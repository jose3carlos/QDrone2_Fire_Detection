function [u, mst, info] = qd2_mpc_position(x_est, ref, other, p, mst)
%QD2_MPC_POSITION MPC lineal de posición a bordo (50 Hz), sustituye al PID
%   de posición del COMMANDER (ANGLE MODE). Ver docs/ARQUITECTURA.md §4.
%
%   [u, mst, info] = qd2_mpc_position(x_est, ref, other, p, mst)
%
%   x_est : 9x1 [x y z vx vy vz roll pitch yaw] estimados a bordo (RSF).
%   ref   : 4x1 [x y z yaw] deseados (ya suavizados por el Pose Switchbox).
%   other : 6x1 [x y z vx vy vz] del otro dron (índices 17-22 del mensaje
%           MPC). Si other(3) no es finito no se usa feedforward.
%   p     : qd2_params() (usa p.mpc, p.T_trim, p.masa, p.g). El modelo de
%           downwash del feedforward es p.mpc.dw (desde dic-2026; antes p.dw,
%           que ahora solo usa la planta de las simulaciones).
%   mst   : estado persistente, qd2_mpc_init(p) al arrancar.
%
%   u     : 5x1 [T roll pitch yaw_rate status]  (N, rad, rad, rad/s, -)
%           mismo orden que la salida del COMMANDER original + status:
%           0 = ok, 1 = FISTA no alcanzó la tolerancia (se aplica igual la
%           última iteración), 2 = entrada inválida (NaN) -> hover nivelado.
%   info  : struct con residuos por eje, d_hat, a_ff y comando sin saturar.
%
%   Modelo por eje: doble integrador + retardo de primer orden en actitud
%   (tau_att identificado). QP con cotas de caja en roll/pitch (+-att_max) y
%   empuje [T_min, T_max] resuelto con FISTA (iteraciones fijas, reinicio
%   adaptativo, arranque en caliente). En z: observador de perturbación
%   (offset-free) + feedforward de downwash con la pose del otro dron
%   (qd2_downwash con p.mpc.dw), propagada con su velocidad sobre el horizonte.
%   Yaw: control P como el original.
%   Fase de despegue (p.mpc.usar_despegue, dic-2026): si el MPC arranca con el
%   dron debajo de p.mpc.z_desp, acota roll/pitch a att_max_desp, congela el
%   observador xy y el sesgo de actitud, acota d_hat a +-d_max_desp y lo
%   arranca en g - T_hover_medido/masa, hasta pasar z_desp o t_desp_max s.
%   Ver qd2_mpc_build.
%   Versión final (dic-2026), tres mejoras, cada una con su bandera (todas en
%   0 = exactamente la cuenta anterior; ver qd2_mpc_build):
%   - p.mpc.usar_vref: v_r se estima a bordo de los valores sucesivos de ref
%     (robusto a paquetes repetidos por WiFi y a saltos de consigna) y el
%     error horizontal pasa a [p - r; v - v_r; th], que con v_r constante
%     tiene el mismo modelo LTI: el dron sigue la rampa del rate limiter
%     (escape a 1.5 m/s) en vez de frenar contra ella. Con
%     p.mpc.usar_vref_frena la v_r usada se acota cerca del borde de las
%     consignas para poder frenar antes de la pared.
%   - p.mpc.usar_retardo: compensación del retardo puro de actitud (~0.10 s):
%     el QP horizontal se resuelve desde el estado (de error) PREDICHO
%     p.mpc.n_retardo pasos adelante con los comandos ya mandados
%     (mst.u_buf), con los pesos *_r; el sesgo de actitud compara contra el
%     comando retrasado, el observador xy usa w_obs_xy_r y el filtro del
%     sesgo tau_bias_att_r.
%   - p.mpc.usar_tubo_dw: estrecha las cotas de empuje de los pasos futuros
%     del QP de z donde el chorro predicho está activo, con el margen
%     conforme calibrado en vuelo (m.cp_q, m.cp_kappa).
%   Ninguna agrega códigos de status.
%#codegen

m  = p.mpc;
N  = size(m.Hxy, 1);
Ts = m.Ts;
masa = p.masa;

info.res = [0 0 0];
info.d_hat = mst.d_hat;
info.a_ff = 0;
info.T_vert = p.T_trim;

if any(~isfinite(x_est(1:9))) || any(~isfinite(ref(1:4)))
    u = [p.T_trim; 0; 0; 0; 2];
    mst.init = 0;
    mst.init_xy = 0;
    mst.vr_init = 0;            % usar_vref: el próximo ref válido arranca de cero
    return;
end

pos = x_est(1:3);
vel = x_est(4:6);
phi = x_est(7); th = x_est(8); psi = x_est(9);

% ---------------- Fase de despegue (usar_despegue, dic-2026) -------------
% Se decide en la primera llamada válida después de qd2_mpc_init: activa solo
% si el dron está debajo de z_desp (FSM 4 recién empezada, o un cambio
% PIV -> MPC muy cerca del piso). Arrancar más arriba la deja terminada.
% d_hat se siembra una sola vez, al decidirla.
en_fase = 0;
if m.usar_despegue > 0.5
    if mst.fase_desp < -0.5
        mst.fase_desp = double(pos(3) < m.z_desp);
        mst.t_desp = 0;
        if mst.fase_desp > 0.5 && m.usar_obs > 0.5
            % el empuje real de hover es ~T_hover_medido, no T_trim
            mst.d_hat = min(max(m.g - m.T_hover_medido/m.masa, -m.d_max_desp), m.d_max_desp);
        end
    end
    if mst.fase_desp > 0.5
        mst.t_desp = mst.t_desp + Ts;
        if pos(3) >= m.z_desp || mst.t_desp >= m.t_desp_max
            mst.fase_desp = 0;
        end
    end
    en_fase = double(mst.fase_desp > 0.5);
end

% ---------------- Velocidad de la referencia (usar_vref, dic-2026) -------
% Referencia efectiva r = ref (+ extrapolación si el paquete viene repetido)
% y su velocidad v_r (marco mundo). Con usar_vref = 0 no se toca nada.
r_x = ref(1); r_y = ref(2); r_z = ref(3);
vr_x = 0; vr_y = 0; vr_z = 0;
if m.usar_vref > 0.5
    [mst, vr_w, r_ext] = estimar_vref(ref, mst, m, Ts);
    if m.usar_vref_frena > 0.5
        % v_r USADA acotada a la que permite frenar antes del borde de las
        % consignas (la estimada, mst.vr_v, no se toca)
        [vr_w, r_ext] = frenar_vref(vr_w, r_ext, ref, p, m);
    end
    if en_fase < 0.5           % fase de despegue: sin v_r (se sigue estimando)
        % fracción de v_r que se usa: vref_k_lento a la velocidad normal de
        % la misión (|v_r| <= vref_v_lento), 1 en el escape (>= vref_v_rapido)
        vn = sqrt(vr_w(1)*vr_w(1) + vr_w(2)*vr_w(2));
        kv = min(max((vn - m.vref_v_lento)/(m.vref_v_rapido - m.vref_v_lento), 0), 1);
        kv = m.vref_k_lento + (1 - m.vref_k_lento)*kv;
        r_x = ref(1) + kv*r_ext(1);
        r_y = ref(2) + kv*r_ext(2);
        vr_x = kv*vr_w(1);
        vr_y = kv*vr_w(2);
        if m.usar_vref_z > 0.5
            r_z = ref(3) + r_ext(3);
            vr_z = vr_w(3);
        end
    end
end

% ---------------- Observador de perturbación vertical --------------------
if mst.init == 0
    mst.v_hat = vel(3);
    mst.init = 1;
else
    v_pred = mst.v_hat + Ts*(mst.a_cmd_prev + mst.a_ff_prev + mst.d_hat);
    e = vel(3) - v_pred;
    mst.v_hat = v_pred + m.obs_l1*e;
    mst.d_hat = mst.d_hat + m.obs_l2*e;
    mst.d_hat = min(max(mst.d_hat, -m.d_max), m.d_max);
    if en_fase > 0.5
        mst.d_hat = min(max(mst.d_hat, -m.d_max_desp), m.d_max_desp);
    end
end
if m.usar_obs < 0.5
    mst.d_hat = 0;
end

% ---------------- Ejes horizontales (horizon frame) ----------------------
c = cos(psi); s = sin(psi);
dx = pos(1) - r_x;
dy = pos(2) - r_y;
pxh = c*dx + s*dy;
pyh = -s*dx + c*dy;
vxh = c*vel(1) + s*vel(2);
vyh = -s*vel(1) + c*vel(2);
% velocidad RELATIVA a la referencia (usar_vref); si no, la absoluta. El
% observador xy usa siempre la absoluta (v' = g*th + d).
evxh = vxh;
evyh = vyh;
if m.usar_vref > 0.5
    evxh = vxh - (c*vr_x + s*vr_y);
    evyh = vyh - (-s*vr_x + c*vr_y);
end
if m.usar_att_medida > 0.5
    thx = th;
    thy = -phi;
else
    thx = mst.att_model(1);
    thy = mst.att_model(2);
end
% Observador de perturbación horizontal (29-nov-2026, tras el hover 9a con
% error constante de ~0.11 m en x): por eje, v' = g*th + d con d constante.
% Usa la actitud MEDIDA del paso anterior. El MPC trabaja en desviación del
% ángulo de equilibrio th_ss = -d/g (offset-free): con d estimado, la consigna
% deja de tener error permanente. Más lento que el de z (w_obs_xy) para no
% quitar margen frente al retardo de actitud.
% Compensación de retardo (usar_retardo, dic-2026): nd pasos de retardo puro
% entre el comando y la actitud. u_buf guarda los comandos mandados.
ret_on = m.usar_retardo > 0.5;
nd = 0;
if ret_on
    nd = min(max(round(m.n_retardo), 0), size(mst.u_buf, 1));
end
if mst.init_xy == 0
    mst.v_xy_hat = [vxh vyh];
    mst.att_aplicado = [thx thy];   % la inclinación al arrancar no es sesgo
    mst.init_xy = 1;
    if ret_on
        % al arrancar (FSM 4 o cambio PIV -> MPC) no se sabe qué se mandó: se
        % supone que lo que viene en camino es lo que ya se ve (neutro)
        for j = 1:size(mst.u_buf, 1)
            mst.u_buf(j,:) = [thx thy] - mst.b_att_hat;
        end
    end
else
    v_pred = mst.v_xy_hat + Ts*(m.g*mst.th_xy_prev + mst.d_xy_hat);
    e = [vxh vyh] - v_pred;
    if en_fase > 0.5
        mst.v_xy_hat = [vxh vyh];   % fase de despegue: d_xy_hat congelado
    elseif ret_on
        % con retardo compensado: observador más rápido (w_obs_xy_r)
        mst.v_xy_hat = v_pred + m.obs_xy_l1_r*e;
        mst.d_xy_hat = mst.d_xy_hat + m.obs_xy_l2_r*e;
        mst.d_xy_hat = min(max(mst.d_xy_hat, -m.d_max_xy), m.d_max_xy);
    else
        mst.v_xy_hat = v_pred + m.obs_xy_l1*e;
        mst.d_xy_hat = mst.d_xy_hat + m.obs_xy_l2*e;
        mst.d_xy_hat = min(max(mst.d_xy_hat, -m.d_max_xy), m.d_max_xy);
    end
end
mst.th_xy_prev = [thx thy];
if m.usar_obs_xy < 0.5
    mst.d_xy_hat = [0 0];
end
th_ss = min(max(-mst.d_xy_hat/m.g, -0.5*m.att_max), 0.5*m.att_max);
% Sesgo de actitud (29-nov-2026, hover 9a con el observador: el dron quedó
% quieto a -0.13 m en x con pitch MEDIDO ~0 mientras el MPC pedía ~+2 deg; el
% estabilizador no lleva la actitud al comando y el observador de arriba no lo
% ve). b = actitud medida - respuesta de primer orden a lo que se mandó,
% filtrado lento (tau_bias_att). Los comandos que salen se corrigen con -b.
if m.usar_bias_att > 0.5 && m.usar_att_medida > 0.5
    if en_fase < 0.5                % fase de despegue: b_att_hat congelado
        eb = [thx thy] - mst.att_aplicado;
        if ret_on
            mst.b_att_hat = mst.b_att_hat + (Ts/m.tau_bias_att_r)*(eb - mst.b_att_hat);
        else
            mst.b_att_hat = mst.b_att_hat + (Ts/m.tau_bias_att)*(eb - mst.b_att_hat);
        end
        mst.b_att_hat = min(max(mst.b_att_hat, -m.b_max_att), m.b_max_att);
    end
else
    mst.b_att_hat = [0 0];
end

att_lim = m.att_max;
if en_fase > 0.5
    att_lim = min(m.att_max, m.att_max_desp);
end
lb = -att_lim*ones(N,1);
ub =  att_lim*ones(N,1);

if ret_on
    % Predictor: estado de ERROR [p - r; v - v_r; th - th_ss] dentro de nd
    % pasos, con los comandos ya mandados que todavía no llegan a la actitud
    % (el de hace nd pasos es el que actúa ahora). Lo que se logra es
    % mandado + sesgo. Con v_r constante el error tiene el mismo modelo LTI
    % (Axy, Bxy), así que la predicción ya incluye que la referencia avanza
    % v_r*nd*Ts. El QP es el mismo (pesos *_r) desde el estado predicho: su
    % primer comando actúa dentro de nd pasos.
    xpx = [pxh; evxh; thx - th_ss(1)];
    xpy = [pyh; evyh; thy - th_ss(2)];
    for j = nd:-1:1
        ue = mst.u_buf(j,:) + mst.b_att_hat - th_ss;
        xpx = m.Axy*xpx + m.Bxy*ue(1);
        xpy = m.Axy*xpy + m.Bxy*ue(2);
    end
    fx = m.Fxy_r*xpx;
    fx(1) = fx(1) - m.Rdxy_r*(mst.ux_prev - th_ss(1));
    U0 = [mst.Ux(2:N); mst.Ux(N)] - th_ss(1);
    [Ux, rx] = fista(m.Hxy_r, fx, lb - th_ss(1), ub - th_ss(1), U0, m.Lxy_r, m.n_iter);
    Ux = Ux + th_ss(1);

    fy = m.Fxy_r*xpy;
    fy(1) = fy(1) - m.Rdxy_r*(mst.uy_prev - th_ss(2));
    U0 = [mst.Uy(2:N); mst.Uy(N)] - th_ss(2);
    [Uy, ry] = fista(m.Hxy_r, fy, lb - th_ss(2), ub - th_ss(2), U0, m.Lxy_r, m.n_iter);
    Uy = Uy + th_ss(2);
else
    fx = m.Fxy*[pxh; evxh; thx - th_ss(1)];
    fx(1) = fx(1) - m.Rdxy*(mst.ux_prev - th_ss(1));
    U0 = [mst.Ux(2:N); mst.Ux(N)] - th_ss(1);
    [Ux, rx] = fista(m.Hxy, fx, lb - th_ss(1), ub - th_ss(1), U0, m.Lxy, m.n_iter);
    Ux = Ux + th_ss(1);

    fy = m.Fxy*[pyh; evyh; thy - th_ss(2)];
    fy(1) = fy(1) - m.Rdxy*(mst.uy_prev - th_ss(2));
    U0 = [mst.Uy(2:N); mst.Uy(N)] - th_ss(2);
    [Uy, ry] = fista(m.Hxy, fy, lb - th_ss(2), ub - th_ss(2), U0, m.Lxy, m.n_iter);
    Uy = Uy + th_ss(2);
end

% ---------------- Eje vertical -------------------------------------------
dk = zeros(N,1);
a_ff0 = 0;
usar_ff = (m.usar_ff > 0.5) && all(isfinite(other(1:6)));
usar_tubo = (m.usar_tubo_dw > 0.5) && usar_ff;
delta = zeros(N,1);
for k = 1:N
    a_ff = 0;
    if usar_ff
        tk = (k-1)*Ts;
        ps = pos + vel*tk;
        po = other(1:3) + other(4:6)*tk;
        F = qd2_downwash(ps, po, m.dw);
        a_ff = F(3)/masa;
        if usar_tubo
            delta(k) = margen_dw(ps, po, -F(3), tk, m);
        end
    end
    if k == 1
        a_ff0 = a_ff;
    end
    dk(k) = mst.d_hat + a_ff;
end
lbz = (m.T_min - p.T_trim)*ones(N,1) + masa*dk;
ubz = (m.T_max - p.T_trim)*ones(N,1) + masa*dk;
% Tubo conforme de downwash (usar_tubo_dw, dic-2026): reserva de empuje
% delta_k en los pasos futuros donde el chorro predicho está activo, para que
% el plan no cuente con llegar al tope si el chorro real es más fuerte que el
% modelo (dentro del cuantil conforme). Solo estrecha la caja [T_min, T_max];
% si cruzaría las cotas, ese paso queda con las nominales.
if usar_tubo
    for k = 1:N
        if k >= m.tubo_k0 && delta(k) > 0
            lt = lbz(k) + delta(k);
            ut = ubz(k) - delta(k);
            if lt <= ut
                lbz(k) = lt;
                ubz(k) = ut;
            end
        end
    end
end
if m.usar_vref > 0.5 && m.usar_vref_z > 0.5
    fz = m.Fz*[pos(3) - r_z; vel(3) - vr_z];
else
    fz = m.Fz*[pos(3) - ref(3); vel(3)];
end
fz(1) = fz(1) - m.Rdz*mst.uz_prev;
U0 = [mst.Uz(2:N); mst.Uz(N)];
[Uz, rz] = fista(m.Hz, fz, lbz, ubz, U0, m.Lz, m.n_iter);

% ---------------- Comandos -------------------------------------------------
% Ux/Uy son la actitud que se quiere lograr; se manda esa menos el sesgo
% estimado (b_att_hat = 0 si usar_bias_att = 0: igual que antes).
u_aplicado = min(max([Ux(1) Uy(1)] - mst.b_att_hat, -att_lim), att_lim);
pitch_c = u_aplicado(1);
roll_c  = -u_aplicado(2);
T_vert  = p.T_trim + Uz(1) - masa*dk(1);
cinc = max(cos(phi)*cos(th), 0.5);
T = min(max(T_vert/cinc, m.T_min), m.T_max);
yaw_rate = m.yaw_kp*qd2_wrap_pi(ref(4) - psi);
yaw_rate = min(max(yaw_rate, -m.yaw_rate_max), m.yaw_rate_max);

% memoria
mst.Ux = Ux; mst.Uy = Uy; mst.Uz = Uz;
mst.ux_prev = Ux(1); mst.uy_prev = Uy(1); mst.uz_prev = Uz(1);
mst.a_cmd_prev = T*cinc/masa - p.g;
mst.a_ff_prev = a_ff0;
al = Ts/m.tau_att;
if ret_on
    % modelo con retardo: en el próximo intervalo actúa el comando de hace nd
    % pasos (el de este paso si nd = 0). Lo usan el sesgo de actitud
    % (att_aplicado) y, sin actitud medida, el estado del modelo.
    u_act = u_aplicado;
    if nd > 0
        u_act = mst.u_buf(nd,:);
    end
    mst.att_model = mst.att_model + al*(u_act + mst.b_att_hat - mst.att_model);
    mst.att_aplicado = mst.att_aplicado + al*(u_act - mst.att_aplicado);
    for j = size(mst.u_buf, 1):-1:2
        mst.u_buf(j,:) = mst.u_buf(j-1,:);
    end
    mst.u_buf(1,:) = u_aplicado;
else
    mst.att_model = mst.att_model + al*([Ux(1) Uy(1)] - mst.att_model);
    mst.att_aplicado = mst.att_aplicado + al*(u_aplicado - mst.att_aplicado);
end

status = 0;
if rx > m.tol_kkt || ry > m.tol_kkt || rz > 10*m.tol_kkt
    status = 1;
end
u = [T; roll_c; pitch_c; yaw_rate; status];
info.res = [rx ry rz];
info.d_hat = mst.d_hat;
info.a_ff = a_ff0;
info.T_vert = T_vert;
end

% =========================================================================
function [mst, vr, r_ext] = estimar_vref(ref, mst, m, Ts)
% Velocidad de la referencia a partir de los valores sucesivos de ref,
% robusta al jitter del WiFi (ref repetido 1-3 ciclos y luego un salto que
% cubre esos ciclos) y a saltos de consigna. Ver qd2_mpc_build (usar_vref).
%   vr    : [vx vy vz] (m/s, marco mundo), |vr xy| <= vref_max
%   r_ext : [dx dy dz] extrapolación del ref mientras viene repetido
r = [ref(1) ref(2) ref(3)];
if mst.vr_init < 0.5
    mst.vr_ref = r;
    mst.vr_v = [0 0 0];
    mst.vr_n = 0;
    mst.vr_init = 1;
else
    n = mst.vr_n + 1;                         % ciclos desde el último cambio
    d = r - mst.vr_ref;
    if max(abs(d)) > m.vref_eps
        % paquete nuevo: velocidad media desde el cambio anterior (si hubo
        % ciclos repetidos, el salto los cubre)
        vm = d/(n*Ts);
        a = 1 - exp(-(n*Ts)/m.vref_tau);
        % prueba de salto: si la consigna venía MOVIÉNDOSE, los ciclos
        % repetidos explican el cambio (se reparte en los n ciclos); si
        % estaba quieta, el movimiento empezó a lo más vref_n_ret+1 ciclos
        % antes (si no, un salto tras una espera larga parecería lento)
        % Prueba POR EJE (el rate limiter de tierra es por eje: en diagonal
        % la norma llega a 1.5*sqrt(2) m/s). Si venía moviéndose se toleran
        % además vref_n_lag paquetes de atraso del flujo (atraso y luego
        % puesta al día: 2-3 incrementos llegan en un solo ciclo).
        ns = n;
        nl = n + m.vref_n_lag;
        mov = sqrt(mst.vr_v(1)*mst.vr_v(1) + mst.vr_v(2)*mst.vr_v(2)) >= m.vref_v_mov;
        if ~mov
            ns = min(n, m.vref_n_ret + 1);
            nl = ns;
        end
        vs = d/(ns*Ts);
        if max(abs(d(1)), abs(d(2))) > m.vref_salto*Ts*nl
            % salto de consigna xy: si venía moviéndose y el salto va en el
            % mismo sentido (puesta al día más larga que vref_n_lag) se
            % retiene v_r; si no, v_r = 0
            if ~(mov && (d(1)*mst.vr_v(1) + d(2)*mst.vr_v(2)) > 0)
                mst.vr_v(1) = 0;
                mst.vr_v(2) = 0;
            end
        else
            mst.vr_v(1) = mst.vr_v(1) + a*(vm(1) - mst.vr_v(1));
            mst.vr_v(2) = mst.vr_v(2) + a*(vm(2) - mst.vr_v(2));
        end
        if abs(vs(3)) > m.vref_salto_z
            mst.vr_v(3) = 0;                  % salto de consigna z
        else
            mst.vr_v(3) = mst.vr_v(3) + a*(vm(3) - mst.vr_v(3));
        end
        mst.vr_ref = r;
        n = 0;
    elseif n > m.vref_n_ret
        % más ciclos sin cambio de los que explica el jitter: se detuvo
        mst.vr_v = mst.vr_v*exp(-Ts/m.vref_tau);
    end
    mst.vr_n = min(n, 1000);
end
nv = sqrt(mst.vr_v(1)*mst.vr_v(1) + mst.vr_v(2)*mst.vr_v(2));
if nv > m.vref_max
    mst.vr_v(1) = mst.vr_v(1)*(m.vref_max/nv);
    mst.vr_v(2) = mst.vr_v(2)*(m.vref_max/nv);
end
mst.vr_v(3) = min(max(mst.vr_v(3), -m.vref_max_z), m.vref_max_z);
vr = mst.vr_v;
r_ext = [0 0 0];
if m.vref_extrap > 0.5
    r_ext = vr*(min(mst.vr_n, m.vref_n_extrap)*Ts);
end
end

% =========================================================================
function [vr, r_ext] = frenar_vref(vr, r_ext, ref, p, m)
% Cota de la v_r que se usa, por eje (usar_vref_frena): con kv = 1 el MPC
% llega al punto donde la rampa de tierra se detiene a la velocidad de la
% rampa (sin el atraso que hoy lo frena) y se pasa ~v^2/(2a). Se acota
% |v_r,eje| <= sqrt(2*vref_a_frena*dist) con dist = distancia del ref al
% borde de las consignas (qd2_limites_xy, estrechado vref_frena_margen) en
% el sentido de v_r; la extrapolación se escala igual. Lejos del borde no
% cambia nada; en el borde v_r = 0 (lo de hoy).
[lo, hi] = qd2_limites_xy(p);
for ax = 1:2
    if vr(ax) > 0
        dl = (hi(ax) - m.vref_frena_margen) - ref(ax);
    else
        dl = ref(ax) - (lo(ax) + m.vref_frena_margen);
    end
    vcap = sqrt(2*m.vref_a_frena*max(dl, 0));
    if abs(vr(ax)) > vcap
        k = vcap/abs(vr(ax));
        vr(ax) = vr(ax)*k;
        r_ext(ax) = r_ext(ax)*k;
    end
end
end

% =========================================================================
function d = margen_dw(ps, po, fz, tk, m)
% Margen conforme (N) del downwash predicho en un paso del horizonte.
% fz = |F_z| del modelo m.dw en (ps, po); tk = tiempo de extrapolación (s).
d = 0;
dz = po(3) - ps(3);
if ~(dz > 0) || dz > m.dw.dz_max
    return;
end
dx = po(1) - ps(1);
dy = po(2) - ps(2);
r = sqrt(dx*dx + dy*dy);
u = r/m.dw.sigma;
nb = numel(m.cp_q);
if ~(u < m.cp_bins(nb+1))
    return;                       % fuera del chorro (o r no finito)
end
q = m.cp_q(nb);
for i = nb:-1:1
    if u < m.cp_bins(i+1)
        q = m.cp_q(i);
    end
end
% |dF/dr| del gaussiano: fz*r/sigma^2
d = q + m.cp_kappa*(fz*r/(m.dw.sigma*m.dw.sigma))*tk;
d = min(max(d, 0), m.tubo_delta_max);
end

% =========================================================================
function [U, res] = fista(H, f, lb, ub, U0, L, nit)
% FISTA con proyección en caja, reinicio adaptativo e iteraciones fijas.
U = min(max(U0, lb), ub);
Y = U;
t = 1;
for k = 1:nit
    G = H*Y + f;
    Un = min(max(Y - G/L, lb), ub);
    if (G'*(Un - U)) > 0      % reinicio adaptativo (O'Donoghue & Candes)
        t = 1;
        Y = Un;
    else
        tn = (1 + sqrt(1 + 4*t*t))/2;
        Y = Un + ((t - 1)/tn)*(Un - U);
        t = tn;
    end
    U = Un;
end
G = H*U + f;
res = max(abs(U - min(max(U - G/L, lb), ub)));
end
