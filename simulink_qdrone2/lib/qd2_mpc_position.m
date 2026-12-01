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
dx = pos(1) - ref(1);
dy = pos(2) - ref(2);
pxh = c*dx + s*dy;
pyh = -s*dx + c*dy;
vxh = c*vel(1) + s*vel(2);
vyh = -s*vel(1) + c*vel(2);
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
if mst.init_xy == 0
    mst.v_xy_hat = [vxh vyh];
    mst.att_aplicado = [thx thy];   % la inclinación al arrancar no es sesgo
    mst.init_xy = 1;
else
    v_pred = mst.v_xy_hat + Ts*(m.g*mst.th_xy_prev + mst.d_xy_hat);
    e = [vxh vyh] - v_pred;
    if en_fase > 0.5
        mst.v_xy_hat = [vxh vyh];   % fase de despegue: d_xy_hat congelado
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
        mst.b_att_hat = mst.b_att_hat + (Ts/m.tau_bias_att)*(eb - mst.b_att_hat);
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

fx = m.Fxy*[pxh; vxh; thx - th_ss(1)];
fx(1) = fx(1) - m.Rdxy*(mst.ux_prev - th_ss(1));
U0 = [mst.Ux(2:N); mst.Ux(N)] - th_ss(1);
[Ux, rx] = fista(m.Hxy, fx, lb - th_ss(1), ub - th_ss(1), U0, m.Lxy, m.n_iter);
Ux = Ux + th_ss(1);

fy = m.Fxy*[pyh; vyh; thy - th_ss(2)];
fy(1) = fy(1) - m.Rdxy*(mst.uy_prev - th_ss(2));
U0 = [mst.Uy(2:N); mst.Uy(N)] - th_ss(2);
[Uy, ry] = fista(m.Hxy, fy, lb - th_ss(2), ub - th_ss(2), U0, m.Lxy, m.n_iter);
Uy = Uy + th_ss(2);

% ---------------- Eje vertical -------------------------------------------
dk = zeros(N,1);
a_ff0 = 0;
usar_ff = (m.usar_ff > 0.5) && all(isfinite(other(1:6)));
for k = 1:N
    a_ff = 0;
    if usar_ff
        tk = (k-1)*Ts;
        ps = pos + vel*tk;
        po = other(1:3) + other(4:6)*tk;
        F = qd2_downwash(ps, po, m.dw);
        a_ff = F(3)/masa;
    end
    if k == 1
        a_ff0 = a_ff;
    end
    dk(k) = mst.d_hat + a_ff;
end
lbz = (m.T_min - p.T_trim)*ones(N,1) + masa*dk;
ubz = (m.T_max - p.T_trim)*ones(N,1) + masa*dk;
fz = m.Fz*[pos(3) - ref(3); vel(3)];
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
mst.att_model = mst.att_model + al*([Ux(1) Uy(1)] - mst.att_model);
mst.att_aplicado = mst.att_aplicado + al*(u_aplicado - mst.att_aplicado);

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
