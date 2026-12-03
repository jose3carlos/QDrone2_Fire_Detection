function m = qd2_mpc_build(p)
%QD2_MPC_BUILD Precalcula las matrices del MPC lineal a bordo.
%   m = qd2_mpc_build(p) se llama desde qd2_params. Construye, para cada
%   eje, la predicción condensada X = Phi*x0 + Gam*U sobre el horizonte N y
%   el QP  min 1/2 U'HU + f'U  s.a.  lb <= U <= ub  que resuelve FISTA.
%
%   Eje horizontal (x e y en horizon frame, idénticos):
%       estado [p; v; th]  (posición relativa a la referencia, velocidad,
%       ángulo real), entrada th_cmd,
%       p' = v,  v' = g*th,  th' = (th_cmd - th)/tau_att.
%       Para y se usa th = -roll (a_y = -g*roll).
%   Eje vertical:
%       estado [z - z_ref; vz], entrada u = dT + masa*d (empuje "neto" que
%       ya cancela la perturbación estimada d = d_hat + a_ff), por lo que el
%       modelo es un doble integrador z'' = u/masa y las cotas de empuje
%       quedan como cotas de caja dependientes de k.
%   Costo: sum (x-r)'Q(x-r) + R u^2 + Rd (du)^2, costo terminal P de la
%   ecuación de Riccati discreta (iteración fija, compatible con codegen).

%#codegen

% Nota codegen: 'm' solo se escribe (nunca se lee mientras se construye).
Ts   = 0.02;      % s (50 Hz)
N    = 20;        % horizonte (constante: fija los tamaños en codegen)
tau  = p.planta.tau_att;
g    = p.g;
masa = p.masa;
% Pesos horizontales reajustados el 29-nov-2026 tras el primer vuelo MPC real
% (vuelo_031346): con [12 3 0] / R 4 / Rd 20 (LQR equivalente 1.6 rad/m, ~3.4x
% el Kp del PID) el lazo x-y oscilaba y divergía (pitch +-40 deg, el dron 1 se
% volteó). Causa: el modelo no incluye el retardo real de actitud (~0.10 s
% identificado + pose y transiciones de tasa). En simulación con retardo puro
% en roll/pitch, los pesos viejos oscilan desde 0.15 s y estos son estables
% hasta 0.25 s (el PID del Equipo2, hasta ~0.15 s). Ver
% docs/HALLAZGOS_PC_LAB_23NOV.md (vuelo MPC del 29-nov).
Qxy  = [1 1.5 0]; % [pos vel ang]   (antes [12 3 0])
Rxy  = 10;        % sobre th_cmd (rad)          (antes 4)
Rdxy = 40;        % sobre cambios de th_cmd     (antes 20)
Qzv  = [60 10];   % [pos vel]
Rz   = 0.05;      % sobre u (N)
Rdz  = 0.2;
% Observador de z: se queda en 6 rad/s. En dic-2026 se probó 9 rad/s: con el
% feedforward de downwash medido (m.dw) casi no aportaba (hundimiento 0.029 ->
% 0.028 m en simulación) y bajaba el retardo de empuje tolerable del lazo z de
% ~40 a ~25 ms (ciclo límite T 5 <-> 30 N). Ver HALLAZGOS_PC_LAB_23NOV.md (1-dic).
w_obs = 6.0;      % rad/s, polo doble del observador de perturbación
lam0  = exp(-w_obs*Ts);
l1    = 2 - 2*lam0;
l2    = (lam0^2 - 1 + l1)/Ts;
% Observador horizontal (29-nov-2026): mismo esquema que el de z, polo doble
% más lento para no quitar margen frente al retardo de actitud.
w_obs_xy = 2.0;   % rad/s
lamxy = exp(-w_obs_xy*Ts);
l1xy  = 2 - 2*lamxy;
l2xy  = (lamxy^2 - 1 + l1xy)/Ts;

% ---------------- Eje horizontal -----------------------------------------
Ac = [0 1 0; 0 0 g; 0 0 -1/tau];
Bc = [0; 0; 1/tau];
[Ad, Bd] = discretizar_zoh(Ac, Bc, Ts);
Q  = diag(Qxy);
P  = riccati_d(Ad, Bd, Q, Rxy);
[Hxy, Fxy] = condensar(Ad, Bd, Q, P, Rxy, Rdxy, N);
Kxy = (Rxy + Bd'*P*Bd) \ (Bd'*P*Ad);   % LQR equivalente (referencia)
% Compensación del retardo de actitud (usar_retardo, dic-2026): mismo modelo
% [p v th] y mismo tamaño de QP, resuelto desde el estado PREDICHO n_retardo
% pasos adelante con los comandos ya mandados (predictor de Smith; equivale
% al modelo aumentado con el retardo, cuyo costo de los primeros n_retardo
% pasos no depende de U). Pesos *_r (reajuste final, dic-2026): el ajuste
% anterior (Qxy_r [8 1.5 10], Rdxy_r 150, observador xy 4 rad/s, sesgo
% 1.5 s; LQR eq. [0.83 0.66 0.84]) solo era robusto con TODO el retardo en
% la actitud; con parte en la pose/velocidad medidas (la pose llega por
% WiFi: HALLAZGOS 23-nov, ping de 2 a 120 ms en el dron 2) entraba en ciclo
% límite (retardo 0.10 s actitud + 0.10 s pose: 28 deg pico a pico). Barrido
% no lineal (qd2_quad_plant 2 ms, retardo de actitud Da 0-0.30 s, de pose Dp
% 0-0.15 s, tau 0.09-0.165 s, escape apilado con jitter de ref) con
% estos pesos (LQR eq. [0.51 0.56 0.78]) y el observador y el sesgo de
% siempre:
% (entre paréntesis, los pesos de arriba sin compensación, que son los de hoy):
%   Da 0.10 + Dp 0.10: sobrepaso 7-9 por ciento, 2 deg p-p (50-160, 13-28 deg)
%   Da 0.30:           sobrepaso 3-8 por ciento (47-66, ciclo límite)
%   Da 0 + Dp 0.15:    sobrepaso 26 por ciento, 4.7 deg p-p (42, 10 deg)
%   nominal (Da 0.10, Dp 0.03): escalón de 0.5 m asentado en 2.2 s (3.2 s)
% A cambio, el pico con una perturbación de 0.5 m/s^2 es ~0.13-0.14 m
% (0.11-0.12 m) y con un sesgo de 2 deg 0.082 m (0.068 m).
% Solo se usan con usar_retardo = 1.
Qxy_r  = [3 1.5 10];  % [pos vel ang]  (antes [8 1.5 10])
Rxy_r  = 10;
Rdxy_r = 80;          % (antes 150)
Pr = riccati_d(Ad, Bd, diag(Qxy_r), Rxy_r);
[Hxy_r, Fxy_r] = condensar(Ad, Bd, diag(Qxy_r), Pr, Rxy_r, Rdxy_r, N);
% Observador xy y filtro del sesgo con retardo compensado: los mismos que sin
% él (2 rad/s y 3 s). Con 4 rad/s / 1.5 s (ajuste anterior) el lazo era
% mucho menos robusto al retardo de la pose.
w_obs_xy_r = 2.0;
lamxr = exp(-w_obs_xy_r*Ts);
l1xr  = 2 - 2*lamxr;
l2xr  = (lamxr^2 - 1 + l1xr)/Ts;

% ---------------- Eje vertical -------------------------------------------
Acz = [0 1; 0 0];
Bcz = [0; 1/masa];
[Adz, Bdz] = discretizar_zoh(Acz, Bcz, Ts);
Qz = diag(Qzv);
Pz = riccati_d(Adz, Bdz, Qz, Rz);
[Hz, Fz] = condensar(Adz, Bdz, Qz, Pz, Rz, Rdz, N);
Kz = (Rz + Bdz'*Pz*Bdz) \ (Bdz'*Pz*Adz);

m.Ts      = Ts;
m.N       = N;
m.n_iter  = 40;        % iteraciones FISTA fijas por eje
m.tau_att = tau;       % s, modelo de actitud (identificado)
m.att_max = 0.25;      % rad, cota de roll/pitch (antes 0.35; 29-nov, ver Qxy)
m.T_min   = 5.0;       % N, empuje mínimo permitido
m.T_max   = 30.0;      % N, empuje máximo permitido (< 43.16 físico)
m.yaw_kp  = p.pid.Kp(4);   % P de yaw como el original (7.5 (rad/s)/rad)
m.yaw_rate_max = 100*pi/180;
m.tol_kkt = 1e-3;      % residuo de gradiente proyectado para status = 0
m.Qxy  = Qxy;  m.Rxy = Rxy;  m.Rdxy = Rdxy;
m.Qz   = Qzv;  m.Rz  = Rz;   m.Rdz  = Rdz;
m.w_obs   = w_obs;
m.obs_l1  = l1;
m.obs_l2  = l2;
m.d_max   = 10.0;      % m/s^2, saturación de la perturbación estimada (antes 6;
                       % con 6 d_hat se quedaba en el tope en los apilados largos)
m.usar_ff = 1;         % feedforward de downwash con la pose del otro dron
% Modelo de downwash DEL CONTROLADOR (dic-2026), separado de p.dw (que es el
% de la planta de las simulaciones). Ajustado a los 4 vuelos apilados del
% 29/30-nov (mpc_0526, mpc_0603, mpc_1645 y crackhead_1930, F = T*cos*cos -
% m*a_z - base, muestras con T < 22 N): F0 = 14 N y sigma = 0.20 m, con el
% otro justo encima a dz = 0.8 m da ~7.8 N (el supuesto anterior, 5.9 N /
% 0.25 m, daba 3.3 N). La dependencia con dz solo está medida entre 0.70 y
% 1.05 m (ahí la fuerza es casi plana); dz_on y l_dec quedan como estaban.
m.dw.F0        = 14.0;   % N  (antes 5.9, supuesto)
m.dw.sigma     = 0.20;   % m  (antes 0.25)
m.dw.dz_on     = 0.10;   % m
m.dw.l_dec     = 1.0;    % m
m.dw.dz_max    = 3.0;    % m
m.dw.ruido_rel = 0.30;   % (no lo usa el controlador; qd2_downwash lo pide)
m.dw.ruido_xy  = 0.15;
% Tubo conforme de downwash (usar_tubo_dw, dic-2026). Margen de empuje
% calibrado con los mismos 4 vuelos apilados: residuo s = |F_medida -
% F_modelo(m.dw)| y cuantil conforme por bloques de 0.5 s (split conformal,
% Mondrian por r/sigma, alpha = 0.10), muestras con T < 22 N (el episodio de
% vuelo_060324 con T > 22 N no es intercambiable con los demás: con él, el
% cuantil de r < 0.2 m sube a 9.4-9.5 N).
% Cobertura leave-one-flight-out 91-100 % por vuelo en esas muestras.
% Con usar_tubo_dw = 1, en los pasos k >= tubo_k0 del horizonte donde el
% chorro predicho está activo (0 < dz <= dz_max, r < cp_bins(end)*sigma) las
% cotas de empuje del QP de z se estrechan en
%   delta_k = cp_q(bin de r_k/sigma) + cp_kappa*|dF/dr|(r_k,dz_k)*(k-1)*Ts,
% acotado a tubo_delta_max. Si el estrechamiento cruzara las cotas se deja
% la cota nominal de ese paso.
% Queda en 0 (dic-2026): en simulación la cota de empuje casi nunca está
% activa en el plan y el hundimiento no cambia de forma medible (con
% ráfagas, +-0.003 m; 4/40 contra 5/40 caídas en el caso límite). Se deja
% el código y la tabla medida para usarla, p. ej., como umbral de alarma.
% usar_tubo_dw = 0: la cuenta es exactamente la de antes.
m.usar_tubo_dw   = 0;
m.cp_alpha       = 0.10;
m.cp_bins        = [0 0.5 1 2 3];        % r/sigma (bordes; último = fin del chorro)
m.cp_q           = [1.70 1.54 1.20 0.83]; % N, cuantil conforme por bin
m.cp_kappa       = 0.135;                % m/s
m.tubo_k0        = 2;    % primer paso estrechado (1 = también el que se aplica)
m.tubo_delta_max = 4.0;  % N
m.usar_obs = 1;        % observador de perturbación (offset-free)
m.w_obs_xy  = w_obs_xy;
m.obs_xy_l1 = l1xy;
m.obs_xy_l2 = l2xy;
m.d_max_xy  = 1.5;     % m/s^2 (~9 deg de inclinación de equilibrio)
m.usar_obs_xy = 1;     % observador horizontal (offset-free en x-y, 29-nov)
m.usar_bias_att = 1;   % estimación del sesgo de actitud (comando vs medida, 29-nov)
m.tau_bias_att  = 3.0; % s, filtro del sesgo (lento frente al lazo de posición)
m.b_max_att     = 0.10; % rad (~5.7 deg)
m.usar_att_medida = 1; % 1 = usa roll/pitch estimados del dron como estado
% Fase de despegue (dic-2026), para despegar en MPC sin PID Backup. Se activa
% solo si el MPC ARRANCA (qd2_mpc_init: al entrar a FSM 4, o al pasar de PIV
% a MPC) con el dron por debajo de z_desp; termina al pasar z_desp o a los
% t_desp_max s. Mientras dura: cota de roll/pitch att_max_desp (en el QP y en
% el comando final), observador xy y sesgo de actitud congelados, d_hat
% acotado a +-d_max_desp, y el observador de z arranca con
% d_hat0 = g - T_hover_medido/masa en vez de 0. Un cambio PIV -> MPC en el
% aire por encima de z_desp no la activa: ese caso queda igual que antes.
% T_hover_medido: empuje real de hover medido en FSM 5 en los RespuestaMPC del
% 29/30-nov (13.8-14.0 N con el Drone Weight de 1.504 kg). Si se cambia el
% Drone Weight, chart_225 reconstruye p.mpc con la masa nueva y d_hat0 se
% ajusta solo (con masa = 13.9/g da 0).
% usar_despegue = 0: la cuenta es exactamente la de antes.
m.usar_despegue = 1;
m.z_desp        = 0.25;  % m
m.t_desp_max    = 3.0;   % s
m.att_max_desp  = 0.20;  % rad (~11.5 deg)
m.d_max_desp    = 3.0;   % m/s^2: si el dron queda atorado en el piso, d_hat
                         % no lleva el empuje hasta el tope (con 10: ~30 N)
m.T_hover_medido = 13.9; % N
% Seguimiento de la VELOCIDAD de la referencia (usar_vref, dic-2026). Con el
% estado [p - r; v; th] una consigna que avanza a v_r (rampa del rate limiter
% de tierra) se ve como "estoy adelante de algo quieto": el término de
% velocidad frena al dron (atraso estacionario g_v/g_p ~ 1.6 s * v_r: 0.53 m a
% 1/3 m/s; en el escape a 1.5 m/s el dron solo llegaba a ~0.54 m/s). Con v_r
% constante el error [p - r; v - v_r; th] tiene EXACTAMENTE el mismo modelo
% LTI, así que basta restar v_r estimada (mismas matrices Hxy/Fxy, y con
% usar_retardo el predictor propaga ese mismo error).
% v_r se estima a bordo de los valores sucesivos de ref (no hay otra fuente):
%  - por WiFi el ref puede REPETIRSE 1-3 ciclos y luego saltar: v se mide como
%    (cambio)/(ciclos desde el último cambio) y se retiene vref_n_ret ciclos
%    sin cambio; después decae a 0 con vref_tau (la consigna se detuvo);
%  - un cambio con velocidad aparente > vref_salto (cambio de waypoint sin
%    rate limiter, tierra desarmada, re-arranque) es un SALTO: v_r = 0;
%  - |v_r| xy acotada a vref_max; ref NaN o qd2_mpc_init reinician todo;
%  - en la fase de despegue no se usa (se sigue estimando).
% vref_extrap = 1: mientras el ref está repetido se extrapola con v_r (hasta
% vref_n_extrap ciclos) para que el error de posición no dé escalones por jitter.
% usar_vref_z: lo mismo en z (tierra limita z a 1/6 m/s). Queda en 0: aporta
% poco y en AUTOLAND la rampa de bajada daría v_r < 0 hasta tocar el piso.
% usar_vref = 0: la cuenta es exactamente la de antes.
m.usar_vref    = 1;
m.usar_vref_z  = 0;
m.vref_extrap  = 1;
m.vref_max     = 1.6;    % m/s, cota de |v_r| xy (escape: 1.5 m/s)
m.vref_max_z   = 0.5;    % m/s
m.vref_salto   = 2.5;    % m/s aparentes POR EJE: un cambio xy > vref_salto*Ts*(n + vref_n_lag)
                         % (n = ciclos desde el cambio anterior) es un salto
m.vref_n_lag   = 2;      % paquetes de atraso tolerados con la consigna en movimiento: si el
                         % flujo se atrasa y se pone al día llegan 2-3 incrementos en un ciclo
                         % (a 1.5 m/s: 3 m/s aparentes por eje; con 0 el escape perdía v_r).
                         % Un salto en el sentido de v_r (puesta al día más larga) retiene v_r
m.vref_salto_z = 1.0;    % m/s aparentes z
m.vref_n_ret   = 5;      % ciclos sin cambio que se atribuyen a jitter (v_r se retiene;
                         % con 3, jitter 30 % + retardo 0.1 s bajaba el escape a 0.90 m)
m.vref_n_extrap = 3;     % ciclos máximos de extrapolación del ref repetido
m.vref_tau     = 0.06;   % s, filtro de v_r y decaimiento al detenerse
m.vref_eps     = 1e-6;   % m, cambio mínimo de ref que cuenta como paquete nuevo
m.vref_v_mov   = 0.05;   % m/s: con |v_r| menor la consigna se considera quieta
% Fracción de v_r que se usa, según |v_r|: vref_k_lento hasta vref_v_lento,
% sube lineal hasta 1 en vref_v_rapido. Con vref_k_lento = 0 la misión
% normal (1/3 m/s) no usa v_r y solo el escape (1.5 m/s) sigue la rampa.
% Con 1 la sigue también a 1/3 m/s: la misión dura ~la mitad (sin atraso de
% 0.5 m), pero el explorador ya no se detiene en los waypoints y pasa sobre
% R en < 1 s (las pruebas test_falla_R/E_apilado, que inyectan la falla
% tras 1 s apilados, dejan de poder inyectarla).
m.vref_k_lento  = 0;
m.vref_v_lento  = 0.5;   % m/s (misión normal: 1/3 m/s)
m.vref_v_rapido = 1.0;   % m/s (escape: p.falla_rate_xy = 1.5 m/s)
% Freno de v_r cerca del borde (usar_vref_frena, dic-2026). Con kv = 1 el dron
% llega a donde se detiene la rampa de tierra a ~1.5 m/s  (sin compensar: llega con
% ~1.6 s*v de atraso) y necesita ~0.45 m para frenar con att_max: en el
% escape hacia el recorte (1.35) cruzaba la pared de 1.5 m. Por eje se usa
% |v_r| <= sqrt(2*vref_a_frena*dist), dist = del ref al borde de las
% consignas (qd2_limites_xy(p) a bordo: +-1.35) estrechado vref_frena_margen
% (+-1.2: cubre las envolventes de config/estacion_dual.json, que a bordo
% no se conocen). Solo acota la v_r USADA; lejos del borde no cambia nada.
% usar_vref_frena = 0 (o usar_vref = 0): la cuenta es la de antes.
m.usar_vref_frena   = 1;
m.vref_a_frena      = 0.75;  % m/s^2 (frenado real con att_max ~2.5 m/s^2, menos retardo y atraso)
m.vref_frena_margen = 0.15;  % m
m.masa = masa;
m.g    = g;
m.T_trim = p.T_trim;
m.Axy = Ad;  m.Bxy = Bd;  m.Pxy = P;
m.Hxy = Hxy; m.Fxy = Fxy;
m.Lxy = lambda_max(Hxy);
m.Kxy = Kxy;
% Compensación de retardo de actitud (dic-2026). usar_retardo = 0: la cuenta
% es exactamente la de antes (no se leen los campos de abajo).
% n_retardo: retardo puro identificado (~0.10 s = 5 pasos), entero en
% [0, 10] (10 = tamaño de mst.u_buf en qd2_mpc_init).
% La bandera va AQUÍ (no en qd2_params) porque chart_225 reconstruye p.mpc
% con qd2_mpc_build(b) cuando el Drone Weight no es el de qd2_params.
m.usar_retardo = 1;
m.n_retardo    = 5;
m.Qxy_r  = Qxy_r;  m.Rxy_r = Rxy_r;  m.Rdxy_r = Rdxy_r;
m.Hxy_r  = Hxy_r;  m.Fxy_r = Fxy_r;
m.Lxy_r  = lambda_max(Hxy_r);
m.w_obs_xy_r  = w_obs_xy_r;
m.obs_xy_l1_r = l1xr;
m.obs_xy_l2_r = l2xr;
m.tau_bias_att_r = 3.0;  % s (antes 1.5)
m.Az = Adz;  m.Bz = Bdz;  m.Pz = Pz;
m.Hz = Hz;   m.Fz = Fz;
m.Lz = lambda_max(Hz);
m.Kz = Kz;
end

% =========================================================================
function [Ad, Bd] = discretizar_zoh(Ac, Bc, Ts)
% Discretización exacta con retenedor de orden cero (exponencial aumentada).
n = size(Ac,1);
M = zeros(n+1, n+1);
M(1:n,1:n) = Ac*Ts;
M(1:n,n+1) = Bc*Ts;
E = expm(M);
Ad = E(1:n,1:n);
Bd = E(1:n,n+1);
end

function P = riccati_d(A, B, Q, R)
% Ecuación algebraica de Riccati discreta por iteración (fija).
P = Q;
for k = 1:3000
    K = (R + B'*P*B) \ (B'*P*A);
    Pn = Q + A'*P*(A - B*K);
    Pn = 0.5*(Pn + Pn');
    if max(abs(Pn(:) - P(:))) < 1e-10*max(1, max(abs(P(:))))
        P = Pn;
        break;
    end
    P = Pn;
end
end

function [H, F] = condensar(A, B, Q, P, R, Rd, N)
% H (NxN) y F (N x n) con  f = F*x0 - Rd*u_prev*e1.
n = size(A,1);
Phi = zeros(n*N, n);
Gam = zeros(n*N, N);
Ak = eye(n);
for k = 1:N
    Ak = A*Ak;
    Phi((k-1)*n+1:k*n, :) = Ak;
    for j = 1:k
        Gam((k-1)*n+1:k*n, j) = A^(k-j)*B;
    end
end
Qb = zeros(n*N, n*N);
for k = 1:N
    if k < N
        Qb((k-1)*n+1:k*n, (k-1)*n+1:k*n) = Q;
    else
        Qb((k-1)*n+1:k*n, (k-1)*n+1:k*n) = P;
    end
end
D = eye(N) - diag(ones(N-1,1), -1);   % diferencias (fila 1: u0 - u_prev)
H = Gam'*Qb*Gam + R*eye(N) + Rd*(D'*D);
H = 0.5*(H + H');
F = Gam'*Qb*Phi;
end

function L = lambda_max(H)
% Valor propio máximo por iteración de potencia (determinista).
n = size(H,1);
v = ones(n,1)/sqrt(n);
L = 0;
for k = 1:300
    w = H*v;
    L = norm(w);
    if L <= 0
        break;
    end
    v = w/L;
end
L = 1.02*L;   % pequeño margen de seguridad para el paso 1/L
end
