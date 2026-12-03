function mst = qd2_mpc_init(p)
%QD2_MPC_INIT Estado inicial (struct de tamaño fijo) de qd2_mpc_position.
%   mst = qd2_mpc_init(p). Llamar al arrancar y cada vez que el dron pase a
%   TAKEOFF_HEIGHT (igual que el reset del integrador del PID original).
%#codegen
N = size(p.mpc.Hxy, 1);
mst.init  = 0;
mst.Ux    = zeros(N,1);   % solución previa (arranque en caliente)
mst.Uy    = zeros(N,1);
mst.Uz    = zeros(N,1);
mst.ux_prev = 0;          % primer comando aplicado en el paso anterior
mst.uy_prev = 0;
mst.uz_prev = 0;
mst.v_hat = 0;            % velocidad vertical estimada por el observador
mst.d_hat = 0;            % perturbación vertical estimada (m/s^2)
mst.a_cmd_prev = 0;       % aceleración vertical comandada en el paso anterior
mst.a_ff_prev  = 0;       % feedforward de downwash usado en el paso anterior
mst.att_model = [0 0];    % [th_x th_y] del modelo si no hay actitud medida
mst.init_xy   = 0;        % observador horizontal (29-nov): 0 = arrancar en el próximo paso
mst.v_xy_hat  = [0 0];    % [vx vy] estimadas (horizon frame)
mst.d_xy_hat  = [0 0];    % perturbación horizontal estimada (m/s^2, horizon frame)
mst.th_xy_prev = [0 0];   % [th_x th_y] medidos en el paso anterior
mst.b_att_hat  = [0 0];   % sesgo de actitud estimado [th_x th_y] (rad): medida - modelo
mst.att_aplicado = [0 0]; % primer orden de los comandos MANDADOS (con la corrección del sesgo)
mst.fase_desp = -1;       % fase de despegue (dic-2026): -1 sin decidir, 1 activa, 0 terminada
mst.t_desp    = 0;        % s dentro de la fase de despegue
mst.u_buf     = zeros(10,2); % comandos [th_x th_y] MANDADOS (usar_retardo, dic-2026):
                          % fila j = el de hace j pasos; tamaño fijo = n_retardo máximo
mst.vr_init   = 0;        % velocidad de la referencia (usar_vref): 0 = sin ref previo
mst.vr_ref    = [0 0 0];  % último ref [x y z] DISTINTO recibido (m)
mst.vr_n      = 0;        % ciclos desde ese cambio
mst.vr_v      = [0 0 0];  % v_r estimada [vx vy vz] (m/s, marco mundo)
end
