function prueba_cola_waypoints()
%PRUEBA_COLA_WAYPOINTS Prueba de qd2_cola_waypoints sin hardware.
%   1) Simulación en MATLAB a 1 kHz con un dron 2 de primer orden: orden FIFO, ids repetidos,
%      duplicado por distancia, foto por foto_ok y por tiempo, cola vacía -> home, rapidez máxima.
%   2) Compila la función dentro de un bloque MATLAB Function en un modelo desechable (tempdir) y lo
%      simula 2 s, para comprobar que Simulink la acepta (codegen).
aqui = fileparts(mfilename('fullpath'));
addpath(aqui);
clear qd2_cola_waypoints

dt = 0.001; T = 90; n = round(T / dt);
home2 = [-0.9, -0.9, 1.0, 0];
pos = home2(1:3);
tau = 0.4;                                   % dron 2 ~ primer orden detrás de su consigna
visitas = zeros(0, 2); fotos = 0; vmax = 0; est_prev = 0; id_prev = 0;
log_pos = zeros(n, 3); log_est = zeros(n, 1); log_n = zeros(n, 1);
for i = 1:n
    t = (i - 1) * dt;
    activo = double(t >= 2);
    dets = zeros(3, 5);
    if t >= 3,  dets(1, :) = [11, 1,  1.00,  1.00, 0.95]; end   % llega y se repite a 1 kHz
    if t >= 4,  dets(2, :) = [12, 0, -1.00,  0.80, 0.93]; end
    if t >= 5,  dets(3, :) = [13, 1, -0.95,  0.90, 0.92]; end   % a 0.11 m del 12 -> duplicado
    if t >= 30, dets(3, :) = [14, 0,  0.50, -1.00, 0.97]; end
    persistent_foto = 0;
    if t > 25 && est_prev == 2, persistent_foto = 1; end          % desde el 2.o waypoint, la cámara confirma
    [pose_d, tomar, nq, cola, est, id] = qd2_cola_waypoints(t, activo, dets, pos, home2, persistent_foto);
    pos_ant = pos;
    pos = pos + (pose_d(1:3) - pos) * (dt / tau);
    if i > 1, vmax = max(vmax, norm(pose_d(1:3) - ref_ant) / dt); end
    ref_ant = pose_d(1:3);
    if est_prev == 2 && est ~= 2
        visitas(end + 1, :) = [id_prev, t]; %#ok<AGROW>
        fotos = fotos + 1;
    end
    est_prev = est; id_prev = id;
    log_pos(i, :) = pos; log_est(i) = est; log_n(i) = nq;
end
fprintf('Visitados (id, t): %s\n', mat2str(visitas, 4));
fprintf('Rapidez máxima de la consigna: %.3f m/s\n', vmax);
fprintf('Cola máx: %d | al final: %d | estado final: %d | pos final (%.2f, %.2f, %.2f)\n', ...
    max(log_n), log_n(end), log_est(end), pos(1), pos(2), pos(3));
assert(isequal(visitas(:, 1)', [11 12 14]), 'orden FIFO incorrecto o duplicados');
assert(max(log_n) == 2, 'el id 13 (duplicado por distancia) no debía entrar');
assert(vmax <= 0.30 + 1e-6, 'la consigna excede V_MAX');
assert(norm(pos(1:2) - home2(1:2)) < 0.05 && abs(pos(3) - home2(3)) < 0.05, 'no regresó al home');
assert(visitas(1, 2) > 0 && visitas(2, 2) - visitas(1, 2) > 0, 'tiempos');
fprintf('OK prueba en MATLAB\n');

% --- 2) bloque MATLAB Function en un modelo desechable ---
mdl = 'qd2_cola_tmp';
d = tempname; mkdir(d); viejo = cd(d);
limpiar = onCleanup(@() fin(mdl, viejo, d));
new_system(mdl);
set_param(mdl, 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.001', 'StopTime', '2');
blk = [mdl '/Cola'];
add_block('simulink/User-Defined Functions/MATLAB Function', blk);
rt = sfroot; ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = fileread(fullfile(aqui, 'qd2_cola_waypoints.m'));
add_block('simulink/Sources/Clock', [mdl '/t']);
add_block('simulink/Sources/Constant', [mdl '/activo'], 'Value', '1');
add_block('simulink/Sources/Constant', [mdl '/dets'], 'Value', '[11 1 1 1 0.9; 0 0 0 0 0; 0 0 0 0 0]');
add_block('simulink/Sources/Constant', [mdl '/pos2'], 'Value', '[0 0 1 0 0 0]');
add_block('simulink/Sources/Constant', [mdl '/home2'], 'Value', '[0 0 1 0]');
add_block('simulink/Sources/Constant', [mdl '/foto_ok'], 'Value', '0');
ch.SampleTime = '0.001';                        % como en el modelo: 1 kHz
for c = {'activo', 'dets', 'pos2', 'home2', 'foto_ok'}, set_param([mdl '/' c{1}], 'SampleTime', '0.001'); end
nombres = {'t', 'activo', 'dets', 'pos2', 'home2', 'foto_ok'};
for k = 1:6, add_line(mdl, [nombres{k} '/1'], sprintf('Cola/%d', k)); end
salidas = {'pose_d', 'tomar_foto', 'n_cola', 'cola', 'estado', 'id_actual'};
for k = 1:6
    add_block('simulink/Sinks/To Workspace', [mdl '/' salidas{k}], 'VariableName', ['s_' salidas{k}], 'SaveFormat', 'Array');
    add_line(mdl, sprintf('Cola/%d', k), [salidas{k} '/1']);
end
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
pd = out.get('s_pose_d'); nc = out.get('s_n_cola');
if ndims(pd) == 3, pd = squeeze(pd)'; end      % señal 1x4 -> To Workspace la guarda como 1x4xN
nc = nc(:);
fprintf('Simulink: %d pasos, n_cola final %d, consigna final (%.3f, %.3f, %.3f)\n', size(pd, 1), nc(end), pd(end, 1), pd(end, 2), pd(end, 3));
assert(nc(end) == 1, 'en Simulink la cola debía tener 1 waypoint');
% 2 s a 0.30 m/s desde (0,0,1) hacia (1,1,0.5): la consigna avanza ~0.6 m
avance = norm(pd(end, 1:3) - [0 0 1]);
fprintf('Simulink: avance de la consigna en 2 s = %.3f m (esperado ~0.60)\n', avance);
assert(abs(avance - 0.6) < 0.01, 'la consigna no avanzó a V_MAX en Simulink');
fprintf('OK bloque MATLAB Function en Simulink\n');
end

function fin(mdl, viejo, d)
if bdIsLoaded(mdl), close_system(mdl, 0); end
cd(viejo);
try, rmdir(d, 's'); catch, end
end
