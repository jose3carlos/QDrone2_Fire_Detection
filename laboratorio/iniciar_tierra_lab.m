function iniciar_tierra_lab(modo)
%INICIAR_TIERRA_LAB Abre, compila y arranca el modelo de tierra PID o MPC (R2022a) en la PC del laboratorio.
%   iniciar_tierra_lab('solo')  -> QD2_MissionCtrl_Dual_PID     + config/estacion.json (solo explorador)
%   iniciar_tierra_lab('dual')  -> QD2_MissionCtrl_Dual_PID_2D  + config/estacion_dual.json (2 drones)
%   iniciar_tierra_lab('mpc')   -> QD2_MissionCtrl_Dual_MPC     + config/estacion_dual.json (2 drones, MPC a
%                                  bordo: despega en PID Backup y el switch MPC Mode se pasa a MPC a mano)
%   iniciar_tierra_lab('crackhead') -> el mismo modelo MPC con MPC Mode FIJO en PID Backup todo el vuelo
%                                  (estandar del 29-nov 16:45, docs/ESTANDAR_29NOV.md): doble clic bloqueado
%   Equivale a: cd versiones\R2022a, open_system, qd2_cargar_config, HARDWARE -> Monitor & Tune
%   (qc_build_model + qc_start_model(mdl, 'external'), qc_start_model.html). Lo llama
%   laboratorio\iniciar_lab.ps1. NO guarda el modelo: los cambios al switch son solo en memoria.
if nargin < 1 || isempty(modo), modo = 'solo'; end
crackhead = strcmpi(modo, 'crackhead');
if crackhead, modo = 'mpc'; end
lab = fileparts(mfilename('fullpath'));
raiz = fileparts(lab);
dirv = fullfile(raiz, 'simulink_qdrone2', 'versiones', 'R2022a');
if strcmpi(modo, 'dual')
    mdl = 'QD2_MissionCtrl_Dual_PID_2D';
    json = fullfile(raiz, 'config', 'estacion_dual.json');
elseif strcmpi(modo, 'mpc')
    mdl = 'QD2_MissionCtrl_Dual_MPC';
    json = fullfile(raiz, 'config', 'estacion_dual.json');
else
    mdl = 'QD2_MissionCtrl_Dual_PID';
    json = fullfile(raiz, 'config', 'estacion.json');
end
fprintf('\n=== Modelo de tierra: %s (%s) ===\n', mdl, json);
fprintf('Antes de seguir: Motive cerrado, Command Source = 0, switches Arm / Takeoff-Land / E-Stop ABAJO.\n');
cd(dirv);                                   % el build y external mode usan la carpeta actual
open_system(fullfile(dirv, [mdl '.slx']));
qd2_cargar_config(mdl, json);               % comillas en ExtModeMexArgs y rutas de Motive (en memoria)
args = get_param(mdl, 'ExtModeMexArgs');
if isempty(args) || args(1) ~= ''''
    error('iniciar_tierra_lab:args', 'ExtModeMexArgs sin comillas: %s', args);
end
if strcmpi(modo, 'mpc')
    registrar_respuesta_mpc(mdl);           % solo en memoria (29-nov): estado del MPC a bordo
    preparar_mpc_mode(mdl, crackhead);      % PID Backup ANTES del build; si no se puede, no se compila
end
fprintf('Compilando y descargando (unos 20 s)...\n');
t0 = tic;
qc_build_model(mdl);
fprintf('Build OK en %.0f s. Conectando y arrancando (Monitor & Tune)...\n', toc(t0));
qc_start_model(mdl, 'external');
if strcmpi(modo, 'mpc')
    verificar_pid_backup(mdl, crackhead);   % candado: con el modelo corriendo debe seguir en PID Backup
end
fprintf(['\nModelo de tierra corriendo. El tiempo T= de Simulink debe avanzar.\n' ...
    'NO guardes el modelo. Para detenerlo: Stop en la pestana HARDWARE (nunca con un dron en el aire).\n']);
end

function b = bloque_mpc_mode(mdl)
b = find_system(mdl, 'LookUnderMasks', 'all', 'Name', 'MPC Mode');
if numel(b) ~= 1
    error('iniciar_tierra_lab:mpcmode', ['Encontre %d bloques MPC Mode en %s (se espera 1): no se compila. ' ...
        'Sin el switch en PID Backup los drones despegarian con el MPC (volteo al dron 1 el 29-nov).'], numel(b), mdl);
end
b = b{1};
end

function preparar_mpc_mode(mdl, crackhead)
%PREPARAR_MPC_MODE Deja el switch MPC Mode en PID Backup antes del build, solo en memoria.
%   El .slx trae InitFcn = set_param(gcb,'sw','0'), que lo regresa a MPC en CADA arranque (tambien al hacer
%   Stop y Start desde Simulink sin el lanzador), y despegar con MPC volteo al dron 1 el 29-nov. Aqui se
%   le quita ese InitFcn y se pone sw = '1' (entrada de arriba: PID Backup, valor 0) antes de compilar, asi
%   el modelo arranca ya en PID Backup y se queda asi aunque se reinicie desde Simulink en este MATLAB.
%   crackhead (estandar 29-nov 16:45): ademas se bloquea el doble clic del switch (OpenFcn), para que
%   nadie lo pase a MPC por costumbre. Con 'mpc' (MPC a bordo) el doble clic sigue funcionando.
b = bloque_mpc_mode(mdl);
set_param(b, 'InitFcn', '');
set_param(b, 'sw', '1');
if crackhead
    set_param(b, 'OpenFcn', ['fprintf(2, ''CRACKHEAD: MPC Mode esta bloqueado en PID Backup todo el vuelo ' ...
        '(estandar 29-nov). Para volar MPC a bordo, vuelve a correr INICIAR_DUAL.bat y elige 3.\n'');']);
else
    set_param(b, 'OpenFcn', '');            % quita el candado de un crackhead anterior en esta sesion
end
if ~strcmp(get_param(b, 'sw'), '1')
    error('iniciar_tierra_lab:mpcmode', 'MPC Mode no quedo en PID Backup (sw = %s): no se compila.', get_param(b, 'sw'));
end
if crackhead
    fprintf('MPC Mode = PID Backup antes del build (InitFcn quitado en memoria, doble clic bloqueado: CRACKHEAD).\n');
else
    fprintf('MPC Mode = PID Backup antes del build (InitFcn quitado en memoria).\n');
end
end

function verificar_pid_backup(mdl, crackhead)
%VERIFICAR_PID_BACKUP Candado despues de qc_start_model: si el switch no esta en PID Backup se intenta
%   ponerlo; si no se puede, se detiene el modelo de tierra (sin tierra los drones no despegan) y se avisa.
b = bloque_mpc_mode(mdl);
if ~strcmp(get_param(b, 'sw'), '1')
    try
        set_param(b, 'sw', '1');
    catch
    end
end
if ~strcmp(get_param(b, 'sw'), '1')
    try
        qc_stop_model(mdl);
    catch
    end
    error('iniciar_tierra_lab:mpcmode', ['MPC Mode no esta en PID Backup con el modelo corriendo (sw = %s): ' ...
        'se detuvo la tierra. NO despegues; vuelve a correr INICIAR_DUAL.bat.'], get_param(b, 'sw'));
end
if crackhead
    fprintf(['\nCRACKHEAD: MPC Mode = PID Backup todo el vuelo (doble clic bloqueado). Es el PID del Equipo2 ' ...
        'con la logica de mision MPC.\n']);
else
    fprintf('\nMPC Mode = PID Backup. Pasa a MPC a mano (doble clic) con los dos drones en HOVER_READY.\n');
end
end

function registrar_respuesta_mpc(mdl)
%REGISTRAR_RESPUESTA_MPC Agrega EN MEMORIA (el .slx no se guarda) un To Host File con la respuesta
%   de 8 doubles de cada dron MPC: [timestamp fsm bateria mpc_status T roll pitch 2] (ARQUITECTURA 3.2).
%   La tierra ya la recibe (Goto globales QDrone1_Telemetry / QDrone2_Telemetry) pero solo usa la FSM y
%   la bateria; asi queda registrado que controlador volaba (mpc_status: 0 MPC aplicado, 1 MPC sin
%   converger aplicado, 2 entrada invalida -> PIV, 3 MPC inactivo (FSM fuera de 4-6), 4 PIV elegido con
%   el switch en PID Backup) y los comandos [T roll pitch] que salieron al estabilizador.
%   Archivo: saved_data/<modelo>/log_<fecha>_RespuestaMPC.mat, variable mpc_resp_data = 17 filas
%   (tiempo, 8 del dron 1, 8 del dron 2) a 50 Hz. No toca ningun bloque existente.
nom = 'Registro respuesta MPC (en memoria)';
if ~isempty(find_system(mdl, 'SearchDepth', 1, 'Name', nom))
    return;
end
s = [mdl '/' nom];
add_block('built-in/Subsystem', s, 'Position', [-600 -300 -420 -220], 'BackgroundColor', 'yellow');
add_block('simulink/Signal Routing/From', [s '/From D1'], 'GotoTag', 'QDrone1_Telemetry', 'Position', [40 30 160 50]);
add_block('simulink/Signal Routing/From', [s '/From D2'], 'GotoTag', 'QDrone2_Telemetry', 'Position', [40 80 160 100]);
add_block('simulink/Signal Routing/Mux', [s '/Mux'], 'Inputs', '2', 'Position', [220 25 225 105]);
add_block('quarc_library/Sinks/To Host/To Host File', [s '/To Host File'], 'Position', [290 45 380 85]);
set_param([s '/To Host File'], ...
    'file_name', 'saved_data/%m/log_%{regexprep(char(datetime),'' '',''_'')}_RespuestaMPC.mat', ...
    'variable_name', 'mpc_resp_data', 'decimation', '20');
add_line(s, 'From D1/1', 'Mux/1');
add_line(s, 'From D2/1', 'Mux/2');
add_line(s, 'Mux/1', 'To Host File/1');
fprintf('Registro de la respuesta MPC agregado en memoria: saved_data/%s/log_<fecha>_RespuestaMPC.mat\n', mdl);
end
