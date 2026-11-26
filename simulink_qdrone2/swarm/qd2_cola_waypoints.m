function [pose_d, tomar_foto, n_cola, cola, estado, id_actual] = qd2_cola_waypoints(t, activo, dets, pos2, home2, foto_ok)
%QD2_COLA_WAYPOINTS Cola FIFO de waypoints para el DRON 2 (respondedor) del modelo Swarm 2x.
%   Pegar TODO este archivo en un bloque "MATLAB Function" (Simulink > User-Defined Functions) o
%   dejar el bloque con:  [pose_d,...] = qd2_cola_waypoints(t, activo, dets, pos2, home2, foto_ok)
%   con este archivo en el path. Corre a 1 kHz (paso fijo del modelo) y es compatible con codegen.
%
%   Entradas
%     t        (1)    tiempo de simulación (s) (bloque Clock o el "Time" de QUARC)
%     activo   (1)    1 = el dron 2 sigue la cola (p. ej. el "enable" / mode_switch del modelo)
%     dets     (Kx5)  detecciones del dron 1, una por renglón: [id, clase, x, y, confianza]
%                     (el mismo formato de las 3 ranuras que manda la estación web). id = 0 = vacío.
%                     Se agrega a la cola SOLO la primera vez que llega un id; los envíos repetidos
%                     a 1 kHz no duplican nada.
%     pos2     (1x3+) posición MEDIDA del dron 2 [x y z ...] (p. ej. "V2 Measured Pose (m, rad) [6]")
%     home2    (1x4)  home del dron 2 [x y z yaw] ("home2" del modelo)
%     foto_ok  (1)    1 = la foto del waypoint actual ya se tomó (cámara/estación). Si no hay quien
%                     la confirme, conéctalo a 0: la foto se da por tomada a los T_FOTO s.
%
%   Salidas
%     pose_d     (1x4)    consigna [x y z yaw] para "V2 Desired Pose" (limitada a V_MAX m/s)
%     tomar_foto (1)      1 mientras el dron 2 está quieto sobre el waypoint (dispara la foto)
%     n_cola     (1)      waypoints pendientes (el actual incluido)
%     cola       (MAXQx4) [id, clase, x, y] de cada waypoint pendiente; renglón 1 = el actual
%     estado     (1)      0 ESPERA (cola vacía o inactivo) | 1 EN RUTA | 2 SOBRE EL WAYPOINT (foto)
%     id_actual  (1)      id del waypoint actual (0 si no hay)
%
%   Funcionamiento: cada detección nueva se AGREGA al final de la cola. El dron 2 va al renglón 1.
%   Al llegar (dentro de TOL_XY / TOL_Z durante T_ESTABLE s) pide la foto; con foto_ok (o al pasar
%   T_FOTO s) se BORRA el renglón 1 y se recorre la cola: el 2 pasa a ser el 1. Con la cola vacía
%   regresa a su home.
%#codegen

% ---------------- parámetros (ajustar aquí) ----------------
MAXQ = 16;          % capacidad de la cola
MAXID = 64;         % ids recordados (para no repetir)
Z_VISITA = 0.5;     % altura del dron 2 sobre cada objetivo (m)
TOL_XY = 0.12;      % llegada: error horizontal (m)
TOL_Z = 0.12;       % llegada: error vertical (m)
T_ESTABLE = 1.0;    % s dentro de la tolerancia antes de tomar la foto
T_FOTO = 2.0;       % s máximos esperando foto_ok; después se da por tomada
V_MAX = 0.30;       % rapidez máxima de la consigna (m/s)
R_DUP = 0.25;       % un objetivo a menos de R_DUP de otro pendiente se considera el mismo (m)
LIM_XY = 1.35;      % la consigna se recorta a la arena (m)

persistent q nq vistos nv ref t_prev t_ok t_foto est activo_prev
if isempty(q)
    q = zeros(MAXQ, 4); nq = 0;
    vistos = zeros(MAXID, 1); nv = 0;
    ref = [home2(1), home2(2), home2(3)];
    t_prev = t; t_ok = -1; t_foto = -1; est = 0; activo_prev = 0;
end

dt = t - t_prev;
if dt < 0 || dt > 0.1, dt = 0; end
t_prev = t;

% ---------------- 1) agregar detecciones nuevas al final ----------------
for k = 1:size(dets, 1)
    id = dets(k, 1);
    if id <= 0, continue; end
    visto = false;
    for j = 1:nv
        if vistos(j) == id, visto = true; end
    end
    if visto, continue; end
    if nv < MAXID
        nv = nv + 1; vistos(nv) = id;
    else                                   % lista llena: se recorre (olvida el id más viejo)
        vistos(1:MAXID-1) = vistos(2:MAXID); vistos(MAXID) = id;
    end
    x = dets(k, 3); y = dets(k, 4);
    dup = false;
    for j = 1:nq
        if hypot(q(j, 3) - x, q(j, 4) - y) < R_DUP, dup = true; end
    end
    if ~dup && nq < MAXQ
        nq = nq + 1;
        q(nq, :) = [id, dets(k, 2), x, y];
    end
end

% ---------------- 2) objetivo y máquina de estados ----------------
tomar_foto = 0;
if activo > 0.5 && activo_prev < 0.5
    ref = [pos2(1), pos2(2), pos2(3)];      % al activarse, parte de donde está el dron (sin saltos)
end
activo_prev = activo;

if activo < 0.5
    est = 0; t_ok = -1;
    meta = [home2(1), home2(2), home2(3)];
    ref = meta;                             % inactivo: igual que el modelo original (home)
elseif nq == 0
    est = 0; t_ok = -1;
    meta = [home2(1), home2(2), home2(3)];  % cola vacía: regresa a su home
else
    meta = [min(max(q(1, 3), -LIM_XY), LIM_XY), min(max(q(1, 4), -LIM_XY), LIM_XY), Z_VISITA];
    if est == 0, est = 1; end
    cerca = hypot(pos2(1) - meta(1), pos2(2) - meta(2)) <= TOL_XY && abs(pos2(3) - meta(3)) <= TOL_Z;
    if est == 1
        if cerca
            if t_ok < 0, t_ok = t; end
            if t - t_ok >= T_ESTABLE
                est = 2; t_foto = t;
            end
        else
            t_ok = -1;
        end
    end
    if est == 2
        tomar_foto = 1;
        if foto_ok > 0.5 || t - t_foto >= T_FOTO
            % borrar el waypoint 1 y recorrer la cola
            if nq > 1
                q(1:nq-1, :) = q(2:nq, :);
            end
            q(nq, :) = zeros(1, 4);
            nq = nq - 1;
            est = 1; t_ok = -1; tomar_foto = 0;
            if nq == 0, est = 0; end
        end
    end
end

% ---------------- 3) consigna con rapidez limitada ----------------
if activo > 0.5
    d = meta - ref;
    L = sqrt(d(1)^2 + d(2)^2 + d(3)^2);
    paso = V_MAX * dt;
    if L > paso && L > 0
        ref = ref + d * (paso / L);
    else
        ref = meta;
    end
end

pose_d = [ref(1), ref(2), ref(3), 0];
n_cola = nq;
cola = q;
estado = est;
if nq > 0
    id_actual = q(1, 1);
else
    id_actual = 0;
end
end
