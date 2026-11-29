# Librería de misión QDrone 2 (`simulink_qdrone2/lib`)

Funciones MATLAB compatibles con codegen (tamaños fijos, sin cell arrays, sin strings, sin `containers.Map`) para los bloques **MATLAB Function** de los modelos de tierra, del dron (MPC) y de la simulación, y también para el simulador 3D. Implementa el contrato de `docs/ARQUITECTURA.md` §4. Unidades SI en todo.

Probado en R2025a (MATLAB + Simulink): 69/69 pruebas pasan (26-nov-2026: las 62 de antes más 7 del dron caído en dual PID, `test_caido_*`; en R2022a lo esperado es 65 + 4 omitidas, ver `../tests/README.md`). Antes, 62/62 (26-nov-2026, en 633 s: las 60 que ya había ese día más `test_guard_sin_evasion_retiene` y `test_regreso_orden_con_ruta_para_los_dos`). Antes, 58/58 (25-nov-2026, en 366 s: las 54 de abajo más 4 de la envolvente por eje, `test_envolvente_*`; antes, 54/54 el 24-nov-2026: las 43 de abajo más 11 de la pérdida de rastreo sostenida en el aire, `test_trk_*`, en 314 s; ver `../tests/README.md`). Antes, 43/43 (23-nov-2026, noche: las 42 de abajo más `test_ext_mode_args_slx`, que lee el `ExtModeMexArgs` guardado en los 13 `.slx` de tierra; antes, 42/42: las 32 de antes más 10 del modo solo explorador; el 22-nov eran 30 tras la revisión de la reacción a falla a bordo, más `test_actitud_y61` y `test_ext_mode_args`), y un modelo Simulink generado por código compila y simula todas las funciones (ver `../tests/README.md` y la sección "Resultados" al final). Solo usa funciones disponibles en R2022a, pero en R2022a no se probó.

## Cómo usarla en un bloque MATLAB Function

```matlab
function [spE, spR, ctx, tel64] = fcn(t, pose1, pose2, trk1, trk2, py32)
persistent s p
if isempty(p)
    p = qd2_params();          % o un parámetro del bloque con qd2_params_from_config()
    s = qd2_mission_init(p);
end
in.t = t; in.pose1 = pose1; in.pose2 = pose2;          % [x y z yaw]
in.tracked1 = trk1; in.tracked2 = trk2; in.py = py32; in.version = 1;
[s, spE, spR, tel] = qd2_mission_step(s, in, p);
ctx = tel.ctx_guard;
```

- Declara los tamaños de las salidas del bloque (por ejemplo `spE` `[1 4]`, `ctx` `[1 6]`, `tel64` `[64 1]`). Así lo hace `../tests/qd2_prueba_simulink.m`.
- Para usar los valores de `config/estacion.json` (vértices de la N, alturas, `d_min_h`…), construye `QD2P = qd2_params_from_config();` en `InitFcn` y pásalo al bloque como parámetro. Esta función solo corre en MATLAB, no en codegen.
- La primera compilación de un bloque que llama a estas funciones tarda unos 2 minutos.

## Funciones públicas (firmas exactas)

| Función | Firma |
|---|---|
| Parámetros | `p = qd2_params()` · `[p, aviso] = qd2_params_from_config([ruta_json o struct])` (`aviso` = '' o por qué `mision.modo` / `mision.dron_solo` no es válido y se usa dual, o por qué `mision.t_perdida_aterrizar_s` no es válido y se usa 0.2 s, o por qué `mision.t_caido_s` no es válido y se usa 1.0 s, o por qué `mision.limites_x` / `limites_y` no es válido o se recortó; varios, separados por "; ") |
| Roles | `[explorer_id, responder_id, home1, home2, ok] = qd2_assign_roles(p1, p2, tracked1, tracked2)` |
| Waypoints | `[wp, n] = qd2_track_waypoints(vertices, spacing, z [, n_vertices])` → `wp` 128x4 `[x y z yaw]` |
| Supervisor | `s = qd2_mission_init(p)` · `[s, sp_E, sp_R, tel] = qd2_mission_step(s, in, p)` |
| Separación (PID) | `gs = qd2_guard_init()` · `[spE_o, spR_o, guard_active, gs] = qd2_separation_guard(pE, pR, spE, spR, p [, gs, ctx])` |
| MPC | `mst = qd2_mpc_init(p)` · `[u, mst, info] = qd2_mpc_position(x_est, ref, other, p, mst)` → `u = [T roll pitch yaw_rate status]` |
| Telemetría | `y64 = qd2_telemetry_pack(t, tel, version, guard_active, pose1, pose2, sp1, sp2, vel1, vel2, aux[, att])`. `att` (opcional) = `[roll1 pitch1 roll2 pitch2]` (rad, por dron) de la Corrected Pose Data `d(4:5)`; llena **y(61)** = roll y **y(62)** = pitch del explorador, y **y(63)** = 1 si son válidos (explorador 1 o 2, rastreado y ángulos finitos; si no, 0 0 0). Sin `att` (llamadores viejos), y(61:63) = 0. **y(64)** = `dron_solo`: con `explorer_id` = 1 o 2 y `responder_id` = 0 (solo explorador) vale `explorer_id` e y(12) = y(13) = 0; si no, 0 (dual) |
| Enlace MPC (tierra) | `[est, t_mal] = qd2_enlace_mpc(t_mal, t, tel1, tel2, lb, cs, p, version)` → `est = [fsm1 fsm2 cod1 cod2]` (cod 0 bien, 1 protocolo incorrecto, 2 enlace perdido; `t_mal` = `[t_mal1 t_mal2 visto1 visto2]`, inicia en `[-1 -1 0 0]`; se acepta `[-1 -1]`) |
| Planta | `x = qd2_quad_plant(x, u, dist, dt [, p.planta])` con `x` 10x1 `[x y z vx vy vz roll pitch yaw T]` |
| Downwash | `[F, sigma] = qd2_downwash(p_low, p_high [, p.dw])` |
| Simulación a bordo | `ob = qd2_onboard_init(p)` · `[u, ob] = qd2_onboard_step(ob, arm, takeoff, ref, x_est, other, p, dt, modo)` |
| PID original | `[u, st] = qd2_pid_position(x_est, ref, st, p, dt)` |
| Envolvente | `[lo, hi] = qd2_limites_xy(p)` → límite efectivo `[x y]` de las consignas xy (`mision.limites_x` / `limites_y` o `xy_lim ∓ xy_margen`; ver "Envolvente por eje") |
| Utilidades | `qd2_rate_limit`, `qd2_ruta_desvio`, `qd2_dist_punto_segmento`, `qd2_dist_segmentos`, `qd2_wrap_pi`, `qd2_mpc_build` |

**Entrada `in` de `qd2_mission_step`:**
- `t`: tiempo en s.
- `pose1`, `pose2`: `[x y z yaw]` de cada dron.
- `tracked1`, `tracked2`.
- `py`: los 32 doubles de Python (§3.3).
- `version`: 1 = PID, 2 = MPC.
- **Opcionales** (versión MPC; si no existen, el supervisor se comporta exactamente como antes; probado: mismas consignas y estados sin los campos que con FSM desconocida):
  - `fsm_a_bordo` [1x2]: FSM a bordo de cada **dron** (índice 2 de la respuesta de 8 doubles, validada con `qd2_enlace_mpc`). 0 o NaN = desconocida.
  - `proto_mal` [1x2]: código del enlace de `qd2_enlace_mpc`. 1 = ese dron responde con protocolo MPC incorrecto desde hace más de `p.t_proto_mal` (0.5 s) estando conectado; 2 = enlace perdido (eco viejo ≥ 0.5 s o `Communication_Status` = 1) después de haber estado conectado. Con 2, la FSM llega como 0: la última respuesta retenida por el Stream Server no dice nada del estado actual.

**Salida `tel`:**
- Campos de §3.3: `mission_state`, `explorer_id`, `responder_id`, `explorer_wp_idx`, `explorer_wp_total`, `responder_target_id`, `n_targets_known`, `n_targets_visited`, `explorer_done`, `visited_mask`, `marking_progress`, `queue_length`, `cmd_seq_ack`.
- Home y rol de cada dron: `home1`, `home2`, `role1`, `role2`.
- Por **dron**: `sp1`, `sp2` (consignas), `arm` [1x2], `takeoff` [1x2], `estop` [1x2].
- Modo de misión: `dron_solo` (0 en dual; 1 o 2 en solo explorador) y `modo_mision` (0 / 1).
- Para el guard: `r_marking` y `ctx_guard`, que es `[r_marking, prioridad_R, d_min_h, solo_respaldo, look_x, look_y]`.
- Valores efectivos tras los overrides: `z_E`, `z_R`, `d_min_h`, `t_mark`.
- Estado del enlace: `hb_ok`, `pausa_por_hb`, `pausa_por_trk`.
- Seguridad: `alerta` y `home_ok`. `alerta` (índice **55** del mensaje de 64, códigos acordados por los dos equipos): 0 nada, 1 homes demasiado cerca (START rechazado), 2 pérdida de rastreo (en el aire, más de `t_perdida_aterrizar_s` = 0.2 s: ese dron aterriza y no vuelve a despegar; en dual el otro hace la reacción de falla; PAUSED solo si la config pone un valor mayor y la pérdida es más corta), 3 timeout de despegue, 4 timeout de aterrizaje, **9 falla a bordo de un dron** (FSM a bordo 7 u 8, o 9 / enlace perdido debiendo volar, versión MPC; o, en dual PID, **dron caído**: en el piso sin que la misión lo pidiera), **10 protocolo MPC incorrecto**. Los códigos 5-8 (E-stop, Takeoff abajo, Arm abajo, respaldo del operador) los pone la capa del operador en tierra, no esta librería; en el TELEMETRY PACK de los modelos de tierra la del operador prevalece sobre todas las de esta librería (también sobre 9 y 10).
- Falla a bordo: `falla` [1x2] por dron (0, 2 = pérdida de rastreo sostenida, 9 o 10; solo va al bus Mission Info, no a y(1..64): la estación identifica al dron perdido por su `tracked = 0` y, con la alerta 9 en PID, al dron caído por su z en el piso), `falla_fase` (0 ninguna, 1 apartarse, 2 regresar, 3 aterriza el sano, 4 espera al dron en falla en el suelo) y `escape` [1x2] por dron (1 = el limitador de consigna debe usar `p.falla_rate_xy`).
- `obj_rot` [1x5] = `[id clase x y estado]`: un objetivo de la tabla que rota cada `p.t_rot_obj` (0.02 s); `qd2_telemetry_pack` lo pone en **y(56:60)** (estado 1 pendiente, 2 asignado, 3 visitado; `id` = 0 con la tabla vacía). Igual que el simulador 3D.
- **y(61:63)** no sale de `tel`: `qd2_telemetry_pack` toma roll y pitch del argumento `att` con el mismo criterio de rol que la pose (`explorer_id`). Convención de OptiTrack (Corrected Pose Data, Tait-Bryan ZYX intrínseca): R = Rz(yaw)·Ry(pitch)·Rx(roll) sobre el cuerpo FLU; roll > 0 baja el lado derecho, pitch > 0 baja la nariz (la misma de `qd2_quad_plant`). La estación la usa para geolocalizar con la inclinación del explorador; con y(63) = 0 geolocaliza nivelada.

**MPC:**
- `x_est = [x y z vx vy vz roll pitch yaw]`.
- `ref = [x y z yaw]`.
- `other = [x y z vx vy vz]` del otro dron (índices 17–22 del mensaje MPC; con `NaN` no hay feedforward).
- `info` trae `res` (residuo de FISTA por eje), `d_hat`, `a_ff` y `T_vert`.

## Comportamiento del supervisor

- **Arranque.** `INIT` → `WAIT_TRACKING`: ambos drones rastreados de forma continua durante 1 s. Luego `ASSIGN_ROLES`, que se reevalúa hasta START: el de menor x es el explorador y los home son las posiciones (x, y) de cada dron.
- **START.**
  - Al pulsarlo quedan fijos los roles y los home, y se genera la N empezando por el extremo más cercano al home de E.
  - **Se rechaza (alerta 1) si los home están demasiado cerca:** a menos de `d_min_h + guard_margen` (1.05 m) en la versión PID, o de `d_home_min_mpc` (0.8 m) en la MPC. Así nunca despegan uno junto al otro. El comando se confirma con `cmd_seq_ack` pero no se ejecuta; hay que separar los drones y volver a dar START.
  - `TAKEOFF`: arm, y 2 s después takeoff. Una vez dado, takeoff no se vuelve a bajar salvo por ABORT/LAND_ALL.
  - `HOVER_READY` dura 2 s y después empieza `MISSION`.
  - **Timeout de despegue** (`t_takeoff_max` = 30 s desde takeoff, alerta 3): si algún dron despegó (z > 0.15 m) pasa a `ABORT` (hover en home hasta LAND_ALL); si ninguno despegó, se cancela en tierra.
- **ABORT / LAND_ALL durante `TAKEOFF` sin ningún dron en el aire** (z ≤ `z_despegado` = 0.15 m). Nunca se da un takeoff nuevo:
  - Si takeoff aún no se dio: arm = takeoff = 0 y se vuelve a `ASSIGN_ROLES` (a bordo ARMED → IDLE, sin error). Se puede dar START otra vez.
  - Si takeoff ya se dio (rampa de empuje a bordo): se baja takeoff de los dos a la vez (`LANDING` paso 4) y luego `DONE`. Ojo: en el stack original, soltar trigger_2 en `TAKEOFF_THROTTLE` es un Error, así que el dron hace la rampa de emergencia en tierra y **el modelo a bordo termina**. Hay que relanzarlo.
  - Si algún dron ya despegó: ABORT y LAND_ALL normales.
- **Overrides de Python (20–23).** Solo se leen antes de START; durante el vuelo quedan fijos. Están acotados:
  - `d_min_h` solo puede **aumentar**, hasta 1.5 m. El guard aplica la misma regla.
  - `t_mark` entre 0.5 y 30 s.
  - Alturas entre 0.3 m y `z_max`.
  - En la versión MPC: `z_R ≤ z_max − dz_min` y `z_E ≥ z_R + dz_min`.
- **E (explorador).**
  - Avanza por los waypoints cuando está dentro de `tol_xy`/`tol_z` durante `t_dwell_wp`.
  - Al terminar la N vuelve a su home y **cede la prioridad** a R.
- **R (respondedor).**
  - Cola de objetivos: siempre elige el más cercano.
  - Hace hover `t_mark` sobre cada objetivo y lo marca como visitado. `marking_progress` va de 0 a 1.
  - Cuando está libre espera sobre el último objetivo.
- **Objetivos.**
  - Tabla de 32. Se actualiza por `id`.
  - Un `id` nuevo a menos de `radio_cluster` de otro objetivo (sin mirar la clase) se registra como **alias** (duplicado): no entra a la tabla ni sale en y(56:60) (ARQUITECTURA §3.3).
  - `visited_mask` usa el **id de Python** (bit id−1) e incluye los duplicados.
- **Comandos.**
  - Un comando se aplica cuando cambia `cmd_seq`. Se confirma (`cmd_seq_ack`) aunque no aplique en el estado actual.
  - Con el primer heartbeat, el `cmd_seq` que llegue solo se confirma y **no se ejecuta**. Así un START viejo de la estación no hace despegar a los drones.
- **Heartbeat.** Más de 1 s sin heartbeat en `MISSION` lleva a `PAUSED`: los dos drones quedan en hover en su sitio. Para salir hace falta `RESUME`.
- **Pérdida de rastreo (OptiTrack).** Rastreo válido significa `tracked = 1` y pose finita. Una pose NaN se reemplaza por la última pose finita, así que nunca entra NaN a la FSM ni sale en una consigna.
  - **En el aire ya no hay PAUSED por rastreo** (24-nov). Si un dron lleva más de `p.t_perdida_aterrizar_s` (config `mision.t_perdida_aterrizar_s`, 0.2 s por defecto = `t_perdida_trk`, válido de 0.2 a 2.0 s) sin rastreo válido en `TAKEOFF` ya despegado, `HOVER_READY`, `MISSION`, `RETURN_HOME`, `ABORT` o `PAUSED` (p. ej. por heartbeat), ese dron queda **en falla 2** (alerta 2) y se le baja el takeoff en ese mismo paso. Nunca se le vuelve a dar, aunque el rastreo regrese o llegue RESUME o START. Es el mismo instante en que la FSM a bordo del Equipo2 pasa a 7 (rampa irreversible): tierra le reenvía `isTracking` al dron, así que lo ve primero.
    - **Dual:** el otro hace la reacción de falla a bordo (abajo, pasos 1-4: estados 9 → 7 → 8). Como la última pose del perdido es vieja, el radio de separación lleva `p.d_deriva_sin_rastreo` = 0.5 m más (1.60 m en vez de 1.10 m). Si el perdido está ENCIMA del sano y cerca, su takeoff se baja cuando el sano ya salió de debajo, como una falla 9.
    - **Solo explorador:** LANDING en su sitio y DONE (5 → 7 → 8).
    - **Rampa de despegue sin nadie arriba de 0.15 m:** se cancela el despegue (`LANDING` paso 4); nadie despega.
    - **En `LANDING`:** sigue aterrizando; al perdido se le baja takeoff y su timeout no pone la alerta 4 (no se le puede ver en el suelo).
    - **Rastreo que nunca vuelve:** DONE después de `t_land_max` (30 s).
  - **0.2 s o menos:** nada (ni pausa ni aterrizaje).
  - **Con `t_perdida_aterrizar_s` mayor que 0.2:** una pérdida entre 0.2 s y ese valor deja a los dos en `PAUSED` (alerta 2) como antes; `RESUME` solo se acepta cuando los dos vuelven a estar rastreados, y desde la pausa también funcionan `ABORT` y `LAND_ALL`. Con el binario PID del Equipo2 es peligroso: el dron ya está cayendo.
  - En `TAKEOFF` antes de dar takeoff: se desarma y se vuelve a `WAIT_TRACKING` (sin cambios).
- **Regreso a home (`RETURN_HOME` / `ABORT`).**
  - Las trayectorias nunca se cruzan: si los segmentos rectos quedan a ≥ `d_min_h + margen`, los dos regresan a la vez.
  - Si no, va primero el dron cuyo home no está bloqueado por el otro, con un desvío si hace falta. El segundo sale cuando el primero ya llegó.
  - Ese orden solo se elige si el segundo **también** tiene ruta (`qd2_ruta_desvio`) alrededor del home del primero. Antes podía elegirse "R primero" sin que E pudiera librar el home de R. Entonces E salía en recta sobre R, el guard lo retenía y la misión se quedaba en RETURN_HOME sin aviso (`test_regreso_orden_con_ruta_para_los_dos`).
  - Si los dos homes están bloqueados, o ningún orden tiene ruta para los dos, R se estaciona en un punto libre.
  - `ABORT` se queda en hover en home hasta `LAND_ALL`.
- **Aterrizaje.**
  - R aterriza primero. E aterriza en su sitio si queda a ≥ `d_min_h` de R; si no, en su home o en el punto libre más cercano.
  - `DONE` llega con los dos en el suelo y pone `arm = 0`.
  - **Timeout por paso** (`t_land_max` = 30 s, alerta 4). Si R no se ve en el suelo (z ≤ 0.08 m), por ejemplo porque el pivot de OptiTrack quedó alto, E baja igual cuando ya está en su punto, que está a ≥ `d_min_h + margen` del de R. Lo mismo vale para E en el paso 2.
  - Ojo: a bordo, el fin del autoland exige z ≤ 0.05 m. Hay que revisar el pivot del rigid body en el laboratorio.
- **Versión MPC.** Se fuerza `z_E ≥ z_R + dz_min`.
- **Falla a bordo (solo con las entradas opcionales, versión MPC).** La versión PID no tiene FSM a bordo (el dron solo devuelve el eco), así que ahí estas entradas no cambian nada; en dual PID la misma reacción la dispara la detección de **dron caído** (más abajo).
  - **Dron en falla:** armado y con FSM a bordo 7 (Error) u 8 (E-stop); o 9 (motores apagados) con takeoff = 1 (o armado en TAKEOFF); o **enlace perdido** (código 2) con takeoff = 1 (o armado en TAKEOFF): a bordo, la "Detect Communication Loss" lo lleva a 7 a los 0.5 s aunque tierra ya no lo vea; o protocolo MPC incorrecto sostenido. En LANDING, el 9 (o el modelo que termina) de un dron al que ya se le bajó takeoff es el fin normal del autoland y no cuenta.
  - **Antes de START** (estados 0-2), como dice ARQUITECTURA §3.2: un dron **desarmado** con FSM 7/8/9 **no** es alerta (un 9 después de aterrizar es el fin normal). Si se da START, en TAKEOFF ya armado se detecta, se cancela el despegue **sin dar takeoff** (vuelve a ASSIGN_ROLES desarmado) y queda la alerta 9 mientras ese dron siga en 7/8/9 (hay que relanzar su modelo). El protocolo incorrecto sí rechaza START (alerta 10) y la alerta se limpia cuando se corrige.
  - **En TAKEOFF sin nadie en el aire:** como ABORT antes de despegar (si takeoff no se dio, se desarma y vuelve a ASSIGN_ROLES; si ya se dio, los dos bajan takeoff y DONE).
  - **En el aire** (TAKEOFF con alguien despegado, HOVER_READY, MISSION, RETURN_HOME, ABORT, PAUSED) **y en LANDING mientras R todavía espera a su altura** (ver abajo): reacción, alerta 9 (10 si solo es el protocolo; 2 si es una pérdida de rastreo sostenida, falla 2, en PID y en MPC). Con falla 2 el radio de los pasos 1 y 2 lleva `+ p.d_deriva_sin_rastreo` (1.60 m) y el takeoff del perdido se baja ya en el paso 1, salvo que esté encima del sano y cerca:
    1. **Apartarse** (estado 9): el dron sano va EN RECTA, a su altura (`z_E` o `z_R`), a un punto a ≥ `d_min_h + margen + 0.05` (1.10 m) del dron en falla, dentro de la arena. Si estaban apilados sale de debajo/encima en ese mismo paso, con límite xy `p.falla_rate_xy` = **1.5 m/s** (`tel.escape`; el normal es 1/3 m/s; con 1.0 m/s, cuando E caía a la altura de R la distancia horizontal era 0.852 m < `d_min_h`). El dron en falla conserva su consigna y su takeoff. Si el dron en falla se desplaza, el punto se recalcula.
    2. **Regresar** (estado 9): cuando ya está a ≥ `d_min_h` (o tras `t_falla_sep_max` = 8 s), al dron en falla se le baja takeoff (si aún volara, autoland en su sitio: ya no tiene a nadie debajo). El sano va a su home, con desvío alrededor del dron en falla (`qd2_ruta_desvio`); si su home queda a < 1.10 m del dron en falla, se queda donde está.
    3. **Aterriza el sano** (estado 7): takeoff = 0 en su punto.
    4. Espera a que el dron en falla esté en el suelo (o `t_land_max`) → **DONE** (arm = 0).
  - **Nunca** se vuelve a dar takeoff al dron en falla (solo puede bajar). Durante la reacción no se pausa por rastreo ni por heartbeat; solo se atiende LAND_ALL (el sano aterriza en cuanto está apartado; el estado pasa a 7 para que la capa del operador lo vea aceptado).
  - **El sano pierde el rastreo durante la reacción** (fases 1-2, más de `t_perdida_aterrizar_s`): queda también en falla 2, se le baja takeoff y aterriza en su sitio (fase 3, estado 7). Al dron en falla se le baja takeoff también, salvo que esté ENCIMA del sano y a menos de `Dm + 0.05 + d_deriva_sin_rastreo` en horizontal de su última pose vista (p. ej. MPC apilado con falla 10 en la fase 1): entonces conserva takeoff **y** su consigna de altura hasta ver al sano en el suelo, hasta la fase 4 o hasta `t_falla_sep_max` (8 s) desde la pérdida, para no bajar a través de él (`test_trk_sano_perdido_encima`: distancia 3D mínima 0.808, 0.938 y 0.995 m, igual que sin pérdida).
  - **Los dos en falla:** aterrizaje ordenado normal (R primero, E a ≥ `d_min_h`), por si aún obedecen.
  - **LANDING (paso 1) con los drones apilados** (versión MPC, p. ej. LAND_ALL de Python o del switch Takeoff del operador con E encima de R): **R no baja** mientras E esté a < `d_min_h` en horizontal de su punto; espera a su altura con takeoff = 1 (`s.land_r_baja` = 0). Así, si E falla en ese momento, R sigue en vuelo y la reacción completa lo saca de debajo. Cuando E ya está a ≥ `d_min_h`, R baja (autoland) y una falla posterior solo se avisa (alerta 9/10) y al dron en falla se le baja takeoff. En la PID (nunca apilados) R baja de inmediato como antes.
- **Dron caído (solo dual con `in.version` < 1.5, PID; 26-nov, decisión del usuario).** Con el binario PID del Equipo2 tierra nunca ve una falla a bordo: "Onboard Status" es la constante 0 y `qd2_enlace_mpc` da ceros con `version` < 1.5. Un dron que pierde el enlace (FSM 7 a los 0.5 s, motores cortados a ~1 s), que entra en error a bordo o en AUTOLAND por batería (14.0 V) acaba en el piso, rastreado por OptiTrack. El bloque "Dron caído (dual PID)" de `qd2_mission_step` lo detecta con la pose y lo pasa a la rama "Falla a bordo" como `nueva(i) = 9`; no hay reacción nueva.
  - **Condición** (por dron, `caido(i)`): misión en un estado de vuelo (`TAKEOFF` con takeoff dado, `HOVER_READY`, `MISSION`, `RETURN_HOME`, `ABORT`, `PAUSED`; nunca `LANDING` —LAND_ALL, aterrizaje secuencial del regreso, auto_land—, `DONE` ni con una reacción en curso), `takeoff` = 1 para ese dron según la propia misión, sin falla previa, **ya estuvo despegado en este vuelo** (latch `s.caido_alto`: alguna vez z > umbral del piso + `p.dz_caido_alto` = 0.10 m, con takeoff = 1; se limpia en los estados 0-2) y ahora **rastreado** y con z < umbral del piso de forma continua **más de `p.t_caido_s`** (1.0 s; cualquier muestra rastreada arriba del umbral, o más de `p.t_perdida_trk` sin rastreo, reinicia la cuenta, `s.t_caido`; un hueco más corto no, ver abajo).
  - **Umbral del piso** = `max(z_despegado, min(z_caido, z_rol − dz_caido))` con `z_caido` = 0.25 m y `dz_caido` = 0.30 m: R a 0.5 m → **0.20 m** (0.3 m bajo su consigna; R marcando se sigue a ±`tol_z` = 0.12 m, en lazo cerrado nunca bajó de 0.496 m); E a 1.5 m → **0.25 m**; con el override mínimo `z_R` = 0.3 m → 0.15 m. Más alto que `z_despegado` (0.15) para cubrir un `bias_z` mal medido (en el piso debe dar 0 ± 0.02 m) y un dron volteado o de lado (pose corregida ~0.1-0.15 m arriba del piso). El latch a +0.10 m es histéresis: un dron que sube despacio en TAKEOFF y todavía no pasa de 0.30 m (R) o 0.35 m (E) no cuenta, y un dron que nunca despegó (o al que se le canceló el despegue) nunca dispara.
  - **`p.t_caido_s` = 1.0 s**: la caída por enlace llega al piso ~1-1.5 s después de perderlo, así que la reacción empieza ~2.5 s después; filtra cualquier transitorio de la pose (el ruido de OptiTrack es de mm). Config: `mision.t_caido_s` (opcional; **no** está en `estacion.json` ni en `estacion_dual.json`, se usa el valor por defecto). `<= 0` → 0 = **desactivada** sin aviso; [0.5, 5.0] s → se usa; otro valor → 1.0 s con aviso (mismas reglas en `web/app/config.py::mision_t_caido`). **Si en el primer vuelo dual dispara sin razón**: `"t_caido_s": 0` en `mision` de `estacion_dual.json` y recompilar `QD2_MissionCtrl_Dual_PID_2D`.
  - **Reacción:** la de "Falla a bordo" (alerta 9, `falla(i)` = 9, estados 9 → 7 → 8). El caído cuenta como "sin rastreo" para la reacción (se le pasa a `iniciar_falla` en `sin_trk`): no tiene control de posición, así que el radio de separación lleva `p.d_deriva_sin_rastreo` (**1.60 m**) y su takeoff se baja **en ese mismo paso** (está en el piso, nunca encima del sano) y nunca se le vuelve a dar. En `TAKEOFF` sin nadie más en el aire: despegue cancelado (los dos bajan en su sitio, DONE). Si caen los dos: aterrizaje ordenado. LAND_ALL durante la reacción se atiende como siempre.
  - **Sin rastreo no aplica:** eso lo cubre la pérdida de rastreo sostenida (alerta 2, 0.2 s). Un **hueco corto** de rastreo (hasta `p.t_perdida_trk` = 0.2 s) **no reinicia** la cuenta "en el piso" (queda como está y solo se declara con una muestra rastreada en el piso): un dron tirado o volteado que parpadea en Motive (p. ej. 60 ms cada 0.3 s) antes no disparaba ninguna de las dos detecciones y la misión seguía en `MISSION` sin alerta (revisión del 26-nov; `test_caido_logica` (g), `test_mock_caido_con_rastreo_intermitente`).
  - **`RETURN_HOME` → `LANDING`:** `paso_regreso` ya no mira la z de un dron que llegó a su home (`ret_paso` = 3). En dual PID con la detección activa, con auto_land no se pasa a `LANDING` mientras uno de los dos esté más de `tol_z` (0.12 m) por debajo de su altura; si se cae ya en su home, se queda en `RETURN_HOME` hasta que lo detecta (alerta 9 → 7 → 8) en vez de terminar en `DONE` sin alerta como un aterrizaje normal (`test_caido_regreso`, `test_mock_caido_en_home_durante_regreso`). Queda una ventana corta (desde que empieza la falla hasta que la z sale de `tol_z`; con enlace, además, los 0.5 s hasta la FSM 7); si el otro llega justo ahí, se pasa a `LANDING` y no hay alerta (los dos acaban en el piso). Un LAND_ALL dado mientras uno ya cae tampoco la da (en `LANDING` la detección no aplica). En **solo explorador** y en **MPC** (`version` ≥ 1.5) el bloque no hace nada (bit a bit igual: `test_caido_solo_y_mpc_iguales`). La estación (`web/app/protocol.py::texto_alerta_caido`) muestra la alerta 9 en PID como "Dron N en el piso sin que la misión lo pidiera (pérdida de enlace, error a bordo o batería): el otro se aparta, regresa y aterriza", con N = el dron que vio en el piso al aparecer la alerta.
  - **Hay que recompilar los dos modelos de tierra** (`QD2_MissionCtrl_Dual_PID` y `_PID_2D`) con esta `lib`; solo cambia el dual.
- **Objetivos: solo ids 1..32.** `visited_mask` y y(56) solo representan los ids de Python del 1 al 32, así que un objetivo con id < 1 o > 32 se **ignora** (no entra a la tabla ni sale en y(56:60)).

## Envolvente por eje de las consignas xy (`mision.limites_x` / `mision.limites_y`, 25-nov)

OptiTrack pierde el dron en la franja x ~1.3, y ≥ 1.0 (vuelos 2-4 del 24-nov) y hacia y− rastrea más lejos. Decisión del usuario: el respondedor llega en y+ hasta **1.2** y en y− hasta **−1.4**; una toma que quede fuera se marca desde el punto más cercano dentro (no se pierde). En `config/estacion.json` y `config/estacion_dual.json`: `"limites_y": [-1.4, 1.2]`. Desde el 26-nov (decisión del usuario), **solo** `config/estacion_dual.json` trae además `"limites_x": [-1.35, 1.2]`: en dual ninguna consigna de los dos drones (evasión del guard, retícula del regreso, `punto_separacion`, aterrizaje, objetivo de R) va a la esquina x 1.2-1.35, y > 0.95 donde OptiTrack pierde el dron. El solo explorador (`estacion.json`, que ya vuela bien) no cambia. Mensaje al compilar: dual `envolvente de consignas x [-1.35 1.20], y [-1.40 1.20] m`; solo explorador `x [-1.35 1.35], y [-1.40 1.20] m`.

- **Qué es.** `mision.limites_x` / `mision.limites_y` (opcionales, `[lo, hi]` en m) son el límite **EFECTIVO** de todas las consignas xy de los **dos** drones en ese eje. El `xy_margen` (0.15 m) **no** se les aplica: con `[-1.4, 1.2]` la consigna en y nunca pasa de 1.2 ni baja de −1.4 (con `limites_xy` ±1.5 y el margen quedaría en ±1.35). El eje sin clave sigue con `limites_xy ∓ xy_margen` (hoy x en ±1.35 en `estacion.json`; en `estacion_dual.json` x va de −1.35 a 1.2).
- **En `P`.** `p.env_x` / `p.env_y` (`[NaN NaN]` = sin envolvente). `[lo, hi] = qd2_limites_xy(p)` da el límite efectivo `[x y]` y lo usan **todos** los recortes que antes usaban `xy_lim ∓ xy_margen`: el objetivo de R (`recortar_xy`), la consigna final de los dos drones (`recortar_sp`, en todos los estados: misión, regreso a home, ABORT, aterrizaje, reacción a falla), el punto de mira del guard, la evasión del SEPARATION GUARD, el estacionamiento del regreso ordenado (retícula 9×9 sobre la envolvente), el punto libre de E al aterrizar, `qd2_ruta_desvio` y `punto_separacion` (apartarse en una falla, con sus 4 esquinas por eje).
- **Reglas de la config** (`qd2_params_from_config`; las mismas en `web/app/config.py::mision_envolvente`). Ausente, `null` o `[]` → sin envolvente, sin aviso. Dos números reales finitos con lo < hi → se usa, recortada a `limites_xy` **sin** margen (aviso si se recortó; sin envolvente con aviso si no queda nada). Otra cosa (un número, `lo ≥ hi`, `NaN`/`null`, texto, `true`, `[[lo, hi]]`…) → sin envolvente, con aviso (en `aviso`, y `qd2_cargar_config` lo imprime).
- **Sin las claves la misión es bit a bit la de antes; el guard ya no (26-nov).** El guard del 26-nov recorta el punto de espera del dron que cede a ±1.35 también en los ejes sin envolvente y, sin punto de evasión, fija su pose UNA vez (`modoB = 3`) en lugar de seguirla en cada paso. Sin `limites_x` (como `estacion_dual.json` antes del 26-nov), un R que por sobretiro pasa de x = 1.35 recibe la consigna 1.35, no su pose, y sin evasión se queda en un punto fijo (`test_guard_sin_evasion_retiene` le quita `limites_x` a `estacion_dual.json` para probar ese caso; `test_envolvente_sin_claves_igual` le quita las dos claves). `test_envolvente_sin_claves_igual` (contra la librería del commit `eabc19e`: 6 escenarios PID/MPC con objetivos fuera de ±1.35, falla apilada, pérdida de rastreo y la ruta real) y `test_trk_dual_identico_base` (commit `b65603f`) copian el guard ACTUAL sobre la base (`usar_guard_actual`) y pasan el `qd2_params()` nuevo a los dos lados: comparan la misión, la pérdida de rastreo y el recorte, pero **no vigilan el guard**. Un error del guard sin envolvente solo lo detectan `test_guard_sin_evasion_retiene` y las pruebas unitarias del guard. Con el guard de la base, solo el escenario 1 de cada una cambia (la consigna de R llegaba a y = 1.369 / 1.386 siguiendo su pose; ahora se queda en 1.35); los otros 5 son iguales con los dos guards. `test_dual_identico` (dual con los campos de modo explícitos o con basura) sí sigue siendo bit a bit. Las referencias cruzadas MATLAB↔Python no cambian (no usan las claves).
- **Explorador.** Su ruta (`pista.vertices`) debe quedar dentro: si un waypoint queda a más de `tol_xy` fuera, la consigna recortada nunca lo alcanza y E se queda en hover ahí (MISSION no avanza). La ruta del 24-nov llega a y = 1.2 / −1.2 (dentro). La estación y `web/preflight_lab.py` avisan si un vértice queda fuera.
- **Home y guard.** El home (pose en el piso al asignar roles) se guarda **recortado** a `qd2_limites_xy` (es a donde van de verdad las consignas): "en home" del regreso, el punto de aterrizaje, la reacción a falla, la separación de los home y `tel.home1/2` usan ese punto; antes un home a más de `tol_xy` fuera (p. ej. `limites_x` hasta 1.1 con el home en x = 1.25) nunca contaba como alcanzado y la misión se quedaba en RETURN_HOME. Sin las claves esto cambia también un home fuera de ±1.35 (además del guard, arriba). `qd2_separation_guard` (corre después de `recortar_sp`) recorta sus salidas en los ejes **con** envolvente, y el punto de espera del dron que cede siempre (26-nov: también en los ejes sin envolvente, a ±1.35): ese punto es su pose, que por sobretiro puede pasar del borde (`test_envolvente_guard_y_home`, `test_guard_sin_evasion_retiene`).
- **Reacción a falla dentro de la envolvente.** Con x −1.35…1.2 (dual, 26-nov) e y −1.4…1.2 (2.55 × 2.6 m) la esquina más lejana de cualquier punto queda a ≥ √(1.275² + 1.3²) = 1.82 m (con x ±1.35, 1.87 m), así que el punto a ≥ 1.60 m (`d_min_h + guard_margen + 0.05 + d_deriva_sin_rastreo`, pérdida de rastreo) o a ≥ 1.10 m (falla a bordo) siempre existe dentro (probado en una retícula 15×15 de posiciones del dron perdido con el `punto_separacion` portado al mock: mínimo 1.60 m, `web/tests/test_envolvente.py`). Ejemplo: R pierde el rastreo marcando la toma (0.46, 1.40) desde (0.48, 1.20) → E se aparta a (−0.28, −0.21), a 1.60 m (mock con `estacion_dual.json`; sin `limites_x`, a (1.14, −0.26)). No se agregó lógica de seguridad nueva.
- **Resultados** (R2025a, 25-nov): lazo cerrado con la ruta real y las 4 anomalías sobre los tubos (`test_envolvente_recorte`): consigna de R en y [−1.400, +1.200] en PID y MPC; posición de R en y [−1.439, +1.236] (PID, sobrepaso de la planta) y [−1.400, +1.201] (MPC); 4/4 visitadas; distancia horizontal mínima en el aire 1.160 m (PID; en MPC 0.034 m, apilados por altura como siempre). Modelo de tierra PID real compilado (copia SIL, `test_envolvente_codegen`): toma en (0.46, 1.40) visitada desde y = 1.2, consignas de los dos drones en y [−1.2, +1.2], dh mín en el aire 1.099 m. **26-nov, con `limites_x` [−1.35, 1.2] en `estacion_dual.json`** (R2025a): `test_envolvente_recorte` sin cambios (la ruta real y sus 4 anomalías no llevan a nadie más allá de x = 1.02: 4/4, DONE t = 129.3 s PID / 84.9 s MPC, dh mín 1.160 m PID); `test_envolvente_codegen` (modelo PID real) consignas de los dos drones en x [−1.170, +1.200], y [−1.2, +1.2], DONE t = 89.3 s, dh mín 1.319 m, y la consola dice `envolvente de consignas x [-1.35 1.20], y [-1.40 1.20] m`. Lazo cerrado PID con y sin la clave (semillas 1-5 con las 4 anomalías reales; 6 escenarios con objetivos en x 1.2-1.45, uno en la esquina x > 1.2, y > 0.95, y homes de R aleatorios; objetivos en (1.40, 1.30) y (1.30, 1.05); pérdida de rastreo de R a 60 s y de E a 45 s): con la clave ninguna consigna (`sp_mision` ni `sp`, en ningún estado) pasa de x = 1.200 y ningún paso queda en la esquina (sin ella llegaban a 1.35, con 183-491 pasos en la esquina); la posición de R pasa de 1.2 a lo más 2.7 cm por sobretiro; todos terminan en DONE, todos los objetivos registrados quedan visitados (los que faltan para 4/4 son los que la visión simulada no publica o une por cercanía, igual sin la clave) y dh mín en el aire ≥ 1.12 m (≥ `d_min_h` 0.9). Mock dual (`web/tests/test_envolvente.py` y 8 semillas PID/MPC): consignas de R y E en x ≤ 1.200 (antes hasta 1.35), DONE, mismos visitados que sin la clave, dh mín PID ≥ 1.07 m.
- **Mock de la estación** (`web/app/mock_sim.py`): en los ejes con envolvente recorta exactamente igual (objetivo de R, consigna final, reacción a falla). En los ejes **sin** envolvente la misión simplificada del mock también recorta a `limites_xy ∓ 0.15` (±1.35, como `qd2_limites_xy`; antes ±1.4). Desde el 26-nov el LANDING simplificado del mock (LAND_ALL normal, en su sitio) también recorta su consigna a la envolvente, como `recortar_sp` en todos los estados: antes un R que por sobretiro estaba en x = 1.217 bajaba con la consigna en 1.217 (sin envolvente no cambia nada).
- **Para que el modelo de tierra la tome hay que RECOMPILAR** (Build) en la PC del laboratorio `versiones/R2022a/QD2_MissionCtrl_Dual_PID.slx` (solo explorador, `config/estacion.json`) y `versiones/R2022a/QD2_MissionCtrl_Dual_PID_2D.slx` (dual, `config/estacion_dual.json`): `P` se arma al compilar. Los `.slx` no cambian; solo las `.m` de esta carpeta (nueva: `qd2_limites_xy.m`). El `limites_x` del dual (26-nov) es solo un cambio de `estacion_dual.json`: recompilar `_PID_2D` con esa config.

## Modo solo explorador (`p.modo_mision = 1`, `p.dron_solo = ds`)

Un solo QDrone (`ds`) hace la misión del explorador; el otro (`da = 3 - ds`, "ausente") no se usa. Se activa con `config/estacion.json → mision.modo = "solo_explorador"` y `mision.dron_solo` (1 por defecto) a través de `qd2_params_from_config`; cualquier otro valor es dual (con texto inválido sale un aviso). Con `p.modo_mision = 0` la librería se comporta **exactamente** como antes (probado bit a bit: `test_dual_identico`).

- **Roles.** `explorer_id = ds` y `responder_id = 0` desde INIT. El ausente ocupa el "rol R" interno.
- **Regla final (todos los estados):** el ausente **nunca** recibe arm ni takeoff y su consigna es su última pose finita en el piso `[x y 0 0]`; `role` del ausente = 0.
- **WAIT_TRACKING / ASSIGN_ROLES:** basta el dron `ds` rastreado 1 s; sin `qd2_assign_roles` ni chequeo de distancia entre homes (nunca alerta 1). El home del ausente es solo informativo.
- **TAKEOFF / HOVER_READY / MISSION / RETURN / ABORT / PAUSED:** arm y takeoff solo del dron `ds`; la llegada de TAKEOFF y "alguien despegó" (`z_despegado`) solo miran a E (un ausente sobre una mesa no cuenta).
- **MISSION:** E recorre la N igual. No hay respondedor: los objetivos se registran y se quedan en estado 1 ("detectados", `queue_length` = cuántos); nunca hay "visitados". Termina cuando E acabó la N + `t_fin_gracia` → RETURN_HOME (E directo a su home; el ausente ya está "en home", `ret_paso(2) = 3`). Con `auto_land` → LANDING; si no, hover hasta LAND_ALL.
- **LAND_ALL / auto_land / falla a bordo:** E aterriza **en su sitio** (`land_r_baja = 1`, el ausente cuenta como "en el suelo"). Una falla a bordo solo puede ser de E: aterriza en su sitio con takeoff = 0 (sin la reacción "el sano se aparta").
- **ABORT / LAND_ALL antes de despegar:** igual que en dual, pero el paso 4 solo espera a E en el suelo.
- **Rastreo:** solo cuenta el dron `ds`. En el aire, más de `t_perdida_aterrizar_s` (0.2 s) sin rastreo → aterriza en su sitio (LANDING con takeoff = 0, luego DONE, alerta 2; no pausa y nunca vuelve a despegar). Solo con un valor mayor en la config, una pérdida más corta pausa (alerta 2) y RESUME exige su rastreo. La pérdida del ausente nunca cuenta.
- **A bordo (MPC):** la FSM, el protocolo y el enlace del ausente se ignoran (sin alertas 9/10 ni bloqueo de START).
- **SEPARATION GUARD:** paso libre (salidas = entradas, `guard_active = 0`).
- **Telemetría:** y(4) = `ds`, y(5) = 0, y(64) = `ds`, y(12) = y(13) = 0; el bloque del ausente lleva su medición tal cual con `role` = 0 y consigna `[x y 0 0]`.
- **En tierra no se regenera nada:** todo vive en estas `.m` y en `P` (parámetro no ajustable: cambiar el modo obliga a recompilar). `qd2_cargar_config` imprime `MODO SOLO EXPLORADOR -> dron N …` o `modo dual (2 drones)`, y avisa si es solo con la versión MPC (validado solo en PID).
- **Command Source = 0 (AUTO).** En MANUAL (1) los switches mueven siempre al dron 1 (comportamiento del Equipo2, sin cambios).

## SEPARATION GUARD (versión PID)

- **Prioridad de E.** E (o R, cuando E ya terminó) avanza salvo que el otro esté a menos de `d_min_h + m` de su segmento [pose, consigna]. En ese caso espera; solo se congela x,y y la z sigue libre.
- **Movimiento de R.** R va a su consigna solo si su camino recto queda a ≥ `d_min_h + 2m` de la zona de E. Esa zona incluye 2 m de la N por delante de E (`ctx(5:6)`).
- **Cuando el camino de R no está libre.**
  - R espera en un punto seguro.
  - Si ese punto deja de ser seguro, se evade sin acercarse a la posición actual de E.
  - Si no encuentra a dónde evadirse, se queda quieto: fija su pose **una vez** (`modoB = 3`) y conserva ese punto mientras no aparezca un punto de evasión. Antes volvía a tomar la pose medida en cada paso. Así se quedaba sin retención de posición y derivaba: en el lazo cerrado con `estacion_dual.json`, R pasó de x = 1.35 a 1.84, fuera de la arena (`test_guard_sin_evasion_retiene`).
  - El punto de espera siempre se recorta a `qd2_limites_xy` en los dos ejes (con envolvente, a ella; sin envolvente, a ±1.35).
- **R marcando.** Mientras R marca, E espera.
- `m = guard_margen = 0.15 m`.
- **Entradas inválidas.** Con una pose NaN usa la última pose finita; con una consigna NaN, la última salida. Las salidas nunca son NaN.
- **Override de `d_min_h`** (`ctx(3)`): solo se usa si es mayor que `p.d_min_h`.
- **`ctx`** puede tener 4 o 6 elementos, o faltar (llamada con 5 argumentos).
- **Modo solo explorador** (`p.modo_mision = 1`): paso libre. Devuelve las consignas tal cual (una consigna NaN → la última salida) con `guard_active = 0`; si no, un ausente sin rastreo (pose NaN) o en (0, 0) congelaría o retendría a E.
- **REQUISITO para el modelo PID (`QD2_MissionCtrl_Dual_PID`).** Después del guard hay que limitar la consigna en x,y **por la norma**: `qd2_rate_limit(..., 1)` dentro de un bloque MATLAB Function. **No** hay que usar el `Rate Limiter2` original, que limita cada eje por separado. Con limitación por eje los movimientos diagonales siguen un camino en "L", mientras que el guard y la planeación del regreso suponen una recta. Ya está en el contrato (`docs/ARQUITECTURA.md` §4 y §5) y en los modelos (SETPOINT RATE LIMITER).
  - Limitador por norma: 90 escenarios aleatorios, mínimo 1.065 m.
  - Limitador por eje: 1 de 30 escenarios bajó a 0.878 m (< `d_min_h`). La prueba `test_mision_pid_rl_por_eje` lo vigila.
- **Colocación inicial.** Coloca los drones a ≥ 1.2 m (`d_min_h + 2m`) al arrancar. Con menos de 1.05 m la misión rechaza START.

## MPC a bordo

- **Modelo.** Por eje, doble integrador con actitud de primer orden (`tau_att = 0.12 s`), discretizado a `Ts = 0.02 s`.
- **Horizonte y costo.** `N = 20`, con costo terminal de Riccati.
- **Pesos horizontales (29-nov-2026).** Q = [1 1.5 0], R = 10, Rd = 40 (LQR equivalente 0.30 rad/m). Antes eran [12 3 0], 4 y 20 (1.6 rad/m), y en el primer vuelo real (`vuelo_031346`) oscilaron hasta voltear el dron 1. Detalle en `docs/HALLAZGOS_PC_LAB_23NOV.md`.
- **Cotas.** Roll/pitch ±0.25 rad (antes ±0.35); empuje entre 5 y 30 N.
- **Observador horizontal (29-nov-2026).** Por eje, v' = g·th + d con la actitud medida; polo doble a 2 rad/s (`w_obs_xy`), |d| ≤ 1.5 m/s². El MPC trabaja en desviación de th_ss = −d/g (|th_ss| ≤ 0.5·`att_max`), así que no queda error permanente en x-y. `p.mpc.usar_obs_xy = 0` lo apaga (cuenta idéntica a la de antes).
- **Sesgo de actitud (29-nov-2026).** El estabilizador real deja ~2° entre la actitud pedida y la medida, y eso el observador anterior no lo ve. `b_att_hat` = actitud medida − primer orden de los comandos mandados (`att_aplicado`), filtrado con `tau_bias_att` = 3 s y limitado a ±0.1 rad. Se manda la actitud deseada menos `b_att_hat`, limitada a ±`att_max`. `p.mpc.usar_bias_att = 0` lo apaga.
- **Solver.** FISTA con 40 iteraciones fijas por eje, reinicio adaptativo y arranque en caliente.
- **Eje z.**
  - Observador de perturbación con polo doble a 6 rad/s.
  - Feedforward de downwash con `qd2_downwash` y la pose/velocidad del otro dron.
  - Compensación de inclinación.
- **Yaw.** Control P como el original: 7.5 (rad/s)/rad.
- **Identificación con el vuelo real del Equipo2** (`../tests/qd2_identificar_actitud.m`):
  - Actitud: retardo de ~0.10 s más un lag ≤ 0.02 s. El primer orden equivalente da 0.09–0.095 s.
  - Empuje medio en FLIGHT: **13.80 N**, contra el trim de 14.754 N del modelo. El observador absorbe esa diferencia: el error final es 0.0000 m con observador y 0.039 m sin él.
- **Limitaciones del modelo de simulación.**
  - `qd2_quad_plant` modela la actitud solo como primer orden (`tau_att = 0.12 s`), sin el retardo puro de ~0.10 s que se identificó. Por eso las pruebas de misión son algo optimistas. En una sonda aparte, con retardo de 0.10 s, el MPC no tuvo sobrepaso; a 0.14 s aparece una oscilación de unos 3 mm. **El vuelo real del 29-nov mostró que eso no bastaba:** con retardo puro solo en roll/pitch y el PID a 1 kHz, los pesos viejos entran en ciclo límite desde 0.15 s y los nuevos son estables hasta ≥ 0.25 s. Con los pesos nuevos fallan 4 pruebas de falla apilada (escape más lento): ver HALLAZGOS.
  - La fuerza de downwash `F0 = 5.9 N` es un **supuesto** (unos 20 % del peso a 1 m), no una medición. Hay que medirla en el laboratorio.

## Resultados (última corrida, R2025a, esta laptop, 22-nov-2026, tras la revisión): 30/30 (hoy 62/62, ver arriba)

- **Misión PID** (limitador por norma):
  - Distancia horizontal mínima medida: 1.135 m. Entre consignas: 1.200 m. Tras el rate limiter: 1.109 m.
  - 12 escenarios aleatorios: mínimo 1.120 m.
- **Misión PID con el `Rate Limiter2` original (por eje)**, 6 escenarios: [1.13 1.23 1.20 **0.878** 1.25 1.08] m. Uno queda por debajo de `d_min_h` = 0.9. Por eso es **obligatorio limitar por norma**.
- **Misión MPC:** 15.8 s de vuelo apilado con error en z de R de 0.015 m. FISTA: 0.22 ms por paso de media (p99 0.43 ms), status siempre 0.
- **Apilado, error máximo en z de R:**

  | Configuración | dz = 1.0 m | dz = 0.8 m |
  |---|---|---|
  | ff + observador | 0.016 m | 0.017 m |
  | sin ff ni observador | 0.157 m | 0.172 m |
  | PID original | 0.090 m | 0.099 m |

- **ABORT / LAND_ALL antes de despegar:**
  - A 0.5 s del START: `ASSIGN_ROLES`, y takeoff nunca vale 1.
  - Durante la rampa: `DONE` con z máxima 0.000 m.
  - Ya despegados: `ABORT`, luego `LAND_ALL` y `DONE`.
- **Homes a 0.45 m:** START rechazado, z máxima 0.000 m, alerta 1 en y(55).
- **Pérdida de rastreo del dron 2 en t = 40 s:**
  - Con `t_perdida_aterrizar_s` por defecto (0.2 s, 24-nov): takeoff 0 del dron 2 a los 40.20 s, alerta 2, sin PAUSED; el otro se aparta, regresa y aterriza (9 → 7 → 8) y la misión llega a `DONE`; RESUME no revive nada (`test_trk_*`). En el modelo de tierra PID real (`test_trk_codegen_dual`, copia SIL): takeoff 0 a los 0.20 s, alertas [0 2], DONE a t = 50.5 s, un despegue por dron, separación mínima en el aire 1.289 m.
  - El resultado de antes, que `test_perdida_rastreo` sigue probando con `t_perdida_aterrizar_s = 100`: `PAUSED` en t = 40.20 s y el dron rastreado deriva 0.064 m; `RESUME` sin rastreo se ignora; con rastreo vuelve a `MISSION`, y la misión termina en `DONE`.
- **Timeouts:**
  - Despegue: nadie despegó, se cancela y llega a `DONE`. Si R no llega a su altura, `ABORT`.
  - Aterrizaje con pivot alto: `DONE` 33.8 s después de `LAND_ALL`, con alerta 4.
- **Simulink:** 8 bloques MATLAB Function compilados y 60 s simulados en 175 s. Estados 0–6 en la versión 1 y en la 2; distancia horizontal mínima 1.319 m.
- **Falla a bordo (pruebas nuevas, lazo cerrado MATLAB con el stack emulado y la rampa de emergencia del estado 7):**
  - `qd2_enlace_mpc`: respuesta válida → FSM; sin etiqueta y(8) = 2, FSM 10, 2.5 o 0 estando conectado → protocolo incorrecto a los 0.51 s; nunca conectado → nada; **enlace perdido después de haber estado conectado** (respuesta retenida con FSM 5, eco de 0.5 s o más) → FSM 0 y código 2 a los 0.50 s; al volver el enlace → FSM otra vez y código 0.
  - Antes de START: FSM 7, 8 o 9 con el dron desarmado → **sin alerta**; con START, ya armado en TAKEOFF → cancelado sin takeoff, ASSIGN_ROLES desarmado, alerta 9 hasta que el dron vuelve a 1; luego START despega normal. Protocolo incorrecto → START rechazado (alerta 10). Sin los campos opcionales, salida idéntica a FSM desconocida (diferencia 0).
  - **R falla DEBAJO de E** (apilados, dh 0.022 m, dz 1.00 m): alerta 9 al paso siguiente (0.02 s); E se aparta a 1.498–1.501 m de altura; dh 0.463 m a 1 s, 1.044 m a 2 s, ≥ d_min_h a los 1.58 s; E aterriza en su home; DONE 12.2 s después.
  - **E falla ENCIMA de R:** R recibe la orden en 0.02 s y se aparta a 0.503–0.511 m de altura; dh 0.664 m a 1 s, 1.195 m a 2 s, ≥ d_min_h a los 1.30 s. Cuando E (cayendo) llega a menos de 0.4 m de la altura de R, la distancia horizontal es **0.982 m** ≥ d_min_h (con 1.0 m/s era 0.852 m; con el límite normal de 1/3 m/s, 0.441 m). La prueba ahora exige ≥ `d_min_h`. DONE 7.7 s después.
  - **Falla en LANDING apilado** (LAND_ALL 1 s después de apilarse, falla 0.2 s después): sin falla, la distancia horizontal mínima mientras R baja con E más arriba es 1.090 m (R esperó a que E se apartara). E falla encima: hay reacción (antes no), distancia 3D mínima **0.988 m** (antes 0.378 m), dh al cruzar 1.017 m, DONE 8.8 s después. R falla debajo: 3D mínima 0.993 m, dh al cruzar 0.953 m, DONE 14.3 s después.
  - **Enlace perdido en los dos sentidos** (E apilado encima, `enlace_off`): a bordo FSM 7 a los 0.5 s; tierra da alerta 9 a los 0.48 s por el código 2; dh cuando E cae a la altura de R 0.880 m (E no tiene deriva horizontal en este caso; la prueba exige ≥ d_min_h − 0.05); DONE.
  - **Protocolo** (dron 2 pierde la etiqueta en MISSION a los 40 s): alerta 10 a los 40.52 s; el sano se aparta, regresa y aterriza; DONE a los 50.7 s; dh mínima ya separados 0.901 m.
  - En todos: al dron en falla nunca se le vuelve a subir takeoff y los dos terminan en el suelo.
  - y(56:60): con 3 objetivos, 6 mensajes seguidos enviaron los ids [7 9 4 7 9 4]; con ids 33, 40 y 32 publicados solo entra y sale el 32.
  - y(61:63) (`test_actitud_y61`, 22-nov): con explorador 1 o 2 se toma la actitud de ese dron. Con el explorador no rastreado, NaN/Inf en sus ángulos, sin explorador o con la llamada de 11 argumentos sale 0 0 0. El resto del vector no cambia con `att`.
- **Simulink/codegen** (`qd2_prueba_simulink`, también con `qd2_enlace_mpc` y los campos opcionales): compila y simula 60 s en 175 s de reloj.
