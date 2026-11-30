# Informe técnico: primera misión dual completa con 2× QDrone 2 (29-nov-2026)

Equipo 2 · Detección de tomas clandestinas y fuegos en ductos con dos cuadricópteros cooperativos.
Base para el documento profesional del proyecto. Todos los datos salen de las cajas negras y registros que están
en el repositorio (`web/datos/vuelos/2026-11-29/`); las métricas y figuras se regeneran con
`web/herramientas/informe_vuelo.py` (ver §9).

## 1. Resumen

El 29-nov-2026 a las 02:28 (vuelo `vuelo_022820`) se completó por primera vez la misión dual de punta a punta en
el laboratorio. Un **explorador** (dron 1, con cámara Intel RealSense D435i) recorrió a 1.5 m la ruta sobre la
maqueta de ductos. La estación de tierra detectó con YOLO **6 anomalías (3 fuegos y 3 tomas clandestinas)** y las
geolocalizó en el plano de la arena. Un **respondedor** (dron 2) fue a cada una, hizo un hover de marcado a
0.75 m y regresó. La misión terminó en DONE **sin alertas**, con los dos drones aterrizados en su punto de
partida: **6 de 6 objetivos visitados**, separación horizontal mínima de 1.08 m entre drones y una sola pérdida de
rastreo de 20 ms en el explorador. La posición de las 6 piezas detectadas coincide con su colocación real (en las
orillas de la arena).

Con esto se cumple el **objetivo principal del proyecto**. Para llegar ahí hubo que resolver en el día problemas de
rastreo (marcadores repetidos entre drones), de calibración, del despegue del respondedor y de compilación (§5).

## 2. Objetivo de la misión

1. Recorrer de forma autónoma la ruta de inspección sobre los ductos con el explorador a altura de cámara.
2. Detectar y clasificar en vivo fuegos y tomas clandestinas con la cámara del explorador.
3. Geolocalizar cada detección en el marco de OptiTrack y asignarla al respondedor.
4. Llevar al respondedor a cada objetivo (hover de marcado de 3 s) sin violar la separación mínima entre drones.
5. Regresar ambos drones a su home y aterrizar.

## 3. Sistema

| Componente | Detalle |
|---|---|
| Drones | 2× Quanser QDrone 2 (Jetson Xavier NX). Dron 1 = explorador con RealSense D435i (640×480, ~10 fps al aire); dron 2 = respondedor |
| Localización | OptiTrack, 6 cámaras a 120 Hz, Motive 2.1.1; rigid bodies `Dron1` y `Dron2` (5 marcadores c/u) |
| PC de tierra | Windows 11, MATLAB R2022a Update 5 + Simulink, QUARC 4.3 (build 4318), targets `win64` y `linux_qdrone2`; NVIDIA RTX 3060 |
| Control a bordo | Binario PID del Equipo 2 (`QD2_DroneStack_PID_2021a.rt-linux_qdrone2`), lanzado con `quarc_run` |
| Tierra / misión | Modelo `simulink_qdrone2/versiones/R2022a/QD2_MissionCtrl_Dual_PID_2D.slx` + librería `simulink_qdrone2/lib` (máquina de estados, roles, guard de separación, envolvente, cola de objetivos), 1 kHz; Stream Servers :18001/:18002 hacia cada dron |
| Estación web | FastAPI (Python 3.12) en :8080; puente con Simulink por :18700 (telemetría 50 Hz, comandos); video del dron por :18800 |
| Visión | YOLO (ultralytics 8.4.216, torch 2.11.0+cu128) con `vision/modelos/mejor.pt`; ~21 ms por cuadro en GPU; confianza mínima 0.9, ≥ 3 observaciones por objetivo, agrupamiento a 0.25 m |
| Registro | Caja negra de telemetría a 50 Hz (`*.tel.jsonl.gz`) y registro de observaciones de la cámara (`*.jsonl`) |

Arquitectura general: `docs/ARQUITECTURA.md`. Operación del dual: `docs/LEEME_SISTEMA_DUAL.md`.

## 4. Configuración del vuelo

Archivo: `config/estacion_dual.json` (commit `ec46a24`).

| Parámetro | Valor | Nota |
|---|---|---|
| Modo / versión | `dual` / PID | |
| Altura del explorador `z_explorador` | 1.5 m | |
| Altura del respondedor `z_respondedor` | 0.75 m | a 0.5 m no se recuperaba del despegue (§5) |
| Separación mínima horizontal `d_min_h` | 0.9 m | guard de la misión |
| Hover de marcado `t_mark` | 3.0 s | |
| Tolerancias `tol_xy` / `tol_z` | 0.12 / 0.12 m | |
| Envolvente de consignas | x [−1.35, 1.20], y [−1.40, 1.20] m | evita la esquina sin rastreo x > 1.2, y > 1.0 |
| Aterrizaje por pérdida de rastreo | 0.2 s | igual al umbral de la FSM a bordo |
| `.motive` | `config/motive/Dual_29nov_v3.motive` (`Dron1` + `Dron2`) | creado en Motive el 29-nov |
| Calibración OptiTrack | 20-nov (`Calibration Exceptional (MeanErr 0.494 mm) 2026-11-20 7.cal`) | la del 26-nov no rastreaba bien al dron 1 |
| `bias_z` dron 1 / dron 2 | −0.111 / −0.114 m | pivote de los rigid bodies nuevos |
| IPs | dron 1 192.168.2.16, dron 2 192.168.2.13, PC 192.168.2.11 | |
| Visión | confianza ≥ 0.9, tomas a ≤ 0.25 m de un tubo, tamaño ≤ 0.35 m | |
| Homes | dron 1 ≈ (−0.87, 0.00), dron 2 ≈ (0.59, −0.03), ambos mirando a +x | separación 1.46 m |

## 5. Problemas encontrados y cómo se resolvieron

| # | Problema | Diagnóstico | Solución |
|---|---|---|---|
| 1 | El dron 1 o el dron 2 parpadeaban en OptiTrack (0-95 % de rastreo) según el `.motive` y la calibración | Los dos drones tenían 3 marcadores en la misma posición relativa (un triángulo idéntico con 0.7 mm de diferencia). Con `MinimumMarkerCount` = 3 el solver tomaba el triángulo de uno como el otro | Se movieron 2 marcadores del dron 2 (el triángulo más parecido pasó a 12.8 mm y luego a 15.3 mm) y se crearon en Motive los rigid bodies `Dron2` y `Dron1` con sus 5 marcadores reales |
| 2 | Con la calibración del 26-nov el dron 1 no se rastreaba | Comparación directa con la del 20-nov: 100 % contra 0-40 % | Se usa la calibración del 20-nov en los dos modos |
| 3 | El dron 1 perdía el rastreo en vuelo (13 cortes y ABORT en `vuelo_021448`) | Usaba la definición de 4 marcadores del 20-nov y el dron tiene 5 | Rigid body `Dron1` nuevo con los 5 marcadores: 1 corte de 20 ms en 155 s |
| 4 | Los rigid bodies nuevos marcaban z ≈ 4 cm en el piso | Motive pone el pivote en el centro de los marcadores | `bias_z_dron1/2` medidos con los drones en el piso (z ≈ 0 ± 4 mm) |
| 5 | El respondedor se iba al despegar y caía (`vuelo_003743`, `vuelo_010550`) | No era el dron (voló bien solo) ni el canal 2 de la tierra (paquete, acondicionamiento y Stream Server idénticos al del dron 1). Al despegar **los dos** drones se deslizan 10-50 cm hacia −x; el explorador sube rápido a 1.5 m y se recupera, el respondedor a 0.5 m se quedaba en efecto suelo | `z_respondedor` 0.5 → 1.0 m (`vuelo_011052`) → 0.75 m (`vuelo_012903`), las dos funcionan; se dejó 0.75 m |
| 6 | Origen del deslizamiento al despegar | El integrador de altura a bordo (Ki = 6, tope 11.25 N) se reinicia al iniciar el despegue y se carga ~5 s con el dron aún en el piso; sale con empuje de más y una inclinación de ~2° (medida por OptiTrack) lo convierte en empuje lateral. Es característico de estos drones y se corrige solo al ganar altura | Se dejó así (ver §8). Mitigaciones: nivelar el piso de despegue y dejar ~0.5 m libres detrás de cada home |
| 7 | Builds de QUARC lanzados desde la terminal del asistente fallaban (`'<modelo>.bat' is not recognized`) | Esa terminal trae `NoDefaultCurrentDirectoryInExePath=1`; no está en el usuario ni en la máquina | Se quita la variable al lanzar MATLAB desde ahí. Los builds abiertos a mano no se ven afectados |
| 8 | El streamer de la cámara no existía en el dron 1 | `correr_streamer.sh` no se había copiado | `scp` de `web/drone/qdrone2_camera_streamer.py` y `correr_streamer.sh` |

Detalle cronológico y causas: `docs/HALLAZGOS_PC_LAB_23NOV.md` (secciones del 28/29-nov).

## 6. Procedimiento

1. Prueba de rastreo en el piso (≥ 15 s a 50 Hz, los dos al 100 %) y de correspondencia rigid body ⇄ IP ⇄ dron
   físico (se levanta cada dron con su stack lanzado y se verifica que se mueve el correcto en la telemetría).
2. Preflight dual (`web/preflight_lab.py --config config/estacion_dual.json`): 0 fallas.
3. `laboratorio/INICIAR_DUAL.bat`: compila y arranca tierra, abre la estación con la config dual, lanza los stacks
   de los drones uno por uno y el streamer de la cámara.
4. Prueba en seco (START con los switches abajo: comando reconocido, nadie despega; LAND ALL).
5. Vuelo: Arm y Takeoff/Land arriba → START → misión autónoma → RETURN_HOME → LAND ALL.
6. Después del vuelo: resumen de la caja negra (`web/herramientas/caja_negra.py resumen …`) y este informe.

## 7. Resultados del vuelo `vuelo_022820`

### 7.1 Fases

| Fase | Inicio (s) | Duración (s) |
|---|---|---|
| ASSIGN_ROLES | 0.0 | 10.0 |
| TAKEOFF | 10.0 | 9.8 |
| HOVER_READY | 19.9 | 2.0 |
| MISSION | 21.9 | 111.5 |
| RETURN_HOME | 133.4 | 35.2 |
| LANDING (LAND ALL) | 168.6 | 6.5 |
| DONE | 175.1 | — |

START y LAND ALL fueron confirmados por Simulink en 72 ms y 91 ms. Sin huecos de telemetría > 0.2 s.

### 7.2 Desempeño de cada dron

| Métrica | Dron 1 (explorador) | Dron 2 (respondedor) |
|---|---|---|
| Tiempo en el aire | 156 s | 153 s |
| Recorrido horizontal | 13.8 m | 18.6 m |
| Altura máxima (sobrepaso al despegar) | 1.66 m (meta 1.5) | 0.82 m (meta 0.75) |
| Error horizontal en MISSION + RETURN_HOME: media / p95 / máx | 0.13 / 0.32 / 0.43 m | 0.17 / 0.44 / 0.56 m |
| Error de altura: media / p95 / máx | 0.013 / 0.054 / 0.155 m | 0.008 / 0.018 / 0.072 m |
| Cortes de rastreo en el aire (más largo) | 1 (0.02 s) | 15 (0.06 s), todos al marcar en el borde superior |
| Deslizamiento al despegar | 0.10 m | 0.43 m (recuperado al ganar altura) |
| Posición final | (−0.92, 0.01) | (0.52, −0.05) |

El error horizontal incluye el retraso normal al seguir consignas en movimiento (ruta del explorador y traslados
del respondedor); en hover el error baja a pocos centímetros (fig. 4). Separación horizontal mínima con los dos en
el aire: **1.08 m** (t = 19.6 s, al terminar el despegue), por encima de `d_min_h` = 0.9 m durante todo el vuelo.

### 7.3 Detección y atención de anomalías

421 observaciones aceptadas (247 de fuego, 174 de toma), ninguna bajo el umbral de confianza. Tiempos medidos desde
el inicio de MISSION.

| Id | Clase | Posición estimada (x, y) m | Confianza | Observaciones | Distancia al tubo | Primera detección |
|---|---|---|---|---|---|---|
| 1 | fuego | (−0.62, −1.58) | 0.92 | 72 | 0.09 m | 3.7 s |
| 2 | toma | (−1.21, −1.66) | 0.93 | 31 | 0.15 m | 4.0 s |
| 3 | fuego | (0.07, −1.57) | 0.93 | 66 | 0.12 m | 8.9 s |
| 4 | toma | (−1.18, 1.44) | 0.92 | 24 | 0.15 m | 52.7 s |
| 5 | toma | (0.38, 1.49) | 0.92 | 119 | 0.09 m | 61.1 s |
| 6 | fuego | (1.21, 0.63) | 0.92 | 107 | 0.20 m | 67.9 s |

- **Las 6 piezas colocadas fueron detectadas, sin falsos positivos**, y su posición coincide con la colocación real
  (en las orillas de la arena). Las que caen fuera de la envolvente se marcan desde el borde más cercano.
- **6 de 6 visitadas**: las visitas se completaron a los 62.1, 68.0, 78.1, 94.2, 101.5 y 111.5 s de MISSION. El
  respondedor espera lejos mientras el explorador recorre la zona de un objetivo (guard de separación) y va en
  cuanto el explorador se aleja.
- La cámara transmitió a 8-12 fps durante todo el vuelo, sin caídas en el aire.

### 7.4 Figuras (`docs/informe_vuelo_dual_29nov/`)

1. `fig_planta.png`: vista en planta con la arena, envolvente, ruta, tubos, trayectorias, homes y objetivos.
2. `fig_altura.png`: altura y consigna de cada dron con las fases de la misión.
3. `fig_separacion.png`: separación horizontal contra el tiempo y `d_min_h`.
4. `fig_error.png`: error horizontal de seguimiento de cada dron.

![Vista en planta](informe_vuelo_dual_29nov/fig_planta.png)
![Altura](informe_vuelo_dual_29nov/fig_altura.png)
![Separación](informe_vuelo_dual_29nov/fig_separacion.png)
![Error de seguimiento](informe_vuelo_dual_29nov/fig_error.png)

Métricas completas en `docs/informe_vuelo_dual_29nov/metricas.json`.

### 7.5 Comparación con la misión de la versión MPC (`vuelo_052649`)

A las 05:26 se repitió la misión con la **versión MPC**: tierra `QD2_MissionCtrl_Dual_MPC` y binario
`QD2_DroneStack_MPC` (md5 `3ca89ed2…`) en los dos drones, con las mismas piezas, la misma ruta de 36 waypoints y
homes parecidos ((−0.68, −0.05) y (0.64, 0.07)). Terminó en **DONE sin alertas, con 6 detecciones y 6 visitas**.

**Importante:** el registro de la respuesta de cada dron (`mpc_status`) muestra que **los dos volaron todo el
vuelo con el PID de respaldo** (switch `MPC Mode` en PID Backup, `mpc_status` = 4). El MPC calculó en sombra y no
mandó. La diferencia de esta comparación viene de la **lógica de misión en tierra** de la versión MPC, no del
controlador a bordo.

**Duración por fase**

| Fase | PID (`vuelo_022820`) | Versión MPC en PID Backup (`vuelo_052649`) | Diferencia |
|---|---|---|---|
| ASSIGN_ROLES | 10.0 s | 10.0 s | = |
| TAKEOFF | 9.8 s | 9.9 s | = |
| HOVER_READY | 2.0 s | 2.0 s | = |
| **MISSION** | **111.5 s** | **78.4 s** | **−33.1 s (−30 %)** |
| **RETURN_HOME** | **35.2 s** | **15.4 s** | **−19.8 s (−56 %)** |
| LANDING | 6.5 s | 6.4 s | = |
| **START → DONE** | **~165 s** | **~112 s** | **−53 s (−32 %)** |

**Visitas (s desde el inicio de MISSION)**

| Visita | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| PID | 62.1 | 68.0 | 78.1 | 94.2 | 101.5 | 111.5 |
| Versión MPC | 15.9 | 26.9 | 35.8 | 59.8 | 70.7 | 78.4 |

Las detecciones salieron casi al mismo tiempo en las dos (3 piezas entre 4 y 9 s, las otras 3 entre 45 y 68 s
después del inicio de MISSION). Lo que cambia es cuándo llega el respondedor:

- **PID:** el guard de tierra mantiene a los drones a ≥ `d_min_h` = 0.9 m en horizontal. Mientras el explorador
  cruza el centro, el respondedor espera o se desvía, y su primera visita llegó a los 62 s.
- **Versión MPC:** la tierra permite apilarse con Δz ≥ `dz_min` = 0.8 m. El respondedor sale a la primera pieza
  casi de inmediato (15.9 s).
- **Regreso a home:** en PID se planea esquivando al otro dron en horizontal; en la versión MPC no hace falta, y
  tardó menos de la mitad.

**Desempeño**

| Métrica | PID: dron 1 / dron 2 | Versión MPC: dron 1 / dron 2 |
|---|---|---|
| Tiempo en el aire | 156 / 153 s | 103 / 100 s |
| Recorrido horizontal | 13.8 / 18.6 m | 11.5 / 13.7 m |
| Error xy en MISSION + RETURN_HOME: media / p95 | 0.13 / 0.32 — 0.17 / 0.44 m | 0.16 / 0.37 — 0.21 / 0.49 m |
| Error z: p95 | 0.054 / 0.018 m | 0.083 / 0.049 m |
| Cortes de rastreo en el aire | 1 / 15 | 5 / 0 |
| Deslizamiento al despegar | 0.10 / 0.43 m | 0.12 / 0.53 m |
| Separación horizontal mínima en el aire | 1.08 m | **0.12 m** (apilados, Δz ≥ 0.82 m) |

**Costo de apilarse.** Estuvieron apilados 2.4 s (horizontal < 0.5 m) al empezar MISSION, con el explorador
pasando sobre el respondedor rumbo al waypoint 1. Por el downwash, el respondedor bajó hasta **0.129 m**, por
encima del criterio de 0.10 m de la Etapa 9c. El seguimiento horizontal fue algo peor (2–4 cm más de error
medio); no se distingue si es por el MPC calculando en sombra o por la variación normal entre vuelos.

Métricas y figuras de este vuelo en `docs/informe_vuelo_dual_29nov/mpc_0526/`. Detalle de los vuelos MPC del
29-nov en `docs/HALLAZGOS_PC_LAB_23NOV.md`.

### 7.6 Misión volada con el MPC a bordo (`vuelo_060324`)

A las 06:03 se repitió la misión con baterías al 100 %: despegue en PID Backup y **cambio a MPC con los dos en
HOVER_READY**. El registro de la respuesta de los drones confirma `mpc_status` = 0 (MPC aplicado) en los dos
durante MISSION, RETURN_HOME y el aterrizaje (~105 s cada uno). **DONE sin alertas, 6 detecciones y 6 visitas.**

| | PID (`vuelo_022820`) | Lógica MPC, PID Backup (`vuelo_052649`) | **MPC a bordo (`vuelo_060324`)** |
|---|---|---|---|
| START → DONE | ~165 s | ~112 s | **~120 s** |
| MISSION | 111.5 s | 78.4 s | **92.0 s** |
| RETURN_HOME | 35.2 s | 15.4 s | **9.7 s** |
| Visitas (s desde MISSION) | 62, 68, 78, 94, 102, 112 | 16, 27, 36, 60, 71, 78 | **20, 26, 34, 64, 84, 92** |
| Error xy media / p95, dron 1 | 0.13 / 0.32 m | 0.16 / 0.37 m | 0.18 / 0.41 m |
| Error xy media / p95, dron 2 | 0.17 / 0.44 m | 0.21 / 0.49 m | 0.23 / 0.55 m |
| **Error z media / p95 / máx., dron 1 (1.50 m en PID, 1.55 m en la versión MPC)** | 0.013 / 0.054 / 0.155 m | 0.014 / 0.083 / 0.166 m | **0.005 / 0.012 / 0.041 m** |
| Error z media / p95 / máx., dron 2 (0.75 m) | 0.008 / 0.018 / 0.072 m | 0.013 / 0.049 / 0.129 m | 0.011 / 0.039 / 0.185 m |
| Cortes de rastreo en el aire (dron 1 / dron 2) | 1 / 15 | 5 / 0 | 3 / 0 |
| Separación horizontal mínima | 1.08 m | 0.12 m | 0.005 m (apilados) |
| Visitados | 6/6 | 6/6 | 6/6 |

- **Altura:** el MPC sigue la altura del explorador 4–5 veces mejor que el PID (p95 1.2 cm contra 5.4 cm), y
  ~7 veces mejor que el PID Backup con la misma lógica de tierra (8.3 cm), por su observador de perturbación.
  Casi toda esa diferencia es el sobrepaso del despegue: con PID y PID Backup el explorador entra a MISSION
  0.15–0.18 m por encima de su consigna (HOVER_READY dura 2 s) y tarda 6–7 s en bajar, y el MPC entró con 4 cm.
  Sin los primeros 8 s de MISSION, el p95 es 1.4 cm con PID Backup (`vuelo_052649`) y 1.15 cm con el MPC (~1.2
  veces).
- **Seguimiento horizontal:** algo peor que el PID (~5 cm más de error medio), pero la mayor parte ya aparecía en
  PID Backup con la misma lógica de tierra (+3–4 cm, §7.5). Al MPC a bordo solo le toca +1.4 / +1.5 cm de media
  y +4–6 cm de p95 (ver abajo), por los pesos xy suaves que hicieron falta para no oscilar con el retardo real de
  actitud.
- **Tiempo:** de START a DONE dura un 27 % menos que la misión PID, pero **esa ganancia es de la lógica de tierra
  de la versión MPC** (apilarse), no del controlador a bordo: con la misma lógica, el MPC a bordo tardó un 7 % más
  que el PID Backup (ver abajo).
- **Apilado:** se apilaron 12.7 s y el respondedor quedó hasta 0.185 m bajo su consigna por el downwash, que
  resultó ~2.7 veces más fuerte que el supuesto del modelo (ver abajo). La Δz bajó a 0.70 m (mínimo de diseño
  0.8 m), pero no por el hundimiento, sino por el rebote que vino después (ver abajo).

**Efecto del controlador a bordo.** Para separarlo de la lógica de misión, la comparación justa es contra
`vuelo_052649`: la misma tierra `QD2_MissionCtrl_Dual_MPC`, el mismo binario, las mismas piezas y la misma ruta de
36 waypoints. Lo único que cambia es quién manda a bordo (PID Backup contra MPC).

| | PID Backup (`vuelo_052649`) | MPC a bordo (`vuelo_060324`) | Diferencia |
|---|---|---|---|
| START → DONE | 112.1 s | 119.7 s | +7.6 s (+7 %) |
| MISSION | 78.4 s | 92.0 s | +13.6 s (+17 %) |
| RETURN_HOME | 15.4 s | 9.7 s | −5.6 s |
| Explorador en el waypoint 36 (s desde MISSION) | 69.2 s | 77.7 s | +8.5 s (+12 %) |
| Primera detección de las piezas 4, 5 y 6 (s desde MISSION) | 45.3, 54.0, 60.5 | 50.7, 60.8, 68.7 | +5.4 a +8.2 s |
| Visitas 5 y 6 (s desde MISSION) | 70.7, 78.4 | 84.1, 92.0 | +13.5 s |
| Error z dron 1: media / p95 / máx. | 0.014 / 0.083 / 0.166 m | **0.005 / 0.012 / 0.041 m** | p95 ~7 veces menor |
| Error z dron 1: p95 sin los primeros 8 s de MISSION | 0.014 m | 0.012 m | ~1.2 veces menor |
| Error xy dron 1: media / p95 | 0.162 / 0.366 m | 0.176 / 0.407 m | +1.4 / +4.1 cm |
| Error xy dron 2: media / p95 | 0.210 / 0.490 m | 0.225 / 0.548 m | +1.5 / +5.8 cm |
| Tiempo apilados (horizontal < 0.5 m) | 2.4 s | 12.7 s | +10.3 s |

- **El MPC a bordo hace la misión más lenta, no más rápida.** El explorador recorrió la ruta un 12 % más despacio
  (pesos xy suaves) y vio las piezas del lado y+ 5–8 s más tarde. El respondedor llegó a las dos últimas ~13.5 s
  después. Solo el regreso fue más corto (−5.6 s).
- **La mejora real del controlador es la altura del explorador**, la que importa para la cámara: p95 de 8.3 cm a
  1.2 cm y máximo de 16.6 cm a 4.1 cm. Sobre todo porque **no trae el sobrepaso del despegue** al entrar a
  MISSION, cuando salen las primeras detecciones. Ya en régimen, la diferencia es chica: 1.4 contra 1.15 cm.
- **El precio es el apilado.** Con el explorador más lento, al final de la ruta (waypoints 31–35) coincidió 9.0 s
  con el respondedor, contra 2.4 s en todo el vuelo de las 05:26.
- **Límites:** es un solo vuelo por condición. Las baterías estaban a 16.40 / 16.40 V en reposo contra 16.30 /
  16.17 V, y los homes eran distintos. Diferencias de 1–2 cm en el error xy medio pueden ser variación entre vuelos;
  las de tiempo y de altura son mayores que eso.

**Δz por debajo de `dz_min`.** En la versión MPC, `qd2_mission_step` sube la consigna del explorador de 1.5 m (config)
a z_R + `dz_min` = 0.75 + 0.8 = 1.55 m. Las consignas quedan con Δz = 0.80 m, justo en `dz_min`, porque la regla
se aplica a las consignas y no a las alturas medidas. No queda margen: cualquier error de altura de cualquiera de
los dos cruza el mínimo. Hubo dos tramos con horizontal < 0.5 m:

| Pasada (s desde MISSION) | Duración | Horizontal mín. | Δz mín. | Respondedor bajo su consigna (máx.) |
|---|---|---|---|---|
| 10.1–13.8 | 3.7 s | 0.05 m | 0.75 m | 0.056 m |
| 68.7–77.6 | 9.0 s | 0.00 m | **0.70 m** | **0.185 m** |

- En el segundo tramo el respondedor bajó a 0.565 m (consigna 0.75 m) a los 72.5 s, con Δz ≈ 0.98 m.
- Cuando el MPC lo recuperó, se pasó hacia arriba hasta 0.84 m. A los 74.2 s, todavía bajo el explorador (0.18 m
  en horizontal), la Δz quedó en 0.70 m.
- **El hundimiento aumenta la Δz; lo que la bajó fue el rebote.** En el primer tramo pasó igual: la Δz mínima,
  0.75 m, llegó con el respondedor 5 cm por encima de su consigna.
- **Relación con la medida del downwash (abajo y en HALLAZGOS).** Lo que allí son las pasadas 2 y 3 (t del modelo
  125.5–128.8 y 129.9–134.5 s, es decir 68.7–72.0 y 73.1–77.7 s desde MISSION) es este mismo segundo tramo: el
  explorador nunca se alejó (horizontal ≤ 0.13 m en el hueco).
  - El hueco de 72.0–73.0 s es el rato en que el respondedor estuvo debajo de 0.6 m, y `medir_downwash.py`
    descarta esas muestras (`z2 > 0.6`).
  - Por eso la tabla del downwash da hundimientos de 0.150 / 0.149 m y no el máximo real de 0.185 m. El ajuste de
    F0 = 15.7 N no incluye el segundo más fuerte, así que puede quedarse corto.
- Los dos valores incumplen el criterio de la Etapa 9c de `CHECKLIST_LABORATORIO.md`: Δz ≥ 0.8 m, y que el de
  abajo no baje más de 0.10 m. Esa etapa dice no repetir apilados si falla. Como la tierra de la versión MPC se
  apila sola durante la misión, **cada misión MPC es de hecho un vuelo apilado**. Antes de repetirla conviene,
  como mínimo:
  - que la Δz de las consignas quede por encima de 0.8 m, con margen para el error de altura de los dos. Subir
    `dz_min` sube la consigna del explorador hasta `z_max`, y cambia la escala de la cámara;
  - subir `p.dw.F0` al valor medido (abajo), lo que exige recompilar el binario del dron.

**Downwash medido.** Con el empuje que mandó el MPC del respondedor (registro de la respuesta de los drones)
se midió la fuerza que tuvo que compensar en las tres pasadas del explorador por encima: **≈ 8.5 N con el
explorador justo encima y Δz ≈ 0.83 m (60 % de su peso)**, con picos de 14–16 N cuando el empuje llegó a su límite
de 30 N. El ajuste del modelo de chorro da **F0 = 15.7 N** (`sigma` = 0.25 m), contra los 5.9 N supuestos. Por eso
el respondedor se hundió: el feedforward cubría solo un tercio. A 0.5 m en horizontal la fuerza baja a ~14 %.

![Downwash medido](informe_vuelo_dual_29nov/mpc_0603/fig_downwash.png)

Métricas y figuras en `docs/informe_vuelo_dual_29nov/mpc_0603/`. Método y límites de la medida en
`docs/HALLAZGOS_PC_LAB_23NOV.md`.

### 7.7 Misiones de la tarde con video de la interfaz (`vuelo_162546` y `vuelo_164516`)

Por la tarde se volaron cuatro misiones duales más, ya con la calibración de OptiTrack del Team3 (13:43). Las dos
últimas se grabaron en video desde la estación web:

| Video | Vuelo | Duración | Qué se ve |
|---|---|---|---|
| [`vuelo_162546_interfaz_PID.mp4`](informe_vuelo_dual_29nov/videos/vuelo_162546_interfaz_PID.mp4) | misión **PID**, 16:25 | 2 min 21 s | la estación desde el despegue hasta el regreso a home: vista 3D, mapa 2D, detecciones y el guard de separación reteniendo al respondedor |
| [`vuelo_164516_interfaz_version_MPC.mp4`](informe_vuelo_dual_29nov/videos/vuelo_164516_interfaz_version_MPC.mp4) | misión **versión MPC**, 16:45 | 2 min 33 s | el lanzador (`INICIAR_DUAL.bat`, opción MPC), los switches Arm / Takeoff en Simulink y la misión en la estación hasta el final de MISSION, con apilado permitido |

![Estación durante la misión PID](informe_vuelo_dual_29nov/videos/vuelo_162546_cuadro.jpg)

**Las dos terminaron en DONE sin alertas, con 6 detecciones y 6 visitas.** El profesor las tomó como el
**estándar del proyecto**. A la de las 16:45 el equipo le llama **modo crackhead**: la lógica de misión de la
versión MPC con el PID del Equipo2 a bordo. Cómo repetirlas, y qué tiene que coincidir: `docs/ESTANDAR_29NOV.md`.

**Importante: en la misión de las 16:45 no mandó el MPC a bordo.** El registro de la respuesta de los drones
(`log_29-Nov-2026_16-43-40_RespuestaMPC.mat`) da `mpc_status` = 4 (PID elegido, switch `MPC Mode` en PID Backup)
en los dos drones desde FSM 4 hasta el aterrizaje, y nunca 0. Así:

- se confirma que el lanzador deja `MPC Mode` en PID Backup al arrancar, como se diseñó;
- el switch no se pasó a MPC en HOVER_READY, así que **esta misión equivale a la `vuelo_052649` (§7.5)**: lógica
  de misión de la versión MPC en tierra y PID de respaldo a bordo.

| | PID (`vuelo_162546`) | Versión MPC en PID Backup (`vuelo_164516`) | Diferencia |
|---|---|---|---|
| TAKEOFF / HOVER_READY | 9.8 / 2.0 s | 9.9 / 2.0 s | = |
| **MISSION** | **108.9 s** | **79.7 s** | **−29.2 s (−27 %)** |
| RETURN_HOME | 12.8 s | 9.0 s | −3.8 s |
| LANDING | 6.4 s | 6.3 s | = |
| **START → DONE** | **~140 s** | **~107 s** | **−33 s (−24 %)** |
| Visitas (s desde MISSION) | 61, 68, 78, 91, 98, 109 | 15, 31, 40, 60, 74, 80 | primera visita 45 s antes |
| Tiempo en el aire, dron 1 / dron 2 | 131 / 128 s | 98 / 95 s | |
| Recorrido horizontal, dron 1 / dron 2 | 12.8 / 17.3 m | 11.5 / 14.7 m | |
| Error xy media / p95, dron 1 | 0.14 / 0.33 m | 0.17 / 0.38 m | |
| Error xy media / p95, dron 2 | 0.20 / 0.47 m | 0.24 / 0.51 m | |
| Error z media / p95 / máx., dron 1 (1.50 m en PID, 1.55 m en la versión MPC) | 0.014 / 0.050 / 0.166 m | 0.017 / 0.092 / 0.173 m | |
| Error z media / p95 / máx., dron 2 (0.75 m) | 0.009 / 0.029 / 0.092 m | 0.014 / 0.059 / 0.122 m | |
| Cortes de rastreo en el aire | 1 / 0 | 0 / 0 | |
| Separación horizontal mínima | 1.21 m | 0.12 m (apilados, Δz ≥ 0.81 m) | |
| Detectados / visitados | 6 / 6 | 6 / 6 | |

**Lectura.**

- **Tiempo:** se repite lo de la mañana. La lógica de la versión MPC permite apilarse y el respondedor sale a la
  primera pieza casi de inmediato (15 s contra 61 s), así que la misión dura un 24 % menos. En la mañana la
  diferencia fue del 32 % porque el regreso a home del PID tardó más (35 s contra 13 s esta vez).
- **Altura del explorador:** con el PID de respaldo, el p95 del error en z subió de 5.0 a 9.2 cm, igual que en
  §7.5 (8.3 cm). No es peor seguimiento.
  - Es el sobrepaso del despegue, que pesa más en una misión más corta: el explorador entra a MISSION 0.15–0.18 m
    alto y tarda 6–7 s en bajar.
  - Sin los primeros 8 s de MISSION, el p95 es 2.2 cm (PID) y 2.5 cm (versión MPC).
  - En el PID el explorador vuela a 1.50 m; en la versión MPC la tierra lo sube a 0.75 + `dz_min` = 1.55 m.
- **Apilado:** 2.3 s con el explorador pasando sobre el respondedor rumbo al waypoint 1 (horizontal mínima
  0.12 m). La Δz se mantuvo en 0.81 m o más; el respondedor bajó hasta 0.63 m, 0.12 m bajo su consigna. Eso
  **rebasa los 0.10 m de la Etapa 9c**, igual que en `vuelo_052649` (0.129 m): con el PID a bordo no hay
  compensación del downwash, y las consignas están en Δz = 0.80 m exactos. Además hubo 1.9 s con h < 0.9 m y
  Δz < 0.8 m a la vez (mínimo h 0.64 m, Δz 0.784 m), sin hundimiento a esa distancia.
- **Batería** (versión MPC, que la reporta): de 16.4 V en reposo a 14.6 V (dron 1) y 14.9 V (dron 2) al aterrizar.

Las otras dos misiones de la tarde, sin video, fueron PID:

- `vuelo_154123`: 6/6, DONE, START → DONE ~138 s.
- `vuelo_161822`: DONE con solo 4 piezas detectadas y visitadas. La estación rechazó 61 detecciones de "toma" por
  quedar lejos del tubo, y las otras dos piezas no quedaron registradas.

Métricas y figuras en `docs/informe_vuelo_dual_29nov/pid_1625/` y `mpc_1645/`. Videos y cuadros en
`docs/informe_vuelo_dual_29nov/videos/` (guardados con Git LFS).

## 8. Discusión, limitaciones y trabajo futuro

- **Rastreo**: el sistema depende de patrones de marcadores distintos entre drones. Mover un marcador obliga a
  crear de nuevo el rigid body y a medir su `bias_z`.
- **Despegue**: el deslizamiento de 10-50 cm es propio del controlador a bordo (integrador de altura cargado en el
  piso más una pequeña inclinación). Arreglo de fondo posible: congelar ese integrador hasta detectar el despegue o
  bajar su ganancia en el binario a bordo; mientras tanto, despegar de superficies niveladas con espacio libre
  detrás de cada home.
- **Esquina sin rastreo**: el guard puede empujar al respondedor hacia x ≈ 1.2, y ≈ 1.2 mientras el explorador
  pasa por el centro; llegó a (1.17, 1.20) sin perder el rastreo. Conviene que el punto de espera del respondedor
  se aleje de esa esquina.
- **Pérdida de rastreo**: si un dron pierde OptiTrack > 0.2 s la misión lo aterriza y el otro se retira; a bordo el
  dron baja sin control de posición (en `vuelo_021448` derivó ~1 m). Por eso es crítico el punto anterior.
- **Error estacionario en xy**: el PID a bordo casi no tiene integral en x/y (ganancia 0.01), por lo que quedan
  errores de 5-17 cm en el borde de la envolvente.
- **Versión MPC**: binario `QD2_DroneStack_MPC` a bordo y tierra `QD2_MissionCtrl_Dual_MPC`, que permite apilar
  drones (separación vertical `dz_min` = 0.8 m) y reporta batería en vivo. Con la lógica de misión de esta versión
  la misión dura un 32 % menos (§7.5). El controlador MPC a bordo voló bien en hover tras reajustarlo (error xy
  medio 0.030 m), y **completó la misión dual** a las 06:03 (§7.6), despegando en PID Backup. Despegar con
  el MPC sigue sin ser seguro: en los dos despegues en modo misión que terminaron mal, el dron 1 oscilaba y se
  volteó (ver HALLAZGOS).

## 9. Reproducibilidad

| Elemento | Ubicación |
|---|---|
| Código y configuración | rama `Quique`, commits `41f55ba`, `c89df76`, `ec46a24` |
| Caja negra del vuelo | `web/datos/vuelos/2026-11-29/vuelo_022820_simulink.tel.jsonl.gz` |
| Observaciones de la cámara | `web/datos/vuelos/2026-11-29/vuelo_022820_simulink.jsonl` |
| Rigid bodies | `config/motive/Dual_29nov_v3.motive` |
| Métricas y figuras | `docs/informe_vuelo_dual_29nov/` (versión MPC: `mpc_0526/`) |
| Misión con MPC a bordo (§7.6) | `web/datos/vuelos/2026-11-29/vuelo_060324_simulink.*` y `mision_mpc_0603/` (respuesta de los drones) |
| Misión versión MPC (§7.5) | `web/datos/vuelos/2026-11-29/vuelo_052649_simulink.tel.jsonl.gz`, `.jsonl` y `mision_mpc_0526/` (respuesta de los drones) |
| **Estándar (29-nov 16:25 PID y 16:45 crackhead)** | `docs/ESTANDAR_29NOV.md`; tag `estandar-29nov` (commit `982ee7c`, el código y la config que volaron); `INICIAR_DUAL.bat` opciones 1 y 2 |
| Misiones de la tarde con video (§7.7) | `web/datos/vuelos/2026-11-29/vuelo_162546_simulink.*`, `vuelo_164516_simulink.*` y `mision_mpc_1645/` (respuesta de los drones); videos en `docs/informe_vuelo_dual_29nov/videos/` (Git LFS) |

Regenerar métricas y figuras (desde la raíz del repo, con el venv de la estación):

```
python web/herramientas/informe_vuelo.py web/datos/vuelos/2026-11-29/vuelo_022820 --salida docs/informe_vuelo_dual_29nov
```

Ver el vuelo de nuevo en la estación (solo lectura): desde `web`,
`python -m app.server --repetir datos/vuelos/2026-11-29/vuelo_022820_simulink.tel.jsonl.gz --puerto 8081`.

## Anexo A. Vuelos del 28/29-nov

| Vuelo | Config principal | Resultado |
|---|---|---|
| `vuelo_002655` | prueba en seco | START y LAND ALL reconocidos, nadie despegó |
| `vuelo_003743` | respondedor a 0.5 m, con piezas | el dron 2 se fue al despegar y cayó (alerta 9) |
| `vuelo_010550` | 0.5 m, sin streamer | igual: el dron 2 cayó; se descartó el video como causa |
| `vuelo_011052` | respondedor a 1.0 m | despegue y hover de los dos; LAND ALL |
| `vuelo_012903` | respondedor a 0.75 m | despegue y hover de los dos; LAND ALL |
| `vuelo_021448` | 0.75 m, con streamer | recorrido completo, 4 detecciones, 3 visitas; ABORT por pérdida de rastreo del dron 1 |
| `vuelo_022820` | 0.75 m, `Dron1` nuevo | **misión completa: 6 detecciones, 6 visitas, DONE sin alertas** |
| `vuelo_030605` | versión MPC, prueba en seco | START y LAND ALL reconocidos, FSM a bordo IDLE |
| `vuelo_031346` | versión MPC, MPC desde el despegue (pesos originales) | los dos oscilaron; el dron 1 se volteó (alerta 9) |
| `vuelo_051253` | versión MPC (MPC reajustado + observadores) | el dron 1 oscilaba al despegar y se volteó; controlador a bordo sin registrar |
| `vuelo_052649` | versión MPC, PID Backup todo el vuelo | **misión completa: 6 detecciones, 6 visitas, DONE sin alertas, 32 % más rápida** |
| `vuelo_060324` | versión MPC, **MPC a bordo** desde HOVER_READY | **misión completa con MPC: 6/6, DONE sin alertas; error z del explorador p95 1.2 cm** |
| `vuelo_154123` | PID, calibración del Team3 | misión completa: 6/6, DONE sin alertas |
| `vuelo_161822` | PID | DONE sin alertas con 4/4 (las otras dos no se registraron; tomas rechazadas por "lejos del tubo") |
| `vuelo_162546` | PID, **con video** | **misión completa: 6/6, DONE sin alertas** (§7.7) |
| `vuelo_164516` | versión MPC, PID Backup todo el vuelo, **con video** | **misión completa: 6/6, DONE sin alertas, 24 % más rápida que `vuelo_162546`** (§7.7) |
