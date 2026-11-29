# Sistema dual: 2× QDrone 2 para detectar tomas clandestinas y fuegos (índice)

Este es el punto de entrada del **sistema nuevo** (rama `Quique`). El `README.md` de la raíz y casi todo lo que hay en la raíz (`Trayectory_Model.slx`, `instalar.m`, `models/`, `native/`, `matlab/`, `simulink/`…) son del proyecto anterior de un dron con FOMO; se conservan, pero no forman parte del sistema dual.

**Qué hace.** Dos QDrone 2 rastreados con OptiTrack en una arena de 3 × 3 m con una tubería en N invertida:

- **Explorador (E)**: el de menor x. Recorre la N a 1.5 m con la RealSense D435i mirando hacia abajo. La estación detecta fuegos y tomas con YOLO11n, los geolocaliza y los publica.
- **Respondedor (R)**: el de mayor x. Vuela a `mision.z_respondedor` (0.75 m en el dual desde el 29-nov; a 0.5 m no salía del efecto suelo al despegar), va a cada anomalía, hace hover 3 s encima y la marca como visitada.
- **Versión PID**: el binario original del Equipo2 a bordo; nunca uno encima del otro (distancia horizontal ≥ `d_min_h` = 0.9 m, la vigila el SEPARATION GUARD en tierra).
- **Versión MPC**: MPC de posición a bordo (`QD2_DroneStack_MPC`); se permite apilarse con Δz ≥ `dz_min` = 0.8 m y compensación de downwash.

**El contrato** entre todas las partes (puertos, índices de los mensajes, alertas, reglas de seguridad) es [`ARQUITECTURA.md`](ARQUITECTURA.md). Si algo de este índice no coincide con el contrato, manda el contrato.

## 1. Qué hay en cada carpeta

| Carpeta | Qué es | README |
|---|---|---|
| `config/estacion.json`, `config/estacion_dual.json` | Configuración (IPs, puertos, Motive, pista, alturas, visión). La leen Simulink, el simulador 3D y la estación web. `estacion.json` es la de solo explorador (modelo `QD2_MissionCtrl_Dual_PID`, estación sin `--config`); `estacion_dual.json` es la del dual (modelos `versiones/R2022a/QD2_MissionCtrl_Dual_PID_2D.slx` y, desde el 28-nov, `QD2_MissionCtrl_Dual_MPC.slx`; estación con `--config config\estacion_dual.json`). Nada las sincroniza: lo medido en el laboratorio se copia a mano (checklist, Etapa 8-0) | — (ARQUITECTURA §5–§6) |
| `simulink_qdrone2/equipo2_original/` | Modelos originales del Equipo2 (`QD2_MissionCtrl_NoJoystick_2021a`, `QD2_DroneStack_PID_2021a`). **No se tocan** | — |
| `simulink_qdrone2/lib/` | Librería MATLAB de misión (`qd2_*.m`, compatible con codegen) y `QD2_Mission_Lib.slx` | [`lib/README.md`](../simulink_qdrone2/lib/README.md) |
| `simulink_qdrone2/pid/` | Tierra versión PID: `QD2_MissionCtrl_Dual_PID.slx` y sus pruebas SIL | [`pid/README.md`](../simulink_qdrone2/pid/README.md) (cubre también tierra MPC) |
| `simulink_qdrone2/mpc/` | Tierra versión MPC (`QD2_MissionCtrl_Dual_MPC.slx`) y dron MPC (`QD2_DroneStack_MPC.slx`) | tierra: `pid/README.md`; dron: [`sim/README.md`](../simulink_qdrone2/sim/README.md) §1 |
| `simulink_qdrone2/sim/` | Simulación SIL `QD2_Sim_Dual.slx` (planta, OptiTrack y stack a bordo simulados; mismo puerto :18700) | [`sim/README.md`](../simulink_qdrone2/sim/README.md) §2 |
| `simulink_qdrone2/tests/` | Pruebas de la librería (`correr_pruebas`), del PROTOCOL CHECK y lazos cerrados MATLAB | [`tests/README.md`](../simulink_qdrone2/tests/README.md) |
| `simulink_qdrone2/versiones/` | Exportaciones R2022a, R2022b, R2023a, R2023b y R2025a (tierra, dron y sim **de la misma construcción**) | `pid/README.md`, `sim/README.md` |
| `simulink_qdrone2/binarios_dron/` | Ejecutables de los drones para `quarc_run`: el binario PID original del Equipo2 y, una vez compilado en el laboratorio, el MPC | [`binarios_dron/README.md`](../simulink_qdrone2/binarios_dron/README.md) |
| `simulink_qdrone2/construir_*.m` | Generan todos los `.slx` por script (no se editan a mano) | `pid/README.md`, `sim/README.md` |
| `simulador3d/` | Simulador MATLAB 3D en tiempo real (sin Simulink ni toolboxes), misma librería y mismo puerto :18700 | [`simulador3d/README.md`](../simulador3d/README.md) |
| `web/` | Estación Python: puente :18700, video :18800, visión, geolocalización y UI web en :8080. `web/drone/` = streamer de la cámara para el Jetson; `web/e2e/` = prueba punta a punta | [`web/README.md`](../web/README.md) |
| `vision/` | YOLO11n (fuego / toma): generador sintético en Blender, entrenamiento, evaluación, etiquetado de fotos reales y `modelos/mejor.onnx` | [`vision/README.md`](../vision/README.md) |
| `impresion3d/` | Piezas impresas (fuegos y válvulas) con placas 3MF, STL, STEP y CAD | [`impresion3d/README.md`](../impresion3d/README.md) |
| `docs/` | Contrato, prueba E2E, diagrama de flujo y este índice | — |
| `contexto/`, `referencias/` | Análisis de los repositorios originales y referencias (simulador 2D del compañero, toolboxes de la laptop) | — |

## 2. Cómo arrancar cada cosa

**Estación web sin MATLAB (mock).**
```bat
web\iniciar_web.bat --fuente mock
:: abre http://127.0.0.1:8080 y pulsa START
```

**Simulación Simulink `QD2_Sim_Dual` con la UI.**
```matlab
cd simulink_qdrone2/sim
open_system('QD2_Sim_Dual')   % VERSION 1 = PID / 2 = MPC; COMMAND SOURCE = 2 para mandar desde la UI
```
Luego `web\iniciar_web.bat --fuente simulink` y Run. Sin interfaz: `R = qd2_correr_sim(1);` (PID) o `qd2_correr_sim(2)` (MPC).

**Simulador 3D con la UI.**
```matlab
cd simulador3d
qdrone2_sim3d                 % opciones arriba del script; espera START
```
Luego `web\iniciar_web.bat --fuente sim3d`.

**Laboratorio (drones reales).** Sigue la checklist imprimible [`CHECKLIST_LABORATORIO.md`](CHECKLIST_LABORATORIO.md) (orden, tiempos y criterios de seguir / no seguir). En corto:
1. Copia el proyecto a una ruta corta fuera de OneDrive (p. ej. `C:\QD2`) y corre `%USERPROFILE%\.venvs\qd2_web\Scripts\python web\preflight_lab.py`.
2. Motive: calibra, crea los **dos** rigid bodies, exporta `.cal` y `.motive` y **cierra Motive**. Vincúlalos en la pestaña **Motive** de la UI.
3. Abre el modelo de tierra (en R2022a, el de `versiones/R2022a/`): `QD2_MissionCtrl_Dual_PID.slx` en solo explorador (lee `config/estacion.json`), `QD2_MissionCtrl_Dual_PID_2D.slx` en dual PID (lee `config/estacion_dual.json`; o `laboratorio\INICIAR_DUAL.bat`) o `QD2_MissionCtrl_Dual_MPC.slx` (dual MPC, también lee `config/estacion_dual.json`). Haz el **build QUARC**, Connect y Start. Después de cualquier cambio de la config que lee el modelo hay que **volver a compilar**. Requisitos, comandos y errores típicos del build: [`GUIA_BUILD_QUARC_LAB.md`](GUIA_BUILD_QUARC_LAB.md).
4. `web\iniciar_web.bat --fuente simulink` (dual: `... --config ..\config\estacion_dual.json`, relativa a `web` porque el `.bat` se cambia a esa carpeta, o la ruta completa; sin eso START sale rechazado porque el modo no coincide con el del modelo).
5. Lanza cada dron con el `quarc_run` de la pestaña **Conexiones** (`-URI_Host tcpip://<IP_PC>:18001` / `:18002`), desde un `cmd` abierto en `simulink_qdrone2\binarios_dron`. PID: binario original del Equipo2 (ya está ahí). MPC: `QD2_DroneStack_MPC.rt-linux_qdrone2`, compilado en el laboratorio, de la misma construcción que tierra.
6. En el dron `camara.dron` (el explorador, en la menor x): `scp web/drone/qdrone2_camera_streamer.py web/drone/correr_streamer.sh nvidia@<IP>:~/` y `ssh nvidia@<IP> "bash ~/correr_streamer.sh --camara auto --serie <serie de la RealSense que mira hacia abajo>"` (queda en segundo plano y se relanza si muere; `--estado` / `--detener`; si `rs-enumerate-devices -s` lista más de una RealSense, sin `--serie` `auto` puede abrir otra). Al terminar, con los dos en el piso: `laboratorio\DETENER_DUAL.bat` o **Detener** de cada dron en Conexiones.
7. Detalle de cada paso: [`PRUEBA_E2E.md`](PRUEBA_E2E.md) §7.

**Visión (solo si se reentrena o se prueba el detector).**
```bat
%USERPROFILE%\.venvs\qdrone2_vision\Scripts\python.exe vision\detector.py --imagen alguna_foto.jpg
%USERPROFILE%\.venvs\qdrone2_vision\Scripts\python.exe vision\evaluar.py --datos vision\datos\sintetico_smoke
```
La estación no necesita torch: corre `vision/modelos/mejor.onnx` con OpenCV.

**Pruebas.**
```matlab
% cada línea, desde la raíz del repositorio
cd simulink_qdrone2/tests; correr_pruebas; cd ../..          % librería: 69 pruebas (R2022a: 65 + 4 omitidas)
cd simulink_qdrone2/pid;   qd2_probar_operador; cd ../..     % capa del operador: 27 casos
cd simulador3d;            res = probar_sim3d(false); cd ..  % simulador 3D: 26 pruebas (27 con figura)
```
```bat
cd web && %USERPROFILE%\.venvs\qd2_web\Scripts\python -m pytest -q tests   :: todas pasan (conteo en web/README.md)
```
Con `matlab -batch`, la ventana "QUARC Tip of the Day" bloquea MATLAB: usa `matlab -sd <carpeta> -batch "..."` con un `startup.m` que solo haga `error('fin')` (ver `simulink_qdrone2/tests/README.md`).

## 3. Mapa de documentos

| Documento | Para qué |
|---|---|
| [`ARQUITECTURA.md`](ARQUITECTURA.md) | **Contrato**: misión, protocolos PC⇄dron (16/1 y 24/8 doubles), puente Simulink⇄Python (64/32 doubles), alertas y(55) 0..10, objetivos y(56:60), librería, modelos, UI y visión |
| [`PRUEBA_E2E.md`](PRUEBA_E2E.md) | Prueba punta a punta de la estación real contra `QD2_Sim_Dual` y el simulador 3D, defectos corregidos y resumen del paso a los drones reales (§7) |
| [`INFORME_VUELO_DUAL_29NOV.md`](INFORME_VUELO_DUAL_29NOV.md) | **Informe técnico de la primera misión dual completa** (29-nov-2026, 6/6 objetivos): sistema, configuración, problemas resueltos, métricas, figuras y reproducibilidad; base del documento profesional |
| [`HALLAZGOS_PC_LAB_23NOV.md`](HALLAZGOS_PC_LAB_23NOV.md) | Bitácora de la PC del laboratorio (23-29 nov): problemas, causas y soluciones |
| [`CHECKLIST_LABORATORIO.md`](CHECKLIST_LABORATORIO.md) | **Checklist imprimible del día de laboratorio**: copia, Motive, builds, red, cámara, fotos reales, prueba en seco, vuelos uno por uno, PID, MPC y abortos, con tiempos y criterios de seguir / no seguir |
| [`GUIA_BUILD_QUARC_LAB.md`](GUIA_BUILD_QUARC_LAB.md) | Build QUARC en la PC del laboratorio: licencia y targets, compiladores, firewall, tierra PID/MPC (`quarc_win64`) y dron MPC (`quarc_linux_qdrone2`), orden de arranque, errores típicos y un prompt listo para Claude Code |
| `simulink_qdrone2/binarios_dron/README.md` | Binarios `.rt-linux_qdrone2` de los drones y opciones de `quarc_run` |
| [`diagrama_flujo.mmd`](diagrama_flujo.mmd) | Diagrama de flujo Mermaid de la misión (se pega tal cual en Lucid o en mermaid.live) |
| `simulink_qdrone2/lib/README.md` | Firmas exactas de la librería, comportamiento del supervisor (falla a bordo, aterrizaje apilado, START rechazado, ABORT antes de despegar) y resultados |
| `simulink_qdrone2/pid/README.md` | Modelos de tierra PID y MPC: cómo abrirlos en el laboratorio, switches del operador, MPC LINK CHECK, qué se agregó al layout del Equipo2 y qué falta verificar |
| `simulink_qdrone2/sim/README.md` | Dron MPC a bordo (PROTOCOL CHECK estricto, índice 24 = 2) y simulación `QD2_Sim_Dual` con sus fallas programables |
| `simulink_qdrone2/tests/README.md` | Qué cubre cada prueba MATLAB |
| `simulador3d/README.md` | Simulador 3D: opciones, controles, uso con la UI y pruebas |
| `web/README.md` | Estación web: arranque, pantalla, fuentes de datos, cámara, detector, config, ids 1..32 y pruebas |
| `vision/README.md` | Datos sintéticos, entrenamiento, métricas del modelo actual y flujo de fotos reales |
| `impresion3d/README.md` | Impresión y armado de fuegos y válvulas |
| `web/GUIA_QDRONE2.md` | Histórico: guía de la estación anterior de un dron |

## 4. Estado de validación (22-nov-2026)

Todo lo que sigue se probó **en software (SIL) en la laptop de desarrollo, con MATLAB R2025a**. Nada se ha volado todavía con el sistema dual. Los resultados detallados están en los README de cada parte; aquí solo va el resumen.

**Probado en SIL**

| Qué | Dónde está el resultado |
|---|---|
| Librería: 69/69 pruebas en R2025a; en R2022a 65 + 4 omitidas, las de codegen con `pid/*.slx` guardado en R2025a (misiones PID y MPC, guard, MPC contra `quadprog`, downwash, ABORT/LAND_ALL antes de despegar, homes cerca, timeouts, pérdida de rastreo, falla a bordo apilada, enlace perdido, protocolo, y(56:60), actitud y(61:63), codegen en Simulink, `ExtModeMexArgs` de tierra entre comillas) | `simulink_qdrone2/lib/README.md` "Resultados" |
| Modelos de tierra PID y MPC: Update Diagram, 246 bloques originales sin mover, `qd2_probar_operador` 27/27, `qd2_probar_tierra` (nominal PID y MPC, falla a bordo, protocolo, enlace caído) | `simulink_qdrone2/pid/README.md` |
| Dron MPC: COMMANDER real en lazo cerrado con la planta; PROTOCOL CHECK estricto (solo índice 24 = 2) con tramas sintéticas | `simulink_qdrone2/sim/README.md` §1 y "Resultados" |
| `QD2_Sim_Dual`: misión completa PID y MPC, fallas a bordo (apilados, protocolo, enlace caído en los dos sentidos), pérdida de rastreo | `simulink_qdrone2/sim/README.md` "Resultados" |
| Simulador 3D: 26 pruebas sin capturas (27 con figura; en la laptop de desarrollo 25/26: "costo de un cuadro" falla ahí desde antes del 26-nov), incluida la telemetría y(61:63), el modelo viejo sin ella y el detector interno, que ahora geolocaliza con roll/pitch igual que la estación (comparado contra `web/app/geo.py`) | `simulador3d/README.md` |
| Estación web: 387 pruebas (pytest, 26-nov; conteo vigente en `web/README.md`), incluida la geolocalización con roll y pitch del explorador (y(61:63)) y el ONNX de 480×640 | `web/README.md` |
| E2E en tiempo real con la estación real: `QD2_Sim_Dual` PID, MPC y MPC con falla a bordo; simulador 3D PID y MPC (todas PASA). Repetida con la actitud y(61:63): error de geolocalización por observación de 22–47 mm (nivelada) a 6–8 mm (mediana) | `PRUEBA_E2E.md` §5 y §5.5 |
| YOLO11n: 10 000 imágenes sintéticas, afinado con negativos (COCO y capturas de webcam sin piezas). Con OpenCV-ONNX (conf 0.5): fotos de COCO apartadas con "toma" falsa 28.8 % → 0 %, capturas de la cara sin piezas con detección 44/50 → 0/50, fuego detectado en capturas de webcam 50/56 → 49/56 y COCO con "fuego" falso en 1/500, con el `.onnx` de 480×640 (con el de 640×640 eran 47/56 y 2/500); la estación lo carga con OpenCV-ONNX en CPU | `vision/README.md` §3 y "Negativos" |

**Falta (hardware y laboratorio)**

- **Build QUARC** de los modelos de tierra y del dron MPC: esta laptop no tiene los targets (`quarc_win64`, `quarc_linux_qdrone2`). Solo se hizo Update Diagram y SIL.
- **Abrir los modelos en un R2022a real** (solo se exportaron).
- **OptiTrack con 2 rigid bodies, los Stream Servers reales y los drones**: nada del enlace real está probado (loopback, `Communication_Status`, respuesta de 8 doubles con la etiqueta y(8) = 2, falsos "enlace perdido").
- **MPC real**: el escape a 1.5 m/s, el vuelo apilado y el LAND ALL apilado con drones reales; medir la fuerza de downwash (en la simulación es un supuesto, `F0` = 5.9 N) y el pivot del rigid body (el autoland exige z ≤ 0.05 m).
- **Cámara real**: intrínsecos de la D435i (`camara.intrinsecos`), `rotacion_montaje` y offset del soporte.
- **Inclinación del explorador (riesgo de geolocalización)**: con 5° de inclinación a 1.5 m el punto proyectado se mueve ~0.13 m (10° → ~0.26 m). Eso se come el margen del filtro "lejos del tubo" (0.25 m). La estación ya corrige con el roll y pitch de OptiTrack que manda el modelo de tierra en y(61:63) (`docs/ARQUITECTURA.md` §3.3 y §7) y descarta lo visto con más de 15° de inclinación. Falta: (1) que los modelos de tierra que se compilen manden y(61:63); un modelo viejo manda 0, la estación geolocaliza nivelado y sale un aviso amarillo; (2) la prueba de signos con el rigid body del día (checklist, etapa 4). La convención R = Rz(yaw)·Ry(pitch)·Rx(roll) se sacó de la cadena QUARC del modelo del Equipo2 y de un vuelo suyo, pero nunca se ha probado con la estación. La corrección no quita una inclinación del soporte de la cámara respecto al rigid body ni un error de la latencia del video (`web.camara_latencia_s`).
- **YOLO con fotos reales**: ninguna foto del laboratorio (cámara del dron sobre el tapete) en el entrenamiento; sólo 151 capturas de webcam (caras y cuarto, 19 con fuego), revisadas por dos revisores automáticos (Claude) y no por una persona. La E2E usó la cámara sintética con el detector falso, no YOLO. Hace falta capturar y etiquetar ~300–500 fotos del laboratorio (`vision/README.md` §4).
- **`quarc_run`**: los comandos de Conexiones usan `-r`, que según la documentación local de QUARC descarga y ejecuta (`-D` solo descarga y es una alternativa excluyente). La ayuda corta es `quarc_run -?`, no `-h`.
- **Abrir `QD2_Sim_Dual` en R2022a**: `qd2_e2e_web`/`qd2_correr_sim` cargan los `.slx` de R2025a. En R2022a hay que abrir `versiones/R2022a/QD2_Sim_Dual.slx` con esa carpeta como carpeta actual (`PRUEBA_E2E.md` §7).
- **Vuelo de cada dron por separado**: ya hay **modo solo explorador** (`mision.modo = "solo_explorador"`, `mision.dron_solo = 1 | 2` en `config/estacion.json`; ver `docs/ARQUITECTURA.md` §1 y `simulink_qdrone2/lib/README.md`): un solo QDrone recorre la pista con la misión completa y el otro nunca recibe arm/takeoff. Probado en la librería, en el simulador 3D y en el modelo de tierra PID en SIL; **no** en vuelo real (checklist, etapa 7-bis). El modo MANUAL del Equipo2 (Command Source = 1, solo dron 1) sigue disponible para el primer vuelo de cada dron (etapa 7).
- **Falla a bordo en PID**: el binario del Equipo2 no manda su FSM a tierra ("Onboard Status" es la constante 0 en el modelo PID). Desde el 26-nov, en **dual** tierra lo detecta por la pose: un dron con takeoff = 1 en un estado de vuelo, que ya había despegado y que OptiTrack ve en el piso más de `mision.t_caido_s` (1.0 s) es una falla 9 ("Dron N en el piso sin que la misión lo pidiera (pérdida de enlace, error a bordo o batería): el otro se aparta, regresa y aterriza"), con la misma reacción que la falla a bordo de MPC (`simulink_qdrone2/lib/README.md`). Probado en la librería (lazo cerrado con enlace caído y AUTOLAND por batería), en el modelo de tierra PID en SIL y en el mock; **falta** probarlo en vuelo real y recompilar `_PID_2D` (y `_PID`) en el laboratorio. Mientras el dron siga en el aire sin enlace, y siempre en solo explorador, la misión no se entera: el operador da LAND ALL (tabla de emergencias de [`CHECKLIST_LABORATORIO.md`](CHECKLIST_LABORATORIO.md)); la estación avisa en rojo con `comm_ok` = 0 o Flight State 9. Si en el primer vuelo dual dispara sin razón: `"t_caido_s": 0` en `estacion_dual.json` y recompilar.
- **Acuerdo entre equipos**: prioridad de las alertas 9/10 frente a las del operador (hoy prevalece la del operador).
