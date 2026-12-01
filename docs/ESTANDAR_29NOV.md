# Estándar de vuelo dual del 29-nov-2026

El 29-nov por la tarde se volaron dos misiones duales que el profesor revisó y tomó como **estándar (100)**. Este
documento dice exactamente qué se voló y cómo repetirlo. Si algo de aquí cambia, el vuelo ya no es el estándar.

| | **Estándar PID** | **Estándar CRACKHEAD** |
|---|---|---|
| Vuelo | `vuelo_162546` (16:25) | `vuelo_164516` (16:45) |
| Video | `informe_vuelo_dual_29nov/videos/vuelo_162546_interfaz_PID.mp4` | `informe_vuelo_dual_29nov/videos/vuelo_164516_interfaz_version_MPC.mp4` (original `29Nov26_CrackheadMode.mp4`) |
| Tierra | `QD2_MissionCtrl_Dual_PID_2D` | `QD2_MissionCtrl_Dual_MPC` |
| Binario de los dos drones (md5) | `QD2_DroneStack_PID_2021a` (`00d4d46e7a2e07158690fe98a9b756af`) | `QD2_DroneStack_MPC` (`3ca89ed2df17b909485f2dfa5833c111`) |
| Controlador a bordo | PID del Equipo2 | **El mismo PID del Equipo2**: `MPC Mode` en PID Backup todo el vuelo (`mpc_status` = 4) |
| `INICIAR_DUAL.bat` | opción **1** | opción **2** |
| Resultado | DONE sin alertas, 6/6 detectados y visitados | DONE sin alertas, 6/6 detectados y visitados |
| START → DONE | 140.0 s | 106.9 s (−24 %) |
| MISSION / RETURN_HOME | 108.9 / 12.8 s | 79.7 / 9.0 s |
| Visitas (s desde MISSION) | 61, 68, 78, 91, 98, 109 | 15, 31, 40, 60, 74, 80 |

## Qué es el modo crackhead

Es la **lógica de misión de la versión MPC en tierra con el PID del Equipo2 a bordo**.

- **A bordo:** el binario `QD2_DroneStack_MPC` trae el mismo PID del Equipo2. Se comparó bloque por bloque con
  `equipo2_original/QD2_DroneStack_PID_2021a.slx`, y tiene las mismas ganancias, la misma FSM y el mismo
  estabilizador. Con `MPC Mode` en PID Backup, el MPC solo calcula en sombra y no manda. Por eso la versión del F0
  del downwash (5.9 o 15.7 N) no cambia el vuelo en este modo.
- **En tierra** (`qd2_mission_step`, versión > 1.5) cambian tres cosas:
  - se permite apilar, con Δz ≥ `dz_min`, en lugar del guard horizontal (en el PID el guard estuvo activo 66 s, el
    61 % de MISSION; en el crackhead, nunca);
  - la consigna del explorador sube de 1.50 a z_R + `dz_min` = 1.55 m;
  - START se acepta con los homes a ≥ 0.8 m (en PID, a ≥ 1.05 m).
- **El resultado:** el respondedor sale a la primera pieza casi de inmediato (15 s contra 61 s), y la misión dura
  un 24 % menos.
- **Ya se había volado así:** `vuelo_052649` (05:26) es el mismo modo con otra colocación de piezas. Dio MISSION
  78.4 s, 2.36 s apilados, Δz mínima 0.815 m y el respondedor 0.129 m bajo su consigna, contra 79.7 s, 2.32 s,
  0.810 m y 0.122 m del estándar.

**No es el MPC a bordo.** Si a mitad de vuelo se pasa `MPC Mode` a MPC (opción 3 de `INICIAR_DUAL.bat`,
`vuelo_060324`), el resultado cambia:

- el explorador va un 12 % más lento;
- se apilan 12.7 s;
- la Δz baja a 0.70 m;
- el respondedor se hunde 0.185 m.

## Configuración que voló

La config que guardó la caja negra de los dos vuelos (`config_datos`) es **igual campo por campo** a
`config/estacion_dual.json` del commit `982ee7c`. Solo cambia `version_control`: PID o MPC, que el lanzador ajusta
solo al elegir. El tag **`estandar-29nov`** apunta a ese commit.

| Parámetro | Valor |
|---|---|
| Alturas (config) | explorador 1.5 m, respondedor 0.75 m. En crackhead la tierra sube al explorador a 1.55 m |
| Separación | `d_min_h` 0.9 m, `dz_min` 0.8 m |
| Misión | `t_mark` 3 s, `tol_xy` / `tol_z` 0.12 m, `espaciado_waypoints` 0.25 m, `auto_land` false (LAND ALL a mano) |
| Envolvente | x [−1.35, 1.2], y [−1.4, 1.2]; arena ±1.5 m |
| Pérdida de rastreo | aterriza si pasa de 0.2 s (`t_perdida_aterrizar_s`) |
| Pista | 7 vértices y 2 tubos (`pista.tubos`), el tramo 4 sin tubo; ruta del explorador de 36 waypoints |
| Detección | confianza ≥ 0.9, `radio_cluster` 0.25 m, ≥ 3 observaciones, toma a ≤ 0.25 m del tubo, inclinación ≤ 15° |
| Drones | dron 1 = explorador y cámara (`.16`, rigid body 1, `bias_z` −0.111); dron 2 = respondedor (`.13`, rigid body 2, `bias_z` −0.114) |
| Rigid bodies | `Dual_29nov_v3.motive` (copia en `config/motive/`) |
| Soporte de la cámara | placa en T amarilla de PLA (4.1 mm, piso de 2.2), lentes hacia abajo. El equipo 1 la rompió el 30-nov. Su reemplazo es la T v2 de PETG (`impresion3d/cad/soporte_camara_T.py`, variante reforzada): la cámara queda 1.8 mm más abajo y la config no cambia. Ajustó perfecto con los valores por defecto (30-nov). Después de montarla, repetir la geolocalización de la etapa 5 del checklist |

## Rastreo: la calibración del Team3

Los dos vuelos usaron la calibración que hizo el Team3 el 29-nov a las 13:43:

`C:\Users\user\Documents\OptiTrack\Session 2026-11-29_Team3\Calibration Exceptional (MeanErr 0.505 mm) 2026-11-29 1.cal`

- **Vive fuera del repo** y es lo más frágil del estándar. Con la calibración del 20-nov, el dron 1 se rastreaba el
  1 % del tiempo (15:33, ver `HALLAZGOS_PC_LAB_23NOV.md`). Si otro equipo recalibra, las cámaras ya no corresponden
  al archivo, aunque el archivo siga en su lugar.
- **El lanzador imprime su md5 y su fecha**, y la caja negra los guarda desde ahora en `optitrack_cal`.
- **Pendiente en la PC del lab:**
  - copiar el `.cal` al repo con su md5 (`config\optitrack\`);
  - anotar el md5 aquí: `________________________________`.

  ```powershell
  New-Item -ItemType Directory -Force C:\QD2\config\optitrack
  Copy-Item -LiteralPath 'C:\Users\user\Documents\OptiTrack\Session 2026-11-29_Team3\Calibration Exceptional (MeanErr 0.505 mm) 2026-11-29 1.cal' C:\QD2\config\optitrack\
  Get-FileHash -Algorithm MD5 -LiteralPath 'C:\QD2\config\optitrack\Calibration Exceptional (MeanErr 0.505 mm) 2026-11-29 1.cal'
  ```

- **Antes de volar el estándar:**
  - el md5 impreso debe coincidir con el anotado;
  - los dos drones deben rastrearse al 100 % en el piso;
  - sus posiciones deben coincidir con los homes marcados.

## Condiciones físicas

| | Estándar PID | Estándar crackhead |
|---|---|---|
| Homes al despegar (x, y) | dron 1 (−0.92, 0.02), dron 2 (0.59, −0.05) | dron 1 (−0.87, 0.00), dron 2 (0.57, −0.03) |
| Separación entre homes | 1.51 m | 1.44 m |
| Baterías en reposo | sin dato (la versión PID no reporta batería) | 16.42 / 16.37 V |

**Piezas** (la misma colocación en los dos vuelos, a ≤ 0.06 m):

| Pieza | Posición estimada (x, y) m |
|---|---|
| toma | (−1.16, −1.56) |
| fuego | (−0.52, −1.47) |
| fuego | (1.22, −1.19) |
| toma | (−1.10, 1.37) |
| fuego | (0.30, 1.38) |
| toma | (1.01, 1.47) |

- **La toma de (−1.10, 1.37) está en el borde del campo de visión:** en los dos estándares solo se vio en la parte
  baja de la imagen. En `vuelo_161822` no se vio nunca, y la misión quedó en 4/6. Conviene ponerla unos centímetros
  hacia el centro.
- **La toma de (1.01, 1.47) debe quedar pegada al tubo.** En `vuelo_161822` quedó en (1.36, 1.36), a 0.35 m del
  tubo, y la estación rechazó sus 61 observaciones.

## Cómo repetirlo

1. Bajar el código: `git pull` en `Quique` y **volar desde la rama**, no desde el tag.
   - El tag `estandar-29nov` sirve para comparar el código y la config con los que volaron
     (`git diff estandar-29nov -- config simulink_qdrone2`).
   - Lo posterior solo agrega el candado del switch, la opción CRACKHEAD y el registro de la variante; la tierra, la
     librería y la config vuelan igual.
   - En el tag, la opción 2 del lanzador se llama "MPC" y su banner pide pasar a MPC en HOVER_READY. Eso lleva al MPC
     a bordo, no al crackhead.
2. Revisar la calibración (sección anterior), los binarios y las piezas.
3. Correr `laboratorio\INICIAR_DUAL.bat`: **1** para el estándar PID y **2** para el crackhead. Revisar que el
   lanzador diga:
   - `Binario del dron: … = el del estandar 29-nov`;
   - el md5 de la calibración.
4. En crackhead, la consola de MATLAB debe decir `CRACKHEAD: MPC Mode = PID Backup todo el vuelo (doble clic
   bloqueado)`. En Simulink, `MPC Mode` debe decir PID Backup. **No lo toques.**
5. Homes a ≥ 1.4 m como en el estándar, START, y LAND ALL cuando la misión termine. Con `auto_land` = false, los
   tiempos de RETURN_HOME y de START → DONE incluyen lo que tarda el operador en apretar LAND ALL.
6. Después del vuelo:
   - en la cabecera de la caja negra, `variante_control` debe ser `pid` o `crackhead`;
   - en crackhead, `saved_data/QD2_MissionCtrl_Dual_MPC/log_<fecha>_RespuestaMPC.mat` debe dar `mpc_status` = 4
     (filas 5 y 13) en todo el vuelo;
   - métricas: `python web/herramientas/informe_vuelo.py web/datos/vuelos/<fecha>/<vuelo> --salida <carpeta>`.

## Candado del crackhead (desde el 29-nov)

- **Qué fallaba antes:** el `.slx` de tierra MPC trae en `MPC Mode` un `InitFcn` que lo regresa a MPC en cada
  arranque. El lanzador lo pasaba a PID Backup después de arrancar y, si fallaba, solo avisaba. Reiniciar la tierra
  desde Simulink hacía despegar con el MPC. Despegar con el MPC volteó al dron 1 el 29-nov en `vuelo_031346`.
  En `vuelo_051253` también se volteó, pero no hay registro de qué controlador volaba.
- **Lo que hace ahora `iniciar_tierra_lab`**, en memoria y sin guardar el `.slx`:
  - quita ese `InitFcn` y pone PID Backup **antes del build**; si no encuentra exactamente un bloque `MPC Mode`, no
    compila;
  - en crackhead, además, bloquea el doble clic del switch (`OpenFcn`);
  - después de arrancar comprueba que siga en PID Backup; si no lo logra, detiene la tierra. Esa revisión ve el
    valor del lado de la PC, no lo que corre en el target. Lo que de verdad asegura el arranque en PID Backup es
    fijarlo antes del build.
- **Probado** en MATLAB R2025a sobre una copia del switch. Falta probarlo en R2022a con el modelo real en el lab.

## Márgenes conocidos (también en el estándar)

| Qué | Estándar | Límite |
|---|---|---|
| Hundimiento del respondedor al apilarse (crackhead) | 0.122 m | 0.10 m (Etapa 9c) |
| Δz mínima apilados (crackhead) | 0.810 m | `dz_min` 0.8 m; las consignas están exactamente en 0.80 m |
| Tiempo con h < 0.9 m y Δz < 0.8 m a la vez (crackhead) | 1.9 s (mínimo h 0.64 m, Δz 0.784 m) | — |
| Deslizamiento del respondedor al despegar, hacia el explorador | 0.46 / 0.49 m | — |
| Pitch del explorador al despegar | 12.8° (PID) / 7.1° (crackhead), máximo absoluto | 15° (`inclinacion_max`) |
| y máxima del respondedor esperando en el borde (PID) | 1.42 m | envolvente 1.2 m, arena 1.5 m |
| Batería mínima del dron 1 en el aire (crackhead) | 14.32 V crudo / 14.53 V filtrado | AUTOLAND en 14.0 V |

- **Apilado y downwash:** con el PID a bordo no hay compensación del downwash, así que el apilado del crackhead
  depende solo de las consignas. No acercar los homes a menos de 1.4 m aunque la tierra MPC acepte 0.8 m.
- **Batería:** volar con los packs a ~16.4 V en reposo, como en el estándar.

Datos: `docs/INFORME_VUELO_DUAL_29NOV.md` §7.7 y `docs/informe_vuelo_dual_29nov/{pid_1625,mpc_1645}/metricas.json`.

## Vuelos posteriores en los mismos modos

| Fecha | Vuelo | Modo | Resultado | START → DONE | Diferencias con el estándar |
|---|---|---|---|---|---|
| 30-nov | `vuelo_191953` (video) | PID | DONE, 5/5 | 148.9 s | Otras piezas; una toma quedó a 0.25–0.33 m del tubo y se rechazó. TAKEOFF 5 s más largo |
| 30-nov | `vuelo_193036` (video) | crackhead (`mpc_status` = 4 todo el vuelo) | DONE, 6/6 | 108.9 s | Otras piezas; segunda pasada apilados (6.1 s) con el respondedor 0.191 m bajo su consigna |

- En los dos: 26 y 33 cortes cortos de rastreo del dron 1 (≤ 0.1 s).
- El Equipo1 había recalibrado OptiTrack a las 18:30, y estos vuelos usaron la calibración del Team3.

Análisis y videos en `docs/informe_vuelos_30nov/`.
