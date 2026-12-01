# Vuelos duales del 30-nov-2026: PID y crackhead, con video

Por la tarde del 30-nov se volaron dos misiones duales, las dos con video de la estación. Repiten los dos modos
del estándar del 29-nov (`docs/ESTANDAR_29NOV.md`), pero con otra colocación de piezas. Por eso **no son
repeticiones exactas del estándar**.

| Video | Vuelo | Modo | Duración | Qué se ve |
|---|---|---|---|---|
| [`vuelo_191953_interfaz_PID.mp4`](videos/vuelo_191953_interfaz_PID.mp4) | `vuelo_191953` (19:19) | **PID** (opción 1) | 4 min 33 s | la estación desde ASSIGN_ROLES hasta DONE |
| [`vuelo_193036_interfaz_crackhead.mp4`](videos/vuelo_193036_interfaz_crackhead.mp4) | `vuelo_193036` (19:30) | **crackhead**: tierra MPC, `MPC Mode` en PID Backup | 1 min 49 s | la estación desde TAKEOFF hasta LANDING, con el panel de batería |

Los videos se llamaban `30Nov26_PID.mp4` y `30Nov26_PID2.mp4` en la carpeta `Equipo2`. Se copiaron sin cambios
(mismo md5) y se guardan con Git LFS (ver `docs/informe_vuelo_dual_29nov/videos/README.md`).

![Misión PID del 30-nov](videos/vuelo_191953_cuadro.jpg)

![Misión crackhead del 30-nov](videos/vuelo_193036_cuadro.jpg)

## Resultado

**Las dos terminaron en DONE sin alertas.** La crackhead tuvo 6/6 detectados y visitados. La PID tuvo 5/5: la
sexta pieza, una toma, se vio pero la estación la rechazó.

**El crackhead se voló como en el estándar.**
- `log_30-Nov-2026_19-29-31_RespuestaMPC.mat` da `mpc_status` = 4 (PID Backup) en los dos drones desde FSM 4
  hasta el aterrizaje, y nunca 0: el MPC no mandó.
- Estos vuelos corrieron con el código del commit `926839c`, de antes del candado de `MPC Mode` (`964e2b2`, que
  llegó a la PC después). Por eso la cabecera de la caja negra no trae `variante_control` ni `optitrack_cal`. El
  switch se quedó en PID Backup porque nadie lo movió.

## Comparación con el estándar del 29-nov

| | Estándar PID (`vuelo_162546`) | **PID 30-nov (`vuelo_191953`)** | Estándar crackhead (`vuelo_164516`) | **Crackhead 30-nov (`vuelo_193036`)** |
|---|---|---|---|---|
| Resultado | 6/6, DONE | 5/5, DONE | 6/6, DONE | 6/6, DONE |
| START → DONE | 140.0 s | 148.9 s | 106.9 s | 108.9 s |
| TAKEOFF / MISSION / RETURN_HOME | 9.8 / 108.9 / 12.8 s | 14.6 / 110.2 / 15.6 s | 9.9 / 79.7 / 9.0 s | 9.9 / 75.1 / 15.4 s |
| Visitas (s desde MISSION) | 61, 68, 78, 91, 98, 109 | 68, 79, 92, 98, 110 | 15, 31, 40, 60, 74, 80 | 15, 27, 38, 57, 64, 75 |
| Homes: dron 1 / dron 2 (separación) | (−0.92, 0.02) / (0.59, −0.05) (1.51 m) | (−0.73, −0.08) / (0.65, −0.06) (1.38 m) | (−0.87, 0.00) / (0.57, −0.03) (1.44 m) | (−0.95, −0.01) / (0.58, −0.03) (1.53 m) |
| Error xy media / p95, dron 1 | 0.14 / 0.33 m | 0.13 / 0.35 m | 0.17 / 0.38 m | 0.17 / 0.36 m |
| Error xy media / p95, dron 2 | 0.20 / 0.47 m | 0.18 / 0.46 m | 0.24 / 0.51 m | 0.23 / 0.54 m |
| Error z p95, dron 1 / dron 2 | 0.050 / 0.029 m | 0.058 / 0.026 m | 0.092 / 0.059 m | 0.078 / 0.122 m |
| Cortes de rastreo del dron 1 en el aire (el más largo) | 1 (0.02 s) | **26 (0.10 s)** | 0 | **33 (0.10 s)** |
| Guard horizontal activo en MISSION | 66.2 s | 62.5 s | 0 | 0 |
| Apilados (horizontal < 0.5 m) | — | — | 2.3 s | **8.7 s** (2.6 + 6.1) |
| Δz mínima apilados | — | — | 0.810 m | **0.785 m** |
| Respondedor bajo su consigna (máx.) | — | — | 0.122 m | **0.191 m** |
| Tiempo con h < 0.9 m y Δz < 0.8 m a la vez | 0 | 0 | 1.9 s | **5.6 s** |
| Pitch máximo del explorador (despegue y misión) | 12.8° | 4.9° | 7.1° | **13.4°** (límite 15°) |
| Baterías en reposo | sin dato | sin dato | 16.43 / 16.38 V | 16.50 / 16.40 V |
| Batería mínima del dron 1 en el aire (crudo) | — | — | 14.32 V | 14.65 V |

Los tiempos de RETURN_HOME y de START → DONE incluyen lo que tardó el operador en apretar LAND ALL
(`auto_land` = false).

## Lectura

**Las piezas no estaban como en el estándar.** Posiciones estimadas por la estación:

| Vuelo | Fuegos | Tomas |
|---|---|---|
| Estándar (los dos) | (−0.52, −1.47), (1.22, −1.19), (0.30, 1.38) | (−1.16, −1.56), (−1.10, 1.37), (1.01, 1.47) |
| PID 30-nov | (−0.72, −1.47), (1.02, −1.21), (0.29, 1.37) | (−1.26, 1.40), (0.86, 1.46); **rechazada**: ~(−1.45, −1.57) |
| Crackhead 30-nov | (−0.64, −1.50), (1.12, −1.24), **(−0.20, 1.33)** | (−1.06, −1.58), (−1.13, 1.36), (0.87, 1.44) |

**PID: 5/5 en lugar de 6/6.**
- La toma de abajo a la izquierda se vio 3 veces, a (−1.41 a −1.49, −1.55 a −1.59). La estación la rechazó por
  quedar a 0.25–0.33 m del tubo; el límite es 0.25 m.
- Es lo mismo que pasó el 29-nov en `vuelo_161822` con otra toma: **las tomas deben quedar pegadas al tubo**.
- Además, el TAKEOFF duró 14.6 s en lugar de ~9.9 s. La FSM de los drones pasó a 1 a los 5.5 s de START; en el
  estándar cambió al mismo tiempo que START. El resto del vuelo fue normal. Con estos datos no se sabe qué retrasó la respuesta.

**Crackhead: misión un poco más corta que el estándar (MISSION 75.1 s contra 79.7 s), pero con más apilado.**
- Hubo dos pasadas con horizontal < 0.5 m:
  - **9.0–11.6 s** desde MISSION (waypoints 4–5): igual que en el estándar. Duró 2.6 s, con Δz mínima 0.798 m y
    el respondedor 0.138 m bajo su consigna.
  - **52.8–59.0 s** desde MISSION (waypoints 26–30): **nueva**. El respondedor estaba marcando el fuego de
    (−0.20, 1.33) (3 s quieto, `t_mark`), en (−0.27, 1.16), junto al tramo y+ de la ruta del explorador. El
    explorador pasó por encima justo entonces. La horizontal llegó a 0.02 m, la Δz a 0.785 m, y **el
    respondedor se hundió 0.191 m**.
- Es una coincidencia de tiempos: en el estándar no hubo segunda pasada, aunque también había un fuego cerca de
  ese tramo, en (0.30, 1.38).
- **Incumple los márgenes de la Etapa 9c** (Δz ≥ 0.8 m y que el de abajo no baje más de 0.10 m), igual que el
  estándar (0.122 m), pero más: 0.191 m. Es el mismo hundimiento que con el MPC a bordo el 29-nov (`vuelo_060324`,
  0.185 m). Con el PID a bordo no hay compensación del downwash.
- **Conclusión práctica:** en crackhead, cualquier pieza junto a la ruta del explorador puede volver a apilarlos,
  según cuándo llegue el respondedor. Para repetir el estándar, usar su colocación de piezas
  (`docs/ESTANDAR_29NOV.md`).

**Cortes de rastreo del dron 1 (26 y 33, contra 1 y 0 en el estándar).**
- Todos duraron 0.10 s o menos, debajo de los 0.2 s que hacen aterrizar (`t_perdida_aterrizar_s`). No hubo
  alertas.
- **Posible causa, no confirmada:** el Equipo1 recalibró OptiTrack el 30-nov a las 18:30
  (`OptiTrack\Equipo1\Calibration_30nov.cal`). Los dos vuelos usaron la calibración del Team3 del 29-nov
  (`archivo_cal` en la cabecera de la caja negra). Si las cámaras se movieron, esa calibración ya no corresponde
  del todo. El 29-nov pasó lo mismo, pero mucho peor: 1 % de rastreo.
- **Antes del próximo vuelo:** revisar en el piso que los dos drones se rastreen al 100 %. Si no, usar la
  calibración más reciente, como dice `docs/ESTANDAR_29NOV.md`.

## Datos

| Qué | Dónde |
|---|---|
| Cajas negras | `web/datos/vuelos/2026-11-30/vuelo_191953_simulink.*` y `vuelo_193036_simulink.*` |
| Respuesta de los drones (crackhead) | `web/datos/vuelos/2026-11-30/mision_crackhead_1930/log_30-Nov-2026_19-29-31_RespuestaMPC.mat` (filas 5 y 13 = `mpc_status`) |
| Métricas y figuras | `pid_1919/` y `crackhead_1930/` (`web/herramientas/informe_vuelo.py`) |
| Videos y cuadros | `videos/` (Git LFS) |
