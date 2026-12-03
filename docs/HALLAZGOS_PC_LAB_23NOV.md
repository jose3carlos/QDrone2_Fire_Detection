# Hallazgos del primer build QUARC en la PC del laboratorio (23-nov-2026)

PC: DESKTOP-CNN8EQJ (192.168.2.11), MATLAB R2022a Update 5, QUARC 4.3 (build 4318, 2023) con targets `win64` y `linux_qdrone2`, Visual C++ 2022. Repo en `C:\Users\user\Documents\Minor2026\Equipo2\QD2` (ruta más larga del repo: 153 caracteres; build sin problemas de longitud).

Resultado: el modelo de tierra `versiones/R2022a/QD2_MissionCtrl_Dual_PID.slx` **compila (17–23 s), se descarga y corre** en modo solo explorador; escuchan 18001, 18002 y 18700; la estación web (`--fuente simulink`, puente en 127.0.0.1) se conecta a 50 Hz y muestra "SOLO EXPLORADOR · dron 1", dron 2 "NO USADO". Falta: rastreo del dron en la arena, `quarc_run`, cámara, prueba en seco y vuelo.

## Problemas encontrados y solución

| # | Síntoma | Causa | Solución aplicada |
|---|---|---|---|
| 1 | Al abrir el modelo: `Error: This statement is incomplete.`; Build desde la interfaz falla igual; **no aparece la pestaña HARDWARE** (sí aparece en los modelos del Equipo2) | El `.slx` guardado traía `ExtModeMexArgs` **sin comillas**. QUARC lo lee **al abrir** el modelo y al empezar el build, **antes** del `InitFcn`; el `PostLoadFcn` llama a `qd2_cargar_config()` sin modelo y no lo corrige. La pestaña HARDWARE (Run on Custom Hardware, enganchada a `quanser.connectivity.ConnectivityConfig`) no se arma por ese error. La §0 de `GUIA_BUILD_QUARC_LAB.md` suponía que el `InitFcn` bastaba: **no basta** | `qd2_cargar_config(mdl)` + `save_system(mdl)` una vez en R2022a. El `.slx` de `versiones/R2022a` ya va guardado con `'-w -d %d -uri %u -URI_Host tcpip://localhost:18001 -URI_Host2 tcpip://localhost:18002'` (config activa `Configuration1`; la inactiva `Configuration` conserva la del Equipo2). Mismo número de bloques (582) y mismos callbacks; el resto del diff es formato de R2022a (el archivo venía exportado desde R2025a). ~~Pendiente para la laptop~~ **Resuelto en la laptop (23-nov-2026):** los otros 11 `.slx` de tierra (`pid/`, `mpc/`, `versiones/R2022a/…_MPC.slx` y `versiones/{R2022b,R2023a,R2023b,R2025a}/…_{PID,MPC}.slx`) ya van guardados con el valor entre comillas (solo se editó ese valor en `simulink/configSet1.xml`; mismos bloques y callbacks; los dos de R2022a PID de esta PC quedaron sin tocar). `construir_modelos` comprueba el valor guardado en cada `.slx` de tierra (`qd2_ext_mode_args_slx`) y `test_ext_mode_args_slx` lo vigila. El `PostLoadFcn` no se cambió (ver `GUIA_BUILD_QUARC_LAB.md` §0) |
| 2 | Tras `qc_start_model`, el proceso del modelo existe pero `T=0.000`, 0 % CPU y no abre puertos | El argumento `-w` hace que el código de tiempo real **espere a que Simulink se conecte** (`configuration_parameters.html`, "Model arguments") | Usar Monitor & Tune (build → deploy → connect → start), o `qc_connect_model` antes de Start |
| 3 | Connect: `Could not execute target data map file 'QD2_MissionCtrl_Dual_PID_quarc_win64\..._targ_data_map'` | El build se hizo con la carpeta actual de MATLAB en otro lado; external mode busca la carpeta de build en la carpeta actual | Siempre `cd …\simulink_qdrone2\versiones\R2022a` antes de compilar y conectar |
| 4 | Modelo atorado en `T=0` aunque conectado | Otro modelo QUARC (`Optitrack_Visualization.exe`, de otro equipo) llevaba horas corriendo con las cámaras OptiTrack | Revisar `Get-CimInstance Win32_Process` (hijos de `quarc_target_manager`) antes de arrancar; detenerlo. Los procesos de QUARC solo se pueden terminar como **administrador** |
| 5 | `Unable to ascertain type of target tcpip://localhost:17000` | Tras terminar los modelos a la fuerza, el servicio "QUARC Target Manager" siguió "Running" pero dejó de escuchar en 17000 | `Restart-Service -Name "QUARC Target Manager" -Force` (administrador) |
| 6 | `Error occurred while executing External Mode MEX-file 'quarc_comm': The rigid body ID is invalid or not found in the rigid body definition file.` | El `.motive` del Equipo2 (`Nov 20_Team2\RigidBody.motive`) define un solo rigid body (ID 1, sin `UserData`); el modelo pide `[1 2]` (ya advertido en la checklist y en `pid/README.md`) | `config/motive/RigidBody_dron1_aux2.motive`: el rigid body 1 idéntico + uno auxiliar con `UserData` = 2 y geometría imposible en la arena (triángulo 0.60/0.75/0.90 m) para que nunca se confunda con un dron. En la PC está en `Documents\OptiTrack\Nov 20_Team2\` y `optitrack.archivo_motive` apunta ahí. **Para el modo dual hace falta un `.motive` con el rigid body REAL del dron 2** |

## Pruebas de la librería en R2022a (esta PC)

`correr_pruebas` sin el arranque de QUARC: **41 de 42**. La que falla, `test_solo_codegen`, carga `pid/QD2_MissionCtrl_Dual_PID.slx`, que está guardado en R2025a (`Simulink:Commands:LoadingNewerModel`): es la versión del archivo, no el código. El modelo equivalente de `versiones/R2022a` sí compiló y corrió con QUARC en modo solo explorador.

**Actualización (26-nov-2026):** hoy son 69 pruebas, y cuatro cargan ese `.slx` (`test_solo_codegen`, `test_trk_codegen_dual`, `test_envolvente_codegen` y `test_caido_codegen_dual`). Ahora las cuatro empiezan con `omitir_si_slx_mas_nuevo`, así que en R2022a salen "Incomplete" (omitidas), no FAIL. En esta PC lo esperado es **64 pasan y 4 Incomplete**. Un FAIL en cualquier otra prueba sí es una regresión (ver `simulink_qdrone2/tests/README.md`).

## Orden que funcionó

1. Motive cerrado y ningún otro modelo QUARC corriendo.
2. MATLAB: `cd …\simulink_qdrone2\versiones\R2022a`, `open_system('QD2_MissionCtrl_Dual_PID.slx')` (sin errores, con pestaña HARDWARE).
3. HARDWARE → Monitor & Tune (switches abajo, Command Source = 0). En el log: `qd2_cargar_config: MODO SOLO EXPLORADOR -> dron 1 …`.
4. `web\iniciar_web.bat --fuente simulink` en la misma PC.

## Modo dual (2 drones) en esta PC, sin tocar el de solo explorador

Archivos aparte (el modo solo explorador sigue en `config/estacion.json` y `QD2_MissionCtrl_Dual_PID.slx`):

| Archivo | Qué es |
|---|---|
| `config/estacion_dual.json` | Igual que `estacion.json` pero `"modo": "dual"` (sin `dron_solo`) |
| `versiones/R2022a/QD2_MissionCtrl_Dual_PID_2D.slx` | Copia del modelo de tierra PID (mismos 451 bloques) cuyo `PostLoadFcn` e `InitFcn` llaman a `qd2_cargar_config(..., <repo>/config/estacion_dual.json)`. Guardada en R2022a con `ExtModeMexArgs` entre comillas (pestaña HARDWARE) |

Comprobado sin hardware (MATLAB R2022a): al abrir dice `qd2_cargar_config: modo dual (2 drones)`, Update Diagram OK, `modo_mision = 0`, `rb_ids = [1 2]`, `qc_get_model_arguments` sin error (`-uri shmem://QD2_MissionCtrl_Dual_PID_2D:1 -URI_Host …:18001 -URI_Host2 …:18002`). **No se ha compilado ni volado en dual.**

Uso:
1. Motive cerrado, ningún otro modelo QUARC corriendo, solo un modelo de tierra a la vez (los dos usan 18001, 18002 y 18700).
2. `cd …\simulink_qdrone2\versiones\R2022a`, `open_system('QD2_MissionCtrl_Dual_PID_2D.slx')`, HARDWARE → Monitor & Tune.
3. Estación: `web\iniciar_web.bat --fuente simulink --config <repo>\config\estacion_dual.json` (la UI debe mostrar modo dual).
4. Drones: `quarc_run` del dron 1 (`:18001`) y del dron 2 (`:18002`) desde la pestaña Conexiones.

Falta (necesita la arena): un `.motive` con el rigid body **real** del dron 2 (ID 2, geometría de marcadores distinta a la del dron 1) y apuntar `optitrack.archivo_motive` de `estacion_dual.json` a ese archivo. Con el auxiliar actual el dron 2 nunca se rastrea y la misión se queda en WAIT_TRACKING (no despega). También falta `red.ip_dron2`.

## 24-nov: pérdida de rastreo en vuelo → aterrizar (librería de misión)

Vuelos 2, 3 y 4 (explorador solo, PID): OptiTrack perdió el dron en la franja x ~1.3, y >= 1.0 a 1.5 m; la misión pasó a PAUSED (alerta 2), pero sin pose el dron derivó ~0.5 m hacia +y y cayó fuera de la arena. Ahora, si un dron en el aire sigue sin rastreo más de `mision.t_perdida_aterrizar_s` (0.2 s, en `config/estacion*.json`: el mismo umbral con el que la FSM a bordo del Equipo2 ya pasa a 7, así que no hay PAUSED intermedio), la misión le baja takeoff (aterriza en su sitio) y nunca se lo vuelve a dar; en dual el otro se aparta, regresa a su home y aterriza. Con 0.3 s (primera versión de este cambio) una pérdida de 0.2-0.3 s, o intermitente, dejaba la misión en PAUSED (RESUME posible) con un dron que ya caía; por eso quedó en 0.2 s. Solo cambian las `.m` de `simulink_qdrone2/lib` (y `P`): para que el modelo de tierra lo use hay que **recompilar** (Build) `versiones/R2022a/QD2_MissionCtrl_Dual_PID.slx` en la PC del laboratorio; los `.slx` no cambian. El dron perdido sigue entrando a la emergencia a bordo (estado 7, rampa) a los 0.2 s: hay que relanzar su modelo.

## 25-nov: envolvente del respondedor (`mision.limites_y`)

Por la misma franja sin rastreo (x ~1.3, y ≥ 1.0) y porque hacia y− OptiTrack rastrea más lejos, `config/estacion.json` y `config/estacion_dual.json` traen `"limites_y": [-1.4, 1.2]`: ninguna consigna xy de los dos drones pasa de y = 1.2 ni baja de y = −1.4 (es el límite efectivo; el margen de 0.15 m de `limites_xy` no se le aplica). Una toma fuera (las orillas en y ≈ +1.40 y −1.48) la marca R desde el punto más cercano dentro; la pestaña Anomalías lo indica con "se marca desde (x, y)" y el mapa 2D y la vista 3D dibujan la envolvente en punteado violeta. Detalles en `simulink_qdrone2/lib/README.md` ("Envolvente por eje").

Solo cambian las `.m` de `simulink_qdrone2/lib` (nueva `qd2_limites_xy.m`) y `P`: para que el modelo de tierra la use hay que **RECOMPILAR** (Build) en la PC del laboratorio, con el `estacion*.json` ya copiado:
- `versiones/R2022a/QD2_MissionCtrl_Dual_PID.slx` (solo explorador, lee `config/estacion.json`);
- `versiones/R2022a/QD2_MissionCtrl_Dual_PID_2D.slx` (dual, lee `config/estacion_dual.json`).

Sin recompilar, el modelo sigue recortando a ±1.35 en y (R podría ir a y = 1.35, dentro de la franja sin rastreo). Al abrir/compilar, `qd2_cargar_config` debe imprimir `envolvente de consignas x [-1.35 1.35], y [-1.40 1.20] m`; si no sale, la librería es vieja (copiar la carpeta `lib` de nuevo), y si sale un warning, `limites_y` es inválido. Los `.slx` no cambian. Sin las claves todo es bit a bit como antes (probado).

## 26-nov: envolvente en x solo en dual (`mision.limites_x`)

Decisión del usuario: `config/estacion_dual.json` (solo ella) trae además `"limites_x": [-1.35, 1.2]`, para que en dual ninguna consigna de los dos drones (evasión del guard, retícula del regreso, `punto_separacion`, aterrizaje, objetivo de R) vaya a la esquina x 1.2-1.35, y > 0.95 donde OptiTrack pierde el dron. `estacion.json` no cambia (el solo explorador ya vuela bien: su envolvente sigue en x ±1.35). Al compilar `QD2_MissionCtrl_Dual_PID_2D.slx`, `qd2_cargar_config` debe imprimir `envolvente de consignas x [-1.35 1.20], y [-1.40 1.20] m`; el de solo explorador, `x [-1.35 1.35], y [-1.40 1.20] m`. Hay que **RECOMPILAR** el `_PID_2D` con el `estacion_dual.json` nuevo. Al copiar `estacion.json` encima de `estacion_dual.json` (checklist, Etapa 8-0) hay que volver a poner `limites_x`; `web/preflight_lab.py` no da AVISO por esa clave (es propia del dual). Pruebas y números en `simulink_qdrone2/lib/README.md` ("Envolvente por eje").

## 28/29-nov: primer vuelo dual en esta PC (PID, `_PID_2D`)

Resultado: el vuelo `web/datos/vuelos/2026-11-29/vuelo_011052` despegó los dos drones, llegó a HOVER_READY y MISSION y aterrizó con LAND ALL (DONE, sin alertas). Antes hubo dos vuelos que abortaron (`vuelo_003743`, `vuelo_010550`): el dron 2 se fue al despegar y cayó (alerta 9).

| Problema | Causa | Qué se hizo |
|---|---|---|
| Build desde una terminal de Claude: `'<modelo>.bat' is not recognized` | El entorno de esa terminal trae `NoDefaultCurrentDirectoryInExePath=1` (cmd no busca en la carpeta actual). No está en el usuario ni en la máquina: los builds desde MATLAB o `INICIAR_DUAL.bat` abiertos a mano no lo tienen | Lanzar MATLAB sin esa variable. Confirmado también que `iniciar_tierra_lab.m` (`qc_build_model` + `qc_start_model`) funciona en esta PC |
| Rastreo: el dron 1 o el dron 2 parpadeaban (0-95 %) según el `.motive` y la calibración | Los dos drones compartían 3 marcadores en la misma posición (un triángulo idéntico, 0.7 mm de diferencia): con `MinimumMarkerCount` 3 (por omisión) el solver confundía un dron con el otro. Además, en Motive había 2 rigid bodies con Streaming ID 1 (respaldo en `OptiTrack\Nov 20_Team2\Respaldo_assets_Motive_29nov_antes.motive`) | Se movieron 2 marcadores del dron 2 (el triángulo más parecido ahora difiere 12.8 mm) y se creó en Motive su rigid body nuevo (`Dron2`, ID 2). `config/motive/Dual_29nov_dron2nuevo.motive` = dron 1 del 20-nov (4 marcadores, el que voló el 24-nov) + `Dron2`. Con la calibración del 20-nov (`archivo_cal` vacío) los dos al 100 % en el piso y en mano |
| Calibración del 26-nov | Con ella el dron 1 no se rastreaba (0-40 %) | El dual vuelve a la del 20-nov (`archivo_cal` vacío, igual que el solo explorador) |
| z del dron 2 en el piso = 0.044 | El pivote del `Dron2` nuevo quedó 4.4 cm más alto | `optitrack.bias_z_dron2` = −0.114 en `estacion_dual.json` (el solo explorador usa el rigid body auxiliar como dron 2; el preflight no compara esa clave) |
| El dron 2 se iba al despegar en dual (2.4 m, cayó) | En los primeros 5-10 cm **los dos** drones se deslizan hacia −x (su parte trasera) y giran unos grados. El dron 1 sube rápido a 1.5 m y su control lo regresa; el dron 2 apuntaba a 0.5 m, subía lento, se quedaba en efecto suelo y no se recuperaba. Se descartó el canal 2 de la tierra (paquete `[4,1,6,4,1]`, Measurement Conditioning y Stream Server idénticos al dron 1) y el dron 2 mismo (voló bien solo por el canal 1, Etapa 7). El video de la cámara no es la causa (falló igual sin streamer) | `mision.z_respondedor` = 0.75 m en `estacion_dual.json` (en PID solo se exige [0.3, 2.0] m; la separación es horizontal, `d_min_h`). Con 1.0 m (`vuelo_011052`) el dron 2 se deslizó 48 cm, se detuvo a 0.84 m y regresó a su consigna; con 0.75 m (`vuelo_012903`, el valor que se dejó) se deslizó 38 cm, se detuvo a ~0.67 m y quedó a 8 cm de su consigna. A 0.5 m no se recuperó: el límite está entre 0.5 y 0.75 m |

Pendiente: el deslizamiento hacia −x al despegar (hasta 48 cm en `vuelo_011052`, 38 cm en `vuelo_012903`) sigue sin explicar (¿arranque de motores del binario del Equipo2? ¿superficie no nivelada o que resbala?): con piezas cerca de los homes es demasiado. Falta volar dual con el streamer de la cámara. El enlace del dron 2 (192.168.2.13) tiene 2-120 ms de ping (el dron 1, 1 ms en reposo). En modo MANUAL con Command Enable = 0 la consigna es la "Default Position" (0, 0, 1), no el punto de armado: el dron se va hacia (0, 0) al despegar.

### 29-nov (madrugada): rigid body nuevo del dron 1 y misión dual completa

- `vuelo_021448` (primer vuelo con el streamer de la cámara): recorrido completo, 4 detecciones y 3 visitas; terminó en ABORT porque el dron 1 perdió el rastreo 0.3 s en (−0.62, 0.11) (13 cortes en el vuelo; el dron 2, 0). Al bajar sin rastreo el dron 1 derivó ~1 m y giró 37° (la emergencia a bordo baja sin control de posición).
- Causa probable: el dron 1 usaba la definición de 4 marcadores del 20-nov y tiene 5. Se creó en Motive `Dron1` (ID 1, sus 5 marcadores, mirando a +x) con la calibración del 20-nov: `config/motive/Dual_29nov_v3.motive` = `Dron1` + `Dron2` (el triángulo más parecido entre los dos difiere 15.3 mm). El pivote de los rigid bodies creados en Motive queda en el centro de los marcadores, ~4.1 cm más alto: `optitrack.bias_z_dron1` = −0.111 en `estacion_dual.json` (en el piso: z = 0.004, yaw 0.0°). El solo explorador sigue con su `.motive` y su `bias_z`; el preflight ya no compara `bias_z_dron1/2` entre modos.
- `vuelo_022820`: **misión dual completa sin alertas**: TAKEOFF → HOVER_READY → MISSION → RETURN_HOME → LAND ALL → DONE, 6 detecciones (3 fuegos, 3 tomas, confianza 0.92-0.93) y 6 visitas, los dos aterrizaron en su home. Dron 1: 1 corte de 0.02 s en 155 s. Dron 2: 15 cortes de 0.02-0.06 s, todos al marcar en el borde de arriba (y ≈ 1.3, más allá de la envolvente por sobretiro). Separación mínima 1.08 m.
- Localización confirmada: las 6 piezas estaban colocadas en las orillas de la arena, donde se detectaron (y ≈ ±1.5, x 1.21). Informe completo del vuelo: [`INFORME_VUELO_DUAL_29NOV.md`](INFORME_VUELO_DUAL_29NOV.md).
- Pendientes: El guard empuja al respondedor hacia la esquina x ≈ 1.2, y ≈ 1.2 cuando el explorador pasa por el centro (llegó a (1.17, 1.20) sin perder el rastreo). `web/app/geo.py` `pivote_de_config` promedia los `bias_z` de los dos drones (−0.111 y −0.114 ya casi iguales; debería usar el de `camara.dron`).

## 29-nov: primer vuelo MPC (`vuelo_031346`) y reajuste del MPC a bordo

**Preparación.** `INICIAR_DUAL_MPC.bat`: tierra `QD2_MissionCtrl_Dual_MPC`, binario MPC (md5 `a6a1f340…`) en los dos drones. Prueba en seco (`vuelo_030605`): FSM a bordo IDLE en los dos, sin alerta 10, batería visible (16.47 / 16.38 V), START y LAND ALL con ack. Los dos drones rastreados y la tabla de objetivos vacía.

**Vuelo `vuelo_031346` (03:13, switch `MPC Mode` = MPC desde el despegue).** Abortó con alerta 9 a los 10.3 s del START:

| t desde START | Dron 1 (explorador) | Dron 2 (respondedor) |
|---|---|---|
| 0–7.7 s | rampa y deslizamiento hacia −x como siempre (−0.79 → −1.13 m) | igual (0.75 → 0.42 m) |
| 7.1 s | despega con la consigna en 1.17 m (igual que en PID) | despega con la consigna en 0.75 m (igual que en PID) |
| 7.8 s | FSM 4 (TAKEOFF_HEIGHT): **el MPC toma el control**, z = 0.14 m | FSM 4 |
| 7.9–9.2 s | pitch +13° → **+33°** (en el piso) → −19° → **+40°** → −58°, roll hasta **−83°**: oscilación que crece cada ~0.4 s. Sube de 0.21 a 1.28 m en 0.6 s (~1.8 m/s) | sube a 0.64 m, FSM 5 a los 9.2 s |
| 9.2–10.3 s | se voltea, cae y sale de la arena hacia −x (x = −2.0); pierde rastreo y enlace (`comm_ok` 0) → alerta 9 | ~1 s en hover a 0.7 m; después vx −0.55, +0.39, −3.1 m/s: la misma oscilación, más lenta; batería hasta 13.7 V |
| 10.95 s | — | emergencia a bordo (FSM 7) → deshabilitado (FSM 9) |

En la misión PID (`vuelo_022820`) el mismo tramo es suave: el dron 1 sube de 0.2 a 1.6 m en ~3 s con roll/pitch dentro de ±5°.

**Signos verificados con el vuelo PID.** Regresión sobre `vuelo_022820` (dron 1 en hover): a_x = +6.2·pitch (corr. 0.83), a_y = −6.2·roll (corr. −0.80). Coincide con la convención del MPC (`v' = g·th`, `th_y = −roll`): no es un error de signo.

**Causa.** Ganancia horizontal demasiado alta para el retardo real de actitud:
- Con Q = [12 3 0], R = 4 y Rd = 20 (`qd2_mpc_build.m`), el LQR equivalente es 1.6 rad/m y 1.1 rad/(m/s). El PID del Equipo2 usa 0.47 y 0.63: el MPC era ~3.4× más agresivo en posición.
- El modelo del MPC es de primer orden (0.12 s) **sin retardo**. La identificación con el vuelo real dio ~0.10 s de retardo puro, más la pose por WiFi y las transiciones 1 kHz ↔ 50 Hz.
- Simulación (`qd2_mpc_position` + `qd2_quad_plant`, paso de 2 ms, PID a 1 kHz, MPC a 50 Hz, retardo puro solo en roll/pitch y 0.02 s en el empuje): el PID es estable hasta ~0.15 s y el MPC viejo entra en ciclo límite contra su cota (17–20°) desde 0.15 s. Eso explica que el PID vuele y el MPC no. En el dron real la cota efectiva es la saturación del COMMANDER (±45°) y terminó volteándose.
- Además, el MPC se activa en FSM 4 con el dron casi en el piso: pidió 33° de pitch todavía apoyado.

**Reajuste (`simulink_qdrone2/lib/qd2_mpc_build.m`).** Qxy [12 3 0] → **[1 1.5 0]**, Rxy 4 → **10**, Rdxy 20 → **40**, `att_max` 0.35 → **0.25 rad**. Eje z sin cambios. LQR equivalente: 0.30 rad/m, 0.48 rad/(m/s).

En simulación con retardo (escenario 1 = hover con error de 0.3 m; escenario 2 = despegue como el del vuelo):

| Pesos | estable hasta | inclinación máx. | asentamiento < 5 cm |
|---|---|---|---|
| PID del Equipo2 | ~0.15 s | 6–20° | 2.2–4.0 s |
| MPC viejo | < 0.15 s (ciclo límite) | 15–20° | 0.9–1.4 s (sin retardo) |
| **MPC nuevo** | **≥ 0.25 s** | 3–13° | 2.7–3.8 s |

**Pruebas de la librería (R2022a, esta PC).** Antes del cambio: 66/70, con 4 incompletas por suposición (codegen) y 0 fallas. Después: fallan 4 pruebas de **falla con los drones apilados** (`test_falla_E_apilado`, `test_falla_landing_apilado`, `test_falla_enlace_perdido`, `test_trk_dual_mpc_apilado`):
- Cuando el de arriba falla y cae, el de abajo debe estar a ≥ 0.85–0.9 m en horizontal al cruzarse.
- Con el MPC viejo se apartaba ~1.0 m; con el nuevo solo 0.43–0.66 m, porque reacciona más lento.
- Se probaron 6 juegos de pesos intermedios (hasta Q [4 3 0], LQR 0.93 rad/m): **ninguno** pasa esas 4 pruebas, y los más agresivos ya oscilan con 0.20 s de retardo.
- Las pruebas no se cambiaron: marcan correctamente que **la Etapa 9c (misión MPC apilada con fallas) no es segura con un ajuste robusto al retardo**.
- Para recuperarla habría que meter el retardo en el modelo del MPC (estado aumentado) o hacer más rápido el escape del dron sano.

**Binario del dron.** Recompilado a las 04:02 sin descargarlo (GUIA_BUILD_QUARC_LAB §2.5, opción C): 361 464 bytes, md5 `49c17ebfa9b2bc76ed72a8d532778b65`. El código generado trae `att_max = 0.25`, `Rxy = 10`, `Rdxy = 40`. La tierra MPC no cambia (el protocolo es el mismo). El binario viejo se respaldó fuera del repo.

**Próximo vuelo MPC (CHECKLIST Etapa 9a):**
1. Un solo dron, con baterías cargadas.
2. **`MPC Mode` = PID Backup para despegar.** Nunca despegar en MPC: el MPC se activa en FSM 4, todavía en el piso.
3. Ya en hover estable, cambiar a MPC con la mano en el switch. Si oscila, regresar a PID Backup de inmediato.
4. Revisar el dron 1: se volteó y cayó cerca de x = −2 m.

### 29-nov 04:10: hover 9a con el MPC reajustado (dron 1)

Binario nuevo (md5 `49c17ebf…`), Command Source = 1, despegue en PID Backup y cambio a MPC en el aire; aterrizó el usuario con Takeoff/Land (AUTOLAND a bordo, sin alertas). En modo manual no hay START, así que no hay caja negra: los datos salen del log de tierra `saved_data/QD2_MissionCtrl_Dual_MPC/log_29-Nov-2026_04-08-29_MissionDual.mat` (los mismos 64 campos de la telemetría, a 50 Hz).

- 34.5 s en el aire a 1.0 m. Despegue con el deslizamiento de siempre (0.42 m hacia −x, pitch hasta 9.6°); a los 3 s ya estaba a 0.12 m de su consigna.
- El cambio a MPC no llega en la telemetría. Se **infiere** a los ~9.7 s del despegue: el error en z pasa de un sobrepaso que bajaba despacio (+0.03 m, integrador del PID) a ~0 de golpe (observador del MPC) y el error en x cambia de −0.05 a −0.15 m en 1 s.

| Fase | duración | error xy medio (máx.) | error z medio (rms) | roll / pitch máx. |
|---|---|---|---|---|
| PID Backup (t+4 a t+9.5 s) | 5.5 s | 0.070 m (0.082) | +0.058 m (0.062) | 0.5° / 0.8° |
| **MPC (t+11 a t+32.5 s)** | 21.5 s | 0.124 m (0.150) | −0.002 m (0.007) | 1.1° / 1.3° |

- **Sin oscilación**: roll y pitch dentro de ±1.3° todo el tramo MPC (en `vuelo_031346`, con los pesos viejos, llegaron a 40–83°). z mucho mejor que con el PID.
- **Pendiente**: el MPC deja un error constante en x de −0.11 m (y −0.04 m): el MPC horizontal no tiene acción integral ni observador de perturbación (solo z lo tiene). Con el criterio de la Etapa 9a (deriva < 0.10 m) queda justo afuera. Opción: un observador de perturbación en x-y como el de z.

### 29-nov 04:30: observador de perturbación horizontal en el MPC

Para quitar el error constante en x del hover 9a (−0.11 m) se agregó en `qd2_mpc_position.m` un observador por eje, igual al de z:
- Modelo: v' = g·th + d, con d constante y la actitud medida del paso anterior.
- Polo doble en `w_obs_xy` = 2 rad/s, más lento que el de z (6 rad/s) para no quitar margen frente al retardo. Estimación limitada a ±1.5 m/s² (`d_max_xy`).
- El MPC trabaja en desviación del ángulo de equilibrio th_ss = −d/g, limitado a ±0.5·`att_max`, y así queda sin error permanente.
- Se apaga con `p.mpc.usar_obs_xy = 0`; apagado, la cuenta es exactamente la de antes.

Simulación (mismo arnés con retardo, escenarios de hover y de despegue, retardo 0.06–0.25 s):

| Caso | sin observador | con observador |
|---|---|---|
| Sin perturbación | estable hasta 0.25 s | igual: estable hasta 0.25 s, mismo asentamiento |
| Fuerza constante [0.2, −0.1] N | error fijo 0.080 m | **0.000 m** en ~2.1 s |
| La misma fuerza y el dron solo da el 65 % de la inclinación pedida | 0.110 m | 0.030 m |

Pruebas de la librería: 62/70, como con el reajuste solo; fallan las mismas 4 de falla apilada (ahora 0.43–0.55 m, siguen bajo 0.85–0.9 m), y 4 se saltan por suposición de entorno (codegen). Dos pruebas comparan contra versiones viejas de la librería (`test_trk_dual_identico_base`, `test_envolvente_sin_claves_igual`). Se ajustaron para comparar con `usar_obs_xy = 0`, que da la cuenta vieja, y pasan.

Binario del dron recompilado a las 04:26 sin descargarlo: 361 392 bytes, md5 `8a426671a6107e3aa487e8fcfe88fea4`. El anterior (`49c17ebf…`, sin observador) se respaldó fuera del repo. Se voló a las 04:31 (siguiente apartado): **no quitó el error**, y eso llevó al estimador de sesgo de actitud.

### 29-nov 04:31: hover 9a con el observador xy, y sesgo de actitud del estabilizador

**Vuelo (binario `8a426671…`, dron 1, Command Source = 1).** Duró 39.9 s en el aire. Se despegó en PID Backup y se cambió a MPC a los ~10 s (dato inferido por el salto en z). El usuario aterrizó con Takeoff/Land. Log de tierra: `log_29-Nov-2026_04-29-24_MissionDual.mat`.
- Estable otra vez: roll y pitch dentro de ±1.3°, z ±1 cm con MPC.
- **El error en x siguió ahí: −0.12 a −0.15 m durante ~27 s en MPC**, cuando en simulación el observador lo quitaba en ~2 s.

**Diagnóstico.**
- El log de tierra a 1 kHz (`..._MissionCtrl.mat`, filas 2–19 = consigna, pose medida, enlace, joystick y plan) muestra que al dron le llegan la consigna (x = −1.281 m) y la pose (x = −1.414 m) iguales a la telemetría: el dron recibe el error de −0.13 m.
- `quarc_run -r` descarga el ejecutable cada vez (documentación de QUARC), así que voló el binario nuevo.
- Lo que explica el error: en los dos hovers, con el dron quieto y desplazado, **el pitch medido promedia −0.06° y el roll −0.33°**, aunque el MPC (ganancia ~0.30 rad/m) debería estar pidiendo ~+2° de pitch para corregir 0.13 m.
- El estabilizador no lleva la actitud al comando: hay un **sesgo de ~2° entre la actitud pedida y la medida**.
- El observador de aceleración no lo puede ver, porque con pitch medido ≈ 0 y velocidad 0 la dinámica cuadra (d ≈ 0).
- En la fase PID pasa lo mismo (error −0.05 a −0.10 m): el integrador xy del PID es muy chico (Ki 0.01).

**Estimador de sesgo de actitud (`qd2_mpc_position.m`).**
- Compara la actitud medida con la respuesta de primer orden (`tau_att`) a los comandos que se mandaron (`att_aplicado`) y filtra la diferencia con `tau_bias_att` = 3 s, limitada a ±0.1 rad (`b_max_att`).
- El MPC sigue calculando la actitud que quiere lograr; lo que se manda es esa menos el sesgo estimado, limitado a ±`att_max`.
- Al arrancar (despegue o cambio de PID a MPC), `att_aplicado` empieza en la actitud medida, para no confundir la inclinación inicial con un sesgo.
- `p.mpc.usar_bias_att = 0` lo apaga, y apagado da la cuenta de antes.

**Simulación** (la planta sigue al comando + un sesgo de −2.3° en pitch y −1° en roll; retardo de 0.06 a 0.25 s):

| Caso | sin nada | solo observador xy | observador + sesgo |
|---|---|---|---|
| Sin perturbación | 0.000 m | 0.000 m | 0.000 m (misma robustez) |
| Sesgo de actitud | **0.161 m** | **0.161 m** (como en el vuelo) | **0.000 m** en ~5.5 s, sesgo estimado −2.3° / +1° |
| Sesgo + fuerza [0.2, −0.1] N | 0.081 m | 0.161 m | 0.000 m |

**Pruebas.** `test_mpc_unitario` pasa (el comando enviado no rebasa `att_max`). Las dos pruebas contra versiones viejas de la librería apagan también `usar_bias_att` y pasan.

**Binario.** Recompilado a las 04:46 sin descargarlo: 361 576 bytes, md5 `3ca89ed2df17b909485f2dfa5833c111`. El código generado trae `usar_bias_att = 1`, `tau_bias_att = 3`, `b_max_att = 0.1`. El anterior (`8a426671…`) se respaldó fuera del repo.

Se voló a las 04:59 (siguiente apartado): **funcionó**.

### 29-nov 04:59: hover 9a con el estimador de sesgo — Etapa 9a cumplida

Binario `3ca89ed2…`, dron 1, Command Source = 1. Duró 47.2 s en el aire. Despegue en PID Backup y cambio a MPC a los ~9 s (inferido por el salto en z); terminó con AUTOLAND a bordo. Log de tierra: `saved_data/QD2_MissionCtrl_Dual_MPC/log_29-Nov-2026_04-58-12_MissionDual.mat`. La batería arrancó en 15.47 V en reposo, ~14.2–14.5 V en el aire.

| Fase | error xy medio (máx.) | error x / y medio | error z medio (rms) | roll / pitch máx. |
|---|---|---|---|---|
| PID Backup (t+4 a t+9 s) | 0.122 m (0.144) | −0.109 / −0.053 m | +0.065 m (0.069) | 0.4° / 0.6° |
| MPC transitorio (t+9 a t+16 s) | 0.107 m (0.179) | −0.100 / −0.035 m | +0.009 m (0.012) | 0.9° / 2.3° |
| **MPC asentado (t+16 a t+45.5 s)** | **0.030 m (0.072)** | **−0.017 / −0.015 m** | **+0.003 m (0.007)** | 1.8° / 1.2° |

- El error en x, que con el PID y con el MPC anterior se quedaba en −0.10 a −0.15 m, **bajó a menos de 5 cm a los ~5.7 s del cambio** (t+14.7 s) y se mantuvo en 1–2 cm unos 20 s. Hacia el final subió a 5–6 cm por un rato y volvió a bajar.
- Criterio de la Etapa 9a (deriva < 0.10 m, z ± 0.05 m, sin FSM 7 ni alertas): **cumplido**.

Comparación de los tres hovers 9a con MPC (mismo dron, misma consigna):

| Binario | error xy medio en MPC | error z rms |
|---|---|---|
| `49c17ebf…` (pesos nuevos) | 0.124 m | 0.007 m |
| `8a426671…` (+ observador xy) | ~0.13 m | ~0.01 m |
| **`3ca89ed2…` (+ sesgo de actitud)** | **0.030 m** | **0.007 m** |

Los tres logs de tierra de los hovers 9a (04:08, 04:29 y 04:58) están copiados en `web/datos/vuelos/2026-11-29/hover_9a/`, con un README que explica el formato.

Siguiente: Etapa 9b (misión MPC dual sin apilarse), con baterías cargadas y despegue en PID Backup. La 9c sigue en pausa.

### 29-nov 05:12: misión dual MPC (`vuelo_051253`) — el dron 1 se volteó al despegar

Binario `3ca89ed2…` en los dos drones. Modo misión (Command Source = 0) con el streamer de la cámara en el dron 1. Baterías: 16.48 / 16.35 V en reposo. **El usuario puso MPC Mode en PID Backup para el despegue.**

| t desde START | Dron 1 (explorador) |
|---|---|
| 6–7.8 s | rampa y deslizamiento de siempre hacia −x (−0.90 → −1.33 m) |
| 7.79 s | FSM 4 (TAKEOFF_HEIGHT), z = 0.12 m, 0.43 m deslizado en x y 1.2 m bajo la consigna en z |
| 7.99 s | pitch +26° (según OptiTrack) con z = 0.09 m |
| 8.4–9.4 s | oscilación creciente cada ~0.5 s: pitch −29° → +28° → +63° → −57°, roll hasta 68° |
| 9.81 s | roll 178°: se volteó y cayó en (−0.42, 0.22); pierde rastreo → FSM 7 → alerta 9 |

El dron 2 llegó a FSM 5 a 0.71 m, se apartó y aterrizó con LAND ALL (separación mínima 1.03 m). Misión: Abortado → Aterrizando → Terminado.

**Lo que no se sabe.**
- No hay dato de qué controlador volaba el dron 1. Con PID Backup el código a bordo no usa el MPC: el MPC calcula en sombra y vuela el PIV.
- El patrón se parece al del primer vuelo MPC (`vuelo_031346`, con MPC Mode = MPC desde el despegue), pero eso es una inferencia.

Lo que comparten los dos vuelos que terminaron volteados:
- modo misión;
- el dron 1 de explorador subiendo a 1.55 m;
- la cámara transmitiendo desde el dron 1.

Los tres hovers estables (9a) fueron en modo manual a 1.0 m.

Hipótesis abiertas:
1. Carga en el dron 1 (streamer + MPC en sombra a 50 Hz) que atrasa los lazos a bordo.
2. El despegue de la misión: deslizamiento y error grande en z al pasar a FSM 4.
3. Que el switch no estuviera en PID Backup en ese momento (su `InitFcn` lo regresa a MPC en cada arranque).

**Nota sobre la actitud de estos análisis.** `explorer_roll` / `explorer_pitch` (y(61:62) de la telemetría) salen de la Corrected Pose de **OptiTrack**, no de la IMU del dron (`qd2_telemetry_pack`). El "sesgo de ~2°" del apartado de las 04:31 se midió contra OptiTrack. El estimador a bordo usa la actitud del dron y funcionó en vuelo.

**Registro del estado del MPC a bordo (desde el 29-nov 05:30).**
- La tierra ya recibe de cada dron MPC 8 doubles `[timestamp fsm bateria mpc_status T roll pitch 2]`, pero solo usaba la FSM y la batería.
- `laboratorio/iniciar_tierra_lab.m`, en modo `mpc`, agrega **en memoria** (el `.slx` no se guarda) un subsistema "Registro respuesta MPC (en memoria)": dos From de `QDrone1_Telemetry` / `QDrone2_Telemetry`, un Mux y un To Host File.
- Archivo: `saved_data/QD2_MissionCtrl_Dual_MPC/log_<fecha>_RespuestaMPC.mat`. Variable `mpc_resp_data`, 17 filas: tiempo y luego los 8 valores del dron 1 y los 8 del dron 2. Muestreo de 50 Hz (decimación 20).
- Probado sin guardar: los bloques se agregan una sola vez, el Mux compila 8 + 8 → 16 y el `.slx` no cambia.
- `mpc_status`: 0 = MPC aplicado; 1 = MPC sin converger, aplicado igual; 2 = entrada inválida → PIV; 3 = MPC inactivo (FSM fuera de 4–6); **4 = PIV elegido (switch en PID Backup)**.
- `T roll pitch` = lo que salió al estabilizador. Así se sabe qué controlador volaba y qué comandaba.

```matlab
d = load('log_<fecha>_RespuestaMPC.mat'); M = d.mpc_resp_data;   % 17 x N
t = M(1,:); fsm1 = M(3,:); mpc1 = M(5,:); T1 = M(6,:); roll1 = M(7,:); pitch1 = M(8,:);
fsm2 = M(11,:); mpc2 = M(13,:);
```

### 29-nov 05:26: misión dual con el binario MPC completa (`vuelo_052649`), pero volada en PID Backup

Binario `3ca89ed2…` en los dos drones, modo misión, streamer en el dron 1. Baterías 16.30 / 16.17 V en reposo. Homes en (−0.68, −0.05) y (0.64, 0.07). Fue el primer vuelo con el registro del estado del MPC a bordo (`log_29-Nov-2026_05-25-35_RespuestaMPC.mat`, copiado en `web/datos/vuelos/2026-11-29/mision_mpc_0526/`).

- **Misión completa sin alertas:** TAKEOFF → HOVER_READY → MISSION (78.4 s) → RETURN_HOME → LAND ALL → DONE. 6 objetivos detectados y 6 visitados; los dos aterrizaron en su home.
- **El registro muestra `mpc_status` = 4 en los dos drones durante todo el vuelo** (FSM 4 → 5 → 6): **voló el PIV con el MPC en sombra; el switch nunca se pasó a MPC.** Es una misión con el binario MPC, no una misión volada por el MPC.
- Despegue limpio esta vez: el dron 1 se deslizó 0.13 m y el dron 2 0.49 m. El registro muestra que el PIV del dron 2 pidió 0.457 rad (26°) de pitch al entrar a FSM 4, para corregir el deslizamiento.
- **Apilado:** 2.4 s al empezar MISSION, con el explorador pasando sobre el respondedor rumbo al waypoint 1. Distancia horizontal mínima 0.118 m y Δz mínima 0.82 m. El respondedor bajó hasta 0.129 m por el downwash (el criterio de la 9c pide ≤ 0.10 m), volando con PID.

| | Este vuelo (binario MPC, PID Backup) | Misión PID `vuelo_022820` (binario del Equipo2) |
|---|---|---|
| Error xy en MISSION, dron 1: media / p95 | 0.162 / 0.366 m | 0.128 / 0.319 m |
| Error xy en MISSION, dron 2: media / p95 | 0.210 / 0.490 m | 0.167 / 0.444 m |
| Error z en MISSION: p95 dron 1 / dron 2 | 0.083 / 0.049 m | 0.054 / 0.018 m |
| Cortes de rastreo en el aire, dron 1 / dron 2 | 5 / 0 | 1 / 15 |
| Visitados | 6 / 6 | 6 / 6 |

**Sobre el vuelo de las 05:12.** Con el registro se confirma que el procedimiento (PID Backup al despegar) se puede seguir y queda medido. En el de las 05:12 no hay registro, así que sigue sin saberse qué controlador volaba cuando el dron 1 se volteó.

**Siguiente:** repetir la misión y, con los dos en HOVER_READY o ya en MISSION, pasar MPC Mode a **MPC**. Confirmar en el registro que `mpc_status` cambia de 4 a 0 y comparar los errores con esta misma tabla.

### 29-nov 06:03: primera misión dual volada con el MPC a bordo (`vuelo_060324`)

Binario `3ca89ed2…` en los dos drones, modo misión, baterías al 100 % (16.40 / 16.40 V en reposo). Homes en (−0.82, 0.00) y (0.59, 0.04). Tabla de objetivos vaciada antes de arrancar.

- **Misión completa sin alertas:** TAKEOFF → HOVER_READY → MISSION → RETURN_HOME → LAND ALL → DONE, 6 detectados y 6 visitados.
- **El registro (`log_29-Nov-2026_06-02-32_RespuestaMPC.mat`) confirma que volaron con el MPC:**
  - despegue en PID Backup (`mpc_status` = 4) desde FSM 4;
  - cambio a **`mpc_status` = 0 (MPC aplicado) en los dos a la vez, a los 1.4 s de HOVER_READY**;
  - MPC en MISSION, RETURN_HOME y el aterrizaje: **107.7 s el dron 1 y 104.4 s el dron 2**, nunca en estado 1 (sin converger) ni 2 (entrada inválida).
- Sin oscilación: roll y pitch del dron 1 (OptiTrack) ≤ 2.6° / 5.9° en todo el vuelo.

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

**Lectura.**
- **Altura:** el MPC sigue mucho mejor la altura del explorador: p95 de 1.2 cm contra 5.4 cm del PID, gracias al observador de perturbación en z.
- **Seguimiento horizontal:** algo peor que el PID (5 cm más de error medio). Casi todo ya aparecía en PID Backup con la misma tierra (+3–4 cm); al MPC a bordo solo le toca +1.4 / +1.5 cm de media, por los pesos xy más suaves que hicieron falta para no oscilar con el retardo de actitud.
- **Tiempo:** la misión dura un 27 % menos que la PID. Se gana sobre todo en el regreso (9.7 s): con la lógica de la versión MPC no hay que esquivar en horizontal.
- **Ojo, ese 27 % es de la lógica de tierra, no del MPC a bordo.**
  - Contra `vuelo_052649` (la misma tierra en PID Backup), el MPC a bordo tardó **+7.6 s (+7 %)** de START a DONE.
  - MISSION duró +13.6 s: el explorador llegó al waypoint 36 a los 77.7 s contra 69.2 s, y las visitas 5 y 6 llegaron 13.5 s después.
  - La ganancia propia del controlador es la altura del explorador: p95 de 8.3 cm a 1.2 cm. Casi todo viene de que el MPC no trae el sobrepaso del despegue al entrar a MISSION; sin los primeros 8 s es 1.4 contra 1.15 cm.
  - Tabla completa en el §7.6 de `INFORME_VUELO_DUAL_29NOV.md`.

**Apilado (pendiente de seguridad).**
- Estuvieron apilados (horizontal < 0.5 m) **12.7 s**, y en un momento el explorador quedó justo encima (0.005 m).
- **La Δz mínima fue 0.70 m**, debajo de `dz_min` = 0.8 m.
- El respondedor bajó hasta **0.185 m** por el downwash, más que con el PID en PID Backup (0.129 m) y más que el criterio de 0.10 m de la Etapa 9c.
  - **La Δz de 0.70 m no la causó el hundimiento**, que la sube: el respondedor tocó 0.565 m a los 72.5 s de MISSION, con Δz ≈ 0.98 m.
  - Al recuperarse se pasó hasta 0.84 m (consigna 0.75), todavía bajo el explorador. **Ese rebote bajó la Δz a 0.70 m**, a los 74.2 s.
  - Las consignas están en Δz = 0.80 m exactos (`qd2_mission_step` sube z_E de 1.5 a z_R + `dz_min` = 1.55 m), así que no hay margen.
  - En la primera pasada (10.1–13.8 s de MISSION) la Δz también bajó a 0.75 m.
- El feedforward de downwash usa `F0` = 5.9 N, que es un **supuesto**; con este vuelo se puede medir el valor real.
- Mientras tanto conviene subir `z_E`, o que la tierra exija más Δz, antes de más vuelos apilados.

### 29-nov: downwash real medido con `vuelo_060324`

**Método.**
- El registro de la respuesta del dron 2 (`mision_mpc_0603/…RespuestaMPC.mat`, 50 Hz) trae el empuje `T` que mandó su MPC al estabilizador, y su roll/pitch.
- Con la caja negra se alinea por el tiempo del modelo y se calcula, cuadro por cuadro: **F = T·cos(roll)·cos(pitch) − m·a_z − base**.
  - m = 1.407 kg, la masa efectiva identificada.
  - a_z = derivada de vz suavizada a 0.2 s.
  - base = mediana local (±8 s) de T·cos − m·a_z con el explorador a más de 1 m en horizontal. Así se quita la deriva lenta por la caída de la batería.
- Solo se usan muestras con el MPC aplicado (`mpc_status` = 0) y el respondedor en vuelo: 101 s.
- Ruido de la medida sin el otro encima (horizontal > 1.2 m): media 0.01 N, desviación 0.53 N.

**Resultados.** Tres pasadas del explorador sobre el respondedor:

| Pasada (t del modelo) | duración | dist. horizontal mín. | Δz | fuerza media / máx. | empuje máx. de R | R se hundió |
|---|---|---|---|---|---|---|
| 66.9–70.6 s | 3.7 s | 0.05 m | 0.75–0.85 m | 4.5 / 9.0 N | 23.8 N | 0.056 m |
| 125.5–128.8 s | 3.3 s | 0.00 m | 0.81–0.95 m | 8.8 / 16.2 N | **30.0 N (saturado 0.46 s)** | 0.150 m |
| 129.9–134.5 s | 4.6 s | 0.13 m | 0.70–0.94 m | 4.8 / 14.2 N | 28.7 N | 0.149 m |

- **Las pasadas 2 y 3 son un solo apilado.** Van de 68.7 a 77.7 s desde MISSION, y en el hueco el explorador siguió encima (horizontal ≤ 0.13 m).
  - El hueco de 128.8–129.9 s es el rato en que el respondedor estuvo debajo de 0.6 m. `medir_downwash.py` descarta esas muestras (`z2 > 0.6`).
  - Ahí cae el hundimiento máximo real: **0.185 m** (0.565 m a los 129.4 s del modelo), no 0.150 m.
  - Ni la fuerza medida ni el ajuste de F0 incluyen ese segundo, así que F0 = 15.7 N puede quedarse corto.

- Con el explorador prácticamente encima (horizontal < 0.2 m, Δz ≈ 0.83 m): **8.5 N en promedio**, unos 60 % del peso del respondedor.
- Ajuste por mínimos cuadrados del modelo de `qd2_downwash` sobre 845 muestras con horizontal < 0.8 m: **F0 = 15.7 N** con el `sigma` del modelo (0.25 m), contra el **supuesto de 5.9 N** (2.7 veces menos). Con `sigma` libre: F0 = 17.7 N, `sigma` = 0.20 m, R² = 0.75, rms 2.1 N.
- En el punto de diseño (horizontal 0, Δz = 0.8 m) el modelo actual da 3.3 N y el ajustado **9.8 N (71 % del peso)**.
- Por qué se hundió el respondedor:
  - el feedforward del MPC solo cubría ~1/3 de la fuerza; el observador de z tenía que hacer el resto y llega tarde;
  - en la segunda pasada el empuje tocó el límite de `T_max` = 30 N.
- Los picos de 14–16 N (segunda y tercera pasada) duran ~1 s y superan lo que predice el modelo con esa geometría; coinciden con la saturación y con el respondedor hundiéndose.
- Figura: `docs/informe_vuelo_dual_29nov/mpc_0603/fig_downwash.png`.

**Límites de la medida.**
- `T` es el empuje comandado: la fuerza "medida" es la que el respondedor tuvo que compensar. Incluye la pérdida de eficiencia de sus hélices al tragar el chorro, no solo el empuje aerodinámico hacia abajo.
- Solo se cubrió Δz entre 0.70 y 0.95 m: la dependencia con Δz (`dz_on`, `l_dec`) no se puede identificar con este vuelo, y F0 vale cerca de ese rango.
- El ancho del chorro (`sigma` ≈ 0.20–0.25 m) sí queda bien medido: a 0.5 m en horizontal la fuerza baja a ~14 % (≈ 1.3 N).

**Qué implica.**
1. Apilarse justo encima cuesta ~10 N de los ~16 N de margen de empuje del respondedor (30 N de `T_max` menos 13.8 N de hover). Con Δz < 0.8 m o batería baja llega a saturar.
2. Con `p.dw.F0` ≈ 15.7 N el feedforward cubriría casi toda la fuerza y el respondedor se hundiría mucho menos. Requiere recompilar el binario del dron y volver a correr las pruebas, porque la planta de simulación usa el mismo modelo.
3. Mover el explorador ~0.5 m en horizontal al pasar sobre el respondedor quita casi todo el downwash (factor 0.14). Subir Δz de 0.8 a 1.0 m solo lo baja ~10 % según la forma del modelo, y eso no está verificado.

### 29-nov: un solo lanzador dual para PID y MPC

`laboratorio\INICIAR_DUAL.bat` corre `iniciar_lab.ps1 -Modo dual -Elegir`. Lo primero que pregunta es la versión: **1) PID** o **2) MPC**. Con solo Enter se usa la última volada (`version_control` de `estacion_dual.json`). Lo elegido manda: si `version_control` no coincide, se cambia solo (clase `Config` de la estación) sin volver a preguntar; con `-Revisar` no se cambia nada.

Se quitó `INICIAR_DUAL_MPC.bat`. En el escritorio quedó un solo acceso directo, "QDrone - Iniciar dual (PID o MPC)", que reemplaza a "Iniciar dual PID" e "Iniciar dual MPC".

Probado con `-Revisar` en la PC del lab:
- opción MPC (la por omisión, porque la última fue MPC) → tierra `_MPC` y binario `QD2_DroneStack_MPC` en los dos drones;
- `-Modo dual` con la config en MPC → avisa y propone volver a PID, con el binario PID del Equipo2;
- en los dos casos `estacion_dual.json` quedó idéntico.

### 29-nov: los lanzadores arrancan limpio y el MPC arranca en PID Backup

A petición del usuario:

- **Limpieza al inicio de todos los `INICIAR_*.bat`** (`iniciar_lab.ps1`, sección "1b"):
  - se cierran solos el modelo de tierra que haya quedado corriendo (`quarc_run -q -t tcpip://localhost:17000 <modelo>.rt-win64`, con `Stop-Process` como respaldo), **todos los MATLAB**, la estación web (`app.server` / `iniciar_web.bat`) y los `quarc_run` colgados de esta PC;
  - después el lanzador abre su propio MATLAB, que compila y conecta el Simulink del modo elegido;
  - seguridad: si la estación reporta un dron en el aire (z > 0.2 m y rastreado), no se cierra nada y el lanzador sale;
  - con `-Revisar` solo se lista lo que se cerraría. Probado así con un MATLAB y la estación de la misión de las 06:03 abiertos: los listó y no cerró nada.
- **MPC Mode en PID Backup al arrancar la tierra MPC** (`iniciar_tierra_lab.m`, `mpc_mode_pid_backup`):
  - es un Manual Switch: `sw = '1'` es la entrada de arriba (PID Backup) y su `InitFcn` lo pone en `'0'` (MPC) en cada arranque;
  - se cambia con `set_param` después de `qc_start_model`, ya conectado en external mode, igual que el doble clic;
  - **falta comprobarlo en el primer lanzamiento**: el switch debe decir PID Backup, y en `…RespuestaMPC.mat` el despegue debe salir con `mpc_status` = 4.
- **Versión del MPC:** se vuela otra vez la de F0 = 5.9 N (binario `3ca89ed2…`, la de la misión `vuelo_060324`). La versión con F0 = 15.7 N quedó guardada fuera del repo en `Equipo2\versiones_guardadas\2026-11-29_F0_15p7\`: parche, binario `16c924ff…` y `LEEME.md` para volver a ella.
- `version_control` regresó a PID en `estacion_dual.json` (igual que en el repo), así que `INICIAR_DUAL.bat` propone PID por omisión.

### 29-nov 15:35: el Team3 recalibró OptiTrack y el dron 1 dejó de rastrearse

A las 15:33 se lanzó el dual PID con la calibración del 20-nov (`archivo_cal` vacío) y **el dron 1 se rastreó solo el 1 % del tiempo** en 20 s ("Esperando OptiTrack"); el dron 2, el 100 %.

**Causa.** A las 13:43 el Team3 había recalibrado el sistema (wanding y ground plane). Su archivo es `Documents\OptiTrack\Session 2026-11-29_Team3\Calibration Exceptional (MeanErr 0.505 mm) 2026-11-29 1.cal`.

**Solución.** `optitrack.archivo_cal` de `estacion_dual.json` apunta a esa calibración. Se relanzó (15:37) y **los dos drones quedaron al 100 % en 25 s, sin cortes**. Las posiciones no cambiaron con el ground plane nuevo:

| Dron | x | y | z | yaw |
|---|---|---|---|---|
| 1 | −0.975 | 0.060 | 0.000 | 0.006 |
| 2 | 0.743 | −0.056 | 0.000 | −0.068 |

Así que los `bias_z` siguen sirviendo.

**Regla:** si otro equipo recalibra, hay que usar su calibración más reciente; la vieja deja de corresponder a las cámaras. El solo explorador (`estacion.json`) no se cambió.

### 29-nov tarde: cuatro misiones más y dos videos de la interfaz

Con la calibración de OptiTrack del Team3:

| Vuelo | Versión | Resultado | START → DONE |
|---|---|---|---|
| `vuelo_154123` | PID | 6/6, DONE sin alertas | ~138 s |
| `vuelo_161822` | PID | DONE sin alertas, 4/4: 61 detecciones de "toma" rechazadas por "lejos del tubo" | ~131 s |
| `vuelo_162546` | PID, **video** `29Nov26_PID.mp4` | 6/6, DONE sin alertas | ~140 s |
| `vuelo_164516` | versión MPC, **video** `29Nov26_CrackheadMode.mp4` | 6/6, DONE sin alertas | ~107 s (−24 %) |

- **Videos:** el usuario los grabó de la estación web y los dejó en la carpeta `Equipo2`.
  - En el repo están en `docs/informe_vuelo_dual_29nov/videos/` con nombres por vuelo (`vuelo_162546_interfaz_PID.mp4` y `vuelo_164516_interfaz_version_MPC.mp4`), copiados sin cambios (mismo md5).
  - Se guardan con **Git LFS** (`*.mp4` en `.gitattributes`): pesan 60 y 56 MiB, y GitHub avisa desde 50 MiB y rechaza desde 100 MiB.
  - Para bajarlos, un clon necesita `git lfs install` y `git lfs pull`. Sin LFS solo se ve un archivo puntero de texto; el resto del repo funciona igual.
- **En `vuelo_164516` el MPC a bordo no mandó:**
  - `log_29-Nov-2026_16-43-40_RespuestaMPC.mat` da `mpc_status` = 4 en los dos drones desde FSM 4 (96.0 s de Simulink) hasta el aterrizaje, y nunca 0;
  - **queda comprobado en un lanzamiento real que `INICIAR_DUAL.bat` (opción MPC) deja `MPC Mode` en PID Backup**, que estaba pendiente;
  - para volar con el MPC hay que pasar el switch a MPC a mano con los dos en HOVER_READY, como en `vuelo_060324`;
  - por eso esta misión se compara con la `vuelo_052649` (lógica MPC en tierra, PID a bordo), no con la `vuelo_060324`.
- **PID contra versión MPC en PID Backup (16:25 contra 16:45):**
  - MISSION 108.9 contra 79.7 s, y primera visita a los 61 contra 15 s;
  - error z p95 del explorador 5.0 contra 9.2 cm;
  - apilados 2.3 s, con horizontal mínima 0.12 m, Δz mínima 0.81 m y respondedor 0.12 m bajo su consigna.
- `config/estacion_dual.json` quedó con `version_control` = MPC porque el lanzador lo cambia solo al elegir. No se sube: el repo sigue proponiendo PID.

Métricas y figuras en `docs/informe_vuelo_dual_29nov/pid_1625/` y `mpc_1645/`; informe §7.7.

### 29-nov: los vuelos de las 16:25 y 16:45 quedan como estándar (modo crackhead)

El profesor tomó `vuelo_162546` (PID) y `vuelo_164516` como el estándar del proyecto. Al de las 16:45 el equipo le llama **modo crackhead**: tierra `QD2_MissionCtrl_Dual_MPC` con `MPC Mode` en PID Backup todo el vuelo. Ficha completa y procedimiento en `docs/ESTANDAR_29NOV.md`.

**El crackhead vuela el PID del Equipo2.** Se compararon `QD2_DroneStack_MPC.slx` y `equipo2_original/QD2_DroneStack_PID_2021a.slx` bloque por bloque:
- mismas ganancias del COMMANDER y del STABILIZER, misma FSM y mismo estimador de actitud;
- lo agregado (MPC en sombra, PID-MPC Switch, PROTOCOL CHECK, Goto de batería y actitud) no toca al PIV en PID Backup.

Lo que lo hace parecido al MPC es la lógica de tierra (apilar, z_E = 1.55 m, homes a ≥ 0.8 m). La config de los dos vuelos es igual campo por campo a la del commit `982ee7c` (tag `estandar-29nov`), salvo `version_control`.

**Lo que no estaba congelado, y lo que se hizo:**

| Faltaba | Ahora |
|---|---|
| El crackhead no era una opción: salía solo si el operador no pasaba el switch a MPC, y el banner decía que lo pasara | `INICIAR_DUAL.bat` pregunta **1) PID, 2) CRACKHEAD, 3) MPC a bordo**; `iniciar_lab.ps1 -Modo mpc -Variante crackhead` (la variante por omisión) |
| El `InitFcn` de `MPC Mode` lo regresa a MPC en cada arranque; el lanzador lo corregía después de arrancar y, si fallaba, solo avisaba | `iniciar_tierra_lab` le quita el `InitFcn` en memoria y pone PID Backup **antes del build**. Aborta si no hay exactamente un `MPC Mode`. En crackhead además bloquea el doble clic (`OpenFcn`). Después de arrancar comprueba el switch y, si no queda en PID Backup, detiene la tierra |
| Nada revisaba el binario | El lanzador compara el md5 con el del estándar (PID `00d4d46e…`, MPC `3ca89ed2…`); si no coincide, pregunta antes de seguir |
| La caja negra no distinguía el crackhead del MPC a bordo ni guardaba la calibración | La estación acepta `--variante pid\|crackhead\|mpc_a_bordo` (la pasa el lanzador); la cabecera guarda `variante_control` y `optitrack_cal` (ruta, md5, tamaño y fecha del `.cal`) |
| La calibración del Team3 está fuera del repo | El lanzador imprime su md5 y su fecha. **Pendiente en el lab:** copiarla a `config/optitrack/` y anotar su md5 en la ficha |

- **Probado** en MATLAB R2025a sobre un modelo de prueba con el mismo switch:
  - con el `InitFcn` original, el switch vuelve a MPC (`sw` = 0) en cada actualización; sin él, se queda en PID Backup;
  - `open_system` (el doble clic) lo cambia, salvo que tenga `OpenFcn`;
  - en crackhead, el doble clic queda bloqueado; en MPC a bordo sigue funcionando;
  - con dos bloques `MPC Mode`, `preparar_mpc_mode` aborta.
- **Falta probarlo** en la PC del lab con R2022a y el modelo real.
- **Márgenes del estándar** (ficha, "Márgenes conocidos"): el respondedor bajó 0.122 m al apilarse (Etapa 9c pide ≤ 0.10 m), Δz mínima 0.810 m, pitch del explorador de 12.8° al despegar en PID y batería del dron 1 en 14.32 V crudo.
- **`vuelo_161822` (4/6)** fue por la colocación de las piezas: una toma a 0.35 m del tubo, y otra que no entró en la imagen. La toma de (−1.10, 1.37) del estándar también se ve solo en el borde de la imagen.

### 30-nov: dos vuelos con video (PID y crackhead)

`vuelo_191953` (PID) y `vuelo_193036` (crackhead), con los videos `30Nov26_PID.mp4` y `30Nov26_PID2.mp4` del usuario. Análisis completo en `docs/informe_vuelos_30nov/README.md`; videos en Git LFS.

- **PID:** DONE con 5/5. La sexta pieza, una toma en ~(−1.45, −1.57), quedó a 0.25–0.33 m del tubo y la estación la rechazó. El TAKEOFF duró 14.6 s: la FSM a bordo pasó a 1 a los 5.5 s de START, por una causa que no se sabe.
- **Crackhead:** DONE con 6/6 y MISSION de 75.1 s.
  - `log_30-Nov-2026_19-29-31_RespuestaMPC.mat` da `mpc_status` = 4 en los dos drones todo el vuelo.
  - Se voló con el código de `926839c`, sin el candado de `MPC Mode` (`964e2b2` llegó a la PC después). Por eso la cabecera no trae `variante_control`.
  - Segunda pasada apilados (52.8–59.0 s de MISSION), con el respondedor marcando un fuego en (−0.20, 1.33) bajo la ruta del explorador: Δz mínima 0.785 m y respondedor 0.191 m bajo su consigna, contra 0.122 m en el estándar.
- **Rastreo:** 26 / 33 cortes del dron 1 (≤ 0.1 s, sin alertas) contra 1 / 0 en el estándar.
  - El Equipo1 recalibró OptiTrack el 30-nov a las 18:30 (`OptiTrack\Equipo1\Calibration_30nov.cal`) y los vuelos usaron la del Team3 del 29-nov. Es una posible causa, no confirmada.
  - Revisar el rastreo en el piso antes del próximo vuelo.

### 1-dic: MPC que despega sin PID Backup y feedforward con el downwash medido (librería; binario aparte, sin volar)

Cambios en `simulink_qdrone2/lib` (todo dentro de `p.mpc`, que solo usa el MPC a bordo; la tierra `QD2_MissionCtrl_Dual_MPC` y la librería de misión no leen `p.mpc` ni `p.dw`). El `.slx` no cambia: el bloque MPC a bordo (chart_225) llama a `qd2_params` / `qd2_mpc_*` al compilar.

**Qué se encontró antes de cambiar nada** (16 cajas negras del 29/30-nov, los RespuestaMPC y un arnés de despegue en MATLAB que reproduce el PID real: FSM 4→5 en 2.25 s contra 2.24-2.28 s medidos):
- Desde el reajuste del 29-nov **nadie había probado despegar en MPC**; la regla "despegar en PID Backup" viene de `vuelo_031346` (pesos viejos).
- Al entrar a FSM 4 el dron ya flota a 0.09-0.135 m (efecto suelo, la rampa de FSM 3 llega a 13.27 N) y viene deslizándose hacia −x a 0.1-0.7 m/s (hasta 0.44 m): en FSM 3 nadie controla la actitud. Eso está en la lógica del Equipo2 dentro del `.slx` y no se cambia.
- El PIV frena ese deslizamiento con hasta 27° de pitch comandado cerca del piso. La consigna de z ya llega suavizada (rate limiter de tierra + sigmoide del Pose Switchbox), así que una rampa propia en el MPC empeoraba (sobrepaso de 6-10 cm).
- Downwash: con los 4 vuelos apilados (muestras con T < 22 N) el modelo da **F0 ≈ 14 N, sigma ≈ 0.20 m** (los 3 vuelos PIV, sin truncar, dan 13.2-14.6 N); con el otro encima a Δz 0.8 m son ~7.8 N y el feedforward cubría 3.3 N. La cadena del feedforward es rápida (loopback 4-5 ms). El 15.7 N anterior salía de un solo episodio de `vuelo_060324` con T > 22 N, que no se explica con los datos: o el chorro se reforzó, o los motores no entregaron el empuje pedido (en el crackhead del 30-nov el PID pidió ≤ 22.3 N y se hundió lo mismo, 0.191 m). Por eso **no se subió T_max**.

**Cambios:**
1. **Fase de despegue** (`usar_despegue = 1`): si el MPC arranca con z < 0.25 m, hasta pasar 0.25 m (o 3 s): roll/pitch acotados a 0.20 rad (en el QP y en el comando), observador xy y sesgo de actitud congelados, `d_hat` acotado a ±3 m/s² y sembrado una vez en `g − 13.9/masa` = 0.568 m/s² (hover real medido en FSM 5: 13.8-14.0 N). Un cambio PIV→MPC por encima de 0.25 m no la activa.
2. **Feedforward con el downwash medido:** `p.mpc.dw` (F0 14 N, sigma 0.20 m). `p.dw` queda como la planta de las simulaciones (sin cambiar, para no mover las referencias de las pruebas).
3. **`d_max` 6 → 10 m/s²** (con 6, `d_hat` se quedaba en el tope en los apilados largos).
4. Se probó subir el observador de z a 9 rad/s y **se descartó**: casi no aportaba con el feedforward nuevo y bajaba el retardo de empuje tolerable del lazo z de ~40 a ~25 ms (ciclo límite T 5↔30 N en el despegue dual con un paso de Rate Transition).

**Simulación (versión final contra HEAD; planta con retardo de actitud 0.10-0.25 s, efecto suelo, sesgo, piso con fricción, masas 1.407/1.504 kg; 40 casos):**

| | HEAD | Final |
|---|---|---|
| Inclinación real con z < 0.25 m (media [máx]) | 9.9° [11.9°] | **7.7° [9.4°]** (PID: 27-30°) |
| Inclinación total (media [máx]) | 10.3° [17.2°] | 8.4° [12.2°] |
| Sobrepaso z / tiempo a 0.1 m | 0 / 1.68 s | 0 / 1.69 s |
| Avance xy después de FSM 4 (media [máx]) | 0.32 [0.62] m | 0.36 [0.74] m |
| Volteos | 0/40 | 0/40 |
| Pasada apilada, chorro 14 N: hundimiento / sobrepaso al irse | 0.046 / 0.051 m | **0.029 / 0.029 m** |
| Pasada, chorro 17.7 N | 0.071 / 0.072 m | 0.043 / 0.039 m |
| Ráfaga ×2 durante 1.5 s, 14 / 17.7 N (hundimiento) | 0.146 / 0.313 m | 0.135 / 0.303 m (satura igual en 30 N) |
| Chorro real de 11 N (sobreestimado) | 0.032 m | 0.024 m |
| Margen de retardo de empuje del lazo z / ruido de T en hover | ~40 ms / 0.141 N | igual |

- El precio de la fase: con el deslizamiento pesimista (sesgo −4.75°, vx 0.77 m/s al entrar a FSM 4, más que lo medido) el dron avanza 0.04-0.12 m más; con el sesgo de −2.8° solo ≤ 0.02 m.
- Dron atorado en el piso con la consigna subiendo: llega a 30 N igual que HEAD (lo satura el error de posición, no `d_hat`); con la cota de ±3 tarda un poco más.
- **Equivalencia:** con `usar_despegue = 0`, `d_max` 6 y `dw = p.dw` la cuenta es bit a bit la de HEAD (40 despegues, 8 cambios PIV→MPC, secuencias con NaN y con el otro encima). Codegen de una réplica del chart_225 con MATLAB Coder R2025a: OK, MEX igual a MATLAB (8.7e-18). **No se probó en R2022a/QUARC.**
- **Pruebas** (`test_qd2_lib`, R2025a): 65/70. Fallan las 4 de falla apilada que ya fallaban desde el reajuste del 29-nov (escape 0.46→0.48 m, sigue bajo 0.85-0.9 m) y `test_caido_codegen_dual` (tierra PID), que falla igual en HEAD (0.92 s contra 0.95). Las dos que comparan con la base usan `mpc_como_29nov` y pasan.
- **Límite del modelo:** no tiene contacto de patas al inclinarse cerca del piso (en `vuelo_031346` se midieron 33° con el comando acotado a 20°), y su PID no reproduce el volteo de `vuelo_051253`. Por eso el primer vuelo es un solo dron en manual (CHECKLIST Etapa 9e).

**Crackhead intacto:** su binario (`binarios_dron\QD2_DroneStack_MPC.rt-linux_qdrone2`, md5 `3ca89ed2…`) no se recompila. El nuevo se compila aparte en `binarios_dron\mpc_despegue` (GUIA_BUILD_QUARC_LAB §2.5b) y solo lo usa la opción 3 de `INICIAR_DUAL.bat`; si no existe, la opción 3 sigue como antes (despegue en PID Backup). La opción 2 nunca lo toca.

### 3-dic: MPC final (velocidad de referencia, compensación del retardo y freno en la pared; librería, sin volar)

Objetivo: que el MPC a bordo pase las 4 pruebas de falla apilada que fallan desde el reajuste del 29-nov, sin tocar el PID original ni el crackhead. Todo vive en `lib/qd2_mpc_position.m`, `qd2_mpc_build.m` y `qd2_mpc_init.m`, detrás de banderas de `p.mpc` definidas **dentro de `qd2_mpc_build`** (así sobreviven al rebuild por masa del chart_225). No cambian la firma, los códigos de status, el `.slx`, la tierra, `qd2_mission_step` ni el PID.

**Por qué fallaba el escape.** Cuando cae E, su empuje baja a 1.75 N/s y llega a la altura de R en ~1.5 s. R solo se había alejado 0.48 m (pide 0.90). La consigna de escape avanza a 1.5 m/s (rate limiter de tierra), pero el MPC la seguía como si estuviera quieta: con el término de velocidad suave el dron se quedaba ~1.6 s atrás (ganancia g_v/g_p = 1.604 s) y no pasaba de 0.54 m/s. Subir el rate limiter o mandar un escalón no alcanza (0.56-0.62 m); seguir la **velocidad** de la consigna sí.

**Cambios (banderas por defecto):**
1. `usar_vref = 1`: estimador a bordo de la velocidad de la referencia (`estimar_vref`, por eje, robusto a paquetes repetidos o atrasados de WiFi: `vref_n_lag = 2`, `vref_salto = 2.5` m/s por eje, `vref_max = 1.6` m/s) y estado de error `[p − r; v − v_r; θ]` en el QP (el término F2 del seminario). Por debajo de 0.5 m/s no se usa (`vref_k_lento = 0`): la misión normal a 1/3 m/s queda igual que antes en ese aspecto; en el escape a 1.5 m/s se usa completa. `usar_vref_z = 0`.
2. `usar_vref_frena = 1`: la v_r que se usa queda acotada por eje a `sqrt(2·0.75·dist)`, con `dist` al borde `qd2_limites_xy` estrechado 0.15 m (±1.20 m), para que siempre pueda frenar antes de la pared. Sin esto, el escape se pasaba hasta 0.33 m de la pared de 1.5 m (8-21 de 81 posiciones de apilado).
3. `usar_retardo = 1`: predictor de Smith de `n_retardo = 5` pasos (0.10 s, el retardo de actitud medido) con un buffer de los comandos enviados (`mst.u_buf`, 10×2), y pesos horizontales reajustados para ser robustos también a retardo en la **pose**: `Qxy_r = [3 1.5 10]`, `Rxy_r = 10`, `Rdxy_r = 80`, observador xy 2 rad/s, sesgo de actitud 3 s.
4. `usar_tubo_dw = 0`: margen conformal del chorro (Mondrian split-conformal, α = 0.10, calibrado con los 4 vuelos apilados) programado pero **apagado**: en simulación no dio mejora medible y su cobertura entre vuelos baja a 52-79 % cuando cambia el régimen (episodio T > 22 N de 0603). Queda como resultado negativo.

**Simulación** (planta no lineal, retardo puro de actitud 0-0.20 s, jitter de WiFi 30 %; "HEAD" = banderas en 0):

| | HEAD | Final |
|---|---|---|
| Escape, cae E: dh al cruzarse (umbral 0.90 m), retardo 0 / 0.10 / 0.20 s | 0.478 / 0.496 / 0.566 m | **1.328 / 1.434 / 1.422 m** |
| Ídem con jitter (peor de 4 semillas) | 0.45-0.60 m | **≥ 0.985 m** |
| Tiempo hasta separarse ≥ 0.90 m | 3.0 s | **1.0 s** |
| Escape: cruces de la pared de 1.5 m (81 posiciones × 4 casos) | 0 | **0** (el más cercano a −0.18 m) |
| Escalón 0.5 / 1.0 m: asentamiento | 3.2 / 4.0 s | **2.3 / 2.7 s** |
| Hover en misión: rms | 0.020-0.023 m | **0.006-0.008 m** |
| Margen de retardo de actitud (τ 0.12) | 0.25 s | **0.34 s** |
| Retardo 0.10 s en actitud + 0.10 s en pose: sobrepaso / actitud pico a pico | 50 % / 12.6° | **7.5 % / 1.9°** |
| Cambio PIV→MPC con retardo 0.20 s: oscilación | 4.2-5.1° | **0.5-0.6°** |
| Misión MPC completa | ~120 s | ~106 s |
| **Costo:** perturbación lateral 0.5 m/s², error máximo | 0.11 m | 0.13 m |

- En el escape el dron sano trabaja en la cota de inclinación (0.25 rad ≈ 14°): es la primera vez que el MPC real llegaría a ella.
- **Equivalencia:** con `usar_vref = usar_vref_frena = usar_retardo = usar_tubo_dw = 0`, bit a bit igual a HEAD (115 000 pasos en 5 variantes de `p.mpc`, 2 lazos duales, réplica del chart_225 con rebuild por masa 13.9/14.754 N). Codegen de la réplica (MATLAB Coder R2025a, MEX y lib C): OK, MEX contra MATLAB ≤ 3.6e-15. **No se probó en R2022a/QUARC.**
- **Pruebas:** `test_mpc_unitario` conserva la comparación FISTA contra quadprog del QP de siempre (con `usar_retardo = 0`) y agrega la del QP que de verdad se resuelve (`Hxy_r` desde el estado predicho), las dos con tolerancia 1e-4 (errores 4.2e-6 y 2.3e-5 rad). `mpc_como_29nov` apaga además las cuatro banderas nuevas, así que las comparaciones bit a bit contra `b65603f` y `eabc19e` siguen iguales. Suite en el repo (R2025a, sin las 7 que compilan o abren `.slx`): **63/63** (en HEAD fallan las 4 de falla apilada). Pasan de FALLA a PASA `test_falla_E_apilado` (dh al cruzar 0.478 → 1.328 m), `test_falla_landing_apilado` (1.362 m), `test_falla_enlace_perdido` (0.529 → 1.352 m) y `test_trk_dual_mpc_apilado` (0.580 → 1.624 m). En `abort v2` el dh mínimo en el aire baja de 0.334 a 0.157 m: la misión es más rápida y el ABORT llega con los drones en otro punto. Es el v2 apilado por diseño (Δz ≈ 1 m), y la prueba pasa.
- **Preflight:** como el 1-dic, cambiar `qd2_mpc_build.m` hace que `preflight_lab.py` pida recompilar los modelos de tierra con sello. Es esperado: el lanzador recompila la tierra en cada arranque y la tierra no lee `p.mpc` (lazos duales con banderas en 0 idénticos). El binario del crackhead no cambia.
- **Riesgos:** todo es simulación. El predictor supone que el retardo está entre el comando y la actitud; con 0.15 s de retardo en la pose da 26 % de sobrepaso y 4.7° pico a pico. Perillas, en `qd2_mpc_build` (requieren recompilar el binario): `n_retardo`, `usar_retardo`, `usar_vref_frena`/`vref_a_frena`, `vref_n_lag`.

**Binario:** se compila como el del 1-dic, en `binarios_dron\mpc_despegue` (GUIA_BUILD_QUARC_LAB §2.5b): incluye la fase de despegue y todo lo de arriba. Lo usa solo la opción 3 de `INICIAR_DUAL.bat`. El del crackhead (`3ca89ed2…`) y el PID original no se recompilan. Primer vuelo: CHECKLIST Etapa 9e (un dron, hover y escalón chico), después 9f (apilados).

### 3-dic: revisión adversarial del MPC final y riesgos que quedan (simulación)

Después del 63/63, el MPC final pasó por dos revisores independientes (código y seguridad) y por una batería adversarial: el dron que cae a la deriva hacia el lado del escape, `d_min_h` de tierra = 1.5 m, Δz chico, velocidad inicial hacia el escape y pérdida del dato del otro dron (NaN) a mitad del escape. Se probaron 4 variantes encima del final: compuerta de la v_r, freno radial, A (retener 2 s el feedforward de downwash + v_r lenta cuando vuela un solo dron) y B (freno radial condicionado). **Ninguna mejoró todo sin empeorar algo** (A: dh mínimo con deriva + NaN 0.753 → 0.697 m; B: 10 filas con dh < 1.5 m contra 4), así que el repo se queda con el MPC final tal cual y las variantes no se integraron.

Riesgos que quedan en el final (todo en simulación):
1. **Pérdida del otro dron a mitad del escape:** se corta el feedforward de downwash (empuje ~12 → 28 N) y el escape puede pasar la pared de 1.5 m hasta **+0.18 m**; con E sin rastreo, hasta +0.13 m. Por eso 9f pide ≥ 0.5 m hasta la pared en la dirección de escape.
2. **Sobrepaso después del escape:** con Dp 0.05, 0.61-0.67 m (Da 0.10) y 0.94-1.06 m (Da 0.20) más allá del punto de separación de tierra.
3. **Un solo dron con saltos de consigna ≥ 0.5 m/s:** sobrepasos de 0.2-0.9 m por la v_r (la variante A los bajaba a ~0.01 m, pero no se adoptó).
4. Fuera de la envolvente probada (Dp 0.10) la posición máxima del escape llega a 1.43-1.49 m.
