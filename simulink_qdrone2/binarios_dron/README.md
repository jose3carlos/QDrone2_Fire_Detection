# Binarios de los drones (`.rt-linux_qdrone2`)

Carpeta para los ejecutables que se lanzan en los QDrone 2 con `quarc_run`. `quarc_run` busca el archivo
**en la carpeta actual**, así que los comandos de la pestaña **Conexiones** se pegan en un `cmd` abierto aquí.

| Archivo | De dónde sale | md5 |
|---|---|---|
| `QD2_DroneStack_PID_2021a.rt-linux_qdrone2` | Binario **original** del Equipo2 (versión PID), sacado tal cual de `Equipo2.zip` (compilado el 20-nov-2026 20:05 con R2022a para `quarc_linux_qdrone2`). No se recompila: es el que ya voló | `00d4d46e7a2e07158690fe98a9b756af` |
| `QD2_DroneStack_MPC.rt-linux_qdrone2` | Se genera en la PC del laboratorio (no va en git) desde `../versiones/R2022a/QD2_DroneStack_MPC.slx` con la carpeta actual de MATLAB aquí. **Recompilado el 29-nov-2026 04:46 en la PC del lab (R2022a, QUARC 4.3) sin descargarlo a ningún dron** (ver `docs/GUIA_BUILD_QUARC_LAB.md` §2.5, opción C), con los pesos horizontales del MPC reajustados tras el primer vuelo MPC, el observador de perturbación horizontal y la estimación del sesgo de actitud (`docs/HALLAZGOS_PC_LAB_23NOV.md`). El de las 02:49 (md5 `a6a1f340…`, pesos viejos) oscilaba y no debe volarse; el de las 04:02 (`49c17ebf…`, pesos nuevos sin observador) voló el hover 9a estable con ~0.11 m de error en x, y el de las 04:26 (`8a426671…`, con observador xy) igual, con ~0.13 m. Tiene que ser de la **misma construcción** que `QD2_MissionCtrl_Dual_MPC` (el dron solo acepta el índice 24 = 2) | `3ca89ed2df17b909485f2dfa5833c111` (29-nov 04:46) |
| `mpc_despegue/QD2_DroneStack_MPC.rt-linux_qdrone2` | **Binario aparte** (dic-2026) con la librería MPC nueva: fase de despegue para despegar en MPC sin PID Backup y feedforward de downwash con lo medido (`docs/HALLAZGOS_PC_LAB_23NOV.md`, 1-dic) y, desde el 3-dic, el **MPC final** (velocidad de referencia, compensación del retardo, freno antes de la pared; HALLAZGOS 3-dic). Se compila en la PC del lab con la carpeta actual en `mpc_despegue` (`docs/GUIA_BUILD_QUARC_LAB.md` §2.5b) para **no sobrescribir** el del crackhead. Lo usa solo la opción 3 de `INICIAR_DUAL.bat`; si no existe, la opción 3 usa el de arriba (despegue en PID Backup) | (anotar al compilar) |

Notas:

- El build del modelo del dron intenta descargarlo al target de su configuración: el Target Manager `tcpip://192.168.2.16:17000` (el `17001` de sus argumentos es la URI **del modelo**, no la del target; con `quarc_run -t` va siempre el `:17000`). Si ese dron no está, el build debería marcar error de conexión **después** de generar el `.rt-linux_qdrone2` (no probado: en la laptop no hay targets de QUARC): revisa que el archivo exista y lánzalo con `quarc_run`.
- Para comprobar el binario PID: `certutil -hashfile QD2_DroneStack_PID_2021a.rt-linux_qdrone2 MD5`.
- Opciones de `quarc_run` (documentación local de QUARC, `%QUARC_DIR%\quarc\doc\quarc_command_line_tools.html`): `-r` descarga y ejecuta, `-D` solo descarga, `-l` solo ejecuta lo ya descargado, `-q` detiene, `-t <URI>` target. La ayuda corta es `quarc_run -?` (no `-h`).
- Los `.rt-*` no se suben a git (van en la copia USB del proyecto).
