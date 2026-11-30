@echo off
REM Doble clic: modo DUAL (2 drones). Al inicio pregunta que volar (la ultima version usada es la opcion por omision)
REM y ajusta version_control de config\estacion_dual.json solo. Estandares del 29-nov: 1 y 2 (docs\ESTANDAR_29NOV.md).
REM 1) PID: tierra QD2_MissionCtrl_Dual_PID_2D + binario PID del Equipo2 (vuelo_162546).
REM 2) CRACKHEAD: tierra QD2_MissionCtrl_Dual_MPC + binarios_dron\QD2_DroneStack_MPC con MPC Mode en PID Backup
REM    TODO el vuelo (vuelo_164516). El switch queda bloqueado: no se pasa a MPC.
REM 3) MPC a bordo (experimental): igual que 2, pero pasando MPC Mode a MPC a mano en HOVER_READY (vuelo_060324).
REM Ver laboratorio\README.md
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0iniciar_lab.ps1" -Modo dual -Elegir
