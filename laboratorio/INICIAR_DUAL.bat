@echo off
REM Doble clic: modo DUAL (2 drones), version PID o MPC. Al inicio pregunta cual volar: 1) PID o 2) MPC
REM (la ultima usada es la opcion por omision) y ajusta version_control de config\estacion_dual.json solo.
REM PID: tierra QD2_MissionCtrl_Dual_PID_2D + binario PID del Equipo2 (mision completa el 29-nov).
REM MPC: tierra QD2_MissionCtrl_Dual_MPC + binarios_dron\QD2_DroneStack_MPC (despegar en PID Backup y
REM pasar a MPC en hover; mision completa con MPC el 29-nov). Ver laboratorio\README.md
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0iniciar_lab.ps1" -Modo dual -Elegir
