@echo off
REM Doble clic: modo DUAL con la version MPC (Etapa 9 de la checklist). Tierra QD2_MissionCtrl_Dual_MPC y
REM binario QD2_DroneStack_MPC en los dos drones; config\estacion_dual.json con version_control = MPC
REM (si no, pregunta y la cambia). Antes: compilar binarios_dron\QD2_DroneStack_MPC.rt-linux_qdrone2
REM (GUIA_BUILD_QUARC_LAB 2.5). Para volver al dual PID: INICIAR_DUAL.bat (pregunta y regresa la version a PID).
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0iniciar_lab.ps1" -Modo mpc
