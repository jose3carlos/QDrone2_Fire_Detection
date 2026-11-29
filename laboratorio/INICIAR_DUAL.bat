@echo off
REM Doble clic: modo DUAL (2 drones), version PID. Volado el 29-nov: mision completa (docs\INFORME_VUELO_DUAL_29NOV.md).
REM Para la version MPC: INICIAR_DUAL_MPC.bat. Ver laboratorio\README.md
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0iniciar_lab.ps1" -Modo dual
