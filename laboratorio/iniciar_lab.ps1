# Lanzador de la PC del laboratorio (Windows PowerShell 5.1). Lo abren INICIAR_EXPLORADOR.bat,
# INICIAR_DUAL.bat (pregunta PID, crackhead o MPC a bordo, -Elegir), DETENER_DRON.bat y DETENER_DUAL.bat. Hace, en orden y preguntando antes de lo que mueve hardware:
#   1) revisiones (Motive, otros modelos QUARC, QUARC Target Manager, puertos)
#   2) modelo de tierra: abre MATLAB R2022a y corre laboratorio\iniciar_tierra_lab.m (build + Monitor & Tune)
#   3) estacion web (web\iniciar_web.bat --fuente simulink) -> abre la UI en el navegador
#   4) quarc_run del dron (binario PID original del Equipo2; en -Modo mpc, binarios_dron\QD2_DroneStack_MPC)
#   5) streamer de la camara por ssh con correr_streamer.sh, en el dron camara.dron (la contrasena la teclea el usuario)
# Nunca prueba el puerto 17000 del dron con una conexion TCP: el Target Manager del dron cierra su
# servicio si alguien conecta y cierra sin hablar QUARC (paso el 23-nov). Al dron solo se le hace ping.
param(
    [ValidateSet('solo', 'dual', 'mpc')][string]$Modo = 'solo',   # mpc = dual con la version MPC (Etapa 9)
    [switch]$Detener,     # solo detiene el stack del dron (quarc_run -q); con -Modo dual, de los drones 1 y 2
    [switch]$Revisar,     # solo revisa y muestra lo que haria; no lanza nada
    [switch]$Elegir,      # dual: pregunta al inicio si se vuela PID, crackhead o MPC a bordo y ajusta version_control
    # Solo con -Modo mpc (tierra MPC). crackhead = estandar del 29-nov 16:45: MPC Mode en PID Backup TODO el vuelo,
    # con el doble clic del switch bloqueado. mpc_a_bordo = MPC a bordo (experimental): con el binario de
    # binarios_dron\mpc_despegue (dic-2026, fase de despegue) se puede despegar en MPC; sin el, el binario del
    # estandar y despegar en PID Backup, pasando a MPC a mano en HOVER_READY (29-nov 06:03). Sin -Variante,
    # -Modo mpc vuela crackhead. El crackhead SIEMPRE usa binarios_dron\QD2_DroneStack_MPC (md5 3ca89ed2...).
    [ValidateSet('crackhead', 'mpc_a_bordo')][string]$Variante = 'crackhead'
)
$ErrorActionPreference = 'Stop'
$lab = $PSScriptRoot
$raiz = Split-Path $lab -Parent
# 29-nov: un solo INICIAR_DUAL.bat para PID y MPC. Con -Elegir (y -Modo dual o mpc) se pregunta la version al
# inicio; la ultima usada (version_control de estacion_dual.json) es la opcion por omision. Lo elegido manda:
# version_control se cambia sin volver a preguntar.
$autoVersion = $false
if ($Elegir -and -not $Detener -and $Modo -ne 'solo') {
    $cfgD = Get-Content (Join-Path $raiz 'config\estacion_dual.json') -Raw -Encoding UTF8 | ConvertFrom-Json
    $ultima = if ($cfgD.version_control) { ([string]$cfgD.version_control).ToUpper() } else { 'PID' }
    $def = if ($ultima -eq 'MPC') { '2' } else { '1' }
    Write-Host ''
    Write-Host '=== Vuelo DUAL: que vas a volar? (estandares del 29-nov: 1 y 2) ===' -ForegroundColor Cyan
    Write-Host '  1) PID        - tierra QD2_MissionCtrl_Dual_PID_2D y el binario PID del Equipo2 (estandar 29-nov 16:25)'
    Write-Host '  2) CRACKHEAD  - tierra QD2_MissionCtrl_Dual_MPC y QD2_DroneStack_MPC con MPC Mode en PID Backup'
    Write-Host '                  TODO el vuelo: el PID del Equipo2 con la logica de mision MPC (estandar 29-nov 16:45)'
    Write-Host '  3) MPC a bordo - lo mismo que 2, pero pasando MPC Mode a MPC a mano (experimental). Con el binario de'
    Write-Host '                  binarios_dron\mpc_despegue (dic-2026) se puede pasar antes de Takeoff; sin el, en HOVER_READY'
    if ($Revisar) { $r = $def; Write-Host ('[revisar] se elegiria ' + $def + ' (la ultima usada: ' + $ultima + ')') -ForegroundColor DarkGray }
    else { $r = Read-Host ('Escribe 1, 2 o 3 y Enter (solo Enter = ' + $def + ', la ultima usada: ' + $ultima + ')') }
    if ([string]::IsNullOrWhiteSpace($r)) { $r = $def }
    switch ($r.Trim()) {
        '1' { $Modo = 'dual' }
        '2' { $Modo = 'mpc'; $Variante = 'crackhead' }
        '3' { $Modo = 'mpc'; $Variante = 'mpc_a_bordo' }
        default { Write-Host ('Opcion no valida: ' + $r) -ForegroundColor Red; Read-Host 'Enter para salir'; exit 1 }
    }
    Write-Host ('Elegido: ' + $(if ($Modo -ne 'mpc') { 'PID' } elseif ($Variante -eq 'crackhead') { 'CRACKHEAD (version MPC en PID Backup todo el vuelo)' } else { 'MPC a bordo' })) -ForegroundColor Green
    $autoVersion = $true
}
# Lo que se vuela, para la tierra (iniciar_tierra_lab) y la caja negra de la estacion (--variante).
$varVuelo = if ($Modo -eq 'mpc') { $Variante } elseif ($Modo -eq 'dual') { 'pid' } else { '' }
$argTierra = if ($Modo -eq 'mpc' -and $Variante -eq 'crackhead') { 'crackhead' } else { $Modo }
$esDual = ($Modo -eq 'dual' -or $Modo -eq 'mpc')   # mpc tambien es dual: 2 drones y config\estacion_dual.json
$cfgPath = if ($esDual) { Join-Path $raiz 'config\estacion_dual.json' } else { Join-Path $raiz 'config\estacion.json' }
$cfg = Get-Content $cfgPath -Raw -Encoding UTF8 | ConvertFrom-Json
$matlab = 'C:\Program Files\MATLAB\R2022a\bin\matlab.exe'
$quarcDir = [Environment]::GetEnvironmentVariable('QUARC_DIR', 'Machine')
if (-not $quarcDir) { $quarcDir = 'C:\Program Files\Quanser\QUARC\' }
$quarcRun = Join-Path $quarcDir 'quarc_run.exe'
$binDir = Join-Path $raiz 'simulink_qdrone2\binarios_dron'
$binDron = 'QD2_DroneStack_PID_2021a.rt-linux_qdrone2'
# version_control (28-nov): estacion_dual.json la comparten el dual PID (_PID_2D) y el MPC (_MPC). -Modo dual
# levanta el PID y -Modo mpc el MPC (29-nov); si version_control no coincide con el modo, pregunta y la cambia.
# Para detener, el binario MPC si el modo es mpc o la config dice MPC.
$verCfg = if ($cfg.version_control) { ([string]$cfg.version_control).ToUpper() } else { 'PID' }
$verModo = if ($Modo -eq 'mpc') { 'MPC' } else { 'PID' }
if ($Modo -eq 'mpc' -or ($Detener -and $verCfg -eq 'MPC')) { $binDron = 'QD2_DroneStack_MPC.rt-linux_qdrone2' }
# MPC a bordo con fase de despegue (dic-2026): binario aparte, compilado en binarios_dron\mpc_despegue
# (GUIA_BUILD_QUARC_LAB 2.5b) con el mismo nombre de archivo, para no pisar el del crackhead. Si todavia no
# existe, la opcion 3 sigue con el binario del estandar (despegue en PID Backup, como el 29-nov 06:03).
$mpcDespegue = $false
if ($Modo -eq 'mpc' -and $Variante -eq 'mpc_a_bordo' -and -not $Detener) {
    $binDirDesp = Join-Path $binDir 'mpc_despegue'
    if (Test-Path (Join-Path $binDirDesp $binDron)) { $binDir = $binDirDesp; $mpcDespegue = $true }
}
$mdlTierra = switch ($Modo) { 'mpc' { 'QD2_MissionCtrl_Dual_MPC' } 'dual' { 'QD2_MissionCtrl_Dual_PID_2D' } default { 'QD2_MissionCtrl_Dual_PID' } }
$ipPc = if ($cfg.red.ip_pc) { $cfg.red.ip_pc } else { '192.168.2.11' }
$puertoWeb = if ($cfg.red.puerto_web) { [int]$cfg.red.puerto_web } else { 8080 }

# drones a lanzar: solo -> mision.dron_solo (1 por defecto); dual -> 1 y 2
$drones = @()
if ($esDual) { $ids = 1, 2 } else { $ids = @($(if ($cfg.mision.dron_solo) { [int]$cfg.mision.dron_solo } else { 1 })) }
foreach ($i in $ids) {
    $ip = $cfg.red."ip_dron$i"
    $pt = $cfg.red."puerto_dron$i"
    $drones += [pscustomobject]@{ Id = $i; Ip = $ip; Puerto = $(if ($pt) { [int]$pt } else { 18000 + $i }) }
}

function Escribir-Titulo($t) { Write-Host ''; Write-Host ('=== ' + $t + ' ===') -ForegroundColor Cyan }
function Preguntar($t) { if ($Revisar) { Write-Host ('[revisar] ' + $t + ' -> se responderia aqui') -ForegroundColor DarkGray; return $false }; $r = Read-Host ($t + ' (S/N)'); return ($r -match '^[sS]') }
function Escuchando($puertos) {
    $l = Get-NetTCPConnection -State Listen -ErrorAction SilentlyContinue | Where-Object { $puertos -contains $_.LocalPort }
    return @($l | Select-Object -ExpandProperty LocalPort -Unique)
}
function Comando-Dron($d) {
    return @('-r', '-t', "tcpip://$($d.Ip):17000", $binDron, '-uri', "tcpip://$($d.Ip):17001?retries=10", '-URI_Host', "tcpip://${ipPc}:$($d.Puerto)")
}

# ------------------------------------------------------------------ detener el dron
if ($Detener) {
    Escribir-Titulo ('Detener el stack ' + $(if ($esDual) { 'de los dos drones' } else { 'del dron ' + $drones[0].Id }))
    Write-Host 'Solo con el dron EN EL PISO. Si esta en el aire: Takeoff/Land abajo o LAND ALL primero.' -ForegroundColor Yellow
    if (-not (Preguntar $(if ($esDual) { 'Los dos drones estan en el piso?' } else { 'El dron esta en el piso?' }))) { Write-Host 'Cancelado.'; if (-not $Revisar) { Read-Host 'Enter para cerrar' }; exit 0 }
    Push-Location $binDir
    try {
        foreach ($d in $drones) {
            if (-not $d.Ip) { Write-Host ("Dron {0} sin IP (red.ip_dron{0}): NO se detiene; usa 'Detener' de ese dron en Conexiones." -f $d.Id) -ForegroundColor Yellow; continue }
            Write-Host ("quarc_run -q dron {0} ({1})" -f $d.Id, $d.Ip)
            & $quarcRun -q -t "tcpip://$($d.Ip):17000" $binDron
        }
    } finally { Pop-Location }
    Read-Host 'Listo. Enter para cerrar'
    exit 0
}

# ------------------------------------------------------------------ 1) revisiones
Escribir-Titulo ("Lanzador QDrone 2 - modo " + $Modo + $(if ($Modo -eq 'mpc') { ' / ' + $Variante } else { '' }) + " (" + (Split-Path $cfgPath -Leaf) + ")")
if ($verCfg -ne $verModo) {
    Write-Host ('version_control = ' + $verCfg + ' en ' + (Split-Path $cfgPath -Leaf) + ', pero el modo ' + $Modo + ' vuela ' + $verModo + '.') -ForegroundColor Yellow
    if ($Modo -eq 'solo') {
        Write-Host 'El solo explorador solo existe en PID: pon la version PID en la pestana Mision de config\estacion.json.' -ForegroundColor Red
        if (-not $Revisar) { Read-Host 'Enter para salir'; exit 1 }
    } elseif (($autoVersion -and -not $Revisar) -or (Preguntar ('Cambiar version_control a ' + $verModo + ' en ' + (Split-Path $cfgPath -Leaf) + '?'))) {
        if ($autoVersion) { Write-Host ('Se cambia version_control a ' + $verModo + ' (lo elegiste al inicio).') }
        # Con la clase Config de la estacion, para no cambiar el formato del archivo (las pruebas lo comparan).
        $py = Join-Path $env:USERPROFILE '.venvs\qd2_web\Scripts\python.exe'
        Push-Location (Join-Path $raiz 'web')
        try { & $py -c ("import sys; sys.path.insert(0, '.'); from app.config import Config; Config(r'" + $cfgPath + "').update({'version_control': '" + $verModo + "'})") } finally { Pop-Location }
        $cfg = Get-Content $cfgPath -Raw -Encoding UTF8 | ConvertFrom-Json
        $verCfg = ([string]$cfg.version_control).ToUpper()
        Write-Host ('version_control = ' + $verCfg) -ForegroundColor Green
    }
    if ($verCfg -ne $verModo -and -not $Revisar) { Write-Host 'Sin cambiar version_control no se lanza (la estacion rechazaria START).' -ForegroundColor Red; Read-Host 'Enter para salir'; exit 1 }
}
if ($Modo -eq 'mpc' -and -not (Test-Path (Join-Path $binDir $binDron))) {
    Write-Host ('Falta ' + $binDron + ' en simulink_qdrone2\binarios_dron: compilalo antes (GUIA_BUILD_QUARC_LAB 2.5, sin descargarlo al dron).') -ForegroundColor Red
    if (-not $Revisar) { Read-Host 'Enter para salir'; exit 1 }
}
# Estandar del 29-nov (docs\ESTANDAR_29NOV.md): binarios y calibracion con los que volaron los vuelos de las 16:25 y
# 16:45. Un md5 distinto no bloquea (puede ser un build nuevo a proposito), pero deja de ser el estandar.
$md5Estandar = @{ 'QD2_DroneStack_PID_2021a.rt-linux_qdrone2' = '00d4d46e7a2e07158690fe98a9b756af';
                  'QD2_DroneStack_MPC.rt-linux_qdrone2'       = '3ca89ed2df17b909485f2dfa5833c111' }
if ($esDual) {
    $rb = Join-Path $binDir $binDron
    if (Test-Path $rb) {
        $md5b = (Get-FileHash $rb -Algorithm MD5).Hash.ToLower()
        if ($mpcDespegue) {
            # No es el estandar a proposito: no se compara ni se pregunta, solo se registra cual vuela.
            if ($md5b -eq $md5Estandar[$binDron]) {
                Write-Host ('OJO: binarios_dron\mpc_despegue tiene el binario del estandar 29-nov (md5 ' + $md5b.Substring(0, 8) + '...), sin la fase de despegue: despega en PID Backup.') -ForegroundColor Yellow
                $mpcDespegue = $false
            } else {
                Write-Host ('Binario del dron: mpc_despegue\' + $binDron + ' (MPC con fase de despegue, md5 ' + $md5b + '). No es el estandar; el del crackhead no se toca.') -ForegroundColor Green
            }
        }
        elseif ($md5b -eq $md5Estandar[$binDron]) { Write-Host ('Binario del dron: ' + $binDron + ' = el del estandar 29-nov (md5 ' + $md5b.Substring(0, 8) + '...)') -ForegroundColor Green }
        else {
            Write-Host ('OJO: ' + $binDron + ' tiene md5 ' + $md5b + ', no el del estandar 29-nov (' + $md5Estandar[$binDron] + ').') -ForegroundColor Yellow
            if ($Modo -eq 'mpc') { Write-Host '  La tierra QD2_MissionCtrl_Dual_MPC debe ser de la misma construccion (alerta 10 si no).' -ForegroundColor Yellow }
            if (-not $Revisar -and -not (Preguntar 'Seguir con este binario (ya no es el estandar)?')) { Read-Host 'Enter para salir'; exit 1 }
        }
    }
    $rcal = [string]$cfg.optitrack.archivo_cal
    if ($rcal -and -not [IO.Path]::IsPathRooted($rcal) -and $cfg.optitrack.carpeta) { $rcal = Join-Path ([string]$cfg.optitrack.carpeta) $rcal }
    if (-not $rcal) { Write-Host 'Calibracion OptiTrack: la del proyecto de Motive (optitrack.archivo_cal vacio).' -ForegroundColor Yellow }
    elseif (Test-Path -LiteralPath $rcal) {
        $ical = Get-Item -LiteralPath $rcal
        Write-Host ('Calibracion OptiTrack: ' + $ical.Name + ' (md5 ' + (Get-FileHash -LiteralPath $rcal -Algorithm MD5).Hash.ToLower() + ', ' + $ical.LastWriteTime.ToString('yyyy-MM-dd HH:mm') + ')') -ForegroundColor Green
        Write-Host '  Si alguien recalibro despues del 29-nov 13:43, el md5 o la fecha cambian: ver docs\ESTANDAR_29NOV.md (Rastreo).' -ForegroundColor DarkGray
    } else { Write-Host ('Calibracion OptiTrack: NO existe ' + $rcal + ' (el preflight lo marca como falla).') -ForegroundColor Red }
}
$tm = Get-CimInstance Win32_Service -Filter "Name='QUARC Target Manager'" -ErrorAction SilentlyContinue
if (-not $tm -or $tm.State -ne 'Running' -or -not (Escuchando @(17000))) {
    Write-Host 'El QUARC Target Manager de esta PC no escucha en 17000. En PowerShell como ADMINISTRADOR:' -ForegroundColor Red
    Write-Host '  Restart-Service -Name "QUARC Target Manager" -Force'
    if (-not $Revisar) { Read-Host 'Enter para salir'; exit 1 }
} else { Write-Host 'QUARC Target Manager: OK (17000)' -ForegroundColor Green }

while (Get-Process Motive -ErrorAction SilentlyContinue) {
    Write-Host 'Motive esta abierto: el bloque OptiTrack de tierra no puede usar las camaras. Cierralo.' -ForegroundColor Yellow
    if ($Revisar) { break }
    Read-Host 'Enter cuando Motive este cerrado'
}

$hijos = @()
if ($tm) { $hijos = @(Get-CimInstance Win32_Process | Where-Object { $_.ParentProcessId -eq $tm.ProcessId -and $_.Name -ne 'conhost.exe' }) }

# ------------------------------------------------------------------ 1b) limpieza (29-nov)
# Cada lanzamiento arranca limpio: se cierran solos el modelo de tierra que haya quedado corriendo (de cualquier
# modo), todos los MATLAB abiertos, la estacion web y los quarc_run colgados de esta PC. Asi el MATLAB que abre
# este lanzador es el unico y compila el Simulink del modo pedido. Seguridad: si la estacion ve un dron en el aire
# (z > 0.2 m y rastreado) no se cierra nada. Lo que no se haya guardado en esos MATLAB se pierde.
Escribir-Titulo 'Limpieza: cerrar lo que quedo abierto'
$urlEst = "http://127.0.0.1:$puertoWeb"
$enAire = @()
if ((Escuchando @($puertoWeb)).Count) {
    try {
        $e0 = Invoke-RestMethod "$urlEst/api/estado" -TimeoutSec 5
        foreach ($pd in $e0.tel.drones.PSObject.Properties) {
            if ($pd.Value.tracked -and [double]$pd.Value.z -gt 0.2) { $enAire += $pd.Name }
        }
    } catch { }
}
if ($enAire.Count) {
    Write-Host ('Dron(es) ' + ($enAire -join ', ') + ' en el aire segun la estacion: NO se cierra nada. Aterriza (LAND ALL) y vuelve a correr este lanzador.') -ForegroundColor Red
    if (-not $Revisar) { Read-Host 'Enter para salir'; exit 1 }
}
$dirTierra = Join-Path $raiz 'simulink_qdrone2\versiones\R2022a'
$modsTierra = @($hijos | Where-Object { $_.Name -like 'QD2_MissionCtrl*' })
$mls = @(Get-Process MATLAB -ErrorAction SilentlyContinue)
$est = @(Get-CimInstance Win32_Process | Where-Object { ($_.Name -match '^(python|cmd)\.exe$') -and ($_.CommandLine -match 'app\.server|iniciar_web\.bat') })
$qrs = @(Get-Process quarc_run -ErrorAction SilentlyContinue)
if (-not ($modsTierra.Count + $mls.Count + $est.Count + $qrs.Count)) { Write-Host 'Nada que cerrar.' -ForegroundColor Green }
foreach ($m in $modsTierra) {
    if ($Revisar) { Write-Host ('[revisar] detendria el modelo de tierra ' + $m.Name + ' (quarc_run -q)') -ForegroundColor DarkGray; continue }
    Write-Host ('Deteniendo el modelo de tierra ' + $m.Name + '...')
    Push-Location $dirTierra
    try { & $quarcRun -q -t 'tcpip://localhost:17000' $m.Name } catch { } finally { Pop-Location }
    $lim = (Get-Date).AddSeconds(20)
    while ((Get-Process -Id $m.ProcessId -ErrorAction SilentlyContinue) -and (Get-Date) -lt $lim) { Start-Sleep -Milliseconds 500 }
    if (Get-Process -Id $m.ProcessId -ErrorAction SilentlyContinue) {
        try { Stop-Process -Id $m.ProcessId -Force -ErrorAction Stop } catch {
            Write-Host ('No se pudo detener ' + $m.Name + ': Stop en la bandeja de QUARC, o en PowerShell como ADMINISTRADOR: Stop-Process -Id ' + $m.ProcessId + ' -Force') -ForegroundColor Red
            Read-Host 'Enter cuando este detenido'
        }
    }
}
if ($mls.Count) {
    if ($Revisar) { Write-Host ('[revisar] cerraria ' + $mls.Count + ' MATLAB (PID ' + (($mls | ForEach-Object { $_.Id }) -join ', ') + ')') -ForegroundColor DarkGray }
    else {
        Write-Host ('Cerrando ' + $mls.Count + ' MATLAB abierto(s)...')
        $mls | ForEach-Object { Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue }
        Start-Sleep -Seconds 2
    }
}
if ($est.Count) {
    if ($Revisar) { Write-Host ('[revisar] cerraria la estacion web (' + $est.Count + ' procesos)') -ForegroundColor DarkGray }
    else { Write-Host 'Cerrando la estacion web anterior...'; $est | ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue } }
}
if ($qrs.Count) {
    if ($Revisar) { Write-Host ('[revisar] cerraria ' + $qrs.Count + ' quarc_run colgado(s) de esta PC') -ForegroundColor DarkGray }
    else { $qrs | ForEach-Object { Stop-Process -Id $_.Id -Force -ErrorAction SilentlyContinue } }
}
if (-not $Revisar) {
    $lim = (Get-Date).AddSeconds(15)
    while ((Escuchando @(18001, 18002, [int]$cfg.red.puerto_puente, $puertoWeb)).Count -and (Get-Date) -lt $lim) { Start-Sleep -Milliseconds 500 }
    $hijos = @()
    if ($tm) { $hijos = @(Get-CimInstance Win32_Process | Where-Object { $_.ParentProcessId -eq $tm.ProcessId -and $_.Name -ne 'conhost.exe' }) }
}
$ajenos = @($hijos | Where-Object { $_.Name -notlike 'QD2_MissionCtrl*' })
if ($ajenos.Count) {
    Write-Host 'OJO: hay otros modelos QUARC corriendo (pueden tener las camaras OptiTrack o los puertos):' -ForegroundColor Yellow
    $ajenos | ForEach-Object { Write-Host ("  {0} (PID {1})" -f $_.Name, $_.ProcessId) }
    Write-Host '  Detenlos (bandeja de QUARC -> Stop, o Stop-Process como administrador) antes de seguir.'
    if (-not $Revisar) { Read-Host 'Enter para seguir' }
}

# ------------------------------------------------------------------ 2) modelo de tierra
Escribir-Titulo 'Modelo de tierra'
$puertosTierra = @(18001, 18002, [int]$cfg.red.puerto_puente | Where-Object { $_ })
$ya = Escuchando $puertosTierra
if ($ya.Count -eq $puertosTierra.Count) {
    Write-Host ('Ya esta corriendo (escuchan ' + ($ya -join ', ') + '). No se toca.') -ForegroundColor Green
    # Los puertos son los mismos en solo, dual y mpc: revisar que el modelo del Target Manager sea el del modo pedido.
    $nuestros = @($hijos | Where-Object { $_.Name -like 'QD2_MissionCtrl_Dual_*' })
    $correcto = @($nuestros | Where-Object { [IO.Path]::GetFileNameWithoutExtension($_.Name) -eq $mdlTierra })
    if ($nuestros.Count -and -not $correcto.Count) {
        Write-Host ('OJO: el modelo que corre (' + (($nuestros | ForEach-Object { $_.Name }) -join ', ') + ') no es el del modo ' + $Modo + ' (' + $mdlTierra + '). Detenlo (Stop en Simulink) y vuelve a correr este lanzador.') -ForegroundColor Yellow
        if (-not $Revisar) { Read-Host 'Enter para seguir de todos modos (o cierra esta ventana)' }
    }
} else {
    $mlAbierto = @(Get-Process MATLAB -ErrorAction SilentlyContinue)
    if ($mlAbierto.Count) {
        Write-Host 'Ya hay un MATLAB abierto. Opcion A: en SU consola escribe:' -ForegroundColor Yellow
        Write-Host ("  cd('" + $lab + "'); iniciar_tierra_lab('" + $argTierra + "')")
        Write-Host 'Opcion B: abrir otro MATLAB desde aqui.'
    }
    if (-not $mlAbierto.Count -or (Preguntar 'Abrir un MATLAB nuevo y arrancar tierra desde aqui?')) {
        if ($Revisar) {
            Write-Host ('[revisar] abriria: "' + $matlab + '" -r "cd(''' + $lab + '''); iniciar_tierra_lab(''' + $argTierra + ''')"') -ForegroundColor DarkGray
        } else {
            Write-Host 'Abriendo MATLAB R2022a. Si sale "QUARC Tip of the Day", cierrala para que siga.'
            # La sentencia va ENTRE COMILLAS DOBLES: Start-Process (PS 5.1) une la lista con espacios sin
            # comillas y MATLAB recibiria "cd('...');" e "iniciar_tierra_lab(...)" como dos argumentos
            # (-r solo toma el primero: hace el cd y se queda en el prompt).
            Start-Process -FilePath $matlab -ArgumentList @('-r', ('"cd(''' + $lab + '''); iniciar_tierra_lab(''' + $argTierra + ''')"'))
        }
    }
    if (-not $Revisar) {
        Write-Host ('Esperando a que escuchen ' + ($puertosTierra -join ', ') + ' (hasta 10 min)...')
        $limite = (Get-Date).AddMinutes(10)
        while ((Escuchando $puertosTierra).Count -lt $puertosTierra.Count) {
            if ((Get-Date) -gt $limite) {
                Write-Host 'No arranco el modelo de tierra. Revisa la consola de MATLAB; si esta en el prompt, escribe en ella:' -ForegroundColor Red
                Write-Host ("  cd('" + $lab + "'); iniciar_tierra_lab('" + $argTierra + "')")
                Read-Host 'Enter para salir'; exit 1
            }
            Start-Sleep -Seconds 5
            Write-Host -NoNewline '.'
        }
        Write-Host ''
        Write-Host 'Modelo de tierra corriendo.' -ForegroundColor Green
    }
}

# ------------------------------------------------------------------ 3) estacion web
Escribir-Titulo 'Estacion web'
$url = "http://127.0.0.1:$puertoWeb"
if ((Escuchando @($puertoWeb)).Count) {
    Write-Host ('La estacion ya corre en ' + $url + '. Abro la UI.') -ForegroundColor Green
    try {
        $e = Invoke-RestMethod "$url/api/estado" -TimeoutSec 5
        if ($e.modo.config.modo -and $e.modo.config.modo -ne $(if ($esDual) { 'dual' } else { 'solo_explorador' })) {
            Write-Host ('OJO: esa estacion esta en modo ' + $e.modo.config.modo + '. Cierrala y vuelve a correr este lanzador.') -ForegroundColor Yellow
        }
    } catch { }
    if (-not $Revisar) { Start-Process $url }
} else {
    $argsWeb = '--fuente simulink'
    if ($esDual) { $argsWeb += ' --config "' + $cfgPath + '"' }
    if ($varVuelo) { $argsWeb += ' --variante ' + $varVuelo }   # queda en la cabecera de la caja negra
    $bat = Join-Path $raiz 'web\iniciar_web.bat'
    if ($Revisar) { Write-Host ('[revisar] abriria otra ventana: "' + $bat + '" ' + $argsWeb) -ForegroundColor DarkGray }
    else {
        # Par de comillas EXTERIOR: con mas de dos comillas en la linea (dual: --config "<ruta>"), cmd /k quita la
        # primera y la ultima; sin el par extra partiria el nombre del .bat y no correria nada.
        Start-Process -FilePath 'cmd.exe' -ArgumentList @('/k', ('""' + $bat + '" ' + $argsWeb + '"'))
        Write-Host ('Estacion arrancando en otra ventana; la UI se abre sola en ' + $url + '.') -ForegroundColor Green
    }
}

# ------------------------------------------------------------------ 4) dron(es)
foreach ($d in $drones) {
    Escribir-Titulo ("Dron " + $d.Id)
    if (-not $d.Ip) { Write-Host ("Sin IP: pon red.ip_dron{0} en la pestana Conexiones." -f $d.Id) -ForegroundColor Yellow; continue }
    $vivo = Test-Connection $d.Ip -Count 2 -Quiet -ErrorAction SilentlyContinue
    Write-Host ("{0}: ping {1}" -f $d.Ip, $(if ($vivo) { 'OK' } else { 'SIN RESPUESTA (prendelo y espera 2-3 min)' }))
    $cmd = Comando-Dron $d
    Write-Host ('quarc_run ' + ($cmd -join ' ')) -ForegroundColor DarkGray
    Write-Host 'Antes: dron en su home EN EL PISO, switches Arm / Takeoff-Land / E-Stop ABAJO.'
    if (Preguntar ("Lanzar el stack del dron {0} ahora?" -f $d.Id)) {
        Push-Location $binDir
        try { & $quarcRun @cmd } finally { Pop-Location }
        Write-Host 'Si dice "remote peer refused" en :17000: en el dron (ssh) "sudo systemctl restart quarc_target_manager" y vuelve a correr esto.' -ForegroundColor DarkGray
    }
}

# ------------------------------------------------------------------ 5) camara
# La camara va en el dron camara.dron (de ahi toma el video la estacion), no en el primero de la lista.
# correr_streamer.sh (no python3 directo): deja el streamer en segundo plano, sobrevive al cierre de ssh y lo
# relanza si termina (codigo 3/4 cuando la camara se cuelga o no da frames). Regresa de inmediato; si ya
# corre, solo dice "Ya corre".
$idCam = if ($cfg.camara.dron) { [int]$cfg.camara.dron } else { 1 }
$ipCam = $cfg.red."ip_dron$idCam"
$puertoVideo = if ($cfg.red.puerto_video) { [int]$cfg.red.puerto_video } else { 18800 }
Escribir-Titulo ("Camara del explorador (dron " + $idCam + ", camara.dron)")
if (-not $ipCam) {
    Write-Host ("Sin IP: pon red.ip_dron{0} en la pestana Conexiones." -f $idCam) -ForegroundColor Yellow
} else {
    $ssh = 'ssh nvidia@' + $ipCam + ' "bash ~/correr_streamer.sh --camara auto --puerto ' + $puertoVideo + '"'
    Write-Host ('Antes (una vez): scp web/drone/qdrone2_camera_streamer.py web/drone/correr_streamer.sh nvidia@' + $ipCam + ':~/') -ForegroundColor DarkGray
    Write-Host $ssh -ForegroundColor DarkGray
    Write-Host 'Si el dron tiene mas de una RealSense, agrega --serie <serie> (Etapa 5 de la checklist).' -ForegroundColor DarkGray
    if (Preguntar 'Lanzar el streamer de la camara en otra ventana (pide la contrasena del dron)?') {
        Start-Process -FilePath 'powershell.exe' -ArgumentList @('-NoExit', '-Command', $ssh)
    }
    Write-Host ('Ver que arranco: ssh nvidia@' + $ipCam + ' "bash ~/correr_streamer.sh --estado"   (--detener lo para)') -ForegroundColor DarkGray
}

Escribir-Titulo 'Emergencias'
Write-Host '- Takeoff/Land ABAJO = aterrizaje ordenado (funciona aunque caiga la estacion o la red).'
Write-Host '- UI: ABORT (regresa a home) o LAND ALL. Sin estacion o red -> PAUSED (hover) en 1 s.'
Write-Host '- E-Stop corta motores: el dron CAE. Nunca bajar Arm para aterrizar ni Stop de tierra en el aire.'
Write-Host '- auto_land = false: al terminar, el dron espera en hover hasta LAND ALL.'
if ($Modo -eq 'mpc' -and $Variante -eq 'crackhead') {
    Write-Host '- CRACKHEAD (estandar 29-nov 16:45): MPC Mode queda en PID Backup TODO el vuelo. iniciar_tierra_lab lo fija antes del build, le quita el InitFcn (en memoria) y bloquea su doble clic. NO lo cambies.' -ForegroundColor Green
    Write-Host '- Se apila con dz = 0.80 m exactos y sin compensar el downwash (el respondedor bajo 0.12 m el 29-nov): homes a >= 1.4 m, como en el estandar.'
    Write-Host '- Revisa en Simulink que MPC Mode diga PID Backup antes de START. Si la tierra se reinicio sin este lanzador, vuelve a correrlo.'
    Write-Host '- En la tarjeta de cada dron: FSM a bordo 1 IDLE, sin alerta 10 y bateria visible (no despegar con menos de ~15.5 V).'
} elseif ($Modo -eq 'mpc' -and $mpcDespegue) {
    Write-Host '- MPC a bordo CON FASE DE DESPEGUE (dic-2026, experimental, binarios_dron\mpc_despegue): MPC Mode arranca en PID Backup. Para despegar en MPC, pasalo a MPC en Simulink ANTES de Takeoff (primeras pruebas: un dron, manual, en (0, 0), con la mano en el switch). Si oscila, regresalo a PID Backup.' -ForegroundColor Yellow
    Write-Host '- Despues del vuelo: en ...RespuestaMPC.mat, mpc_status = 0 desde FSM 4 confirma que despego el MPC (4 = PID Backup).' -ForegroundColor Yellow
    Write-Host '- Si relanzas un dron a mano (comandos de Conexiones), hazlo desde binarios_dron\mpc_despegue: desde binarios_dron lanzarias el del estandar, sin fase de despegue.' -ForegroundColor Yellow
    Write-Host '- Con MPC a bordo el explorador va mas lento y se apilan mas tiempo (29-nov 06:03: 12.7 s apilados, dz 0.70 m). No es el estandar.' -ForegroundColor Yellow
    Write-Host '- En la tarjeta de cada dron: FSM a bordo 1 IDLE, sin alerta 10 y bateria visible (no despegar con menos de ~15.5 V).'
} elseif ($Modo -eq 'mpc') {
    Write-Host '- MPC a bordo (experimental): iniciar_tierra_lab deja MPC Mode en PID Backup al arrancar y le quita el InitFcn (en memoria). Despega asi y pasalo a MPC a mano con los dos drones en HOVER_READY. Revisa en Simulink que diga PID Backup antes de START.' -ForegroundColor Yellow
    Write-Host '- Este es el binario del estandar 29-nov (sin fase de despegue): NO despegues en MPC. Para despegar en MPC hay que compilar binarios_dron\mpc_despegue (GUIA_BUILD_QUARC_LAB 2.5b).' -ForegroundColor Yellow
    Write-Host '- Con MPC a bordo el explorador va mas lento y se apilan mas tiempo (29-nov 06:03: 12.7 s apilados, dz 0.70 m). No es el estandar.' -ForegroundColor Yellow
    Write-Host '- En la tarjeta de cada dron: FSM a bordo 1 IDLE, sin alerta 10 y bateria visible (no despegar con menos de ~15.5 V).'
}
if ($esDual) {
    Write-Host '- Al terminar, con los dos drones en el piso: DETENER_DUAL.bat (o "Detener" de cada dron en Conexiones) y luego Stop en Simulink.'
} else {
    Write-Host '- Al terminar, con el dron en el piso: DETENER_DRON.bat y luego Stop en Simulink.'
}
if (-not $Revisar) { Read-Host 'Enter para cerrar esta ventana (lo demas sigue corriendo)' }
