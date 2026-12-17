# Lanza el bot de Telegram (rosbot_telegram_ai) en Windows con ROS 2 Humble de pixi.
# El resto (drivers, SLAM, Nav2) corre en el robot.
# Uso:  powershell -ExecutionPolicy Bypass -File lanzar_bot_windows.ps1 [-RobotIp 1.2.3.4]
param(
    [string]$RobotIp = '',
    [string]$RobotHost = 'ubuntu'
)
$ErrorActionPreference = 'Stop'
$ws   = $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
if (-not (Test-Path $pixi)) { throw "Falta pixi. Instálalo con:  iwr -useb https://pixi.sh/install.ps1 | iex" }
# Entorno de ROS 2 Humble: el de windows\pixi.toml (se instala solo la primera vez, ~2 GB).
# Si ya hay uno instalado fuera del repo (ROSBOT_PIXI_MANIFEST o ..\..\..\ros2win), se reutiliza.
$man = $env:ROSBOT_PIXI_MANIFEST
if (-not $man) {
    $viejo = Join-Path $ws '..\..\..\ros2win\pixi.toml'
    $man = if (Test-Path $viejo) { $viejo } else { Join-Path $ws 'windows\pixi.toml' }
}

# 1. IP del robot: por nombre o, si no, la IP habitual en el hotspot. Espera hasta 5 min.
if (-not $RobotIp) {
    Write-Host "Buscando al robot '$RobotHost' en la red..."
    $fin = (Get-Date).AddMinutes(5)
    while (-not $RobotIp -and (Get-Date) -lt $fin) {
        try {
            $RobotIp = ([System.Net.Dns]::GetHostAddresses($RobotHost) |
                        ? AddressFamily -eq 'InterNetwork' | Select -First 1).IPAddressToString
        } catch { }
        if (-not $RobotIp -and (Test-Connection 10.241.228.33 -Count 1 -Quiet)) { $RobotIp = '10.241.228.33' }
        if (-not $RobotIp) { Start-Sleep 5 }
    }
}
if (-not $RobotIp) { throw "No encuentro al robot '$RobotHost'. ¿Está encendido y en la misma Wi-Fi (hotspot del POCO)? Pasa -RobotIp x.x.x.x" }

# 2. IP local de la interfaz por la que se llega al robot
$local = (Find-NetRoute -RemoteIPAddress $RobotIp | ? IPAddress | Select -First 1).IPAddress
Write-Host "Robot: $RobotIp   |   Este PC: $local"
if (-not (Test-Connection $RobotIp -Count 1 -Quiet)) { Write-Warning "El robot no responde al ping." }

# 3. Mismo DDS que el robot (launch_rosbot.sh): Cyclone, dominio 0
$xml = "<CycloneDDS><Domain><General><Interfaces><NetworkInterface address=`"$local`"/></Interfaces>" +
       # Multicast sólo para descubrirse: el hotspot del móvil pierde los datos grandes
       # (lidar, cámara) si el robot los manda por multicast; así llegan directos.
       "<AllowMulticast>spdp</AllowMulticast>" +
       "<MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1280B</FragmentSize></General>" +
       "<Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>" +
       "<Peers><Peer address=`"$RobotIp`"/></Peers></Discovery></Domain></CycloneDDS>"
$env:CYCLONEDDS_URI     = $xml
$env:ROS_DOMAIN_ID      = '0'
$env:ROS_LOCALHOST_ONLY = '0'
$env:RMW_IMPLEMENTATION = 'rmw_cyclonedds_cpp'
$env:PYTHONUTF8         = '1'
$env:PYTHONUNBUFFERED   = '1'
# faster-whisper (notas de voz) trae su propio OpenMP y choca con el de conda.
$env:KMP_DUPLICATE_LIB_OK = 'TRUE'

# 4. Claude Code que trae la extensión de VS Code (ya con sesión iniciada)
$claude = Get-ChildItem "$env:USERPROFILE\.vscode\extensions\anthropic.claude-code-*\resources\native-binary\claude.exe" -ErrorAction SilentlyContinue |
          Sort-Object LastWriteTime -Descending | Select -First 1
if (-not $claude) { throw 'No encuentro claude.exe de la extensión de Claude Code para VS Code.' }

# 5. Compilar si hace falta y lanzar
Set-Location $ws
if (-not (Test-Path "$ws\install_win\local_setup.ps1")) {
    & $pixi run --manifest-path $man colcon build --packages-select rosbot_telegram_ai `
        --build-base build_win --install-base install_win
}
$params = "$ws\src\rosbot_telegram_ai\config\telegram_ai.yaml"
$cmd = @"
. '$ws\install_win\local_setup.ps1'
ros2 run rosbot_telegram_ai telegram_ai_node --ros-args --params-file '$params' -p use_sim_time:=false -p lidar_yaw:=-3.141592653589793 -p env_file:='$ws\.env' -p claude_path:='$($claude.FullName)'
"@
& $pixi run --manifest-path $man powershell -NoProfile -ExecutionPolicy Bypass -Command $cmd
