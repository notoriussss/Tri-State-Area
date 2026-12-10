<#
.SYNOPSIS
    Starts the live overhead stack: Windows camera viewer, overhead node, and Perry sim or bridge.

.DESCRIPTION
    1. Warns if the robots (or the real Perry web panel when -PerryUrl is set) do not answer.
    2. Starts the Windows web viewer (owns the camera) unless something already listens on its port.
    3. Starts `ros2 launch overhead_ros live.launch.py` inside the tsa-ros WSL2 distro.
    4. Waits for the Perry sim panel (unless -NoPerrySim or -PerryUrl is set), prints each robot's
       web status, and prints the real Perry's arbiter state when -PerryUrl is set.
    Pass -Stop to stop what this script started.
    Pass -NoPerrySim when the real Perry is present and bridged elsewhere.
    Pass -PerryUrl <url> (e.g. http://192.168.1.111:8000) to bridge the real Perry instead of
    running the simulator.
#>
[CmdletBinding()]
param(
    [switch]$Stop,
    [switch]$NoPerrySim,
    [string]$PerryUrl = "",
    [int]$CameraIndex = 1,
    [int]$ViewerPort = 8082,
    [int]$PanelPort = 8083,
    [int]$RobotWebPort = 8081,
    [string[]]$RobotHosts = @("192.168.1.108", "192.168.1.109"),
    [int]$StartupTimeoutS = 120
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$CoreDir = Join-Path $RepoRoot "overhead\overhead_core"
$SetupScript = Join-Path $PSScriptRoot "setup-wsl.ps1"
$ViewerPidFile = Join-Path $env:TEMP "tsa-viewer.pid"
$WslLogFile = Join-Path $env:TEMP "tsa-live.log"
$ViewerLogFile = Join-Path $env:TEMP "tsa-viewer.log"
$DistroName = "tsa-ros"

function Test-PortListening {
    param([int]$Port)
    return $null -ne (Get-NetTCPConnection -State Listen -LocalPort $Port -ErrorAction SilentlyContinue)
}

function Test-PanelAnswering {
    param([int]$Port)
    # The panel lives inside WSL, so Windows does not list it as a listening port.
    try {
        Invoke-WebRequest -Uri "http://127.0.0.1:$Port/api/state" -UseBasicParsing -TimeoutSec 2 | Out-Null
        return $true
    }
    catch {
        return $false
    }
}

function Test-LogContains {
    param(
        [string]$Path,
        [string]$Pattern
    )
    # The log is still open for writing by the child process, so read it with a shared handle.
    if (-not (Test-Path -LiteralPath $Path)) {
        return $false
    }
    try {
        $stream = [System.IO.File]::Open($Path, "Open", "Read", "ReadWrite")
        $reader = New-Object System.IO.StreamReader($stream)
        $content = $reader.ReadToEnd()
        $reader.Dispose()
        return $content.Contains($Pattern)
    }
    catch {
        return $false
    }
}

function Get-RobotStatus {
    param([string]$HostName)
    try {
        $uri = "http://${HostName}:$RobotWebPort/api/status"
        return Invoke-RestMethod -Uri $uri -TimeoutSec 3
    }
    catch {
        return $null
    }
}

function Get-PerryStatus {
    param([string]$BaseUrl)
    try {
        return Invoke-RestMethod -Uri "$BaseUrl/status" -TimeoutSec 3
    }
    catch {
        return $null
    }
}

function ConvertTo-WslPath {
    param([string]$WindowsPath)
    $resolved = (Resolve-Path -LiteralPath $WindowsPath).Path
    if ($resolved -match '^([A-Za-z]):\\(.*)$') {
        $drive = $Matches[1].ToLowerInvariant()
        $rest = $Matches[2] -replace '\\', '/'
        return "/mnt/$drive/$rest"
    }
    throw "Cannot convert Windows path to WSL path: $resolved"
}

if ($Stop) {
    & wsl.exe -d $DistroName -- pkill -f "ros2 launch" 2>$null
    Write-Host "[OK] Stopped ros2 launch inside $DistroName."
    & wsl.exe -d $DistroName -- pkill -f "perry_bridge.py" 2>$null
    Write-Host "[OK] Stopped perry_bridge.py inside $DistroName."
    if (Test-Path -LiteralPath $ViewerPidFile) {
        $viewerPid = [int](Get-Content -LiteralPath $ViewerPidFile)
        Stop-Process -Id $viewerPid -ErrorAction SilentlyContinue
        Remove-Item -LiteralPath $ViewerPidFile -Force
        Write-Host "[OK] Stopped the viewer started by this script (pid $viewerPid)."
    }
    else {
        Write-Host "[SKIP] No viewer pid file; a viewer started by hand stays running."
    }
    exit 0
}

foreach ($robotHost in $RobotHosts) {
    $reachable = Test-Connection -ComputerName $robotHost -Count 1 -Quiet
    if ($reachable) {
        Write-Host "[OK] $robotHost answers ping."
    }
    else {
        Write-Warning "$robotHost does not answer ping. Is the PC on the robots' Wi-Fi?"
    }
}

if (Test-PortListening -Port $ViewerPort) {
    Write-Host "[SKIP] Something already listens on port $ViewerPort; using it as the camera viewer."
}
else {
    $env:PYTHONPATH = $CoreDir
    $viewer = Start-Process `
        -FilePath "python" `
        -ArgumentList @("-m", "overhead_core.web_viewer_app", "--camera-index", "$CameraIndex", "--port", "$ViewerPort") `
        -WorkingDirectory $CoreDir `
        -RedirectStandardError $ViewerLogFile `
        -WindowStyle Hidden `
        -PassThru
    Set-Content -LiteralPath $ViewerPidFile -Value $viewer.Id
    Write-Host "[OK] Started the camera viewer on port $ViewerPort (pid $($viewer.Id)); log: $ViewerLogFile"
}

$perryBaseUrl = $PerryUrl.TrimEnd("/")
$useRealPerry = -not [string]::IsNullOrWhiteSpace($perryBaseUrl)
$skipPerrySim = $NoPerrySim -or $useRealPerry

if ($useRealPerry) {
    $initialPerryStatus = Get-PerryStatus -BaseUrl $perryBaseUrl
    if ($null -eq $initialPerryStatus) {
        Write-Warning "$perryBaseUrl/status does not answer. Is Perry's web panel running on that host?"
    }
    else {
        Write-Host "[OK] $perryBaseUrl/status answers."
    }
}

$perryArg = if ($skipPerrySim) { "use_perry_sim:=false" } else { "use_perry_sim:=true" }
if ($useRealPerry) {
    $bridgeWinPath = Join-Path $PSScriptRoot "perry_bridge.py"
    $bridgeWslPath = (ConvertTo-WslPath -WindowsPath $bridgeWinPath).Replace("'", "'\''")
    $quotedPerryUrl = $perryBaseUrl.Replace("'", "'\''")
    $perryArg = "$perryArg perry_url:='$quotedPerryUrl' perry_bridge_script:='$bridgeWslPath'"
}
$launchCommand = "ros2 launch overhead_ros live.launch.py video_source:=http://localhost:$ViewerPort/frame.jpg $perryArg"
$wslArgs = "-NoProfile -ExecutionPolicy Bypass -File `"$SetupScript`" -Run `"$launchCommand`""
Start-Process `
    -FilePath "powershell" `
    -ArgumentList $wslArgs `
    -RedirectStandardOutput $WslLogFile `
    -RedirectStandardError "$WslLogFile.err" `
    -WindowStyle Hidden | Out-Null
Write-Host "[OK] Starting the overhead stack in WSL; log: $WslLogFile"

$deadline = (Get-Date).AddSeconds($StartupTimeoutS)
$isReady = $false
while ((Get-Date) -lt $deadline) {
    Start-Sleep -Seconds 3
    $isViewerUp = Test-PortListening -Port $ViewerPort
    $isPanelUp = $skipPerrySim -or (Test-PanelAnswering -Port $PanelPort)
    $isLaunchLogged = Test-LogContains -Path $WslLogFile -Pattern "Overhead node initialized"
    if ($isViewerUp -and $isPanelUp -and $isLaunchLogged) {
        $isReady = $true
        break
    }
}

if (-not $isReady) {
    Write-Warning "The stack did not report ready within $StartupTimeoutS s. See $WslLogFile and $ViewerLogFile."
    exit 1
}

Write-Host ""
Write-Host "Viewer:      http://localhost:$ViewerPort"
if (-not $skipPerrySim) {
    Write-Host "Perry panel: http://localhost:$PanelPort"
}
elseif ($useRealPerry) {
    Write-Host "Perry panel: $perryBaseUrl"
}
if ($useRealPerry) {
    $perryStatus = Get-PerryStatus -BaseUrl $perryBaseUrl
    if ($null -eq $perryStatus) {
        Write-Warning "Perry ($perryBaseUrl): /status unreachable."
    }
    else {
        $arbiterState = "UNKNOWN"
        if ($null -ne $perryStatus.PSObject.Properties["arbiter"] -and $null -ne $perryStatus.arbiter) {
            if ($null -ne $perryStatus.arbiter.PSObject.Properties["state"]) {
                $arbiterState = [string]$perryStatus.arbiter.state
            }
        }
        Write-Host "Perry ($perryBaseUrl): arbiter state=$arbiterState"
        if ($arbiterState -eq "STOP") {
            Write-Host "  -> STOP: press `"Habilitar zona (FREE)`" on Perry's panel ($perryBaseUrl) to let robots enter."
        }
    }
}
Write-Host ""
Write-Host "Robots (own web status; a pose means /world/state arrives and the robot is located):"
Start-Sleep -Seconds 10
foreach ($robotHost in $RobotHosts) {
    $status = Get-RobotStatus -HostName $robotHost
    if ($null -eq $status) {
        Write-Host ("  {0}: web unreachable" -f $robotHost)
    }
    else {
        Write-Host ("  {0}: mode={1} fsm={2} pose={3} camera_age={4}" -f $status.robot_name, $(if ($status.auto_enabled) { "AUTO" } else { "MANUAL" }), $status.fsm_state, $status.pose_text, $status.camera_age_text)
    }
}
