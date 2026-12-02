<#
.SYNOPSIS
    Starts the live overhead stack: Windows camera viewer, overhead node and Perry simulator.

.DESCRIPTION
    1. Warns if the robots do not answer ping (wrong Wi-Fi?).
    2. Starts the Windows web viewer (owns the camera) unless something already listens on its port.
    3. Starts `ros2 launch overhead_ros live.launch.py` inside the tsa-ros WSL2 distro.
    4. Waits for the Perry panel and prints what each robot reports on its own web status.
    Pass -Stop to stop what this script started. Pass -NoPerrySim when the real Perry is present.
#>
[CmdletBinding()]
param(
    [switch]$Stop,
    [switch]$NoPerrySim,
    [int]$CameraIndex = 1,
    [int]$ViewerPort = 8082,
    [int]$PanelPort = 8083,
    [int]$RobotWebPort = 8081,
    [string[]]$RobotHosts = @("192.168.1.105", "192.168.1.106"),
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

if ($Stop) {
    & wsl.exe -d $DistroName -- pkill -f "ros2 launch" 2>$null
    Write-Host "[OK] Stopped ros2 launch inside $DistroName."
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

$perryArg = if ($NoPerrySim) { "use_perry_sim:=false" } else { "use_perry_sim:=true" }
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
    $isPanelUp = $NoPerrySim -or (Test-PanelAnswering -Port $PanelPort)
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
if (-not $NoPerrySim) {
    Write-Host "Perry panel: http://localhost:$PanelPort"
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
