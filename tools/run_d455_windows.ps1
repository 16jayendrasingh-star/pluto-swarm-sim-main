# Start the D455f ArUco tracker on WINDOWS and stream it to the Ubuntu swarm stack (vision:=d455).
#
#   powershell -ExecutionPolicy Bypass -File <repo>\tools\run_d455_windows.ps1   (e.g. \\wsl.localhost\Ubuntu-24.04\home\<user>\<repo>\...)
#   ... -MarkerSize 0.0525 -CameraHeight 2.77 -Headless
#
# Before: close every program using the camera (Chrome camera page, Windows Camera, RealSense Viewer).
# Keep the floor still for ~8 s at start-up (floor calibration). Ctrl+C stops it.
param(
    [double]$MarkerSize = 0.055,     # black square side [m] (hardware.yaml marker.size_m)
    [double]$CameraHeight = 2.77,    # lens height above the floor [m]: only a search hint for the floor fit
    [int]$Port = 8091,
    [string]$WslHost = 'auto',     # 'auto' = Ubuntu's own address (bypasses the WSL localhost relay); or 127.0.0.1
    [switch]$Headless
)
# The localhost relay into WSL added 120-190 ms in some runs (2026-11-19), enough for the estimator to drop every
# frame as too old. Connecting to Ubuntu's own (virtual network) address avoids the relay.
if ($WslHost -eq 'auto') {
    $ip = ((wsl.exe -d Ubuntu-24.04 -- hostname -I) -join ' ').Trim().Split(' ')[0]
    if ($ip -match '^\d+\.\d+\.\d+\.\d+$') { $WslHost = $ip } else { $WslHost = '127.0.0.1' }
}
Write-Host "Sending to Ubuntu at ${WslHost}:$Port"
$py = Join-Path $env:LOCALAPPDATA 'pluto-swarm\calib-venv\Scripts\python.exe'
if (-not (Test-Path $py)) {
    Write-Host "Python environment missing. Create it once with:"
    Write-Host "  py -3.14 -m venv `"$env:LOCALAPPDATA\pluto-swarm\calib-venv`""
    Write-Host "  & `"$py`" -m pip install pyrealsense2 numpy opencv-contrib-python"
    exit 2
}
$sender = Join-Path $PSScriptRoot 'd455_windows_sender.py'
$s = $MarkerSize.ToString([Globalization.CultureInfo]::InvariantCulture)
# --mount-default with a ZERO lever arm: the tracker reports the MARKER centre (and the body attitude when it is
# unambiguous). With a lever arm the two mirror pose solutions of a small marker put the drone centre > 1.5 cm apart
# as soon as the drone tilts, and the tracker rejects the frame ("ambiguous 3D pose": 25% of in-flight frames,
# 2026-11-19). The marker -> drone-centre height (marker.height_above_com_m) is subtracted in d455_bridge_node.
$flags = @('--output-mode', 'raw', '--long-range',
           '--floor-height-hint', $CameraHeight.ToString([Globalization.CultureInfo]::InvariantCulture),
           '--marker-sizes', $s, $s, $s, $s,
           '--mount-default', '0', '0', '0', '0', '0', '0')
if ($Headless) { $flags += '--headless' }
& $py $sender --host $WslHost --port $Port -- @flags
