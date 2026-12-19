# D455 camera streamer on WINDOWS for the Docker netcam pipeline (tag netcam, 2026-12-05).
# Camera on this PC's USB 3 port; the tracker + swarm run in Docker (docker compose up netcam).
#   powershell -ExecutionPolicy Bypass -File tools\run_d455_stream.ps1              # stream into the container
#   powershell -ExecutionPolicy Bypass -File tools\run_d455_stream.ps1 -ProbeOnly   # browser depth probe, camera untouched
# First run creates tools\.venv_stream (Python 3.10-3.12 from python.org; pyrealsense2 has no wheel for newer ones yet).
# Page: http://127.0.0.1:8094/   (live colour + depth, stream numbers)
param([string]$Push = "127.0.0.1:8093", [switch]$ProbeOnly, [string]$Color = "raw", [string]$Depth = "zlib")
$ErrorActionPreference = "Stop"
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$venv = Join-Path $here ".venv_stream"
$py = Join-Path $venv "Scripts\python.exe"
if (-not (Test-Path $py)) {
    $base = $null
    foreach ($v in @("-3.12", "-3.11", "-3.10")) { try { & py $v -c "import sys" 2>$null; if ($LASTEXITCODE -eq 0) { $base = $v; break } } catch {} }
    if (-not $base) { throw "Python 3.10-3.12 not found (py launcher). Install Python 3.12 from python.org." }
    & py $base -m venv $venv
    & $py -m pip install --upgrade pip
    & $py -m pip install pyrealsense2 numpy opencv-python
}
$args = @((Join-Path $here "d455_stream_server.py"), "--color", $Color, "--depth", $Depth)
if ($ProbeOnly) { $args += "--probe-only"; Start-Process "http://127.0.0.1:8094/probe" }
else { $args += @("--push", $Push); Start-Process "http://127.0.0.1:8094/" }
& $py @args
