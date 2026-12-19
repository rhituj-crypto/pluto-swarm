#!/usr/bin/env bash
# Network-camera D455 tracker INSIDE Docker (tag netcam, 2026-12-05). Second, separate camera pipeline:
#   host:      python tools/d455_stream_server.py --push 127.0.0.1:8093      (camera on USB, Windows or Ubuntu)
#   container: this script = the same tracker code as ./run_d455_tracker.sh, frames from :8093 instead of USB,
#              publishing the same ROS topics (/drone_<marker>/pose ...) -> hardware_mission.launch.py vision:=d455
# The default pipeline (./run_d455_tracker.sh on the host, camera over USB) is not touched by this.
#
# Same marker ids / sizes / front offsets / camera height as run_d455_tracker.sh (from hardware.yaml).
# NOT done here: the tape-square calibration at start (it needs the camera itself) -> camera.mount_x/y/yaw in
# hardware.yaml stay as last calibrated on the Ubuntu PC. Floor calibration (8 s) runs as usual on the streamed frames.
#   NETCAM_PORT (8093)  CAMERA_HEIGHT (2.94)  MARKER_SIZE (0.058)  TRACKER_WINDOW=1 (window instead of --headless)
set -eo pipefail
WS="${WS:-/ws}"
TRACKER_DIR="${D455_TRACKER_DIR:-/opt/d455_tracker}"
[[ -f "$TRACKER_DIR/network_source.py" ]] || TRACKER_DIR="$WS/d455f_aruco/d455f_aruco_ros2"
PY="${TRACKER_PYTHON:-/opt/tracker-venv/bin/python}"
if [[ ! -f "$TRACKER_DIR/network_source.py" || ! -x "$PY" ]]; then
    echo "netcam tracker not in this image (built without the d455f_aruco tracker source, or WITH_TRACKER=0)" >&2
    exit 2
fi
PORT="${NETCAM_PORT:-8093}"
MARKER_SIZE="${MARKER_SIZE:-0.058}"
CAMERA_HEIGHT="${CAMERA_HEIGHT:-2.94}"
HW_CONFIG="${SWARM_HARDWARE_CONFIG:-$WS/src/swarm_v4/config/hardware.yaml}"
PARAMS="${SWARM_PARAMS_FILE:-$WS/src/swarm_v4/config/mission.yaml}"
mapfile -t IDS < <(python3 - "$HW_CONFIG" <<'PY'
import sys, yaml
for d in (yaml.safe_load(open(sys.argv[1])).get('drones') or {}).values():
    if d and d.get('marker_id') is not None:
        print(int(d['marker_id']))
PY
)
if [[ ${#IDS[@]} -ne 4 ]]; then echo "need exactly 4 marker ids in $HW_CONFIG, got: ${IDS[*]}" >&2; exit 2; fi
EXTRA=(--small-marker --quad-track --tiny-cells)
while read -r mid deg; do EXTRA+=(--front-offset "$mid" "$deg"); done < <(python3 - "$HW_CONFIG" <<'PY'
import sys, yaml
for d in (yaml.safe_load(open(sys.argv[1])).get('drones') or {}).values():
    if d and d.get('marker_id') is not None:
        print(int(d['marker_id']), float(d.get('marker_yaw_offset_deg', 0.0)))
PY
)
[[ "${TRACKER_WINDOW:-0}" == 1 ]] || EXTRA+=(--headless)
LOG_DIR="${NETCAM_LOG_DIR:-$WS/logs/netcam}"; mkdir -p "$LOG_DIR"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
echo "=== netcam tracker: waiting for the camera streamer on port $PORT (host: python tools/d455_stream_server.py --push 127.0.0.1:$PORT)"
echo "=== ids ${IDS[*]}, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}, logs $LOG_DIR. Fly from another shell IN THIS CONTAINER:"
echo "    docker compose exec netcam swarm-fly drones:=m2,m1 task:=line          (dry run; add dry_run:=false LAST to fly)"
cd "$TRACKER_DIR"
exec "$PY" d455f_aruco_localization.py --ros --camera-source "listen:0.0.0.0:$PORT" \
    --output-mode raw --long-range --fps 60 --calibration-seconds 8 "${EXTRA[@]}" \
    --floor-height-hint "$CAMERA_HEIGHT" --ids "${IDS[@]}" \
    --marker-sizes "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" \
    --mount-default 0 0 0 0 0 0 --flight-frame-config "$HW_CONFIG" --mission-config "$PARAMS" \
    --log-dir "$LOG_DIR" "$@"
