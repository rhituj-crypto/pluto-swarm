#!/usr/bin/env bash
# Start the D455f ArUco tracker (<repo>/d455f_aruco/d455f_aruco_ros2, unchanged) so the Pluto stack can use it.
# Run this in its own terminal BEFORE:  ros2 launch swarm_v4 hardware_mission.launch.py vision:=d455 ...
#
#   ./run_d455_tracker.sh                 # window with detections, 5.5 cm markers, camera ~2.74 m up
#   CAMERA_HEIGHT=3.0 ./run_d455_tracker.sh
#   ./run_d455_tracker.sh --headless      # any extra tracker flag is passed through
#
# Options added for the Pluto stack:
#   --ros                 publish /drone_<id>/pose and /drone_<id>/tracking_status (read by d455_bridge_node)
#   --output-mode raw     fresh measurements; the Pluto estimator does its own filtering
#   --mount-default ...   report the drone centre: MARKER_LIFT metres below the marker (hardware.yaml
#                         marker.height_above_com_m), so the tracker also publishes the body yaw
# Keep the floor clear (or just the drone sitting still) during the ~8 s floor calibration at start-up.
# Every start first runs the tape calibration (~5 s, see TAPE_CAL below): keep the tape square visible.
set -eo pipefail
REPO="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Tracker folder (2026-12-03, portable): <this repo>/d455f_aruco/d455f_aruco_ros2, else the old ~/d455f_aruco/d455f_aruco_ros2;
# D455_TRACKER_DIR overrides both. Found relative to THIS script, so it works from any working directory / user.
if [[ -n "${D455_TRACKER_DIR:-}" ]]; then TRACKER_DIR="$D455_TRACKER_DIR"
elif [[ -d "$REPO/d455f_aruco/d455f_aruco_ros2" ]]; then TRACKER_DIR="$REPO/d455f_aruco/d455f_aruco_ros2"
else TRACKER_DIR="$HOME/d455f_aruco/d455f_aruco_ros2"; fi
MARKER_SIZE="${MARKER_SIZE:-0.058}"      # black square side [m], same as hardware.yaml marker.size_m
MARKER_LIFT="${MARKER_LIFT:-0.02}"       # marker height above the drone's centre [m]
CAMERA_HEIGHT="${CAMERA_HEIGHT:-2.94}"   # lens height above the floor [m] (only a search hint; 2026-12-02 camera moved to 2.94 m, was 2.80)
SMALL_MARKER="${SMALL_MARKER:-1}"        # 1: 5.5 cm tag mode (centre ray + stereo/size range, edge yaw); 0: stock PnP
QUAD_TRACK="${QUAD_TRACK:-1}"
TINY_CELLS="${TINY_CELLS:-1}"           # 2026-12-02: 1 = --tiny-cells (finer bit sampling for 11-14 px tags; 0 = old decoding)
CORNER_SUBPIX="${CORNER_SUBPIX:-0}"     # 2026-12-02: 1 = sub-pixel marker corners (--corner-refine subpix). Default 0: offline test on
                                         # 16-24 px tags: centre scatter 0.18 -> 0.22 px (worse xy), size scatter 1.4 -> 0.9 % but biased -1.5 %            # 1: follow the tag's black square when its bits do not decode (blur)
RGB_EXPOSURE="${RGB_EXPOSURE:-}"         # optional manual RGB exposure (SDK units) against prop-vibration blur
RGB_GAIN="${RGB_GAIN:-}"                 # optional manual RGB gain (needs RGB_EXPOSURE)

if [[ ! -r "$TRACKER_DIR/run_tracker.sh" ]]; then
    echo "D455f tracker not found in $TRACKER_DIR (set D455_TRACKER_DIR)" >&2; exit 2
fi
# Jazzy build (2026-11-29, this PC is Ubuntu 24.04 / Python 3.12; the Humble build is Python 3.10 and cannot load):
#   cd "$TRACKER_DIR" && python3 -m venv --system-site-packages .venv_jazzy && .venv_jazzy/bin/pip install -r requirements.txt
#   colcon --log-base ros2/log_jazzy build --base-paths ros2/d455f_aruco_tracker --build-base ros2/build_jazzy --install-base ros2/install_jazzy
if [[ -r "$TRACKER_DIR/ros2/install_jazzy/setup.bash" && -r "$TRACKER_DIR/.venv_jazzy/bin/activate" ]]; then
    source /opt/ros/jazzy/setup.bash
    source "$TRACKER_DIR/ros2/install_jazzy/setup.bash"
    source "$TRACKER_DIR/.venv_jazzy/bin/activate"
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    TRACKER_CMD=(ros2 run d455f_aruco_tracker tracker_node --localization --fps 60 --calibration-seconds 8)
else
    TRACKER_CMD=(bash "$TRACKER_DIR/run_tracker.sh")
fi
EXTRA=()
# --small-marker (2026-11-29): the 5.5 cm tag is only 12 px at take-off and 19 px at 1 m. Its 3-D pose is ambiguous and
# its size-based range read ~4 % long on the bench, so 42 % of resting frames were rejected "pose below floor".
# This mode takes the position from the tag's centre ray at a stereo-depth height (size range as backup, with its
# scale learnt from depth) and yaw from the tag edges. See $TRACKER_DIR/d455f_aruco_localization.py
[[ "$SMALL_MARKER" == 1 ]] && EXTRA+=(--small-marker)
[[ "$QUAD_TRACK" == 1 ]] && EXTRA+=(--quad-track)
[[ "$TINY_CELLS" == 1 ]] && EXTRA+=(--tiny-cells)
[[ "$CORNER_SUBPIX" == 1 ]] && EXTRA+=(--corner-refine subpix)
[[ -n "$RGB_EXPOSURE" ]] && EXTRA+=(--rgb-exposure "$RGB_EXPOSURE")
[[ -n "$RGB_GAIN" ]] && EXTRA+=(--rgb-gain "$RGB_GAIN")
# Red FRONT arrow in the tracker window: each drone's nose direction from the SAME marker_yaw_offset_deg the
# controller uses (hardware.yaml), so a wrong offset is visible on screen before take-off.
# 2026-12-02: the tracker's 4 marker ids come from the full hardware.yaml (all four drones), override with TRACKER_IDS="4 1 2 3".
# Before, the tracker used its built-in default ids 0 1 2 3 (marker 0 has been replaced by marker 4).
if [[ -n "${TRACKER_IDS:-}" ]]; then read -r -a TRACKER_IDS <<< "$TRACKER_IDS"; else
    mapfile -t TRACKER_IDS < <(python3 - "$REPO/src/swarm_v4/config/hardware.yaml" <<'PY'
import sys, yaml
for d in (yaml.safe_load(open(sys.argv[1])).get('drones') or {}).values():
    if d and d.get('marker_id') is not None:
        print(int(d['marker_id']))
PY
)
fi
if [[ ${#TRACKER_IDS[@]} -ne 4 ]]; then echo "need exactly 4 tracker marker ids, got: ${TRACKER_IDS[*]}" >&2; exit 2; fi
HW_CONFIG="${SWARM_HARDWARE_CONFIG:-$REPO/src/swarm_v4/config/hardware.yaml}"
if [[ -r "$HW_CONFIG" ]]; then
    while read -r mid deg; do EXTRA+=(--front-offset "$mid" "$deg"); done < <(python3 - "$HW_CONFIG" <<'PY'
import sys, yaml
for d in (yaml.safe_load(open(sys.argv[1])).get('drones') or {}).values():
    if d and d.get('marker_id') is not None:
        print(int(d['marker_id']), float(d.get('marker_yaw_offset_deg', 0.0)))
PY
)
fi
# 2026-12-03 (on request): TAPE CALIBRATION on every start, so the flight (0,0) is the tape-square centre and +x runs
# along the tape. Two steps, so the result is in the tracker's OWN floor frame of this run:
#   1. now, camera still free: tools/show_centres.py --measure-only finds the tape (white or black) corners (~5 s);
#   2. in the background: once the tracker logs "Floor saved" (~8 s after it starts), --from-tracker turns those corners
#      into the tracker's floor frame and, if the origin moved > 0.5 cm / 0.2 deg, rewrites camera.mount_x_m /
#      mount_y_m / mount_yaw_deg in hardware.yaml (backup .bak_tapeorigin_*). Wait for
#      "=== TAPE ORIGIN SET ===" before launching the mission (the bridge reads hardware.yaml at launch).
# TAPE_CAL=0 skips it; TAPE_CAL_STRICT=1 refuses to start when the tape cannot be seen; TAPE_COLOUR=white|black|auto.
# A picture of every check: ~/swarm_hw_logs/tape_cal/
if [[ "${TAPE_CAL:-1}" == 1 ]]; then
    TAPE_PY="$TRACKER_DIR/.venv_jazzy/bin/python"; [[ -x "$TAPE_PY" ]] || TAPE_PY="$TRACKER_DIR/.venv/bin/python"
    TAPE_TOOL="$REPO/tools/show_centres.py"
    TAPE_JSON="$HOME/swarm_hw_logs/tape_cal/tape_$(date +%Y%m%d_%H%M%S).json"
    mkdir -p "$(dirname "$TAPE_JSON")"
    echo "=== tape calibration step 1: measuring the tape square (TAPE_CAL=0 to skip) ==="
    if "$TAPE_PY" "$TAPE_TOOL" --measure-only "$TAPE_JSON" --config "$HW_CONFIG" --tape "${TAPE_COLOUR:-auto}"; then
        "$TAPE_PY" "$TAPE_TOOL" --from-tracker "$TAPE_JSON" --config "$HW_CONFIG" --tracker-log-dir "$PWD/logs" \
            --wait-s 120 2>&1 | sed -u 's/^/[tape-cal] /' &
    else
        echo "!!! TAPE CALIBRATION FAILED (tape not seen): keeping the previous mount_x_m / mount_y_m / mount_yaw_deg !!!" >&2
        [[ "${TAPE_CAL_STRICT:-0}" == 1 ]] && { echo "TAPE_CAL_STRICT=1: tracker not started" >&2; exit 3; }
    fi
    sleep 1   # let the camera be released before the tracker opens it
fi
exec "${TRACKER_CMD[@]}" --ros --output-mode raw --long-range "${EXTRA[@]}" \
    --floor-height-hint "$CAMERA_HEIGHT" --ids "${TRACKER_IDS[@]}" \
    --marker-sizes "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" "$MARKER_SIZE" \
    --mount-default 0 0 0 0 0 0 --flight-frame-config "$HW_CONFIG" \
    --mission-config "${SWARM_PARAMS_FILE:-$REPO/src/swarm_v4/config/mission.yaml}" "$@"
# zero lever arm on purpose: see tools/run_d455_windows.ps1 ("ambiguous 3D pose"); d455_bridge_node subtracts
# marker.height_above_com_m (MARKER_LIFT is kept only for older notes)
