#!/usr/bin/env bash
# Pluto Swarm -- v4 full mission in ROS 2 (ground start, RGB-D perception, supervisor, landing).
#
# USAGE
#   ./run_v4_mission.sh [FLAGS] [launch args as key:=value ...]
#
# FLAGS (all optional)
#   -n, --drones N       number of drones, 1..10                         (default 4). 1-4 fly the real 3 x 3 m mission
#                        (sim_mission.yaml / sim_mission_gazebo.yaml, both based on mission.yaml), camera fixed at 10 ft = 3.05 m), 5-10 fly a bigger arena with a higher camera:
#                        5-6: 4.5 m / 5.55 m, 7-8: 6.0 m / 6.90 m, 9-10: 7.5 m / 8.25 m (sim_scaling_n6/_n8/sim_scaling.yaml)
#                        Camera field of view 87 deg along y (the line axis) x 58 deg along x, image 720 x 1232 px
#                        (launch args hfov_deg = x, fov_y_deg = y, image_width). At 3.05 m it sees x +-1.03 / y +-1.76 m
#                        at the wave top, so the x fence is not fully in view for 1-4 drones.
#       --task T         circle | line | both | comma list e.g. line,circle   (default line, as on hardware)
#       --wave S         seconds of travelling wave per formation        (default 18, as on hardware)
#       --seed N         ground layout + noise seed                      (default 3)
#       --speed X        simulation speed: 0.5x, 1x, 1.5x, 2x ...  (0.05x..2x)   (default 1x = real time)
#       --viewer V       3-D viewer: gazebo | pybullet | none (default gazebo; if Gazebo Harmonic is not installed the
#                        default falls back to pybullet with a warning). Render only: it does not change the physics
#   PHYSICS              Gazebo (DART) rigid-body physics is the DEFAULT (since 2026-12-06; floor + drone-drone
#                        collisions, 1-4 drones use config/sim_mission_gazebo.yaml). Our own 6-DoF plant: physics:=plant
#                        Without Gazebo Harmonic installed the launch falls back to physics:=plant with a warning
#       --gazebo         same as --viewer gazebo (Gazebo Harmonic window with paths, arena and camera; the default)
#       --pybullet       same as --viewer pybullet (lightweight window, no Gazebo needed)
#       --camera-mode M  rgbd | rgb (default rgbd, or env CAMERA_MODE). rgbd = depth camera pipeline, unchanged.
#                        rgb = RGB-only camera (e.g. Logitech C920): the colour image alone gives a pixel ray + marker-size
#                        range, fused with each drone's barometer (docs/RGB_ESTIMATOR.md). Same topics and interfaces.
#       --gui | --no-gui 3-D window on/off                               (default on)
#       --paths | --no-paths   draw desired path (dark line + ball) and actual path (bright line) per drone
#                                                                       (default on)
#       --trail N        path segments kept per trail                    (default 150)
#       --rviz           also open RViz (shows /swarm/viz/paths: desired vs actual)
#       --image-view     also open rqt_image_view on the detection overlay
#       --faults JSON    fault list, e.g. '[{"kind":"phase_offset","drone":"D3","degrees":90,"t0":28}]'
#       --force          stop a simulation that is already running instead of refusing to start (or FORCE=1)
#   -h, --help           this text
# Anything written as key:=value is passed straight to the launch file (see launch/v4_mission.launch.py), e.g.
#   hide_camera:=true  link_loss_prob:=0.1  wind_x:=0.5  vision_max_lag_s:=0.04  physics:=plant
# DRONE PARAMETERS (speed, wave amplitude/period/wavelength, rotation, takeoff, landing, PID gains) live in
#   src/swarm_v4/config/mission.yaml (shared with the real drones). The simulator flies files built on it:
#   sim_mission.yaml (sim gains, physics:=plant), sim_mission_gazebo.yaml (Gazebo gains, the default physics) and the
#   sim_scaling*.yaml files (bigger arena for 5-10 drones) -- or use another file:  params_file:=/path/my_params.yaml
#
# EXAMPLES
#   ./run_v4_mission.sh                                     # 4 drones, line, window, real time (1x)
#   ./run_v4_mission.sh --task circle                       # 4 drones, circle
#   ./run_v4_mission.sh --drones 1                          # a single drone
#   ./run_v4_mission.sh --pybullet -n 6 --task both         # watch it in PyBullet instead of Gazebo
#   ./run_v4_mission.sh --camera-mode rgb -n 4              # RGB-only camera pipeline
#   ./run_v4_mission.sh -n 10 --task both --speed 0.5x      # ten drones, circle then line
#   ./run_v4_mission.sh --drones 6 --speed 2x --rviz        # as fast as the PC allows, plus RViz paths
#   ./run_v4_mission.sh --no-gui --no-paths -n 3 --wave 6   # headless
#   ./run_v4_mission.sh -n 4 hide_camera:=true              # anti-leak test -> PREFLIGHT_REJECTED
# The old positional form still works: ./run_v4_mission.sh DRONES TASK WAVE SEED GUI [key:=value ...]
#
# END OF A RUN: the simulation shuts itself down ~3 s after the mission ends (report + logs written; since 2026-12-06).
# To keep it open (e.g. to look at the Gazebo window) add exit_on_end:=false and press Ctrl-C when done.
#
# ONE SIMULATION AT A TIME: all runs share the same ROS topics. Starting a second run while one is still open (still
# flying, or kept open with exit_on_end:=false) used to kill the first one silently; now the
# script refuses and tells you which process is running. Use --force to stop it and start the new one.
#
# NOTE ON SPEED: the python RGB-D renderer + vision cost roughly 60-100 ms of wall time per frame. The simulation
# clock waits for it (vision pacing), so --speed is an upper bound: if the machine cannot keep up, the run is simply
# slower (achieved_real_time_factor in /swarm/plant_status) and stays valid.
set -e

DRONES=4; TASK=line; WAVE=18.0; SEED=3; GUI=true; VIEWER=""; SPEED=""; PATHS=""; TRAIL=""; RVIZ=""; IMGV=""; FAULTS=""
FORCE="${FORCE:-0}"
CAMERA_MODE="${CAMERA_MODE:-rgbd}"
EXTRA=()

usage() { sed -n '2,/^set -e/p' "${BASH_SOURCE[0]}" | sed '$d' | sed 's/^# \{0,1\}//'; }
die() { echo "error: $*" >&2; echo "run with --help for usage" >&2; exit 2; }
need() { [ $# -ge 2 ] || die "$1 needs a value"; }

if [ $# -gt 0 ] && [[ "$1" =~ ^[0-9]+$ ]]; then
  # legacy positional form: DRONES TASK WAVE SEED GUI [key:=value ...]
  DRONES=${1:-4}; TASK=${2:-line}; WAVE=${3:-18.0}; SEED=${4:-3}; GUI=${5:-true}
  shift $(( $# < 5 ? $# : 5 )) || true
  EXTRA=("$@")
else
  while [ $# -gt 0 ]; do
    case "$1" in
      -h|--help) usage; exit 0;;
      -n|--drones) need "$@"; DRONES="$2"; shift 2;;
      --task) need "$@"; TASK="$2"; shift 2;;
      --wave) need "$@"; WAVE="$2"; shift 2;;
      --seed) need "$@"; SEED="$2"; shift 2;;
      --speed) need "$@"; SPEED="$2"; shift 2;;
      --viewer) need "$@"; VIEWER="$2"; shift 2;;
      --gazebo) VIEWER=gazebo; shift;;
      --pybullet) VIEWER=pybullet; shift;;
      --camera-mode) need "$@"; CAMERA_MODE="$2"; shift 2;;
      --gui) GUI=true; shift;;
      --no-gui) GUI=false; shift;;
      --paths) PATHS=true; shift;;
      --no-paths) PATHS=false; shift;;
      --trail) need "$@"; TRAIL="$2"; shift 2;;
      --rviz) RVIZ=true; shift;;
      --image-view) IMGV=true; shift;;
      --faults) need "$@"; FAULTS="$2"; shift 2;;
      --force) FORCE=1; shift;;
      *:=*) EXTRA+=("$1"); shift;;
      *) die "unknown option '$1'";;
    esac
  done
fi

# fail fast, before the (slow) build
[[ "$DRONES" =~ ^[0-9]+$ ]] && [ "$DRONES" -ge 1 ] && [ "$DRONES" -le 10 ] || die "--drones must be an integer 1..10 (got '$DRONES')"
[ -z "$SPEED" ] || [[ "$SPEED" =~ ^[0-9]*\.?[0-9]+[xX]?$ ]] || die "--speed must look like 0.5x, 1x, 2x or 1.5 (got '$SPEED')"
[ -z "$SPEED" ] || awk -v s="${SPEED%[xX]}" 'BEGIN{exit !(s>=0.05 && s<=2.0)}' || die "--speed must be between 0.05x and 2x (got '$SPEED')"
[ -z "$TRAIL" ] || [[ "$TRAIL" =~ ^[0-9]+$ ]] || die "--trail must be an integer (got '$TRAIL')"
case "$CAMERA_MODE" in rgbd|rgb) ;; *) die "--camera-mode must be rgbd or rgb (got '$CAMERA_MODE')";; esac
case "$VIEWER" in ""|none|pybullet|gazebo) ;; *) die "--viewer must be pybullet, gazebo or none (got '$VIEWER')";; esac
have_gazebo() { command -v gz >/dev/null && python3 -c "import gz.transport13, gz.msgs10" >/dev/null 2>&1; }
if [ "$GUI" = true ] && [ "$VIEWER" = gazebo ] && ! have_gazebo; then
  die "--viewer gazebo needs Gazebo Harmonic ('gz' plus its Python bindings). Install: sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10   (or use --pybullet)"
fi
if [ "$GUI" != true ]; then
  VIEWER=none                                    # no window requested: nothing to render
elif [ -z "$VIEWER" ]; then                      # default viewer: Gazebo, PyBullet only if Gazebo is missing
  if have_gazebo; then VIEWER=gazebo
  else echo "warning: Gazebo Harmonic not found (gz / python3-gz-transport13 / python3-gz-msgs10); using the PyBullet viewer instead" >&2; VIEWER=pybullet
  fi
fi

# one simulation at a time (same ROS topics). Never kill a running one silently.
RUNNING=$(pgrep -f "ros2 launch swarm_v4 v4_mission.launch.py" | tr '\n' ' ' | sed 's/ $//')
if [ -n "$RUNNING" ] && [ "$FORCE" != 1 ]; then
  die "another simulation is already running (pid $RUNNING). Wait for it to end (it shuts down by itself after the mission) or press Ctrl-C in its terminal, or rerun with --force to stop it"
fi

LAUNCH_ARGS=("camera_mode:=$CAMERA_MODE")
[ -n "$SPEED" ]  && LAUNCH_ARGS+=("speed:=$SPEED")
[ -n "$VIEWER" ] && LAUNCH_ARGS+=("viewer:=$VIEWER")
[ -n "$PATHS" ]  && LAUNCH_ARGS+=("show_paths:=$PATHS")
[ -n "$TRAIL" ]  && LAUNCH_ARGS+=("trail_len:=$TRAIL")
[ -n "$RVIZ" ]   && LAUNCH_ARGS+=("rviz:=$RVIZ")
[ -n "$IMGV" ]   && LAUNCH_ARGS+=("image_view:=$IMGV")
[ -n "$FAULTS" ] && LAUNCH_ARGS+=("faults_json:=$FAULTS")

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash
else echo "ROS 2 Jazzy not found at /opt/ros/jazzy"; exit 1; fi

NODES="v4_plant_node|v4_rgbd_camera_node|v4_perception_node|v4_rgb_perception_node|rgb_estimator_node|v4_executive_node|v4_supervisor_node|v4_path_viz_node|estimator_node|controller_node|metrics_node|logger_node"
if [ -n "$RUNNING" ]; then
  echo "--force: stopping the simulation that is already running (pid $RUNNING)"
  pkill -INT -f "ros2 launch swarm_v4 v4_mission.launch.py" 2>/dev/null || true
  sleep 3
fi
# leftovers of a crashed / force-stopped run (no launch process is left at this point)
pkill -9 -f "ros2 launch swarm_v4 v4_mission.launch.py" 2>/dev/null || true
pkill -9 -f "$NODES" 2>/dev/null || true
pkill -9 -f "v4_render_worker|pluto-viewer" 2>/dev/null || true
pkill -9 -f "gz sim.*pluto_swarm_world" 2>/dev/null || true     # Gazebo window of a crashed run
sleep 0.3
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true

echo "Building workspace..."
(cd "$SCRIPT_DIR" && colcon build --symlink-install 2>&1 | tail -3)
source "$SCRIPT_DIR/install/setup.bash"

trap 'pkill -P $$ 2>/dev/null || true; pkill -9 -f "$NODES" 2>/dev/null || true; pkill -9 -f "v4_render_worker|multiprocessing.spawn" 2>/dev/null || true; pkill -f "gz sim.*pluto_swarm_world" 2>/dev/null || true' EXIT INT TERM

RUN_ID="v4_$(date +%Y%m%d_%H%M%S)_${DRONES}drones_${TASK}_seed${SEED}"
RUN_DIR="${LOG_DIR:-$SCRIPT_DIR/sim_logs/$RUN_ID}"
mkdir -p "$RUN_DIR"
echo "=========================================================="
echo " v4 mission  drones=$DRONES task=$TASK wave=${WAVE}s seed=$SEED gui=$GUI viewer=$VIEWER camera=$CAMERA_MODE speed=${SPEED:-1x (default)}"
echo " run folder: $RUN_DIR"
echo " first start calibrates the RGB-D camera (~2 min, drones stay on the ground until it finishes;"
echo " cached in ~/.ros/swarm_v4 afterwards; 'docker compose down -v' deletes the cache)"
if [ "$GUI" = true ] && [ "${PATHS:-true}" = true ]; then
echo " window legend: bright line = where each drone ACTUALLY went | dark line = DESIRED path | dark ball = target now"
fi
echo " the simulation closes by itself ~3 s after the mission ends (exit_on_end:=false keeps it open until Ctrl-C)"
echo "=========================================================="
ros2 launch swarm_v4 v4_mission.launch.py drones:="$DRONES" task:="$TASK" wave_seconds:="$WAVE" \
    seed:="$SEED" gui:="$GUI" log_dir:="$RUN_DIR" "${LAUNCH_ARGS[@]}" "${EXTRA[@]}" 2>&1 | tee "$RUN_DIR/console.log"
