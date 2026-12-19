#!/usr/bin/env bash
# Start the WHOLE dashboard with one command (2026-12-05, tag hwrun):
#   - hardware adapter WITH the Run panel (port 8766, ROS_DOMAIN_ID 42): Live Demo can start the hardware launch
#     (dry run or real flight), LAND and KILL; Previous Flights, Mission Setup
#   - simulation adapter (port 8765, ROS_DOMAIN_ID 88): Simulation tab Start/Stop
#   - frontend (Vite dev server, http://127.0.0.1:5173)
# You still start the camera tracker yourself first: ./run_d455_tracker.sh
#
#   ./dashboard.sh              everything, opens the browser
#   ./dashboard.sh --no-open    do not open a browser
#   ./dashboard.sh --read-only  hardware adapter without the Run panel (old behaviour)
# Ctrl+C stops all three (a launch started from the dashboard is stopped by its adapter: land first!).
set -uo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
REPO="$PWD"
OPEN=1; CONTROL=--control
for a in "$@"; do
  case "$a" in
    --no-open) OPEN=0 ;;
    --read-only) CONTROL= ;;
    -h|--help) sed -n 2,13p "$0"; exit 0 ;;
    *) echo "unknown option $a" >&2; exit 2 ;;
  esac
done

set +u                                   # ROS setup scripts read unset variables
source /opt/ros/jazzy/setup.bash || { echo "ROS 2 Jazzy not found (/opt/ros/jazzy)" >&2; exit 1; }
source install/setup.bash || { echo "workspace not built: colcon build --symlink-install --base-paths src" >&2; exit 1; }
set -u
export ROS_DOMAIN_ID=42

busy=0
for port in 8765 8766 5173; do
  if ss -ltnH "sport = :$port" 2>/dev/null | grep -q .; then
    echo "port $port is already in use: $(ss -ltnpH "sport = :$port" 2>/dev/null | sed -E 's/.*users:\(\((.*)\)\).*/\1/')" >&2
    busy=1
  fi
done
if [ "$busy" = 1 ]; then
  echo "Stop the old dashboard parts first (Ctrl+C in their terminals, or: pkill -INT -f 'run_adapter.py|run_hw_adapter.py|node_modules/.bin/vite')" >&2
  exit 1
fi
[ -d dashboard/node_modules ] || { echo "installing dashboard packages (npm ci) ..."; (cd dashboard && npm ci) || exit 1; }

LOGDIR="$REPO/logs/dashboard"; mkdir -p "$LOGDIR"
PIDS=()
cleanup() {
  trap - INT TERM EXIT
  echo; echo "stopping the dashboard ..."
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  for _ in $(seq 1 50); do
    alive=0; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [ "$alive" = 0 ] && break; sleep 0.2
  done
  for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done
}
trap cleanup INT TERM EXIT

python3 dashboard/adapter/run_hw_adapter.py $CONTROL --domain 42 --log-dir "$HOME/swarm_hw_logs" \
  > "$LOGDIR/hw_adapter.log" 2>&1 & PIDS+=($!)
python3 dashboard/adapter/run_adapter.py > "$LOGDIR/sim_adapter.log" 2>&1 & PIDS+=($!)
(cd dashboard && exec npm run dev -- --strictPort) > "$LOGDIR/vite.log" 2>&1 & PIDS+=($!)

ok=0
for _ in $(seq 1 40); do
  if ss -ltnH 'sport = :5173' | grep -q . && ss -ltnH 'sport = :8766' | grep -q . && ss -ltnH 'sport = :8765' | grep -q .; then ok=1; break; fi
  sleep 0.5
done
if [ "$ok" != 1 ]; then
  echo "something did not start; logs in $LOGDIR:" >&2
  tail -n 5 "$LOGDIR"/*.log >&2
  exit 1
fi
echo "dashboard running: http://127.0.0.1:5173   (Live Demo = hardware ${CONTROL:+with the RUN panel}, Simulation, Previous Flights)"
echo "logs: $LOGDIR   ·   Ctrl+C here stops everything"
pgrep -f 'd455f_aruco_tracker/tracker_node' >/dev/null || echo "NOTE: the camera tracker is not running: start ./run_d455_tracker.sh"
[ "$OPEN" = 1 ] && command -v xdg-open >/dev/null && xdg-open "http://127.0.0.1:5173/#/live" >/dev/null 2>&1 &
wait -n "${PIDS[@]}"
echo "a dashboard part exited; see $LOGDIR" >&2
