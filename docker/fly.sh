#!/usr/bin/env bash
# Hardware mission inside the netcam container (tag netcam): same launch as on Ubuntu, vision from the in-container
# tracker (docker/netcam_tracker.sh). Dry run unless dry_run:=false is given (put it LAST).
#   docker compose exec netcam swarm-fly drones:=m2,m1 task:=line
#   docker compose exec netcam swarm-fly drones:=4 task:=circle wave_seconds:=30 dry_run:=false
#   docker compose exec netcam ./operator.sh land        docker compose exec netcam ./kill.sh
set -eo pipefail
cd "${WS:-/ws}"
set +u
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
source install/setup.bash
exec ros2 launch swarm_v4 hardware_mission.launch.py vision:=d455 d455_port:=0 \
    hardware_config:="${SWARM_HARDWARE_CONFIG:-/ws/src/swarm_v4/config/hardware.yaml}" "$@"
