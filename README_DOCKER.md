# Running the Pluto swarm in Docker

Image: ROS 2 Jazzy (Ubuntu 24.04) + apt numpy/scipy/OpenCV 4.6 (the repo's own ArUco shim handles the old OpenCV) +
Gazebo Harmonic (default viewer) + pybullet (fallback viewer, compiled once in a builder stage) + the workspace pre-built with `colcon build --symlink-install`.

## Build
```bash
docker compose build              # ~10-20 min the first time (pybullet compiles from source), cached afterwards
# options:  WITH_PYBULLET=0 (skip the long pybullet compile)  WITH_GUI_TOOLS=0 (no rviz2)  WITH_GAZEBO=0 (no Gazebo)
WITH_PYBULLET=0 docker compose build
```
If your host uid is not 1000: `export USER_UID=$(id -u) USER_GID=$(id -g)` before building and running.

## Run
```bash
docker compose run --rm test        # offline tests  (python3 -m pytest -m "not slow")
docker compose run --rm headless    # 4-drone mission, no window
docker compose run --rm --service-ports sim    # 4-drone mission with the Gazebo window IN YOUR BROWSER
docker compose run --rm shell       # interactive shell, ROS + workspace already sourced
```
**3-D window (default `sim` service):** the container runs a virtual desktop (Xvfb + openbox + x11vnc + noVNC) and
Gazebo draws into it with software OpenGL. Open <http://localhost:6080/vnc.html?autoconnect=1&resize=scale> after the
container prints the URL. No host X server, GPU or `xhost` is needed. The first run calibrates the camera (~2 min
under software rendering); that is cached in the `ros_cache` volume. Double-click the Gazebo title bar to maximise it.
Port 6080 is published on `127.0.0.1` only and has no password, so it is not reachable from other machines.

**Native window (`sim-x11`)** needs a native Docker Engine (docker-ce). Docker Desktop refuses to mount `/tmp/.X11-unix`.

Any script flag works, e.g. `docker compose run --rm --service-ports sim swarm-web-desktop ./run_v4_mission.sh -n 6 --task both --rviz`
or `docker compose run --rm headless ./run_scenario.sh <scenario>`. Viewer: Gazebo by default, `--pybullet` for PyBullet.

Results: `sim_logs/` in this folder (host side).

## Camera modes (one image, both pipelines)

The same image runs the depth-camera pipeline (`rgbd`, default) and the RGB-only pipeline (`rgb`, e.g. a Logitech C920).
Pick one at run time; nothing is rebuilt and no second image exists:

```bash
docker compose run --rm headless                              # rgbd (default)
CAMERA_MODE=rgb docker compose run --rm headless              # RGB-only camera pipeline
docker compose run --rm headless ./run_v4_mission.sh --camera-mode rgb --no-gui --viewer none -n 6
CAMERA_MODE=rgb docker compose run --rm --service-ports sim   # RGB mode with the browser Gazebo window
```

The real-drone `hardware` service uses the RGB estimator by default (`estimator:=legacy` restores the old one).
Details and measurements: `docs/RGB_ESTIMATOR.md`.

## Real drones
```bash
# 1. put drone IPs + camera calibration into src/swarm_v4/config/hardware.yaml (or a copy under this folder)
docker compose run --rm shell ros2 run swarm_v4 hw_preflight --config /ws/src/swarm_v4/config/hardware.yaml
docker compose up hardware                        # DRY RUN (never arms). Open http://localhost:8080/ on the host.
docker compose run --rm --service-ports hardware ros2 launch swarm_v4 hardware_mission.launch.py \
    hardware_config:=/ws/src/swarm_v4/config/hardware.yaml dry_run:=false     # flies; read docs/HARDWARE_INTERFACE.md first
```
The `hardware` service reaches the drones with outbound TCP through Docker's NAT and publishes the camera page on
`127.0.0.1:8080`. Use `up`, or `run --service-ports`: plain `run` does not publish ports.

No camera calibration file yet? `SKIP_CAMERA_CALIBRATION=true docker compose up hardware` (PowerShell:
`$env:SKIP_CAMERA_CALIBRATION="true"` first) runs on the nominal lens model, with depth from the marker size and the
barometer. Positions are biased (worst near the image edges): test use only. Same switch: launch argument
`skip_calibration:=true`, or `hw_preflight --skip-calibration`.

Fewer drones than `hardware.yaml` lists (e.g. ONE drone)? Preflight requires every drone it flies, so select them:
`HARDWARE_DRONES=D1 docker compose up hardware` (PowerShell: `$env:HARDWARE_DRONES="D1"` first; `D1,D2` for two).
Ids must stay consecutive from D1: to fly another physical drone alone, put its `ip` / `marker_id` under `D1`.
Only the selected drones' IPs must be set. Same switch: launch argument `drones:=D1`, or `hw_preflight --drones D1`.
One drone in simulation needs no switch: `./run_v4_mission.sh -n 1` (any task).
The camera is opened by the browser on the host, not by the container.

## Real drones with the D455 depth camera: network camera (`netcam` service)
Docker cannot open the D455 over USB (Docker Desktop has no USB pass-through), so the camera is opened on the HOST by a
small streamer and its frames (colour + lossless 16-bit depth + the camera's own calibration) go into the container,
where the SAME tracker code runs and publishes the same ROS topics. Works on Windows and Ubuntu.
The Ubuntu default without Docker is unchanged: `./run_d455_tracker.sh` (camera over USB), then `ros2 launch ...`.

On the host (camera on USB 3; only Python + `pip install pyrealsense2 numpy opencv-python`, no swarm code needed):
```powershell
powershell -ExecutionPolicy Bypass -File tools\run_d455_stream.ps1          # Windows (creates tools\.venv_stream once)
python3 tools/d455_stream_server.py --push 127.0.0.1:8093                     # Ubuntu
```
Page http://127.0.0.1:8094/ shows live colour + depth and the stream rate. Then:
```bash
docker compose up netcam                                         # tracker in the container: floor calibration 8 s, then TRACKING
docker compose exec netcam swarm-fly drones:=m2,m1 task:=line    # dry run (never arms)
docker compose exec netcam swarm-fly drones:=4 task:=line dry_run:=false   # REAL flight: dry_run:=false LAST
docker compose exec netcam ./kill.sh                             # emergency disarm   (./operator.sh land = gentle land)
```
(Older Docker on Ubuntu: `docker-compose` with a hyphen.) Only ONE program may hold the camera: stop
`./run_d455_tracker.sh` before starting the streamer. Not done in Docker: the tape-square calibration at tracker start
(it needs the camera directly) -> `camera.mount_x/y/yaw` in hardware.yaml stay as last calibrated.
Network cost measured on one PC: raw colour + zlib depth 30 fps, ~27 ms camera-to-pose (png colour: 17 fps, too slow).
Browser depth experiment: `tools\run_d455_stream.ps1 -ProbeOnly` (or `--probe-only`) opens http://127.0.0.1:8094/probe,
which tells whether that browser can read real 16-bit D455 depth.

## Notes
* Source is bind-mounted at `/ws`; `build/ install/ log/` live in named volumes. After pulling an image update that adds
  nodes (as the RGB mode did), run `docker compose down -v` once so the volumes pick up the new entry points (the
  simulation scripts and the `hardware` service also rebuild on start). After changing the Dockerfile or dependencies:
  `docker compose build && docker compose down -v`.
* Line endings: `.gitattributes` forces LF for `*.sh`; the Dockerfile also normalises them.
* Without pybullet, `pytest` over the whole `tests/` folder collects nothing (a module-level skip in `tests/viz`);
  the image includes pybullet, so this does not happen there.
