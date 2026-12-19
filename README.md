# Pluto Swarm — Multi-Quadrotor Simulation & Real-Hardware Framework (v4.2)

A ROS 2 Jazzy stack for a swarm of 1–10 Pluto 1.2 micro-quadrotors flying synchronized travelling-wave formations
(circle, line, or both in sequence) under an overhead camera. The **same** estimator, mission executive, planner,
safety supervisor and controller run in two worlds:

* **Simulation** — 6-DoF physics, ray-cast RGB-D (or RGB-only) camera, delayed RC link, 34 fault scenarios, Gazebo
  Harmonic / PyBullet viewers. Nothing is armed.
* **Real hardware** — Pluto drones over Wi-Fi (MSP over TCP) tracked by an Intel RealSense **D455** ArUco tracker
  (or a browser-fed webcam). Flown with up to four drones indoors in a 3 × 3 m arena.

```
ground start → clock sync → overhead camera → ArUco (+ depth) perception → EKF fusion → mission executive
→ CBS formation planning → independent fault supervisor (v5) → cascaded heading-aligned PID + safety QP gate
→ RC link → drone (6-DoF physics in sim, Pluto firmware on hardware) → smooth landing
```

> **⚠️ Real drones fall.** Hardware runs default to `dry_run:=true` (never arms). Before any live flight read
> [RUN_GUIDE.md](RUN_GUIDE.md) and keep `./kill.sh` ready in its own terminal. Simulation plant parameters are
> representative, not measured; the per-drone hardware values (throttle lines, trims, yaw offsets) **are** measured
> and live in `src/swarm_v4/config/hardware*.yaml`.

---

## Highlights of Version 4.2

* **Real-hardware path**: `hardware_mission.launch.py` swaps the simulated plant and camera for `pluto_bridge_node`
  (MSP to each drone) and `d455_bridge_node` / `hw_vision_node` (camera). Everything else is the same code as in simulation.
* **Battery-compensated hover throttle**: each drone has a measured line
  `hover = hover_throttle + counts_per_volt × (4.13 − V_cell)`, fitted from flight logs with `./fit_throttle.sh`.
* **Hardened Failsafe Supervisor (v5)**: per-drone authority (`CLOSED_LOOP`, `FALLBACK`, `FALLBACK_CTRL`, `NO_LINK`,
  `OFF`), so one degraded, blind or link-lost drone no longer blocks healthy ones. Adds horizontal keep-out columns,
  a leaky-bucket controller-block accumulator, camera + baro touchdown cross-check and an independent fallback RC channel.
* **CBS+ Acquisition Planner**: a tiered ladder (`direct` → `cbs` → `cbs_deep` → `prioritized` → v4 A*) for
  collision-free transitions from the ground layout into formation.
* **Centralized parameters (`mission.yaml` + `hardware.yaml`)**: flight limits, formation, wave, rotation, take-off, landing,
  PID gains and failsafe thresholds in `mission.yaml`; every drone and camera fact in `hardware.yaml`. Edits apply on the next run, **no rebuild**.
* **Smooth exponential landing** and **smoothed take-off** (z-command low-pass during TAKEOFF/SETTLE on hardware).
* **Heading-aligned cascaded PID**: desired world accelerations are rotated into the body frame using the measured
  yaw, so drones translate in any direction without yawing first.
* **GCS ↔ drone clock sync** (`clock_sync_node`): NTP-style probes bound latency and offset before arming.
* **Two camera pipelines**: RGB-D (depth back-projection) or RGB-only (pixel ray + marker-size range + barometer).
* **D455 over the network (for Docker)**: a small host streamer sends colour + lossless 16-bit depth + calibration into
  the container, where the same tracker code runs. The normal USB tracker stays the default ([details](#d455-camera-three-ways-to-connect-it)).
* **Web dashboard**: live view of a real flight (arena, heights, battery, phases), a Run panel (dry run / real flight,
  LAND, KILL), simulation start/stop, previous-flight replays ([details](#web-dashboard)).
* **Viewers**: Gazebo Harmonic (default when installed) or PyBullet, with arena, axes, camera and path trails.
* **Offline tools**: pure-Python fault matrix for all 34 scenarios, planner benchmark, flight-log index and a
  battery/thrust dataset exporter.
* **~500 offline tests** covering estimator, planner, controller, supervisor, hardware bridge, physics and viewers.

![Pluto Swarm web dashboard: Live Demo with the 3-D view of a 4-drone circle wave and per-drone telemetry](dashboard.png)

*Web dashboard (`./dashboard.sh`, see [Web dashboard](#web-dashboard)), Live Demo tab (sample preview): 4-drone circle wave in 3-D with the planned wave, mission timeline, and per-drone altitude, xy error, link RTT and camera age.*

---

## Report & Video Demonstration

| What | Where |
|:---|:---|
| Technical documentation (28 pages): architecture and software design, swarm algorithms and trajectory planning, simulation and hardware integration, external positioning and drift correction, safety and testing methodology, scalability | [`report/5709_technical_report.pdf`](report/5709_technical_report.pdf) |
| Performance and testing report (10 pages): test setup, formation accuracy, synchronisation and wave tracking, safety and separation, localisation and drift correction, mission reliability and simulation, failure analysis | [`report/5709_performance_report.pdf`](report/5709_performance_report.pdf) |
| Video demonstration: Task 1 (line + wave) and Task 2 (circle + wave), each in Gazebo simulation and on the real drones | [`video_demonstration/README.md`](video_demonstration/README.md) (video files and download link) |

---

## Table of Contents

- [Report & Video Demonstration](#report--video-demonstration)
- [Setup & Deployment for Hardware Evaluation](#setup--deployment-for-hardware-evaluation)
- [What This Project Does](#what-this-project-does)
- [Prerequisites](#prerequisites)
- [Installation](#installation)
- [Quick Start (Your First Simulation)](#quick-start-your-first-simulation)
- [Flying Real Drones](#flying-real-drones)
- [D455 camera: three ways to connect it](#d455-camera-three-ways-to-connect-it)
- [Web dashboard](#web-dashboard)
- [Camera Modes: RGB-D or RGB-only](#camera-modes-rgb-d-or-rgb-only)
- [System Architecture](#system-architecture)
- [Parameters & Configuration Files](#parameters--configuration-files)
- [Project File Structure](#project-file-structure)
- [Running Simulations — Complete Guide](#running-simulations--complete-guide)
- [All Available Fault Scenarios](#all-available-fault-scenarios)
- [Understanding the Output](#understanding-the-output)
- [Creating Your Own Scenarios](#creating-your-own-scenarios)
- [Running Tests](#running-tests)
- [Configuration Reference](#configuration-reference)
- [Timing, Pacing & Clock Model](#timing-pacing--clock-model)
- [Troubleshooting & FAQs](#troubleshooting--faqs)
- [Where to Change What](#where-to-change-what)
- [Known Limitations & Open Issues](#known-limitations--open-issues)
- [Imports & Starting v5](#imports--starting-v5)
- [License](#license)

---

## Setup & Deployment for Hardware Evaluation

Complete path from an empty PC to a real flight. Two ways to install; both fly the same code with the same
configuration files. **Option A (native Ubuntu)** is the setup the drones were tuned and flown with. **Option B
(Docker image)** runs everything in a container on Windows or Ubuntu.

### 1. Hardware you need

| Item | Requirement |
|:---|:---|
| Drones | 1–4 Drona Aviation **Pluto** quadrotors (MSP over TCP port 23, Wi-Fi), charged packs (≥ 4.0 V/cell resting is best; never fly < 3.85 V) |
| Markers | one ArUco tag per drone on top, **DICT_4X4_50**, black square **58 mm**, ids **2, 1, 3, 4** (printable PNGs: `d455f_aruco/d455f_aruco_ros2/aruco_markers/`) |
| Camera | **Intel RealSense D455 / D455F**, USB 3 port, mounted **looking straight down at ~2.9 m** above the floor |
| Arena | **3 m × 3 m** floor area marked by a **white tape square** (5 cm tape); world origin = its centre; room height ≥ 3 m |
| Network | one Wi-Fi router/AP for drones + PC; the PC can be wired to it. Every drone needs a fixed (DHCP-reserved) IP |
| PC | Ubuntu 24.04 (Option A) or Windows 10/11 / Ubuntu with Docker (Option B); 8 GB RAM, ~15 GB free disk |

### 2a. Option A — native Ubuntu 24.04 (reference setup)

```bash
# copy the project folder (including d455f_aruco/, the camera tracker) to the PC, e.g. ~/DRONA/pluto-swarm-sim
bash setup_new_pc.sh            # apt: ROS 2 Jazzy, RealSense SDK 2.59 + udev rules, tracker venv + build, colcon build
                                #   (--no-apt = only rebuild; --tests = also run the quick tests)
# log out and in once (camera permission group)
```

Every terminal then starts with:
```bash
cd ~/DRONA/pluto-swarm-sim && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
```

### 2b. Option B — Docker image

The image contains ROS 2 Jazzy, the full swarm code (built), Gazebo, and the D455 tracker with its own Python
environment. Only the camera stays on the host (Docker cannot open USB on Windows): a small streamer sends its frames
into the container.

**Get the image** — either load the delivered file or build it from the project folder:
```bash
docker load -i pluto-swarm.tar.gz                 # delivered image  ->  pluto-swarm:latest
docker compose build                              # or build it (Ubuntu with older Docker: docker-compose build)
```
(The project owner creates the file with `docker save pluto-swarm:latest | gzip > pluto-swarm.tar.gz`.)

Run the compose commands from the project folder: `docker-compose.yml` mounts it, so `src/swarm_v4/config/*.yaml`
edited on the host are used by the container without rebuilding.

**Host side (once):** install Python 3.10–3.12 and `pip install pyrealsense2 numpy opencv-python`
(Windows: `tools\run_d455_stream.ps1` does it in `tools\.venv_stream`). Plug the D455 into USB 3.

**Each session:**
```bash
# host, terminal 1: camera streamer  (page http://127.0.0.1:8094/ shows live colour + depth)
powershell -ExecutionPolicy Bypass -File tools\run_d455_stream.ps1          # Windows
python3 tools/d455_stream_server.py --push 127.0.0.1:8093                     # Ubuntu
# terminal 2: tracker in the container (floor calibration ~8 s, then TRACKING)
docker compose up netcam
# terminal 3: kill switch, ready before every flight
docker compose exec netcam ./kill.sh
# terminal 4: mission
docker compose exec netcam swarm-fly drones:=m2,m1 task:=line                 # DRY RUN (never arms)
docker compose exec netcam swarm-fly drones:=4 task:=line dry_run:=false      # REAL flight (dry_run:=false LAST)
docker compose exec netcam ./operator.sh land                                 # gentle land of all drones
```
Flight logs: Docker volume `hw_logs` (`docker compose exec netcam ls ~/swarm_hw_logs`). Only one program may use
the camera: stop the streamer before running `./run_d455_tracker.sh` natively, and the other way round.
In Docker the floor-tape calibration is not run at tracker start, so `camera.mount_x/y/yaw` (below) must already be set.
More: [README_DOCKER.md](README_DOCKER.md).

### 3. Configuration for your site (`src/swarm_v4/config/`)

All drone and camera facts are in **`hardware.yaml`**; mission behaviour is in **`mission.yaml`**. Edits apply at the
next launch (no rebuild on a symlink install / Docker bind mount). Values to check or set:

**`hardware.yaml` → `drones:`** (one entry per drone, `D1`..`D4`)

| Key | Meaning | How to get it |
|:---|:---|:---|
| `ip`, `port` | drone address, MSP port 23 | router DHCP list, or `./update_ips.sh` (finds drones by MAC) |
| `marker_id` | ArUco id on that drone | the printed tag (2, 1, 3, 4) |
| `marker_yaw_offset_deg` | tag rotation vs the drone's nose (0 = tag top edge to the nose, CCW +) | how the tag was stuck on |
| `hover_throttle`, `hover_counts_per_volt`, `hover_ref_v_per_cell` | battery-compensated hover line `hover = hover_throttle + counts_per_volt × (4.13 − V)` | `./fit_throttle.sh --marker N --last 6 --write` after a few flights; start with ~1620 / 250 |
| `roll_trim`, `pitch_trim` | stick trims (counts) | 0 first; adjust if a drone drifts the same way at every lift-off |

**`hardware.yaml` → `arena:` / `camera:`**

| Key | Meaning |
|:---|:---|
| `arena.size_x_m / size_y_m / height_m` | tape square and room height (3.0 / 3.0 / 3.048); must match `mission.yaml arena` (the launch refuses > 1 cm difference) |
| `camera.calibration_file` | lens calibration, relative name: `d455_rgb_1280x720.yaml` (in the same folder) |
| `camera.mount_height_m` | lens height above the floor (~2.92) |
| `camera.mount_x_m / mount_y_m / mount_yaw_deg`, `world_axis_turn_deg` | where flight (0,0) and +x/+y are in the camera image. **Native: set automatically** by `./run_d455_tracker.sh` from the tape square at every start. Docker: copy the values from a native run, or set them by hand |
| `camera.mount_tilt_deg` | camera tilt from straight down (`python3 tools/calibrate_d455.py`) |

**`mission.yaml`** (defaults are the evaluated ones): hover height and wave (`wave:` amplitude 0.20 m, period 6 s),
formations (`formation.line` along y, spacing 0.75 m; `formation.circle` radius 0.85 m), speed limit
`flight.max_speed_mps` 0.40, separation (`separation:`), geofence ±1.5 m, take-off/landing, PID gains, failsafes
(`failsafe:`). The camera tracker's height hint is `CAMERA_HEIGHT` in `run_d455_tracker.sh` (2.94).

Network: one PC per drone network — two PCs on `ROS_DOMAIN_ID=42` at once would both command the drones.

### 4. Evaluation run (native commands; Docker: see 2b)

```bash
./battery.sh                                   # 0. every drone answers, packs ≥ 4.0 V/cell
./run_d455_tracker.sh                          # T1 camera; wait for "=== TAPE ORIGIN SET ===" and TRACKING
./kill.sh                                      # T2 emergency disarm, typed and ready (motors stop, drone falls)
ros2 launch swarm_v4 hardware_mission.launch.py drones:=m2,m1 task:=line                 # T3 dry run first
ros2 launch swarm_v4 hardware_mission.launch.py drones:=4 dry_run:=false                 # line + 18 s wave
ros2 launch swarm_v4 hardware_mission.launch.py drones:=4 task:=circle wave_seconds:=30 dry_run:=false
./operator.sh land                             # gentle land at any time
```
Or from the web page: `./dashboard.sh` → Live Demo → Hardware → Run panel ([Web dashboard](#web-dashboard)).

Before each flight: drones on the floor **≥ 0.55 m apart**, within **x ±0.85 m** of the centre (camera view), near
their slots (line along y); do not touch them until `ACC_CAL DONE`; tracker started < 20 min ago (restart it otherwise).
After a landing, if a drone stays armed, press `./kill.sh` before the next launch.

### 5. What a run produces

`~/swarm_hw_logs/live_<YYYYmmdd_HHMMSS>/`: `mission_v4_n<N>_report.json` (outcome `COMPLETED` / stop reason,
events, faults), `record.jsonl` (all telemetry, estimates, references), `manifest.json` (launch arguments and
config). One-line summaries: `python3 tools/flight_log_index.py --since live_<stamp>`; replays: dashboard → Previous Flights.

### 6. Quick checks if something refuses

| Message | Fix |
|:---|:---|
| `PREFLIGHT_REJECTED ACC_CALIBRATION_FAILED ... armed` | a drone was still armed from the last run: `./kill.sh`, relaunch |
| `PREFLIGHT_GROUND_GEOFENCE` / separation refusal | move drones inside the start area, ≥ 0.55 m apart |
| `PERCEPTION_LOST` / marker not seen | tag flat and visible; nudge a resting drone a few cm; tracker < 20 min old |
| `RC_LINK_LOSS_PERSISTS` | Wi-Fi: check the drone answers `./battery.sh`; keep the PC near the AP |
| `IDENTITY_MISMATCH` | wrong `marker_id` ↔ `ip` pairing in `hardware.yaml` (or a weak pack: charge it) |

---

## What This Project Does

The swarm flies coordinated formations while performing a synchronized vertical travelling wave
(`z = hover + A·sin(2πt/T − 2πk·slot/N)`). The full perception-to-control pipeline:

1. **Plant** — *sim*: 6-DoF rigid body with motor lag, drag, ground contact, wind/gusts, RC link delay/loss.
   *hardware*: Pluto 1.2 drones (MagisV2 firmware) driven with `MSP_SET_RAW_RC` over TCP.
2. **Clock sync** — the GCS measures each drone's round-trip time and clock offset before take-off.
3. **Overhead camera** — *sim*: ray-cast RGB-D camera rendering ArUco markers with noise and latency.
   *hardware*: D455 at ~2.8 m (or a webcam streamed from a browser page).
4. **Perception** — ArUco detection; 3D position from depth, or from pixel ray + marker size.
5. **Estimation** — EKF with fixed-lag out-of-order replay fusing camera, barometer and IMU heading.
6. **Planning** — Hungarian slot assignment, CBS+ acquisition ladder, phase-synchronized wave generator.
7. **Control** — cascaded PID (position → velocity → attitude → RC) with heading alignment, a safety QP gate and
   per-drone battery-compensated hover throttle.
8. **Supervision** — independent fault supervisor: per-drone authority, keep-out columns, HOLD / LAND / DISARM.
9. **Landing** — height-dependent exponential sink profile, touchdown detection and disarm.

Simulation ships **34 fault/disturbance scenarios** (RC blackouts, occlusions, identity swaps, sensor jumps, motor
degradation, wind, tilt kicks, multi-fault cascades) for systematic resilience testing.

---

## Prerequisites

| Requirement | Version | Notes |
|:---|:---|:---|
| **Ubuntu** | 24.04 LTS | WSL2 on Windows also works (WSLg provides the display) |
| **ROS 2** | Jazzy Jalisco | Installed at `/opt/ros/jazzy/` |
| **Python** | 3.12+ | Ships with Ubuntu 24.04 |
| **OpenCV** | ≥ 4.7 | With ArUco contrib (`pip install opencv-contrib-python`) |
| **NumPy / SciPy** | ≥ 1.24 / ≥ 1.10 | `pip install numpy scipy` |
| **colcon** | Any | `python3-colcon-common-extensions` |
| **PyBullet** | Any | Lightweight viewer and fallback when Gazebo is missing (`pip install pybullet`) |

### Optional

| Tool | Purpose | Install |
|:---|:---|:---|
| **Gazebo Harmonic** | Default 3D viewer (falls back to PyBullet without it) | `sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10` |
| **pytest ≥ 7** | Test suite | `pip install pytest` |
| **matplotlib ≥ 3.7** | Benchmark plots | `pip install matplotlib` |
| **rqt_image_view** | Camera overlay (`--image-view`) | `sudo apt install ros-jazzy-rqt-image-view` |
| **rviz2** | Desired vs actual paths (`--rviz`) | `sudo apt install ros-jazzy-rviz2` |
| **Docker** | Run everything in a container | see [README_DOCKER.md](README_DOCKER.md) |

### Hardware only

* Pluto 1.2 drones with an ArUco marker on top (5.5 cm, DICT as configured in `hardware.yaml`), on the same Wi-Fi as the GCS.
* Intel RealSense D455 mounted looking down (~2.8 m), plus the separate **D455 ArUco tracker** repository
  (`d455f_aruco/d455f_aruco_ros2` inside this repo, git-ignored, copied by USB; started by `./run_d455_tracker.sh`) — *or* any webcam via the browser page.

---

## Installation

```bash
# 1. Clone
git clone <this-repo-url> pluto-swarm-sim
cd pluto-swarm-sim

# 2. Python dependencies
pip install numpy scipy opencv-contrib-python pybullet
pip install pytest matplotlib                  # optional: tests and plots

# 3. Optional: Gazebo Harmonic viewer
sudo apt install gz-harmonic python3-gz-transport13 python3-gz-msgs10

# 4. Build once (symlink install: later code/config edits need NO rebuild)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

> **Note**: the first simulation run calibrates the simulated RGB-D camera (~1 min) and caches it in `~/.ros/swarm_v4/`.

---

## Quick Start (Your First Simulation)

### Step 1: Run the baseline

```bash
./run_v4_mission.sh                 # Gazebo window if installed, otherwise PyBullet
./run_v4_mission.sh --pybullet      # force the lightweight PyBullet window
```

**4 drones**, **circle formation**, **10 s travelling wave**, real-time (1×):

* **~0–6 s**: clock sync check, then staggered take-off (0.6 s apart).
* **~6–21 s**: CBS formation planning and transit to the formation slots.
* **~21–31 s**: travelling wave — drones bob up and down with coordinated phase offsets.
* **~31 s+**: smooth landing, touchdown, disarm.

**Window legend**: bright lines = actual flight paths; dark lines + balls = desired reference setpoints.
Press **Ctrl+C** to close after landing (the window stays open on purpose).

### Step 2: Run a fault scenario

```bash
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one
```

Drops D2's RC link for 0.4 s during the wave; exits by itself when the mission report is written.

### Step 3: Check the result

```bash
cat sim_logs/scenario_link_rc_blackout_short_one_*/mission_v4_n4_report.json | python3 -m json.tool | head -30
```

---

## Flying Real Drones

Full step-by-step procedure: **[RUN_GUIDE.md](RUN_GUIDE.md)** (D455, multi-drone) ·
[FLIGHT_GUIDE.md](FLIGHT_GUIDE.md) (single drone, sign checks, PID tuning) ·
[docs/HARDWARE_INTERFACE.md](docs/HARDWARE_INTERFACE.md) (bridge, MSP protocol, state machine).

### Safety rules

* `dry_run:=true` is the default: everything runs but nothing is armed. Fly only with `dry_run:=false`.
* Keep **`./kill.sh`** typed in a spare terminal: it disarms every drone immediately over direct TCP (works even if ROS
  is frozen). Motors stop and the drone **falls**. For a gentle landing use `./operator.sh land`.
* Drones at least **0.55 m apart** on the floor (preflight refuses below 0.50 m), inside the start area, not moving.
  Accelerometer calibration runs at every launch — do not touch the drones until `ACC_CAL DONE`.
* Start only with charged packs (≥ ~3.75 V/cell resting, check with `./battery.sh`). Low packs lose thrust and fall.
* Above ~1.3 m the camera's view shrinks: start drones within x ±1.0 m, y ±0.6 m of the arena centre.

### Three terminals

Every terminal first:

```bash
cd pluto-swarm-sim && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
```

```bash
# T1 — camera (start first, leave running)
./run_d455_tracker.sh

# T2 — kill switch (keep your hand on Enter)
./kill.sh

# T3 — mission
ros2 launch swarm_v4 hardware_mission.launch.py drones:=4 dry_run:=false
#   defaults: D455 tracker on this PC, task line, 18 s wave, config/mission.yaml + config/hardware.yaml
#   task:=circle wave_seconds:=30 | task:=hover wave_seconds:=60 | task:=line,circle
```

While it flies:

```bash
./operator.sh land      # supervisor lands every drone gently
./operator.sh kill      # disarm via ROS (./kill.sh is the direct path)
```

### Choosing which drones fly

Drones are identified by their **ArUco marker** (and MAC). All of them live in ONE file, `config/hardware.yaml`;
`drones:=` picks who flies (1–4 on hardware):

| `drones:=` | Flies |
|:---|:---|
| `4` | the first four drones of hardware.yaml (D1..D4) |
| `D1,D2` | those slots |
| `m2,m3` | the drones with markers 2 and 3 (renumbered D1, D2 for this run) |

A single drone flies `task:=hover` (line / circle need a formation).

### Hardware helper scripts

| Command | What it does |
|:---|:---|
| `./battery.sh` (`--watch`) | Battery of every drone, read-only (no mission running) |
| `./update_ips.sh` | Finds drones by MAC on the Wi-Fi and rewrites their IPs in the configs |
| `./fit_throttle.sh --marker N --last 6` | Fits that drone's hover-throttle line from recent flights (`--write` backs up and edits every config with that marker) |
| `python3 tools/flight_log_index.py --since live_<stamp>` | One-line summary per flight (outcome, faults, battery) |
| `python3 tools/export_battery_dataset.py` | Exports all flights to `Drone_Battery_Modelling/` (per-drone CSVs, thrust table, notes) |
| `ros2 run swarm_v4 hw_preflight --config <file>` | Checks config, calibration and every drone link; never arms (`--watch`: props-off sign check) |
| `ros2 run swarm_v4 hw_bench --write-config /tmp/bench.yaml` | Mock drones + synthetic frames for a closed-loop bench without hardware |

### Hardware logs

`~/swarm_hw_logs/<dry|live>_<YYYYmmdd_HHMMSS>/` — `record.jsonl` (`{"t", "topic", "data"}` per line: telemetry,
estimates, RC candidates, mission status, detections) and `mission_v4_n<N>_report.json` (outcome, events,
`faults_logged`). Tracker raw logs go to `logs/` (git-ignored).

---

## D455 camera: three ways to connect it

All three run the **same tracker code** and feed the mission the same data (`vision:=d455`, the launch default).
Only ONE program may use the camera at a time.

| Setup | Camera runs in | How | When |
|:---|:---|:---|:---|
| **Ubuntu, no Docker (default)** | this PC, USB | `./run_d455_tracker.sh`, then `ros2 launch swarm_v4 hardware_mission.launch.py ...` | normal flying |
| **Docker (Windows or Ubuntu)** | host streams it into the container | host: `tools\run_d455_stream.ps1` (Windows) or `python3 tools/d455_stream_server.py --push 127.0.0.1:8093`; then `docker compose up netcam` | everything in Docker |
| Tracker on a Windows host, results by TCP | Windows | `tools\run_d455_windows.ps1` + launch `d455_port:=8091` | older Windows path |

**Network camera (Docker):** `tools/d455_stream_server.py` needs only Python + `pip install pyrealsense2 numpy`
(opencv optional) on the host. It sends colour (bgr8), **lossless 16-bit depth** and the camera's own calibration
(intrinsics, extrinsics, depth scale) to the tracker, which rebuilds real RealSense frames from them
(`--camera-source listen:PORT`; default `usb`). Its page http://127.0.0.1:8094/ shows live colour and depth.
In the container:

```bash
docker compose up netcam                                         # tracker: floor calibration ~8 s, then TRACKING
docker compose exec netcam swarm-fly drones:=m2,m1 task:=line    # dry run
docker compose exec netcam swarm-fly drones:=4 dry_run:=false    # REAL flight (dry_run:=false LAST)
docker compose exec netcam ./kill.sh                             # emergency disarm
```

Not done in Docker: the floor-tape calibration at tracker start (it needs the camera itself), so the
`camera.mount_x/y/yaw` values in hardware.yaml stay as last calibrated on Ubuntu. Measured with the real D455F
(network mode, drones on the floor): ~28 fps, 93 MB/s on the host, all 4 markers tracked, camera-to-pose 54 ms median.
Browser experiment: `--probe-only` serves http://127.0.0.1:8094/probe, which reports whether that browser can read
real 16-bit D455 depth. Full Docker guide: [README_DOCKER.md](README_DOCKER.md).

---

## Web dashboard

```bash
./run_d455_tracker.sh        # camera first, as always
./dashboard.sh               # hardware adapter (Run panel) + simulation adapter + web page; Ctrl+C stops all
```

Opens http://127.0.0.1:5173. Tabs: **Live Demo → Hardware** (live arena, heights, battery, throttle, phase; left
panel = Run: pick markers in take-off order, task, wave, Dry run / REAL FLIGHT (checklist + type FLY), LAND, KILL,
Stop), **Simulation** (start/stop a simulated mission, ROS domain 88), **Mission Setup** (effective configuration),
**Previous Flights** (replay of `~/swarm_hw_logs`, fleet health). `./dashboard.sh --read-only` = view only, no Run panel.
The camera image is not shown in the dashboard (show it on a separate screen).
After a flight, press **Stop** before the next Run; if a drone is still armed after landing, press KILL first.
Details: [dashboard/README.md](dashboard/README.md).

---

## Camera Modes: RGB-D or RGB-only

Both pipelines publish the same topics, so planner, controller, supervisor and executive are identical.

| Mode | Camera | Perception | Estimator | Select |
|---|---|---|---|---|
| `rgbd` (sim default) | depth camera | ArUco + depth back-projection | `estimator_node` | nothing / `--camera-mode rgbd` |
| `rgb` | RGB-only (webcam, C920, …) | ArUco corners → pixel ray + marker-size range | `rgb_estimator_node` (ray + range + barometer) | `--camera-mode rgb` or `CAMERA_MODE=rgb` |

```bash
./run_v4_mission.sh -n 4                          # RGB-D (default)
./run_v4_mission.sh -n 4 --camera-mode rgb        # RGB-only
CAMERA_MODE=rgb ./run_scenario.sh sensor_baro_jump_one
```

On hardware, `vision:=d455` (default) uses the D455 tracker (`d455_port:=0` = ROS topics from `run_d455_tracker.sh`
or the Docker network camera, or a TCP port for `tools/d455_windows_sender.py`; see
[D455 camera](#d455-camera-three-ways-to-connect-it)); `vision:=browser` serves a webcam page on `http://localhost:8080/`.
With the D455 the estimator is always `legacy`; with the browser camera `estimator:=auto` picks `rgb`.

A monocular camera measures direction well and distance poorly, so the RGB estimator keeps the pixel ray and the
marker-size range apart, takes height mainly from the barometer and propagates height uncertainty into x/y.
Details: [docs/RGB_ESTIMATOR.md](docs/RGB_ESTIMATOR.md), benchmark [docs/RGB_BENCH.md](docs/RGB_BENCH.md).

---

## System Architecture

### Data flow (simulation)

```
                         /clock (simulated time master, published by the plant)
  v4_plant_node ────────────────────────────────────────────────────────────────────────┐
    │  /sim/truth_poses (camera only)                                                   │
    ▼                                                                                   │
  v4_rgbd_camera_node ──color/depth images──► v4_perception_node                        │
                                                │ /swarm/perception/detections          │
  plant ──baro_sample, imu_heading──────────┐   ▼                                       │
                                            └► estimator_node ──estimated_state, health │
                                                    │                                   │
  clock_sync_node ◄──probes/replies──► plant        ▼                                   │
         │ /swarm/time_sync/status            v4_executive_node                         │
         └─────────────────────────────────►        │ /swarm/mission_trajectory         │
                                                    ▼                                   │
                                              v4_supervisor_node (safety gate v5)       │
                                               │ /swarm/desired_trajectory              │
                                               │ /swarm/formation_status                │
                                               ├─ supervisor fallback RC ───────────────┤
                                               ▼                                        ▼
                                              controller_node ──rc_candidates──► v4_plant_node
                                               /swarm/control_status
```

**Truth boundary**: ground truth goes **only** to the camera ray-caster, the plant's barometer model and the
metrics/logger nodes. Estimator, executive, supervisor, planner and controller **never see ground truth** —
`hide_camera:=true` must end in `PREFLIGHT_REJECTED`.

Full ROS graph: [rosgraph.png](rosgraph.png). Topics, QoS and contracts: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

### What changes on hardware

| Simulation | Hardware | Notes |
|---|---|---|
| `v4_plant_node` | `pluto_bridge_node` | MSP over TCP to each drone; publishes the same telemetry topics; arming, dead-man, battery |
| `v4_rgbd_camera_node` + `v4_perception_node` | `d455_bridge_node` (D455 tracker) or `hw_vision_node` (browser webcam) | |
| `logger_node` / `metrics_node` (need truth) | `hw_recorder_node` | writes `record.jsonl` |
| estimator, executive, supervisor, controller, clock sync | **unchanged** | run on the system clock |

### ROS 2 nodes

| Node | Source | Description |
|:---|:---|:---|
| `v4_plant_node` | `nodes/v4_plant_node.py` | *Sim.* 6-DoF dynamics for N drones, `/clock` master, RC link latency/jitter/loss, sensor noise, fault injection |
| `v4_rgbd_camera_node` | `nodes/v4_rgbd_camera_node.py` | *Sim.* Ray-cast overhead RGB-D camera; self-calibrates on first start |
| `v4_perception_node` / `v4_rgb_perception_node` | `nodes/` | *Sim.* ArUco detection → 3D camera-frame poses with covariance |
| `pluto_bridge_node` | `nodes/pluto_bridge_node.py` | *HW.* Drone link: MSP RC, arm/disarm, ACC calibration, battery, hover-throttle compensation, dead-man |
| `d455_bridge_node` | `nodes/d455_bridge_node.py` | *HW.* Bridges the D455 tracker's poses into `/swarm/perception/detections` |
| `hw_vision_node` | `nodes/hw_vision_node.py` | *HW.* Browser webcam page + monocular ArUco perception |
| `hw_recorder_node` | `nodes/hw_recorder_node.py` | *HW.* Flight recorder (`record.jsonl`) |
| `clock_sync_node` | `nodes/clock_sync_node.py` | GCS ↔ drone clock sync; gates arming (`/swarm/time_sync/status`) |
| `estimator_node` / `rgb_estimator_node` | `nodes/` | EKF fusion of camera, barometer and IMU heading |
| `v4_executive_node` | `nodes/v4_executive_node.py` | Mission sequencer: preflight → take-off → planning → wave → landing; `IdentityMonitor` |
| `v4_supervisor_node` | `nodes/v4_supervisor_node.py` | Independent safety supervisor (v5): authority, keep-out, fallback RC |
| `controller_node` | `controller/ros_node.py` | Cascaded heading-aligned PID + safety QP gate → RC candidates |
| `metrics_node`, `logger_node` | `nodes/` | *Sim.* RMSE / separation metrics vs truth; CSV, events and summary logging |
| `pluto_viewer.py`, `gazebo_viewer.py` | `nodes/` | PyBullet / Gazebo Harmonic viewers (own process; closing them does not stop the flight) |
| `v4_path_viz_node` | `nodes/v4_path_viz_node.py` | RViz path markers (`/swarm/viz/paths`) |

### Mission phases

```
WAIT_SENSORS → DISCOVER → TAKEOFF → SETTLE → PLAN → ACQUIRE ⇄ RECOVERY → WAVE → COMPLETE → (TRANSITION → …) → LAND → DONE
```

| Phase | What happens |
|:---|:---|
| **WAIT_SENSORS** | Camera, perception, supervisor, controller and clock sync must all be publishing, then 2 s settling |
| **DISCOVER** | Preflight: every marker seen in 5 consecutive frames with low σ, ground spacing (sim ≥ 0.84 m; hardware ≥ 0.50 m), inside the geofence and on the floor, clocks synced. Fails → `PREFLIGHT_REJECTED` |
| **TAKEOFF** | Staggered arming, trapezoidal climb (sim 0.30 m/s; hardware 0.15 m/s, smoothed). `IdentityMonitor` checks that the drone commanded to arm is the marker that rises |
| **SETTLE** | Hover at the target height until stable |
| **PLAN** | Hungarian slot assignment + CBS ladder for collision-free transits (worker thread) |
| **ACQUIRE** | Quintic trajectories into the formation slots |
| **RECOVERY** | Tracking too far off → brake the swarm and replan locally |
| **WAVE** | Travelling wave for `wave_seconds`; circles may rotate at the same time. With `task:=hover` drones hold their start point instead |
| **COMPLETE / TRANSITION** | Next formation if chained (`--task both`): settle, then plan the next geometry |
| **LAND** | Synchronized smooth descent, touchdown detection, disarm |
| **DONE** | `mission_v4_n*_report.json` written |

### Hardened failsafe supervisor (v5)

Independent of the executive and controller. Details: [docs/FAILSAFE_SUPERVISOR.md](docs/FAILSAFE_SUPERVISOR.md).

**Swarm modes**: `CONTINUE` (trajectory forwarded) → `HOLD` (hold position; executive may resume, up to 3 times) →
`LAND` (coordinated landing) → `DISARMED` (touchdown, or one drone at extreme tilt / flyaway; per drone).

**Per-drone authority**

| Authority | Condition | Commanded by |
|:---|:---|:---|
| `CLOSED_LOOP` | Normal tracking, valid estimate, good link | Controller (PID + safety QP) |
| `FALLBACK` | Estimate degraded, blind, identity suspect, diverging | Supervisor fallback RC (level, baro-based descent) |
| `FALLBACK_CTRL` | Controller blocked > 1.5 s | Supervisor fallback RC; controller in shadow mode |
| `NO_LINK` | RC uplink loss | Airframe failsafe; supervisor streams a safe probe packet |
| `OFF` | Touchdown confirmed or emergency cut | Disarmed |

**Keep-out columns**: blind, link-lost, falling or fallback-descending drones get a vertical keep-out cylinder;
neighbours' HOLD/LAND setpoints are shifted **horizontally** away — drones are never stacked (downwash).

**Key monitors** (simulation defaults; hardware values in the params file)

| Monitor | Trigger | Action |
|:---|:---|:---|
| Perception gap | > 0.70 s / > 1.20 s | HOLD + drone `FALLBACK` / LAND |
| Estimate jump | > 0.30 m in < 0.30 s | HOLD + that drone `FALLBACK` |
| Controller blocked | leaky accumulator ≥ 0.50 s / ≥ 2.00 s | HOLD / LAND |
| Controller stalled | blocked continuously > 1.50 s | `FALLBACK_CTRL` |
| Tilt | > 25° / > 40° / > 60° for 0.3 s | HOLD / LAND / disarm that drone |
| Crashed on ground | tilt > 45° while z < 0.25 m for 0.3 s | disarm that drone |
| RC link loss | > 0.30 s / > 1.00 s | HOLD (`NO_LINK`) / that drone LAND |
| Separation breach | below the breach distance (hardware 0.35 m xy) | HOLD |
| Geofence | outside the arena box (hardware z ceiling 2.0 m) | LAND |
| Touchdown cross-check | camera says ground but baro > 0.25 m | disarm vetoed until baro agrees |
| Identity swap / suspect | markers swap within 2 s / marker jumps to a neighbour | remap + soft landing / `FALLBACK` |
| Thrust-margin deficit | vertical trim > baseline + 0.30 m/s² for 1 s | land that drone (battery sag) |
| Low battery | per-cell below `batt_land_v` | land |
| No progress | ACQUIRE/RECOVERY > 45 s | LAND |
| Airborne timeout | > 420 s | LAND |

### Acquisition planner & CBS

```
Input check → [Direct] → [CBS grid] → [CBS deep] → [Prioritized] → [v4 adaptive A*]
```

1. **Direct** — all drones fly straight when no segment violates separation (~70 % of random layouts).
2. **CBS** — 9 space-time grid resolutions (0.35 s budget each); drones delay or route around conflicts.
3. **CBS deep** — 2 finer resolutions, 1.0 s budget, for congested layouts.
4. **Prioritized** — up to 86 priority orders, minimum total start delay.
5. **v4 adaptive A\*** — fallback.

Details: [docs/V5_PLANNER_AND_CLOCK_SYNC.md](docs/V5_PLANNER_AND_CLOCK_SYNC.md).

### Smooth landing

$$v_z(h) = v_{touchdown} + (v_{sink} - v_{touchdown}) \cdot \left(1 - e^{-h / h_{slowdown}}\right)$$

Fast descent high up, slowing to `touchdown_sink_mps` near the floor; touchdown = below `touchdown_height_m` and slower
than `touchdown_speed_mps`, then disarm.

---

## Parameters & Configuration Files

| File | Used by | Contents |
|:---|:---|:---|
| `src/swarm_v4/config/mission.yaml` | hardware and 1–4 drone simulation (default) | line + circle in one file, 3 × 3 m floor, hover 1.0 m, flight limits, take-off, PID, failsafe, mission_timing, controller_timing |
| `src/swarm_v4/config/sim_scaling.yaml` | 5–10 drone simulation (default) | `base: mission.yaml` with an 8 × 8 m arena |
| `src/swarm_v4/config/hardware.yaml` | hardware | drone IPs/markers/yaw offsets/trims/hover-throttle lines, camera, arena, RC maps, link |
| `src/swarm_v4/config/controller.yaml` | both | controller defaults |
| `scenarios/*.json` | simulation | fault scenarios |

* **No rebuild**: edits apply on the next run (`--symlink-install`).
* **Strict validation**: misspelled keys or inconsistent values (e.g. a wave faster than `max_speed_mps`) fail at startup.
* **Override**: `params_file:=/path/to/my_params.yaml` or `export SWARM_PARAMS_FILE=/path/to/my_params.yaml`.

### Key sections (example values; the current ones are in `mission.yaml`)

```yaml
flight:
  max_speed_mps: 0.55            # max speed [m/s] (planner + controller)
  max_accel_xy_mps2: 0.70
  max_accel_z_mps2: 0.55
  max_tilt_deg: 12.0
  hover_height_m: 0.90           # formation / wave centre height [m]

formation:
  spacing_m: 0.68                # neighbour spacing [m]
  slot_margin_m: 0.25            # kept inside the geofence [m]
  acquisition_speed_mps: 0.22
  acquisition_schedule: parallel # parallel | sequential

wave:
  amplitude_m: 0.22              # crest height above hover [m]
  period_s: 6.0
  wavelengths_across_formation: 1
  ramp_s: 3.0

rotation:
  period_s: 18.0                 # circle revolution [s]
  ramp_s: 5.0

takeoff:
  climb_speed_mps: 0.30
  climb_accel_mps2: 0.40
  stagger_s: 0.60
  # command_smoothing_s: 0.20    # hardware file: low-pass on the z command during TAKEOFF/SETTLE (0 = off)

landing:
  sink_mps: 0.25
  touchdown_sink_mps: 0.08
  slowdown_height_m: 0.25
  touchdown_height_m: 0.06
  touchdown_speed_mps: 0.05

pid:
  pos_kp: [2.0, 2.0, 1.1]
  vel_kp: [1.25, 1.25, 1.9]
  vel_ki: [0.15, 0.15, 0.45]
  vel_kd: [0.2, 0.2, 0.4]
  outer_hz: 25.0

failsafe:
  link_loss_hold_s: 0.30
  link_loss_land_s: 1.00
  keepout_base_m: 0.55
  block_hold_s: 0.50
  block_land_s: 2.00
  thrust_margin_mps2: 0.30
  acquire_timeout_s: 45.0
```

### Hover throttle on hardware

Each drone in `hardware*.yaml` has `hover_throttle`, `hover_ref_v_per_cell` (4.13 V pivot), `hover_counts_per_volt`
and `hover_comp_max_counts`:

```
hover = hover_throttle + hover_counts_per_volt × (4.13 − V_cell_smoothed)      (capped by hover_comp_max_counts)
```

The controller adds roughly −120…+75 counts around it; RC throttle is clamped to 1100–1940. Refit after new flights
with `./fit_throttle.sh --marker N --last 6`.

---

## Project File Structure

```
pluto-swarm-sim/
├── run_v4_mission.sh              # 🚀 Simulation launcher (build + all nodes)
├── run_scenario.sh                # 🧪 Fault/disturbance scenarios
├── watch_phase_offset_90deg.sh    # 👁️ Demo: one drone 90° out of phase
├── run_d455_tracker.sh            # 📷 HW: start the D455 ArUco tracker (separate repo)
├── dashboard.sh, dashboard/       # 🖥️ web dashboard (React + Python adapters)
├── kill.sh                        # 🛑 HW: emergency disarm of every drone
├── operator.sh                    # HW: land / kill via the supervisor
├── battery.sh, update_ips.sh, fit_throttle.sh   # HW helpers
├── calibrate_pluto.py             # HW: accelerometer calibration helper
├── RUN_GUIDE.md, FLIGHT_GUIDE.md  # HW flight procedures
├── report/                        # technical + performance report (PDF)
├── video_demonstration/           # demo videos: Task 1 line, Task 2 circle (sim + hardware)
├── README_DOCKER.md, Dockerfile, docker-compose.yml, docker/   # docker/netcam_tracker.sh, fly.sh = network camera
├── dashboard/, dashboard.sh, dashboard.png   # web dashboard (React) + its adapters
├── rosgraph.png
│
├── scenarios/                     # 34 fault scenarios (JSON) + README
├── Drone_Battery_Modelling/       # exported flight dataset (per-drone CSVs, thrust table)
│
├── tools/
│   ├── scenario.py                # scenario validator / command generator
│   ├── failsafe_matrix.py         # all 34 scenarios offline (no ROS)
│   ├── planner_benchmark.py       # acquisition planner benchmark
│   ├── flight_log_index.py        # HW flight summaries
│   ├── export_battery_dataset.py  # HW logs → Drone_Battery_Modelling/
│   ├── fit_hover_throttle.py      # HW hover-throttle line fit
│   ├── battery_check.py, emergency_disarm.py, update_drone_ips.py, tilt_check.py
│   ├── pluto_acc_calibrate.py, pluto_throttle_cal.py, calibrate_d455.py
│   ├── d455_windows_sender.py, run_d455_windows.ps1   # D455 attached to a Windows host
│   ├── d455_stream_server.py, run_d455_stream.ps1, d455_browser_probe.html   # network camera (Docker)
│   └── estimator_probe.py, rgb_estimator_bench.py, rgb_replay.py
│
├── src/swarm_v4/                  # 📦 ROS 2 package
│   ├── launch/
│   │   ├── v4_mission.launch.py         # simulation
│   │   └── hardware_mission.launch.py   # real drones
│   ├── config/                    # mission.yaml, sim_scaling.yaml, hardware.yaml, controller.yaml, D455 calibration
│   ├── rviz/, models/pluto_1_2/   # RViz layout, Pluto meshes/URDF
│   └── swarm_v4/
│       ├── params.py, run_options.py, sim_pacing.py, swarm_size.py
│       ├── nodes/                 # ROS wrappers (sim, hardware, viewers, recorder, clock sync)
│       ├── controller/            # 🎮 core.py (PID, QP gate), supervisor.py (v5), ros_node.py, timing.py
│       ├── planner/               # 📐 mission.py, acquisition_planner.py, conflict_based_search.py, geometry.py,
│       │                          #    paths.py, phase_sync.py, acquisition_safety.py, models.py
│       ├── state_layer/           # 🔍 filter_core.py (EKF), fusion.py, clock_sync.py, rgbd_perception.py, msp.py, …
│       ├── rgb/                   # RGB-only perception + estimator, synthetic bench
│       ├── hardware/              # 🛩️ pluto_link.py, pluto_msp.py, rc_map.py, bridge_core.py, config.py,
│       │                          #    camera_model.py, mono_perception.py, web_camera.py, preflight.py, mock_pluto.py
│       ├── simulation/            # 🔬 rigid_body.py, rgbd_camera.py, plant.py, …
│       ├── mission/               # pure-Python reference mission
│       └── viz/                   # trail palette / rendering
│
├── tests/                         # ✅ controller, supervisor, planner, estimator, perception, simulation,
│                                  #    hardware, rgb, mission (slow), scenarios, viz
├── examples/                      # 📚 standalone demos and benchmarks (no ROS)
├── docs/                          # 📖 ARCHITECTURE, FAILSAFE_SUPERVISOR, HARDWARE_INTERFACE, RGB_ESTIMATOR,
│                                  #    V5_PLANNER_AND_CLOCK_SYNC, V4_INTEGRATION, controller/, v4_reference/
├── pytest.ini
└── requirements*.txt
```

> **Rule of thumb**: `nodes/` is plumbing (topics, timers, JSON). The algorithms in `controller/`, `planner/`,
> `state_layer/`, `rgb/`, `hardware/` and `simulation/` have **no ROS dependency** and are tested standalone.

Git-ignored (machine-local or large): `build/`, `install/`, `log/`, `logs/` (tracker raw logs), `sim_logs/`,
`*.jsonl`, `.venv/`, `*.bak_*` edit backups.

---

## Running Simulations — Complete Guide

All commands from the repository root.

### Method 1: Custom missions (`run_v4_mission.sh`)

Builds the workspace, refuses to start if another simulation is running (unless `--force`) and launches all nodes.
It accepts CLI flags **and** ROS launch arguments (`key:=value`), freely mixed:

```bash
./run_v4_mission.sh viewer:=gazebo task:=line render_workers:=10 drones:=6   # launch-argument style
./run_v4_mission.sh -n 6 --task line --gazebo --speed 0.5x                    # flag style
./run_v4_mission.sh -n 6 --gazebo --task line render_workers:=10              # hybrid (recommended)
```

**Why hybrid**: flags set the script's own variables, so the log folder name
(`sim_logs/v4_<time>_<N>drones_<task>_seed<S>`) and the startup banner are correct and values are validated before the
build; parameters without a flag (`render_workers`, `params_file`, `hide_camera`, `wind_x`, …) go as `key:=value`.

| Purpose | Flag | Launch argument |
|:---|:---|:---|
| Viewer | `--gazebo`, `--pybullet`, `--viewer X` | `viewer:=gazebo\|pybullet\|none\|gazebo-direct` |
| Formation | `--task line` | `task:=circle\|line\|both` |
| Drone count | `-n 6` | `drones:=6` (1–10) |
| Wave duration | `--wave 12` | `wave_seconds:=12` |
| Seed | `--seed 5` | `seed:=5` |
| Speed | `--speed 0.5x` | `speed:=0.5x` / `real_time_factor:=0.5` |
| Window / trails | `--no-gui`, `--no-paths`, `--trail 200` | `gui:=false`, `show_paths:=false`, `trail_len:=200` |
| RViz / camera view | `--rviz`, `--image-view` | `rviz:=true`, `image_view:=true` |
| Camera pipeline | `--camera-mode rgb` | `CAMERA_MODE=rgb` (env) |
| Inline faults | `--faults '[...]'` | `faults_json:='[...]'` |
| Render workers | — | `render_workers:=10` (default 4) |
| Params YAML | — | `params_file:=/path.yaml` |

```bash
./run_v4_mission.sh                                         # default: 4 drones, circle, 10 s wave
./run_v4_mission.sh --drones 1                              # solo
./run_v4_mission.sh -n 10 --task both --wave 12 --speed 0.5x
./run_v4_mission.sh -n 6 --task circle --rviz
./run_v4_mission.sh --no-gui --no-paths -n 4 --wave 8       # headless, fastest
./run_v4_mission.sh --image-view                            # camera detection overlay
./run_v4_mission.sh wind_x:=0.8 gust_sd_mps:=0.3            # wind
./run_v4_mission.sh -n 4 hide_camera:=true                  # anti-leak: MUST end PREFLIGHT_REJECTED
./run_v4_mission.sh drone_clock_offset_s:="0.5,-0.3,1.0,0.0"
./run_v4_mission.sh --help
```

**Running cleanly**

* `render_workers:=8` or `10` on 8+ core CPUs cuts ray-casting latency (~60 ms → ~20 ms) and keeps real time.
* The window stays open after touchdown; **Ctrl+C** stops every process (trap on `EXIT INT TERM`).
* A stale or parallel run blocks the start: `--force` (or `FORCE=1`) stops it and clears `/dev/shm`.
* For runs that should exit by themselves, use `run_scenario.sh` with `AUTO_STOP=1` or `GUI=false`.

### Method 2: Fault scenarios (`run_scenario.sh`)

```bash
./run_scenario.sh list                                  # all 34, grouped
python3 tools/scenario.py validate all                  # check every JSON
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one
VIEWER=gazebo AUTO_STOP=1 ./run_scenario.sh 00_nominal  # or: ./run_scenario.sh 00_nominal viewer:=gazebo
GUI=false ./run_scenario.sh link_rc_blackout_long_one   # headless (auto-stops)
./run_scenario.sh --dry-run wind_gusty                  # print the ros2 command only
./run_scenario.sh wind_gusty rviz:=true                 # extra launch arguments
./run_scenario.sh all-headless                          # full regression (~25 min)
```

**Recommended order** — start easy, then harder:

```bash
AUTO_STOP=1 ./run_scenario.sh 00_nominal                   # 1. learn the timeline
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_short_one   # 2. mild fault → COMPLETED
AUTO_STOP=1 ./run_scenario.sh link_rc_blackout_long_one    # 3. severe fault → FAULT_LANDING_COMPLETED
AUTO_STOP=1 ./run_scenario.sh wind_gusty                   # 4. disturbance, watch tracking error
AUTO_STOP=1 ./run_scenario.sh phase_lag_tilt_kick_extreme  # 5. 63° kick → emergency landing
AUTO_STOP=1 ./run_scenario.sh combo_cascade                # 6. whole supervisor ladder
```

### Method 3: Visual demos

```bash
./watch_phase_offset_90deg.sh          # D3 runs 90° out of phase in the wave
RTF=0.5 ./watch_phase_offset_90deg.sh  # slower
```

### Gazebo Harmonic

Gazebo is only a **viewer**: physics, link delays, sensor noise and faults all run in `v4_plant_node`.
It is used by default when installed (`gz`, `python3-gz-transport13`, `python3-gz-msgs10`); otherwise the script warns
and uses PyBullet. Shows actual trails (bright), desired setpoints (dark line + sphere), arena outline, geofence
(yellow), world axes (red X / green Y / blue Z) and the overhead camera. Picks GPU rendering when available and falls
back to CPU (`nodes/gazebo_render_backend.py`). `viewer:=gazebo-direct` runs it without a window.

### Offline tools (pure Python)

```bash
python3 tools/failsafe_matrix.py list
python3 tools/failsafe_matrix.py run link_rc_blackout_short_one
python3 tools/failsafe_matrix.py run all                       # 34 scenarios + battery-sag cases

python3 tools/planner_benchmark.py --config mission            # n = 4..10
python3 tools/planner_benchmark.py --config compact --seeds 20 # dense 3×3 m arena
python3 tools/planner_benchmark.py --drones 4 6 8 --tasks circle line
```

---

## All Available Fault Scenarios

### Baseline
| Scenario | Description | Expected |
|:---|:---|:---|
| `00_nominal` | No faults — run this first | `COMPLETED` |

### Communication (RC link)
| Scenario | Description | Expected |
|:---|:---|:---|
| `link_rc_blackout_short_one` | D2 loses RC for 0.4 s (below the 0.6 s failsafe) | `COMPLETED` |
| `link_rc_blackout_long_one` | D2 loses RC for 3 s | `FAULT_LANDING_COMPLETED` |
| `link_rc_blackout_all` | All drones lose RC for 2 s (GCS outage) | `FAULT_LANDING_COMPLETED` |
| `link_lossy_10pct` | 10 % packet loss all mission | `COMPLETED` (degraded tracking) |
| `link_high_latency` | 120 ms delay + 40 ms jitter | `COMPLETED` |

### Vision / perception
| Scenario | Description | Expected |
|:---|:---|:---|
| `vision_occlusion_short_one` | D2 marker hidden 0.5 s | `COMPLETED` (estimator coasts) |
| `vision_occlusion_long_one` | D2 marker hidden 3 s | `FAULT_LANDING_COMPLETED` |
| `vision_camera_blackout_short` | Camera off 1 s | HOLD → resume or fault landing |
| `vision_camera_blackout_long` | Camera off 4 s | `FAULT_LANDING_COMPLETED` |
| `vision_depth_bias_step` | Depth +5 cm for 5 s | `COMPLETED` (height offset) |
| `vision_outlier_packet_one` | D2 position +0.3 m for 1 s | `COMPLETED` (outlier rejected) |
| `vision_identity_swap_midflight` | D1/D2 markers swapped mid-wave | `FAULT_LANDING_COMPLETED` |
| `vision_identity_swap_at_takeoff` | D1/D2 swapped before arming | `PREFLIGHT_REJECTED` |
| `preflight_hide_camera` | Camera publishes nothing | `PREFLIGHT_REJECTED` |

### Sensor
| Scenario | Description | Expected |
|:---|:---|:---|
| `sensor_baro_jump_one` | D2 barometer jumps +0.15 m permanently | `COMPLETED` (camera dominates) |

### Dynamics / disturbance
| Scenario | Description | Expected |
|:---|:---|:---|
| `phase_lag_motor_mild` | D3 motor 0 loses 15 % thrust | `COMPLETED` |
| `phase_lag_motor_severe` | D3 motor 0 loses 50 % thrust | `FAULT_LANDING_COMPLETED` |
| `phase_lag_tilt_kick_small` | D3 kicked 0.15 rad (~9°) | `COMPLETED` |
| `phase_lag_tilt_kick_large` | D3 kicked 0.5 rad (~29°) | HOLD/RECOVERY → `COMPLETED` |
| `phase_lag_tilt_kick_extreme` | D3 kicked 1.1 rad (~63°) | `FAULT_LANDING_COMPLETED` |
| `phase_lag_command_dropout` | D3 loses RC 0.4 s | `COMPLETED` |
| `wind_steady` | 0.8 m/s wind from the wave | `COMPLETED` (integral action) |
| `wind_gusty` | 0.8 m/s + gusts (σ 0.4) | `COMPLETED` (watch separation) |
| `wind_from_start` | 0.5 m/s + gusts from t = 0 | `COMPLETED` (harder take-off) |
| `plant_mass_heavier` | 20 % heavier than the model | `COMPLETED` (altitude sag) |
| `plant_hover_rc_bias` | Hover throttle +25 RC units off | `COMPLETED` (overshoot) |
| `plant_slow_motors` | Motor time constant ×1.6 | `COMPLETED` (sluggish) |

### Multi-fault & layouts
| Scenario | Description | Expected |
|:---|:---|:---|
| `combo_vision_then_link` | D2 occluded 1 s, then RC lost 1 s | `FAULT_LANDING_COMPLETED` |
| `combo_wind_and_motor` | Gusts + D4 motor degraded | `FAULT_LANDING_COMPLETED` |
| `combo_cascade` | Outlier → occlusion → tilt kick → blackout → baro jump | full supervisor ladder |
| `six_drones_line_rc_blackout` | 6 drones, line, D5 RC lost 2 s | `FAULT_LANDING_COMPLETED` |

### Phase offset
| Scenario | Description | Expected |
|:---|:---|:---|
| `phase_offset_90deg_one_drone` | D3 forced 90° ahead in the wave | `COMPLETED` |
| `phase_offset_90deg_watch` | Same with a 45 s wave, for watching | `COMPLETED` |

---

## Understanding the Output

### Simulation

```
sim_logs/scenario_<name>_<YYYYMMDD_HHMMSS>/     (or sim_logs/v4_<time>_<N>drones_<task>_seed<S>/)
├── mission_v4_n4_report.json    # machine-readable report: events, faults, verdict
├── summary.txt                  # human-readable metrics
├── timeseries.csv               # 50 Hz telemetry (poses, setpoints, errors, tilt, clearances)
└── console.log                  # full terminal output
```

| Report field | Meaning |
|:---|:---|
| `outcome` | `COMPLETED`, `FAULT_LANDING_COMPLETED` (safe abort), `PREFLIGHT_REJECTED` (never armed) |
| `stop_reason` | Why it ended (`MAX_SECONDS_REACHED`, `null` = normal) |
| `mission_seconds` | Mission duration |
| `events` | Timestamped events (take-off, wave start, faults, landing) |
| `faults_logged` | Every supervisor fault with severity and action |
| `supervisor_stats` | HOLD / LAND / DISARM counts |
| `controller_emergency_ticks` | Safety QP interventions |
| `phase_seconds` | Time per phase |
| `plant.hard_landings`, `plant.faults_injected` | *Sim only*: hard touchdowns; faults applied and when |

```bash
cat sim_logs/scenario_00_nominal_*/mission_v4_n4_report.json | python3 -c "
import json, sys
r = json.load(sys.stdin)
print('Outcome        :', r.get('outcome'))
print('Duration       :', f\"{r.get('mission_seconds', 0):.2f}s\")
print('Stop reason    :', r.get('stop_reason'))
print('Faults logged  :', len(r.get('faults_logged', [])))
print('Emergency ticks:', r.get('controller_emergency_ticks', 0))
for phase, dur in r.get('phase_seconds', {}).items():
    print(f'  {phase:16s}: {dur:.2f}s')
for t, msg in r.get('events', [])[:10]:
    print(f'  t={t:6.2f}s  {msg}')
"
```

`summary.txt` example:

```
VERDICT             : REACHED_WAVE_NOT_COMPLETED   flags: HOLD_USED(1)
max tracking error  : 1.153 m      closest approach: 0.455 m at t=38.8s
max tilt            : 36.9 deg     max |xy| excursion: 2.21 m (arena ±2.78 m)
safety HOLD entries : 1            REPLAN_REQUIRED seen: 0
```

Tracking error < 0.15 m is good; closest approach < 0.42 m is a near miss; tilt > 60° disarms.

### Hardware

See [Hardware logs](#hardware-logs). Notes when analysing `record.jsonl`: the recorder keeps ~4–5 messages/s per
topic; detections carry one marker per message (per-marker counts are a sampling artifact); the reference height is not
recorded; the Pluto battery reading jumps **up** 0.03–0.13 V within 2–4 s of arming.

---

## Creating Your Own Scenarios

```bash
cp scenarios/00_nominal.json scenarios/my_custom_test.json
```

```json
{
  "name": "my_custom_test",
  "category": "custom",
  "description": "D2 motor degraded + wind gusts during the wave",
  "expected": "D2 lags the wave; supervisor may HOLD or land",
  "how_to_run": ["./run_scenario.sh my_custom_test"],
  "drones": 4,
  "task": "circle",
  "wave_seconds": 25,
  "seed": 3,
  "faults": [
    {"kind": "motor_degrade", "drone": "D2", "motor": 1, "scale": 0.70, "t0": 28.0},
    {"kind": "wind", "wind": [0.5, 0.3, 0.0], "gust_sd": 0.2, "t0": 25.0}
  ],
  "launch_args": {}
}
```

```bash
python3 tools/scenario.py validate my_custom_test
AUTO_STOP=1 ./run_scenario.sh my_custom_test
```

### Fault kinds

| Kind | Required fields | Effect |
|:---|:---|:---|
| `rc_blackout` | `drone` (or `"all"`), `t0`, `t1` | Drops RC commands in [t0, t1] |
| `motor_degrade` | `drone`, `motor` (0–3), `scale`, `t0` | Permanently scales one motor's thrust |
| `wind` | `wind` [x,y,z], `gust_sd`, `t0` | Steady wind + gusts |
| `tilt_kick` | `drone`, `angle_rad`, `t0` | Instant attitude disturbance |
| `baro_jump` | `drone`, `offset` (m), `t0` | Permanent barometer shift |
| `camera_blackout` | `t0`, `t1` | No camera frames |
| `marker_occlusion` | `drone`, `t0`, `t1` | One marker invisible |
| `depth_bias` | `bias_m`, `t0`, `t1` | Constant depth offset |
| `identity_swap` | `a`, `b`, `t0` | Swap two marker IDs |
| `outlier_packet` | `drone`, `offset_m` [x,y,z], `t0`, `t1` | Bad position measurements |

> **Timing**: `t0`/`t1` are seconds after `MISSION_START`. In the reference run (4 drones, circle, seed 3) the wave
> starts at about t + 21 s, so `t0 = 28` lands inside the wave.

---

## Running Tests

`pytest.ini` sets `pythonpath = . src/swarm_v4`, so tests run from the source tree without `colcon build`.
Use a separate ROS domain so tests never talk to a live flight:

```bash
export ROS_DOMAIN_ID=77

python3 -m pytest -q -m "not slow"                       # fast tests (~1 min)

python3 -m pytest -q tests/controller tests/hardware     # ~35 s
python3 -m pytest -q tests/supervisor tests/planner tests/mission   # slow (~13 min)
python3 -m pytest tests/estimator tests/perception tests/simulation tests/rgb tests/viz tests/scenarios -v
python3 -m pytest tests/test_params.py tests/test_sim_pacing.py -v

python3 -m pytest -m slow tests/mission/ -v              # full end-to-end missions
```

Known pre-existing failure: `tests/hardware/test_bridge_core_and_web_camera.py::test_page_config_time_and_status`.

---

## Configuration Reference

### `run_v4_mission.sh` flags

| Flag | Values | Default | Description |
|:---|:---|:---|:---|
| `-n`, `--drones` | 1 – 10 | 4 | Number of drones |
| `--task` | `circle`, `line`, `both` | `circle` | Formation (`both` = circle then line) |
| `--wave` | seconds | 10.0 | Wave duration per formation |
| `--seed` | int | 3 | Ground layout / noise seed |
| `--speed` | 0.05x – 2x | 1x | Real-time factor (upper bound; vision pacing may slow it) |
| `--viewer` / `--gazebo` / `--pybullet` | `gazebo`, `pybullet`, `none` | Gazebo if installed, else PyBullet | 3D viewer |
| `--gui` / `--no-gui` | — | `--gui` | Viewer window on/off |
| `--paths` / `--no-paths`, `--trail` | —, int | on, 150 | Path trails |
| `--rviz`, `--image-view` | — | off | RViz paths; rqt_image_view camera overlay |
| `--camera-mode` | `rgbd`, `rgb` | `rgbd` | Camera pipeline |
| `--faults` | JSON | `""` | Inline faults |
| `--force` | — | off | Stop a running simulation first |
| `-h`, `--help` | — | — | Usage |

### Simulation launch arguments (`key:=value`)

| Parameter | Default | Description |
|:---|:---|:---|
| `params_file` | `""` | Params YAML (default: `mission.yaml` for 1–4 drones, `sim_scaling.yaml` for 5–10) |
| `drone_clock_offset_s` | `0.0` | Simulated drone clock offsets, e.g. `"0.5,-0.3,1.0,0.0"` |
| `link_delay_s` / `link_jitter_s` | 0.03 / 0.01 | RC latency / jitter [s] |
| `link_loss_prob` | 0.0 | RC packet drop probability |
| `wind_x`, `wind_y`, `gust_sd_mps` | 0.0 | Wind [m/s] and gust σ |
| `mass_scale`, `hover_rc_bias`, `motor_tau_scale` | 1.0, 0.0, 1.0 | Plant mismatch |
| `camera_hz`, `camera_height_m`, `hfov_deg` | 20.0, 5.01, 100.0 | Simulated camera |
| `render_workers` | 4 | Parallel ray-cast workers |
| `vision_pacing`, `vision_max_lag_s` | true, 0.04 | Hold the sim clock for slow vision |
| `hide_camera` | false | Anti-leak test |
| `max_seconds` | 180.0 | Mission time limit |
| `compute_deadline_s`, `tick_on_estimate` | 0.035, true | Controller timing |
| `real_time_factor` | 1.0 | Requested speed |
| `baro_report_sigma_m`, `heading_zero` | default, false | Barometer noise; force headings to 0 |

### Hardware launch arguments (`hardware_mission.launch.py`)

| Parameter | Default | Description |
|:---|:---|:---|
| `hardware_config` | `""` → `SWARM_HARDWARE_CONFIG` → packaged `hardware.yaml` | Drones, camera, arena, RC maps |
| `params_file` | `""` → `mission.yaml` | Mission/controller parameters |
| `drones` | all in the config (`SWARM_HARDWARE_DRONES`) | Consecutive subset, e.g. `D1,D2` |
| `dry_run` | **true** | `false` = arm and fly |
| `vision` | `d455` | `d455` (D455 tracker) or `browser` (webcam page :8080) |
| `d455_port` | 0 | `0` = ROS topics from `run_d455_tracker.sh` / the Docker netcam tracker; else TCP port of the Windows sender |
| `estimator` | `auto` | `auto`, `rgb` or `legacy` (the D455 always uses `legacy`) |
| `task` | `line` | `line`, `circle`, `hover`, `line,circle` or `circle,line` |
| `wave_seconds` / `max_seconds` | 18.0 / 120.0 | Wave (or hover hold) duration; mission time limit |
| `command_delay_s` | 0.06 | Prediction lead for the controller → drone delay |
| `max_link_round_trip_s` | 0.15 | Slower drones count as not synchronised |
| `preflight_max_sigma_m`, `preflight_ground_tol_m`, `preflight_timeout_s` | 0.06, 0.15, 8.0 | Preflight thresholds |
| `skip_calibration` | false | Run without a camera calibration file (test only) |
| `autostart`, `rviz`, `log_dir` | true, false, `~/swarm_hw_logs/…` | |

### Environment variables

| Variable | Effect |
|:---|:---|
| `ROS_DOMAIN_ID` | 42 for live flights, 77 for tests (keep them apart) |
| `SWARM_PARAMS_FILE` | Params YAML override |
| `SWARM_HARDWARE_CONFIG`, `SWARM_HARDWARE_DRONES` | Hardware config / drone subset defaults |
| `CAMERA_MODE` | `rgbd` / `rgb` |
| `AUTO_STOP` | 1 = `run_scenario.sh` exits when the report is written |
| `GUI`, `VIEWER` | Window on/off and engine for `run_scenario.sh` |
| `LOG_DIR`, `MAX_WAIT_S` | Log folder; auto-stop wait (default 400 s) |
| `FORCE` | Same as `--force` |

---

## Timing, Pacing & Clock Model

* **Plant is the clock master (sim)**: `v4_plant_node` publishes `/clock`; simulated time advances only when physics
  steps complete, so a host stall pauses the simulation instead of creating fake sensor gaps. The plant runs with
  `use_sim_time:=false`, every other node with `true`. On hardware all nodes use the system clock.
* **Vision pacing**: with `vision_pacing:=true` the physics waits for the camera pipeline, keeping simulated camera
  latency realistic; `--speed` is an upper bound.
* **Command lead**: estimator, planner and controller all work at `t + command_delay_s` (sim 0.03 s, hardware 0.06 s)
  to cancel link latency.
* **Clock sync**: offsets smaller than the round-trip uncertainty are ignored.
* **Rates**: physics 100 Hz · barometer/telemetry 20 Hz · camera 20 Hz (sim) · EKF, executive, supervisor 50 Hz ·
  controller inner loop 50 Hz, position loop 25 Hz.

---

## Troubleshooting & FAQs

**The simulation doesn't close after landing.** The viewer stays open on purpose; press **Ctrl+C**. For automatic exit
use `AUTO_STOP=1 ./run_scenario.sh <name>` or `GUI=false`.

**"Another simulation is already running".** Runs share ROS topics, so the script refuses to start. Use `--force`.

**The simulation runs slower than requested (0.7× instead of 1×).** Vision pacing: Python ray-casting takes ~60–100 ms
per frame. Add `render_workers:=8`.

**`PREFLIGHT_REJECTED`.** Markers not seen in 5 consecutive frames, drones too close on the ground, outside the
geofence or not on the floor, clocks not synced — or `hide_camera:=true` (expected).

**Can I close the 3D window during a flight?** Yes. Viewers run in their own process; the mission continues.

**Hardware: `no link: D1 (connect: timed out)`.** The Wi-Fi may have changed subnet. Stop the launch and run
`./update_ips.sh`, then check `ping` times are under ~50 ms.

**Hardware: `ACC_CALIBRATION_FAILED ... armed`.** The drone was still armed from a previous run — disarm it
(`./kill.sh`) and relaunch.

**Hardware: a drone drifts out at the edge.** Above ~1.3 m the camera footprint shrinks; drones that start near
|y| ≈ 0.8 m leave the view. Start them closer to the centre.

**Hardware: drones sit armed and hop after landing.** Touchdown detection is unreliable on the real drones (see open
issues). Run `./operator.sh land` again or `./kill.sh`.

**Hardware: a drone sinks or falls late in a flight.** Low battery — throttle hits its upper limit at ~3.6–3.8 V/cell.
Charge packs and check with `./battery.sh`.

---

## Where to Change What

| Want to change… | Edit |
|:---|:---|
| Flight limits, formation, wave, PID, take-off/landing, failsafe values | `src/swarm_v4/config/mission.yaml` |
| Drone IPs, markers, trims, yaw offsets, hover-throttle lines, camera, arena | `src/swarm_v4/config/hardware*.yaml` |
| Hold / land / disarm rules | `controller/supervisor.py` (logic), `nodes/v4_supervisor_node.py` (wiring) |
| PID, heading alignment, safety QP, take-off smoothing | `controller/core.py` |
| RC mapping, MSP, drone link, battery compensation | `hardware/rc_map.py`, `hardware/pluto_msp.py`, `hardware/pluto_link.py`, `nodes/pluto_bridge_node.py` |
| Acquisition ladder & CBS | `planner/acquisition_planner.py`, `planner/conflict_based_search.py` |
| Formation geometry & travelling wave | `planner/geometry.py`, `planner/phase_sync.py`, `planner/mission.py` |
| Estimation | `state_layer/filter_core.py`, `state_layer/fusion.py`, `rgb/estimator.py` |
| Clock sync | `state_layer/clock_sync.py`, `nodes/clock_sync_node.py` |
| Mission sequence, preflight, take-off, resume | `nodes/v4_executive_node.py` |
| Physics & fault models (sim) | `simulation/rigid_body.py`, `nodes/v4_plant_node.py` |
| Simulated camera & perception | `simulation/rgbd_camera.py`, `state_layer/rgbd_perception.py` |
| Viewers | `nodes/gazebo_viewer.py`, `nodes/pluto_viewer.py` |
| A topic, QoS or message field | the node in `nodes/` + `nodes/v4_common.py` |
| Launch arguments | `launch/v4_mission.launch.py`, `launch/hardware_mission.launch.py` |
| New fault scenario | a JSON in `scenarios/`, then `python3 tools/scenario.py validate <name>` |

(Paths under `src/swarm_v4/swarm_v4/` unless shown in full.)

---

## Known Limitations & Open Issues

**Simulation** (full list: [docs/v4_reference/STATUS_AND_LIMITATIONS.md](docs/v4_reference/STATUS_AND_LIMITATIONS.md))

* Plant parameters (mass, inertia, thrust, motor lag) are representative of the Pluto class, not measured.
* RC-loss failsafe is modelled as level + gentle descent after 0.6 s; real firmware behaviour differs.
* Yaw comes from the IMU, not from vision.
* The RGB-D renderer is analytical: no lighting changes, motion blur, rolling shutter or reflections.
* Wave phase is not preserved across HOLD/resume (the wave restarts).
* In-flight identity swaps are caught only partly (the `IdentityMonitor` is strongest at take-off).
* The safety QP is a sampled linear approximation, not a certified barrier function.

**Hardware**

1. Touchdown is often not detected after landing; drones stay armed near hover throttle.
2. Low batteries cause falls; the battery-land threshold (`batt_land_v`) is probably too low.
3. One airframe (marker 3) wobbles and lifts weakly — suspected props/motors.
4. Wi-Fi RC link can drop right after arming on low packs (`RC_LINK_LOSS_PERSISTS` → swarm land).
5. Take-off can still overshoot on some drones (feed-forward surplus + ground effect).
6. The planner's camera-bounds check ignores the camera mount offset.

---

## Imports & Starting v5

```python
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.acquisition_planner import plan_acquisition
from swarm_v4.controller.core import SwarmController
from swarm_v4.controller.supervisor import FaultSupervisor
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.simulation.rigid_body import RigidBodyQuad
from swarm_v4.params import load_params
```

To create a v5 package alongside v4:

```bash
cp -r src/swarm_v4 ../swarm_v5_ws/src/swarm_v5
cd ../swarm_v5_ws/src/swarm_v5
grep -rl swarm_v4 . | xargs sed -i 's/swarm_v4/swarm_v5/g'
mv swarm_v4 swarm_v5   # inner package dir
```

Prefer git branches/tags for history; copy only when both must run side by side.

---

## License

MIT
