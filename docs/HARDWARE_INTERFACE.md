# Hardware interface: real Pluto drones + browser-fed webcam

**Status: written and bench-tested against mock drones and synthetic camera frames. It has NOT been run on a real
Pluto, a real webcam or real Wi-Fi.** RC signs, gains, throttle mapping and all timing values are starting values.

## 1. What replaces what

| Simulation | Hardware | Notes |
|---|---|---|
| `v4_plant_node` | `pluto_bridge_node` | MSP over TCP to each drone; same topics as the plant |
| `v4_rgbd_camera_node` + `v4_perception_node` | `hw_vision_node` | HTTP frame ingest + monocular ArUco perception |
| `logger_node` / `metrics_node` (need truth) | `hw_recorder_node` | `record.jsonl` in the run folder |
| estimator, executive, supervisor, controller, clock sync | unchanged nodes | run on the system clock |

Code: `swarm_v4/hardware/` (ROS-free library), `swarm_v4/nodes/{pluto_bridge,hw_vision,hw_recorder}_node.py`,
`launch/hardware_mission.launch.py`, `config/hardware.yaml`, `config/mission.yaml`, `tests/hardware/`.

## 2. Running

```bash
# 1. fill in config/hardware.yaml (or a copy): drone IPs, camera calibration file
ros2 run swarm_v4 hw_preflight --config my_hardware.yaml          # config + calibration + every drone link, never arms
ros2 run swarm_v4 hw_preflight --config my_hardware.yaml --watch  # props OFF: check roll / pitch / heading signs by hand

# 2. dry run (DEFAULT): everything runs, drones are never armed
ros2 launch swarm_v4 hardware_mission.launch.py hardware_config:=my_hardware.yaml
#    open http://localhost:8080/ in a browser on the machine with the webcam

# 3. fly
ros2 launch swarm_v4 hardware_mission.launch.py hardware_config:=my_hardware.yaml dry_run:=false
```

The launch refuses to start while a drone `ip` or the camera calibration is missing, and lists every problem.
Logs: `~/swarm_hw_logs/<dry|live>_<time>/` (`record.jsonl`, `mission_v4_n<N>_report.json`); `log_dir:=` overrides.

Bench without hardware (mock drones + synthetic frames, closed loop):

```bash
ros2 run swarm_v4 hw_bench --write-config /tmp/bench_hardware.yaml
ros2 launch swarm_v4 hardware_mission.launch.py hardware_config:=/tmp/bench_hardware.yaml dry_run:=false
```

## 3. Drone link (`pluto_link.py`, `pluto_msp.py`, `rc_map.py`)

Protocol facts, from the MagisV2 source and plutocontrol 2.0.0:

* `MSP_SET_RAW_RC` (200): 8 x uint16 `roll, pitch, throttle, yaw, aux1..aux4`. The controller's candidates are
  `roll, pitch, yaw, throttle`; `rc_map.py` reorders them.
* Arm: AUX4 = 1500 with the throttle low; disarm: AUX4 = 1200. After arming the motors idle until throttle > 1500.
* With altitude hold on (AUX3 = 1500, stock): throttle is a climb-rate stick. `|thr-1500| <= 40` holds height,
  otherwise rate = `(thr-1500)/4` cm/s. `rc.throttle.mode: althold_rate` maps the controller's throttle deflection
  onto that stick and jumps the dead band. **This mapping is the least certain part: the controller computes an
  acceleration-based throttle and the firmware reads it as a climb rate. `rc.throttle.gain` must be tuned on one drone.**
* `MSP_SET_COMMAND` (217) 2 = firmware LAND. `MSP_STATUS` box bit 0 = ARMED. `MSP_ANALOG` = battery mV.

Per-drone state machine: `DISARMED -> ARMING -> ARMED_IDLE -> FLYING`, plus

* **dead-man**: no RC candidate for `hold_after_s` (0.3 s) -> level sticks, hold height; for `land_after_s` (1.0 s)
  -> firmware LAND, latched;
* **latches** (no re-arm until an explicit disarm): `ARM_REJECTED_BY_FIRMWARE`, `EXTERNAL_DISARM`,
  `LANDED_AND_DISARMED`, `LAND_TIMEOUT`, `ARM_IDLE_TIMEOUT`;
* automatic reconnect; `link_ok` = a reply within 0.25 s;
* on bridge shutdown armed drones get the firmware LAND (`shutdown.action`).

RC ownership: `/swarm/rc_candidates` messages are accepted per drone only from the publisher named in
`formation_status.rc_owner`; if the supervisor goes silent the controller's dead-man descent is accepted.

Heading: the firmware compass heading is fused with the marker yaw seen by the camera (offset learnt on the ground,
looked up at the frame's capture time). No heading is published before `heading.min_fixes` marker fixes.

Clock sync: the drones expose no clock, so every stamp is GCS arrival time minus a configured lag. The bridge
answers a sync probe only after a real MSP exchange with that drone, so the "sync" measures the radio round trip.

> **Estimator choice (new).** The hardware launch now defaults to `estimator:=rgb`: `hw_vision_node` publishes, besides
> the back-projected point, the pixel ray and marker-size range of every detection (`rgb_rays`), and `rgb_estimator_node`
> fuses them with the barometer (docs/RGB_ESTIMATOR.md). `estimator:=legacy` restores the previous behaviour
> (`estimator_node` fed the back-projected 3-D point). Topics and message contracts are the same either way.

## 4. Vision (`web_camera.py`, `web_page.py`, `mono_perception.py`, `camera_model.py`)

* The container cannot open the webcam. It serves a page on `camera.http_port`; the browser captures the webcam and
  POSTs JPEG frames to `/frame`. Run the container with `-p 8080:8080`.
* Browsers give camera access only on `http://localhost` or HTTPS.
* Only the newest frame is kept. Each frame carries its capture time converted to the server clock; if that stamp
  is not trustworthy the frame is stamped `arrival - camera.assumed_latency_s`. Frames older than
  `max_frame_age_s` are dropped.
* Range comes from the marker's known size (`solvePnP`, IPPE_SQUARE): about 4-5 cm 1-sigma in z for a 6 cm marker
  at 2.7 m. The estimator also fuses each drone's firmware altitude.
* Detection and pose follow the validated D455f tracker (`aruco_detection.py`): long-range ArUco parameters,
  motion-guided crops with a full frame every 5 frames, a CLAHE / lens-corrected / upscaled recovery pass for
  missing IDs, lens-corrected IPPE with an iterative fallback for a marker straight below the camera, and
  reprojection / level-flight / continuity selection between the two mirror pose branches. A position whose
  branches disagree by more than 1.5 cm is rejected (`ambiguous_pose`); a yaw that cannot be resolved is sent as
  `null` and the bridge skips it. Each detection carries `pose_quality`.
* Keep the `drones` list to the drones that are flying: while a configured marker is missing, the recovery pass
  (about 150-200 ms at 1080p) runs once per second.
* Marker convention: the marker's **top edge faces the drone's nose** (else set `marker_yaw_offset_deg`).
* Calibration file: OpenCV / ROS `camera_info` YAML or JSON. It is rescaled to the delivered resolution if the
  aspect ratio matches; otherwise perception stays not-ready.
* No calibration yet: `skip_calibration:=true` (or env `SWARM_SKIP_CAMERA_CALIBRATION=true`, docker compose
  `SKIP_CAMERA_CALIBRATION=true`, `hw_preflight --skip-calibration`) behaves like `camera.allow_nominal_intrinsics: true`
  without editing the file: nominal `nominal_hfov_deg` lens, no distortion, depth from marker size + barometer.
  A calibration file that is set is still used. Positions are biased: test use only.
* Optional floor tags refine the camera pose at start-up (`camera.floor_tags*`).
* The page shows the detection overlay, drone links and mission phase. With `camera.token` set and
  `?token=...` in the URL it also offers **Land all** and **KILL**.

## 5. Mission parameters for the small arena

`mission.yaml` has an `arena:` section (new, optional in `params.py`): the planner arena, controller
geofence and supervisor area are derived from it. Without the section the built-in 6 m arena is unchanged.
Current values (mission.yaml): 3 x 3 m floor, geofence x +-2.0 / y +-1.5, hover 1.0 m with a 0.20 m wave, start area
x +-1.50 / y +-1.20 (`preflight.start_inset_*`); drones start at least `mission.min_start_sep_m` apart (hardware.yaml).
(Originally, with a 70 degree webcam 2.74 m up: hover 0.65 m, 0.10 m wave.)

Changes to shared nodes (defaults keep the simulation's behaviour):

* `v4_executive_node`: parameters `marker_side_m`, `image_width`, `image_height`, `preflight_max_sigma_m`,
  `preflight_ground_tol_m`.
* `controller_node`: parameter `max_sigma_m` (hardware launch: 0.06; default keeps 0.03).
* `v4_supervisor_node`: waits for the first telemetry from every drone before judging the swarm.

## 6. Before the first real flight

1. `hw_preflight --watch`, props off: confirm roll / pitch / heading signs (`telemetry.*_sign`, `heading.imu_sign`).
2. Dry run with real drones and camera: check detection rate, `capture_to_detection_ms`, sigma, link RTT.
3. One drone, props off, `dry_run:=false`: confirm it arms, the stick directions (`rc.*_sign`) and disarm.
4. One drone tethered: tune `rc.throttle.gain`, `rc_per_rad`, trims; measure `telemetry.baro_lag_s`,
   `command_delay_s`.
5. Only then several drones.

Not done / known limits: no real-hardware validation; firmware-LAND on `FALLBACK_DESCEND` is not used (the
supervisor's RC is); a whole-host stall longer than ~0.7 s makes the supervisor land the swarm (seen once on WSL
during a bench landing); the executive's "simulated time" latency warning text is from the simulator.
