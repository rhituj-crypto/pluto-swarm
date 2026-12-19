# v4 standalone system → ROS 2 integration

Source: the v4 standalone Python system (pure Python, no ROS). Everything in it is now part
of this workspace, either as ROS 2 nodes, as libraries used by the nodes, or as reference material.

**SIMULATION ONLY.** No hardware bridge. All plant, camera and RC-mapping numbers are the v4 PROVISIONAL values.

## 1. What came from the zip and where it went

| v4 zip | In this workspace | Notes |
|---|---|---|
| `swarm_planner/` (v4: `slot_margin_m`, camera FOV bounds, acquisition envelopes, `replan_after_recovery`, `resume_after_hold`, recovery livelock fix, tier ladder) | `src/swarm_integration/swarm_planner/` (replaced) | backward compatible: legacy `planner_node` unchanged |
| `swarm_cascaded_controller/core.py`, `timing.py` (tiered `CoupledSafety` gate, 0.8 s horizon, TAKEOFF/SETTLE/HOLD/LAND phases) | `src/swarm_cascaded_controller/swarm_cascaded_controller/` (replaced) | same `SwarmController.step()` API |
| `swarm_cascaded_controller/supervisor.py` (FaultSupervisor) | same package (new) | wrapped by `v4_supervisor_node` |
| `swarm_state_layer/rgbd_perception.py` (calibration, ArUco+depth, IdentityMonitor) | `src/swarm_integration/swarm_state_layer/` (new) | wrapped by `v4_perception_node` / camera / executive |
| `swarm_simulation/` (RGB-D ray-cast camera, 6-DoF `RigidBodyQuad` with RC link + mismatch, legacy v3 harnesses) | `src/swarm_integration/swarm_simulation/` (new package) | wrapped by `v4_plant_node`, `v4_rgbd_camera_node` |
| `swarm_mission/executive.py` (end-to-end mission) | `src/swarm_integration/swarm_mission/` (new package) | ported to `v4_executive_node`; also runnable as-is via `v4_standalone` |
| `run.py` | `ros2 run swarm_integration v4_standalone` (+ `standalone_v4/run.py`) | all 7 modes, plus `--faults` / `--hide-camera` |
| `tests/` (196), `diagnostics/`, `tools/`, `validation/`, `calibrations/`, `examples/`, `legacy/`, `sample_output/` | `standalone_v4/` | runnable against the workspace sources (see §6) |
| `docs/*.md`, `README.md` | `docs/v4/` | API reference, status/limitations, changelog, measurement requirements |

## 2. New ROS 2 nodes (package `swarm_integration`)

| Executable | Wraps | Role |
|---|---|---|
| `v4_plant_node` | `RigidBodyQuad` ×N, executive `World` + baro model + plant fault hooks | truth plant: drones start **disarmed on the ground**; RC link delay/jitter/loss/blackout; mismatch; assumed RC-loss failsafe; **`/clock` source** |
| `v4_rgbd_camera_node` | `RGBDCameraSim`, `DepthNoiseModel`, `SensorTiming`, calibration functions | overhead RGB-D camera: renders colour + metric depth, publishes `sensor_msgs/Image`; runs chessboard / floor-tag / depth-bias calibration on rendered images and publishes only the ESTIMATED model |
| `v4_perception_node` | `RGBDMarkerPerception` | GCS ArUco + depth back-projection → world-frame airframe centres with σ and quality |
| `estimator_node` (`v4_mode:=true`) | `SwarmFusion(..., use_vario=False, xy_from=('rgbd',))` | existing node, new mode: RGB-D detections with quality, bias-corrected baro without vario |
| `v4_executive_node` | `Mission.run()` phase machine, `IdentityMonitor`, `SwarmPlanner` | DISCOVER/preflight → staggered TAKEOFF (identity check) → SETTLE → PLAN → ACQUIRE/RECOVERY → WAVE → next formation → LAND |
| `v4_supervisor_node` | `FaultSupervisor` | independent reference gate between executive and controller: CONTINUE → HOLD → LAND, per-drone modes, disarm after touchdown / extreme tilt / flyaway |
| `controller_node` (existing) | v4 `SwarmController` | accepts TAKEOFF/SETTLE/LAND phases; optional level-hover RC while blocked (v4 executive behaviour) |
| `v4_standalone` | `run.py` | the pure-Python v4 simulator, unchanged behaviour |

Launch file: `v4_mission.launch.py` (all of the above + `metrics_node` + `logger_node`, optional PyBullet viewer,
RViz, `rqt_image_view`). Helper script: `./run_v4_mission.sh`.

```
 v4_plant_node ──/sim/truth_poses──> v4_rgbd_camera_node ──/camera/rgbd/{color,depth}──> v4_perception_node
   │  ▲  /clock (sim time)                                                       /swarm/perception/detections
   │  │                                                                                         ▼
   │  └─/swarm/rc_candidates── controller_node <─desired_trajectory/formation_status─ v4_supervisor_node
   │                               │ control_status (tier/emergency) ─────────────────────▲  ▲ mission_trajectory
   ├─baro_sample/imu_heading──> estimator_node(v4) ──estimated_state/estimator_health──> v4_executive_node
   └─telemetry (attitude/link) ──────────────────────────────────────────> supervisor     │ arm_cmd / supervisor_request
```

Truth boundary (as in v4): ground truth leaves the plant only to the camera renderer (the scene it looks at),
the barometer sensor model inside the plant, and `metrics_node`/`logger_node`. Executive, supervisor, estimator,
planner and controller never subscribe to truth. `hide_camera:=true` must end in `PREFLIGHT_REJECTED`.

Topic contract for the new topics: docstring of `swarm_integration/v4_common.py`.

## 3. Real-time engineering (why the ROS version needed more than wrappers)

The v4 executive runs everything in one loop on a simulated clock that *pauses* while Python renders and plans.
Split into ROS processes on a real clock, three things broke and were fixed:

1. **Vision latency.** The pure-Python renderer needs ~60 ms (1 core) per 1280×960 frame, image transport +
   ArUco/depth ~35 ms more. v4 models 55 ms capture→GCS. At ~100 ms the vertical loop (a lightly damped ~0.4 Hz
   mode that exists in v4 too, see `docs/v4/STATUS_AND_LIMITATIONS.md`) became a ±5 cm limit cycle and the planner
   cycled ACQUIRE↔RECOVERY. Fixes:
   * frames are rendered in **horizontal bands in parallel worker processes** (`v4_render_worker.py`); a band is the
     unchanged `RGBDCameraSim.render()` on a sliced view, verified **bit-identical** to the full-frame render;
   * frames are stamped with the exact time of the truth sample they show (no hidden latency in stamps);
   * the plant's **real-time factor** (default 0.5) gives the pipeline time: compute delays shrink in simulated
     time and the camera models exactly v4's 55 ms latency. Measured capture→detection ≈ 62–75 ms (sim time).
2. **Host stalls.** The WSL2 VM on the development PC pauses for 1.5–2 s about once a minute (measured with the
   simulation idle). On a wall clock that is a 2 s sensor gap and v4's supervisor correctly lands the swarm. The
   plant is now the **`/clock` source**: simulated time advances only with physics steps actually taken, so a host
   stall pauses the simulation. All v4 nodes use `use_sim_time:=true`.
3. **Start-up order.** The discovery window (3 s, v4) opens only when camera, perception, supervisor and controller
   are all live, plus 2 s settling; otherwise drones were armed before anything was commanding them.

Smaller items: rclpy executor overhead (~1 ms/callback) → aggregated `/sim/truth_poses`, moderate plant output
rates; BLAS/OpenMP limited to one thread per process; RGB-D calibration (~1–2 min) cached in `~/.ros/swarm_v4/`.

## 4. Changes made to v4 code (all disclosed; no threshold, gain or assertion changed)

* `swarm_state_layer/cv_aruco_compat.py` (new): ROS 2 Jazzy ships OpenCV 4.6, v4 uses the 4.7+ ArUco object API.
  Adapters are installed only when the new names are missing; detection is still `cv2.aruco.detectMarkers`.
* `swarm_simulation/rgbd_camera.py`: `undistortPoints(criteria=)` falls back to `undistortPointsIter` on OpenCV < 4.7.
* `swarm_state_layer/rgbd_perception.py`: the marker depth mask is rasterised in the polygon's bounding box instead
  of a full 1.2 MP frame (integer shift ⇒ same pixel set). Perception tests pass unchanged.
* `standalone_v4/pytest.ini`: `-p no:nose` (Ubuntu's pytest 7.4 calls a test module's `setup()` helper as a nose hook).
* Executive port: TAKEOFF timeout measured from the takeoff command (v4 measures from mission start, where DISCOVER
  takes 0.3 s); planning runs on a worker thread with position-hold references meanwhile (v4 pauses its clock).
* Existing nodes: `estimator_node` (`v4_mode`, readiness ages as parameters, extra health fields), `controller_node`
  (TAKEOFF/SETTLE/LAND phases, RC-mapping and deadline parameters, `fallback_hover_on_block`, numpy-safe JSON),
  `logger_node` (time origin under `use_sim_time`). Legacy defaults are unchanged.

## 5. Results (executed on this PC)

See the "Verified" section at the end of this file.

## 6. Tests

```bash
cd <workspace>/standalone_v4
export PYTHONPATH=$PWD/../src/swarm_integration:$PWD/../src/swarm_cascaded_controller
python3 -m pytest -q -m "not slow"        # 194 fast tests
python3 -m pytest -q -m slow tests/mission   # 2 full standalone missions (minutes)
```
