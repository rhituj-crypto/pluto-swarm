# Pluto Swarm — Cascaded PID and Coupled Safety (ROS 2)

**Status: research/prototype, preview-only. NOT FLIGHT-READY. Does not arm, land, control motors, transmit MSP, or publish `/drone_command`.** Do not connect it to physical rotors until you have characterized the Pluto's channel signs and nonlinear actuator response, verified the actual flight mode, bounded worst-case network and estimation latency, flight-tested gain stability on one isolated drone, and provided independent onboard failsafes plus an operator emergency override.

## 1. Exact integration with the previous project layers

This ROS 2 package was designed for the files `Swarm_Top_Layer_ROS2_v2.zip` and `GCS_Z_Estimation_ROS2_v2.zip`. Their **actual message contracts** were read when this package was built. We deliberately did not assume the existing GCS estimator outputs orientation: its Odometry quaternion is an identity **placeholder with huge rotational covariance**. Yaw must be supplied through a separate measured/calibrated input.

| Topic | Type | Direction | Exact contract |
|---|---|---|---|
| `/swarm/D1/estimated_state` | `nav_msgs/msg/Odometry` | input | XYZ and VX/VY/VZ in ENU `map`; `header.stamp` is estimated-state time (possibly already predicted into future); `child_frame_id=map`; covariances at indices 0,7,14 |
| `/swarm/D1/estimator_health` | `std_msgs/msg/String` (JSON) | input | `drone_id`, `status`, `flight_ready`, health freshness |
| `/swarm/desired_trajectory` | `trajectory_msgs/msg/MultiDOFJointTrajectory` | input | Planner V2's **group-atomic** target, ID ordering in `joint_names`; one point; XYZ in `transforms`, velocity/acceleration in `velocities`/`accelerations`; `header.stamp` + `time_from_start` is execution time; identity orientation is placeholder |
| `/swarm/formation_status` | `std_msgs/msg/String` (JSON) | input | Planner status, **only** `ACQUIRE` and `WAVE` allow candidate generation |
| `/swarm/D1/heading` | `geometry_msgs/msg/Vector3Stamped` | **NEW input** | Calibrated yaw in `vector.z` **radians**, ENU `map`, positive CCW, physical measurement time stamped; must be produced by verified onboard attitude telemetry or vision |
| `/swarm/rc_candidates` | `std_msgs/msg/String` JSON | output | Single **atomic group snapshot** for same `t_exec`, per-drone RC previews (not hardware commands); a future bridge must handle actual radio skew and watchdogs |
| `/swarm/D1/rc_candidate` | `std_msgs/msg/Int16MultiArray` | output | **Preview only**: `[roll, pitch, yaw, throttle]`. Not a hardware topic. Produces no AUX/arm fields |
| `/swarm/D1/control_candidate_details` | `std_msgs/msg/String` JSON | output | World acceleration, quantized-model acceleration, roll/pitch angles, desired yaw rate, thrust/mass and RC previews |
| `/swarm/control_status` | `std_msgs/msg/String` JSON | output | Global status and reason, preview flag, number of drones, min distance, whether safety modified any acceleration, QP diagnostics |

**Dynamic swarm count**: configure `drone_ids` with *any* 4–10 unique IDs at mission start. A loss/change of membership mid-flight is a separate mission-replanning operation; do not silently remap slots.

## 2. System pipeline

1. Read one atomic group planner reference for the same execution timestamp, and one independently estimated current state for **each** drone.
2. Check flight readiness, no reference/health/position/yaw expiration, consistent world frames, common execution time, bounded uncertainty, and `ACQUIRE/WAVE` mission status.
3. Estimate states at **actuator-arrival time**, respecting states which the estimator has **already** predicted into the future. Never blindly add a duplicate 30 ms compensation.
4. Each drone's **10 Hz outer position PI** computes and holds a position-based velocity *correction*. Every 50 Hz inner tick combines this held correction with the **latest planner velocity feedforward**; the 50 Hz travelling-wave reference is never frozen to 10 Hz.
5. Each drone's **50 Hz inner velocity PI(D)** computes target world acceleration from `(v_set - v_est)`, planner `a_ff`, velocity integrator, and **optional filtered derivative on measured velocity**. D is disabled by default until sensor noise is characterized.
6. Solve one **coupled swarm acceleration filter** for N=4..10 with pairwise separation, downwash-aware horizontal clearance, prediction horizon, uncertainty inflation, actuator acceleration limits, and geofence bounds. The optimizer minimizes the squared change from the nominal controller requests.
7. Convert each safe world acceleration to body-frame roll, pitch, thrust and yaw rate using measured yaw. Convert to **candidate** RC values using a placeholder, intentionally uncalibrated map. Reject saturation rather than silently changing control authority.
8. Recheck all sampled future constraints using the acceleration reconstructed from **integer-quantized** RC candidates (under the placeholder map). Publish previews only if the group passed.
9. Freeze/decay position/velocity integrators when safety intervenes or acceleration saturates. Planner phase offsets and coordinated correction remain the planner's job; the PID never runs independently fighting another drone over phase corrections.

## 3. Control equations

For drone `i`, all inputs are in world ENU, and `t_a` is planned actuation time:

```
delta = t_a - t_est
p_hat(t_a) = p_hat(t_est) + max(0,delta)*v_hat(t_est)       [constant-velocity approximation]
```

The **existing GCS estimator** should do full delayed-sensor replay and Kalman fusion itself. Its `header.stamp` may already be at the desired actuation timestamp; if so `delta = 0`. The controller checks prediction range and grows its positional uncertainty conservatively using velocity uncertainty, acceleration process noise, and clock uncertainty:

```
sigma_pred <= sigma_pos + delta*sigma_vel + 0.5*delta^2*sigma_accel + sigma_clock*||v||
```

This is a conservative scalar envelope, **not** a full Kalman covariance update; the estimator itself is responsible for covariance fusion. If full 6x6 covariance is available, use `P_pp(t)=P_pp + t(P_pv+P_vp) + t²P_vv + Q_pp(t)`.

Planner V2's trajectory target is adjusted from its timestamp to actuation time:

```
tau = t_a - t_reference
p_ref(t_a) = p_ref + tau*v_ref + 0.5*tau²*a_ref
v_ref(t_a) = v_ref + tau*a_ref
```

Outer loop and inner loop:

```
e_p = p_ref(t_a) - p_hat(t_a)
v_sp = limit_speed(v_ff + K_pp*e_p + K_ip*integral(e_p))
e_v = v_sp - v_hat(t_a)
a_nom = limit_accel(a_ff + K_pv*e_v + K_iv*integral(e_v) - K_dv*LPF(d(v_hat)/dt))
```

All multiplications by gains are componentwise with independently tunable XY and Z gains. The differentiation is on **measured velocity**, not the reference, avoiding derivative kick. Default `K_dv=0`. External planner `a_ff` is a very important feedforward term for synchronized waves.

World-to-body transform for ENU `map` and body **FLU** (x forward, y left, z up):

```
[a_bx, a_by] = Rz(-yaw)*[a_safe_x,a_safe_y]
w = [a_safe_x, a_safe_y, g+a_safe_z]
T_over_m = ||w||
phi_roll = asin(-a_by/T_over_m)
theta_pitch = atan2(a_bx, g+a_safe_z)
psi_rate = clip(K_yaw*wrap(psi_ref-psi_hat), +-yaw_rate_limit)
```

This corresponds to a convention `R=Rz(yaw)Ry(pitch)Rx(roll)` and is **not guaranteed to match the real Pluto RC sign mapping**; the sign is a per-axis hardware calibration parameter. Yaw target defaults to the measured yaw **at first valid controller step** (yaw hold), not the dummy identity quaternion from the GCS.

RC preview conversion:

```
roll     = round(1500 + roll_sign * K_rc_roll * phi)
pitch    = round(1500 + pitch_sign * K_rc_pitch * theta)
yaw      = round(1500 + yaw_sign * K_rc_yaw * psi_rate)
throttle = round(hover_rc_per_drone + K_rc_T * (||a + g*e_z|| - g))
```

These values are **only a simulated local linearization**. Actual hover throttle, angle-per-RC, thrust-vs-RC, voltage, inertia and response time depend on the firmware/mode/hardware. ANGLE + manually mapped THROTTLE_MODE would require physical mode verification. If ALTITUDEHOLD is active, a raw throttle-to-thrust controller may be **wrong** because the onboard mode has its own altitude semantics. Do not stack unknown altitude loops.

## 4. Predictive collision constraints (why not check only present distances?)

At predicted execution time, relative vectors are `r=p_i-p_j` and `v=v_i-v_j`. For lookahead time `tau`, actuator lag `L`, and candidate accelerations `a_i,a_j`, the approximate relative future position is:

```
r_future = r + tau*v + 0.5*max(0,tau-L)^2*(a_i-a_j)
```

For each pair, with `n=r/||r||`, require `n·r_future >= d_safe` at three lookahead samples (0.10, 0.22, and 0.40 s). Repeat this in XY when the drones' altitudes could interact via downwash, and enforce 3D separation independently. Repeat predictive inequalities for min/max XYZ geofences and bounded XY/Z acceleration. `d_safe = nominal_sep + k*sqrt(sigma_i²+sigma_j²) + uncertainty_in_delay*speed_sum + command_quantization_margin`.

These constraints produce a single small, bounded numerical optimization across **all drones**, rather than each drone independently asking neighbors to speed up/slow down and creating circular deadlocks. On a failed/infeasible solver, stale inputs, wrong heading, wrong mode, or immediate separation violation, this package publishes `BLOCKED` with a diagnostic reason, **not fabricated control values**.

**Limitations**: the horizon is sampled rather than continuous; using a fixed separating hyperplane is conservative; acceleration dynamics, downwash and Wi-Fi jitter are merely approximated; unknown/misestimated latency invalidates the prediction; a delayed or already-unsafe state may be physically unrecoverable. Formal separation needs independently measured worst-case latency, braking authority, robust forward reachability, a dedicated active safety supervisor, and hardware test evidence. This is a safety *candidate filter*, not a flight collision guarantee.

## 5. Relation to planner phase recovery

The existing **Swarm Top Layer V2** owns a shared mission clock and its centralized exponential relative-phase correction (`local_exp_gain = 3.5` in the planner's example configuration). The PID consumes **the resulting position, velocity, acceleration**; it does not run a second phase clock, choose individual wave speeds, or adjust phase offsets itself.

- One mild lagger/leader: normal per-drone tracking; other drones do not stop.
- Multiple mild phase errors: planner modifies centralized references; PID follows them independently.
- A significant collision risk: safety filter modifies the simultaneous acceleration requests, reports `modified_by_safety=true`; external GCS should ingest that and reconsider trajectory.
- Infeasible clearance / loss of estimate / heading loss: emit `BLOCKED`, invalidate group candidates. An **independent** operational supervisor must execute the verified hold/avoidance/controlled landing plan. Not outputting RC packets does **not** itself stop an already airborne drone; a bridge watchdog and onboard failsafe must handle that situation.
- Wave completion/restart: controller integrators reset on mission-mode changes so old saturated commands do not contaminate the next phase.

The preexisting planner currently does **not** subscribe to this controller's safety status, so planning feedback is an interface to wire into the GCS supervisor in the next integration step.

## 6. ROS 2 install and run (preview only)

On an Ubuntu/ROS 2 machine, extract `swarm_cascaded_controller/` alongside the existing `swarm_state_layer/` and `swarm_formation_planner/` into `~/swarm_ws/src/`. E.g.:

```bash
source /opt/ros/humble/setup.bash
cd ~/swarm_ws
# Use an environment compatible with your ROS installation.
python3 -m pip install numpy scipy
colcon build --symlink-install --packages-select swarm_v4
source install/setup.bash
ros2 launch swarm_v4 controller.launch.py drones:=4      # controller node alone (controller.yaml + mission.yaml)
```

Launch the GCS estimator and planner through their *existing* launch files. For N=10 change the three packages' `drone_ids` lists consistently. You need one **real calibrated heading producer per drone**, publishing to `/swarm/<ID>/heading` in ENU radians with correct physical timestamps; the GCS Z estimation ZIP deliberately does not do this.

Preview inspection:

```bash
ros2 topic echo /swarm/control_status
ros2 topic echo /swarm/rc_candidates
ros2 topic echo /swarm/D1/control_candidate_details
ros2 topic echo /swarm/D1/rc_candidate
```

The ROS wrapper measures per-cycle compute time and suppresses candidate publication when its 50 Hz tick budget is exceeded. This is only a deadline *warning/check*, not a real-time scheduler.

No commands will appear unless the estimator reports `flight_ready`, a valid heading source is present, and the planner has an active safe mission. Do **not** connect `/swarm/D1/rc_candidate` directly to the vendor's `/drone_command`: vendor `PlutoMsg` also needs verified AUX channels, arming protocol, mode selection, per-drone routing, packet freshness, and physical calibration.

## 7. Offline execution (no ROS/no drones)

From within the `swarm_cascaded_controller` directory:

```bash
python -m pip install -r requirements.txt
python -m pytest tests -q
python -m examples.dry_run --drones 4 --task line --seconds 12
python -m examples.dry_run --drones 10 --task circle --seconds 12
python -m examples.dry_run --drones 10 --task line --seconds 12
```

The dry-run plant is a simplistic double integrator with 75 ms first-order acceleration response and a synthetic 80 ms old observation; velocity-based GCS extrapolation to actuation time is simulated. **It is not the Pluto's dynamics**, and good results in this artificial environment do not predict real tracking or collision performance. It intentionally does not simulate battery sag, wind, attitude dynamics, downwash, network congestion, identifier swaps, or a hardware RC bridge.

## 8. Before real multi-drone flight

1. Determine real per-drone RC roll/pitch/yaw signs, neutral trim and rate/angle mapping (propellers removed first); verify firmware ANGLE and THROTTLE_MODE/ALTITUDEHOLD semantics before any vertical control.
2. Obtain valid yaw in ENU radians and consistent `map` timestamps; check synchronized clocks, measured camera exposure-to-estimator, Wi-Fi delivery, scheduler jitter, and actual motor reaction delay, including p99/worst-case bounds.
3. Characterize each drone's hover throttle vs battery voltage, thrust curve, maximum horizontal acceleration, maximum descent/ascent, tilt tracking and stop distance. Replace the preview map and conservative parameters with measured ranges.
4. Tune position P first in low-energy single-drone tests; then velocity P, small velocity I for drift/battery changes, and optionally filtered D **only if needed**. Enable trajectory acceleration feedforward. Check overshoot, saturation and integrator recovery at transitions.
5. Perform independent real-plant collision reachability checks including asynchronous actuation and downwash before first tightly spaced multi-drone wave. Add a hardware mode/arming/receiver watchdog and safe manual intervention path.
6. Test 4 drones before N=10; deliberately inject delayed camera data, wrong markers, yaw glitches, packet loss, phase laggers/leaders, low battery, close approaches, and solver timeouts. Reconcile ROS logs with actual flight telemetry. ROS 2 is not a real-time guarantee.

## 9. Intended engineering scope

- `swarm_cascaded_controller/core.py`: tested pure-Python control/safety math, optional filtered D and anti-windup.
- `swarm_cascaded_controller/ros_node.py`: ROS 2 group-state/reference subscriptions, validity checks, preview publishers.
- `config/controller.yaml`: starting ROS interface parameters (position 10 Hz / velocity-safety-command 50 Hz); not a tuned flight config.
- `swarm_cascaded_controller/timing.py`: ROS-arrival metrics and physical observation age checks.
- `examples/timing_analysis.py`: analyze logged physical sensor capture/arrival timestamps and compare observed cadence to both loop rates.
- `examples/dry_run.py`: repeatable illustrative synthetic test; controller consumes its outputs just like a ROS adapter would.
- `tests/test_controller.py`: 4/10 drone behavior, yaw transform, delay, stale inputs, collision projection, geofence, health, reference watchdog.

**Vendor references**: Drona Aviation's FC Control (`dronaaviation.com/docs/FC-Control`), RC Interface (`dronaaviation.com/docs/RC-Interface`), and ROS Programming (`dronaaviation.com/ros-programming`).


## 10. V2 multirate PID, timing and latency integration (2026-11-08)

**Changed compared with V1:** In V1, position and velocity controllers both updated on each 50 Hz tick. V2 implements an actual separate **10 Hz position-correction cadence**, while the **50 Hz velocity controller, coupled safety optimization, yaw/RC mapping, and preview generation run every inner tick**. The planner continues publishing 50 Hz `p/v/a` references and the estimator continues publishing up to 50 Hz predicted states.

### 10.1 Scheduling (no fake 5× faster physics)

At times `0,100,200,...ms`, the position loop recomputes

`c_pos = K_pp*(p_ref(t_exec)-p_est(t_exec)) + K_ip*I_p`.

At times `0,20,40,60,80,100,...ms`, the velocity loop uses

`v_set = clamp(v_ff_latest(t_exec) + c_pos_held)`

and calculates `a_nom` using `a_ff_latest`, measured velocity, filtered derivative, and the velocity integral. It also runs the collision filter on all drones and generates candidate RC preview packets. The outer integral updates using **measured 100 ms-ish elapsed time** only when an outer tick is scheduled and no safety/actuator limit intervened. The inner integral updates using **measured 20 ms-ish elapsed time** every successful inner tick. Both integrals stop accumulating against saturation or safety intervention. The next position tick uses the updated outer integral.

The clock-based scheduler tolerates small ROS callback timing jitter without accidentally changing the number of position updates over a long run. A gap exceeding `max_inner_gap_s` (50 ms example) or `max_outer_gap_s` (160 ms example) blocks candidates and resets held commands and integrators instead of pretending that only 20 ms elapsed. The guard thresholds are initial prototype settings, not measured hardware deadlines. The ratio must be a positive integer (default 50/10=5).

### 10.2 Sampling frequency is not control bandwidth

A 50 Hz predicted-state topic does **not** imply 50 Hz fresh camera samples. The existing `swarm_state_layer` GCS V2 estimator publishes physical-source ages in `estimator_health.age_s` (`xy`, `cam1`, `cam2`, `baro`). V2 controller adds a freshness gate:

- Physical XY age (including health arrival lapse plus a conservative guard) must be no more than 150 ms by initial configuration.
- Freshest eligible physical Z age must be no more than 200 ms. Both thresholds require bench validation and tightening as appropriate.
- Unknown source age is treated as invalid when `require_source_ages: true`.
- Separate state, reference, heading, health and actuation-time validation still applies, including covariance limits and GCS flight readiness.

Important limitation: the estimator's health JSON currently lacks a publication timestamp; the `sensor_age_guard_s` allowance is a **configuration assumption**, not measured one-way transport delay. To establish a rigorous age bound, extend the upstream estimator health message with an acquisition/publication timestamp in a synchronized clock domain, then use it directly. For flight, treat unvalidated clock offsets as an unsafe condition.

The controller logs **estimated ROS input arrival rates**, median-derived Hz, p95/p99 receive intervals, and received-message minus header-timestamp offsets in `/swarm/control_status` once per second. Future predicted-state stamps can yield **negative offsets**, which do *not* represent negative physical sensor delay. The per-tick status also reports current observation ages and whether the 10 Hz position loop executed. ROS monitoring is diagnostic and does not automatically retune control rates.

### 10.3 Command lead and prediction alignment

Planner V2 sets `control_lead_s: 0.03` by default; the controller V2 uses `command_delay_s: 0.03` by default. **Set these to the same validated expected actuation time**, after measuring command transmission, scheduling, and actuation delays. If the estimator publishes `Odometry.header.stamp` already equal to the future actuation timestamp (possibly from `estimator.command_delay_s`), the controller does **not** extrapolate that future-predicted state again. If it publishes at the current time, the controller extrapolates only to the actuator timestamp. The collision model applies `actuator_lag_s` after that time.

Approximate delay budget (measurement to physical acceleration) = sensor exposure + camera processing/transfer + estimator processing/jitter + controller scheduling/compute + Wi-Fi delivery/jitter + onboard response. Averages are insufficient for safety; measure p95/p99 and worst credible delay. The 10/50 Hz **execution** split is provisional until the **closed-loop** bandwidth and phase margins are established with those delays.

### 10.4 Timing collection & evaluation

Record camera and barometer physical capture timestamps along with arrival timestamps (all in one synchronized clock domain) in a CSV:

```csv
stream,sample_stamp_s,arrival_stamp_s
camera_xy,100.000,100.024
camera_xy,100.033,100.058
barometer_z,100.000,100.080
```

This is a **format illustration**, not measured Pluto data. The included template is `examples/capture_timing_template.csv`. Run:

```bash
python -m examples.timing_analysis --csv your_measured_timestamps.csv --outer-hz 10 --inner-hz 50
```

It reports each source's capture cadence, capture-to-arrival p50/p95/p99, and nominal fresh samples per outer tick / inner ticks per sample. It rejects impossible negative capture latency when clocks are not aligned; it **does not** recommend safe PID gains automatically. To choose validated frequencies, also collect command/actuator response times, ROS executor missed deadlines, loss, and control-system Bode/step response on the actual single-drone plant.

### 10.5 Tests and known limitations

- The pure-Python unit tests explicitly verify **51 velocity/safety ticks versus 11 position ticks during 1 second at nominal 50/10 Hz**, held position correction with live wave velocity feedforward, actual elapsed-time integrals, timer-gap resets, phase-transition resets, input rate diagnostics, and observation-age rejection.
- Standalone synthetic 4-drone line, 10-drone circle, and 10-drone line configurations now complete nominal 12-second trials with a simplistic model. The line example's **old 0.533 m spacing** had already violated the V1 downwash clearance; the V2 example uses **0.56 m** instead. This is not evidence that an actual 10-drone physical line is collision safe.
- The supplied system remains **preview-only**. ROS 2 was not installed in the test environment; no actual RCLPY topic flows, Wi-Fi bridge, autopilot actuation, yaw source, hardware failsafe, or real flight response have been verified.

---

## V2.1 review fixes (verified on a closed-loop bench, see tests/test_pid_fixes.py)

| # | Fault found | Effect | Fix |
|---|---|---|---|
| 1 | Post-RC-rounding safety re-check used the *same* boundary the QP solution sits on | ~50 % of safety interventions ended in `POST_MAPPING_SAFETY_VIOLATION` (100 % of ticks in a persistent conflict) -> whole swarm silenced | QP rows tightened by the worst-case half-count RC rounding error (`quantization_tighten`); verify unchanged |
| 2 | Safety clearance `nominal_sep=0.50 + 3 sigma` exceeded planner slot spacing (0.56 m line, 0.578 m circle chord) | Swarm on its own planner slots blocked (`ALREADY_UNSAFE_PAIR`) once estimator sigma >= 1.5 cm, while the estimator gate allowed 6.5 cm | `nominal_sep=0.42` (planner `physical_sep_m` 0.35 + 0.07), `max_sigma_m=0.03`, error messages show distances |
| 3 | Integrator clip limited the *state* (0.30 m): max trim 0.036 m/s^2 = 2.7 RC counts; Ki 0.12-0.15 | +/-20 count hover-throttle error left 6.7 cm RMS / 9.5 cm Z error; trim took ~25 s | clip bounds the acceleration contribution (`int_accel_limit_xy/z`); `vel_ki` 0.5 (bench-tuned) |
| 4 | `modified_by_safety` was swarm-wide; integrators decayed 10 % per tick | one drone's safety event wiped every drone's trim | per-drone anti-windup; slow bleed (5 s) only for the affected drone |
| 5 | Every `BLOCKED` (even one late tick) and every phase change cleared integrators and yaw hold | learned trim lost on timer jitter; yaw reference re-captured at drifted yaw | `reset(keep_trim=True)` for transient blocks/phase change; cleared after `integral_keep_s`=1 s without a good tick |
| 6 | `COMPLETE` (planner `stop()`) was treated as inactive | controller went silent instead of holding | `COMPLETE` is an active hold phase |

Bench result (same plant, original -> fixed): hover RMS 6.7 cm -> 0.6 cm; Z-wave RMS 6.8 cm -> 1.1 cm (max Z error 10.6 -> 1.7 cm).
`python -m examples.closed_loop_bench --drones 8 --wave` reproduces it.

### Still required before flight (not fixable offline)
- RC maps (350 counts/rad, 75 counts per m/s^2, 1500 hover) are uncalibrated; `vel_ki`, `pos_kp`, `vel_kp` are bench-tuned on a *stand-in* plant and must be re-tuned on a real drone.
- `BLOCKED` emits no command: the hardware bridge needs its own hold/failsafe policy.
- Planner `control_lead_s` must equal this node's `command_delay_s` (both 0.03 now).
- ROS adapter changes were syntax-checked only (no ROS in the review sandbox).
