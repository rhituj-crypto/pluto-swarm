# Scenarios

Each `*.json` here is one fault / disturbance scenario. JSON has no comments, so every file carries a `_comment`
block, a `description`, an `expected` line and a `how_to_run` list. **"Expected" is what the code suggests, not
something we have observed yet;** replace it with real results as you run them.

## Run

```bash
cd <repo>
./run_scenario.sh list                       # all scenarios
./run_scenario.sh link_rc_blackout_long_one  # run one with the 3-D window
GUI=false ./run_scenario.sh vision_camera_blackout_long      # headless
./run_scenario.sh --dry-run wind_gusty       # print the command only
./run_scenario.sh wind_gusty rviz:=true      # extra launch args are appended
./run_scenario.sh all-headless               # every scenario in a row (long)
python3 tools/scenario.py validate all       # check all files without running anything
```

Results go to `sim_logs/scenario_<name>_<time>/` (`mission_v4_n<N>_report.json`, `console.log`, logger CSVs).

## File format

```json
{ "name": "...", "category": "...", "description": "...", "expected": "...", "how_to_run": ["..."],
  "drones": 4, "task": "circle", "wave_seconds": 25, "seed": 3,
  "faults": [ {"kind": "rc_blackout", "drone": "D2", "t0": 28, "t1": 30} ],
  "launch_args": { "link_loss_prob": 0.1 } }
```

## Fault kinds

| kind | fields | owner node |
|---|---|---|
| `rc_blackout` | drone (or `"all"`), t0, t1 | plant |
| `motor_degrade` | drone, motor 0-3, scale (1.0 = normal), t0 | plant |
| `wind` | wind [x,y,z], gust_sd (optional), t0 | plant |
| `tilt_kick` | drone, angle_rad, t0 | plant |
| `baro_jump` | drone, offset (m), t0 | plant |
| `camera_blackout` | t0, t1 | camera |
| `marker_occlusion` | drone, t0, t1 | camera |
| `depth_bias` | t0, t1, bias_m | camera |
| `identity_swap` | a, b, t0 | camera |
| `outlier_packet` | drone, offset_m [x,y,z], t0, t1 | perception |

Allowed `launch_args` are listed in `tools/scenario.py` (`LAUNCH_ARGS`). `validate` rejects unknown fault kinds
because the nodes would otherwise ignore them silently.

## Timing

Fault times are seconds after MISSION_START. In the reference run (4 drones, circle, seed 3) the wave started at about t+21 s, so t0=28 lands inside the wave. Check "WAVE_STARTED" in the console log and adjust t0/t1 if you change drones, task or seed.

## Out-of-phase note

There is no direct "phase offset" fault. The `phase_lag_*` scenarios make one drone fall behind its reference
(weak motor, tilt kick, command dropout), which is what `planner/phase_sync.py` then tries to correct.

## Scenario list

### baseline

| name | what | expected (unverified) |
|---|---|---|
| `00_nominal` | No faults. Run this first to learn the timeline (when WAVE_STARTED happens). | Mission outcome COMPLETED. Use it as the reference for every other scenario. |

### link

| name | what | expected (unverified) |
|---|---|---|
| `link_rc_blackout_short_one` | D2 loses the RC command link for 0.4 s (shorter than the 0.6 s failsafe). | No firmware failsafe. D2 holds its last command, so it lags the wave and the phase coordinator may nudge its virtual clock. The supervisor may or may not hold, depending on telemetry link_ok (stale after 0.25 s). |
| `link_rc_blackout_long_one` | D2 loses the RC command link for 3 s (longer than the 0.6 s failsafe). | The plant failsafe (assumed, unverified on Pluto) levels D2 and descends gently. Supervisor sees link_ok=false and should escalate HOLD/LAND. Look for outcome FAULT_LANDING_COMPLETED and entries in faults_logged. |
| `link_rc_blackout_all` | All drones lose the RC command link for 2 s (GCS radio outage). | Every drone hits the failsafe after 0.6 s. Expect a swarm-wide HOLD/LAND decision from the supervisor. |
| `link_lossy_10pct` | Continuous bad link: 10% of RC packets dropped for the whole mission. | Mission probably still completes; look at rc_link stats in the report (packets_lost) and tracking error. |
| `link_high_latency` | Slow, jittery RC link: 120 ms delay, 40 ms jitter (nominal 30 +/- 10 ms). | Reduced phase margin; expect larger tracking error, more controller tier activity, possibly RECOVERY. |

### vision

| name | what | expected (unverified) |
|---|---|---|
| `vision_occlusion_short_one` | D2 marker hidden from the camera for 0.5 s. | Estimator coasts on its prediction (PREDICTED) for 0.5 s, then recovers. Possibly a brief controller BLOCKED. |
| `vision_occlusion_long_one` | D2 marker hidden from the camera for 3 s. | Estimate for D2 goes stale; supervisor should HOLD (stale detections) and later LAND if it persists. |
| `vision_camera_blackout_short` | Camera delivers no frames for 1 s (all drones unseen). | All estimates coast for 1 s. Expect HOLD at least; may recover via resume_after_hold. |
| `vision_camera_blackout_long` | Camera delivers no frames for 4 s. | Estimates become stale for everyone; expect HOLD then LAND (FAULT_LANDING_COMPLETED). |
| `vision_depth_bias_step` | Depth sensor reads 5 cm off for 5 s (height measurement corrupted). | Height estimate shifts toward the bias; the baro partly resists. Watch z tracking error and estimator rejected counts. |
| `vision_outlier_packet_one` | One bad position measurement for D2: offset 0.3 m in x for 1 s. | Estimator should reject or down-weight it (see estimator_health "rejected"). If accepted, D2 jumps off formation. |
| `vision_identity_swap_midflight` | Markers of D1 and D2 are swapped mid-wave (GCS now mixes the two drones up). | Estimates of D1/D2 jump to each other positions. Likely large tracking error, planner RECOVERY/BLOCKED, supervisor HOLD/LAND. This is a hard case; the IdentityMonitor only checks during takeoff. |
| `vision_identity_swap_at_takeoff` | Markers of D1 and D2 are swapped just before takeoff. | IdentityMonitor compares the drone it armed with the marker that actually rose: expect IDENTITY_MISMATCH and a landing. |
| `preflight_hide_camera` | Anti-leak test: the camera publishes nothing, the mission must refuse to start. | Outcome PREFLIGHT_REJECTED (PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S). Nothing should ever arm. |

### sensor

| name | what | expected (unverified) |
|---|---|---|
| `sensor_baro_jump_one` | D2 barometer suddenly reads 0.15 m high and stays that way. | Estimator should lean on the camera depth and re-learn the baro bias; watch D2 z error. |

### dynamics

| name | what | expected (unverified) |
|---|---|---|
| `phase_lag_motor_mild` | D3 motor 0 loses 15% thrust: D3 struggles and lags behind its wave phase. | D3 tracking error grows, lag appears in wave_sync; planner phase_sync slows others / speeds D3 within limits. |
| `phase_lag_motor_severe` | D3 motor 0 loses 50% thrust. | D3 cannot hold the reference: expect large tracking error, controller emergency ticks, HOLD/LAND, maybe CoordinationInfeasible stopping the wave. |
| `phase_lag_tilt_kick_small` | D3 is kicked 0.15 rad (about 9 degrees) in roll once. | Short transient; D3 falls briefly behind the wave then catches up. Good test of the phase coordinator. |
| `phase_lag_tilt_kick_large` | D3 is kicked 0.5 rad (about 29 degrees) in roll once. | Big transient; possible safety-tier activation, RECOVERY or HOLD. Below the 60 degree single-drone disarm limit. |
| `phase_lag_tilt_kick_extreme` | D3 is kicked 1.1 rad (about 63 degrees): above the supervisor disarm threshold. | Supervisor should DISARM D3 only (extreme tilt >= 60 degrees) and handle the rest of the swarm; hard landing likely. |
| `phase_lag_command_dropout` | D3 loses the RC link for 0.4 s: a clean way to make one drone fall out of phase. | Same mechanism as link_rc_blackout_short_one on a different drone; compare wave_sync in the report. |
| `wind_steady` | Steady wind of 0.8 m/s along x starting mid-wave. | All drones drift; controller compensates with integral action. Watch min separation and tracking error. |
| `wind_gusty` | Wind 0.8 m/s along x with gusts (sd 0.4 m/s) starting mid-wave. | Uneven disturbance per drone, so relative phase errors appear; stresses collision-avoidance margins. |
| `wind_from_start` | Constant wind 0.5 m/s in x and y plus gusts from t=0 (including takeoff). | Takeoff and settling are harder; may take longer to pass SETTLE. Uses launch args, not faults. |
| `plant_mass_heavier` | Drones are 20% heavier than the controller assumes (model mismatch). | Hover trim is off: slower climb, altitude sag until the integrator catches up. |
| `plant_hover_rc_bias` | Hover throttle is off by +25 RC units versus what the controller assumes. | Persistent vertical offset at takeoff; check altitude overshoot and SETTLE time. |
| `plant_slow_motors` | Motor time constant 1.6x slower than modelled. | Less phase margin in the attitude loop: possible oscillation or sluggish response. |

### combo

| name | what | expected (unverified) |
|---|---|---|
| `combo_vision_then_link` | D2 occluded for 1 s, then D2 loses RC for 1 s, back to back. | Stacks two faults on the same drone; checks that HOLD/resume bookkeeping (max 3 resumes) behaves. |
| `combo_wind_and_motor` | Gusty wind at t0 and D4 motor 1 degraded 10 s later. | Disturbance plus a weak drone: tests the safety tiers and the phase coordinator together. |
| `combo_cascade` | Everything in sequence: outlier, occlusion, tilt kick, short camera blackout, baro jump. | Stress test of the whole supervisor ladder. Read faults_logged in the report for the order of reactions. |
| `six_drones_line_rc_blackout` | 6 drones, line formation, D5 loses RC for 2 s (checks non-default layout). | Wave timing differs for a line; check WAVE_STARTED first and move t0 if it falls outside the wave. |

## Phase scenario (added later)

| name | what | observed |
|---|---|---|
| `phase_offset_90deg_one_drone` | D3 runs +90 degrees (1.5 s) ahead of the wave phase from t+28 s. New fault kind `phase_offset {drone, degrees, t0[, t1]}`, applied by the executive to the planner after the planner's own reference validation (on the circle the planner would otherwise reject the shifted reference). | COMPLETED; D3 really flew about 83 degrees out of phase; D3 tracking error peaked at 0.28 m then returned to 0.03 m; no BLOCKED, no emergency; minimum separation 0.50 m. See the `observed` field in the JSON for details and limits. |
