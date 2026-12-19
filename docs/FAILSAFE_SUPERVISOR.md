# Safety supervisor v5: failsafes, per-drone isolation, fault matrix

`src/swarm_v4/swarm_v4/controller/supervisor.py` (FaultSupervisor) is the swarm's independent safety layer. v5 is a
hardening pass driven by the two failure/failsafe audits (*Failure & Failsafe Architecture Report* and
*Sim Failure and Failsafe Report*). Scope was **failsafe only**: planner, estimator, controller tuning, perception
and the phase synchroniser were not changed. Issues found there are listed in section 8.

## 1. The core problem the audits found

The controller is all-or-nothing: `SwarmController.step()` refuses the **whole swarm** if any one drone's estimate is
`DEGRADED`/`LOST`, too uncertain or stale. Before v5 the executive always handed it every drone, including a
crashed, blind or link-lost one, and on a refusal sent every drone open-loop level-hover RC. Consequences seen
in the audits:

| Audit run | What happened before v5 | Root cause |
|---|---|---|
| Severe motor loss D3 (circle / line) | D3 crashes, then D1, D2, D4 hover open-loop for 120 s and never land; controller BLOCKED 5996 of 7436 ticks; D1 drifts out of the geofence | crashed D3 (`LOST`) blocks the controller for everyone |
| Identity swap mid-flight | resumed with swapped IDs; D1/D2 fly away and are killed in the air (10.2 m/s impact); D3/D4 never land | swapped closed loop is positive feedback; then the same blocking as above |
| Wind + motor combo | D4 flyaway-killed, then D1 and D2 flyaway-killed (5.5 / 6.2 m/s), D3 never lands | same blocking; flyaway kill on a single estimate |
| Long RC blackout on one drone | only a `WARN` logged; the swarm keeps flying the wave around the falling drone | link loss had no action |
| Crashed drone | stays **armed** on the ground (props spinning) because touchdown needs a camera fix | no ground / crash detection without vision |
| Controller blocks | escalation fired on *exactly* 25 and 100 consecutive ticks and reset on any good tick | flapping never escalated |

## 2. Authority: who flies each drone

Every tick the supervisor gives each drone an **authority** (`decision.authority`):

| Authority | Meaning | Who sends RC |
|---|---|---|
| `CLOSED_LOOP` | normal: planner / HOLD / LAND references, cascaded PID + safety QP | controller (only these drones are in `decision.ctrl_ids`) |
| `FALLBACK` | the controller cannot use this drone's estimate (blind, degraded, identity suspect, diverging) | supervisor `decision.fallback_rc`: level attitude, horizontal hold or brake, PI vertical-speed loop on the drone's **own barometer** |
| `FALLBACK_CTRL` | the controller has been blocked continuously for `open_loop_max_s` | supervisor RC; the controller is still computed in *shadow* so recovery is seen |
| `NO_LINK` | RC uplink lost: nothing can be commanded | airframe's own RC-loss failsafe; the supervisor keeps streaming a safe probe packet (level, gentle sink) |
| `OFF` | disarmed | nobody |

A fallback drone is steered horizontally only when its estimate is known good (the `FALLBACK_CTRL` case). A
drone whose estimate was flagged brakes its last good velocity open loop and stays level, because steering it on a
biased estimate moves it by the bias. Returning from `FALLBACK` needs the estimate to stay usable for
`fallback_exit_s` and to be jump-free for `jump_settle_s` (hysteresis), and every return to
`CLOSED_LOOP` **re-bases** the drone's HOLD / LAND reference at its current position (no lunge back to a stale
setpoint: tech report item 8, "reacquisition whiplash").

**Keep-out columns.** Every drone that is blind, link-lost, identity-suspect or descending in fallback, and every
drone disarmed in the air (for `fall_column_s`), gets a vertical keep-out cylinder (`decision.keepout`). A drone
that only holds in place in fallback while the camera still sees it gets no column: the separation monitor still
watches it, and a column would needlessly push its neighbours off their slots. For `NO_LINK` the column is centred on
where the drone will be when MagisV2 stops replaying its last sticks; for a blind drone it grows with time since its
last good fix. HOLD and LAND references of the `CLOSED_LOOP` drones are pushed **horizontally** out of these columns.
Nothing is ever separated by stacking (your comment on the downwash item: drones are never parked above one another):
landing columns are spread to `land_column_min_xy_m` before a drone starts descending, and separation is an
ellipsoid, so a drone directly above another is a breach even at 0.4 m.

## 3. Monitors

| Monitor | Condition (defaults) | Action | Audit item |
|---|---|---|---|
| Perception gap | gap > 0.70 s or `DEGRADED` / gap > 1.2 s or `LOST` | HOLD + that drone FALLBACK-HOLD / LAND in FALLBACK | existing, now isolated |
| Estimate unusable | status not TRACKING/PREDICTED or sigma > 0.30 m | that drone FALLBACK (the controller would refuse it and block all) | sim report D |
| Stale estimate (ROS) | estimate message older than 0.30 s | LOST | new |
| Frozen camera frame | 3 bit-identical consecutive fixes | treated as no detection (gap grows, then HOLD / LAND) | tech #2 (highlighted) |
| Estimate jump | > 0.30 m off its own prediction within 0.30 s | HOLD | sim report B |
| Identity swap | two labels exchanged places within 2 s | re-map (`decision.state_remap`), both land closed-loop with the corrected table, swarm LAND | sim report priority 2 |
| Identity suspect | a label jumped onto another drone while attitude says it stayed level (< 15 deg) | that drone FALLBACK + LAND | sim report priority 2 |
| Takeoff identity verdict | the executive's rise-timing check (`IdentityMonitor`) flags a drone; now kept alive after an early LAND | that drone FALLBACK, descends on its own baro | vision_identity_swap_at_takeoff |
| Touchdown cross-check | camera says "on the ground" but the drone's own baro says > 0.25 m | no disarm (estimate belongs to another body); disarm when its own baro reaches the floor, or after 2 s if the baro is static (baro fault) | found in the fault matrix (disarm in the air) |
| Baro vs camera | own baro differs from the camera height by > 0.25 m | WARN; the baro offset is not learned (never chases a divergence) | identity / baro jump |
| Geofence | outside by > 0.10 m / > 0.80 m for 0.30 s with a trustworthy estimate | LAND / DISARM that drone | existing; kill now needs persistence |
| Tilt | > 25 deg / > 40 deg / > 60 deg for 0.30 s | HOLD / LAND / DISARM that drone | sim report C (mid-tier) |
| Crashed on ground | tilt > 45 deg while below 0.25 m for 0.30 s | DISARM | new (armed crashed drone) |
| RC link | `link_ok` false (already ~0.25 s without ack) for 0.30 s / 1.0 s / 20 s; shorter = WARN only | NO_LINK + HOLD / that drone LAND when it returns / presumed landed | sim report A, priority 6 |
| Link RTT | > 0.15 s for 1 s / > 0.35 s | HOLD / LAND that drone | sim report A (latency) |
| Controller blocked | leaky accumulator >= 0.5 s / 2.0 s (drains at half rate) | HOLD / LAND | sim report D (exact 25/100 counter) |
| Open-loop time limit | blocked continuously 1.5 s | every drone FALLBACK_CTRL (supervisor RC, then descent) | sim report D |
| Tracking divergence | > 0.40 m from its HOLD/LAND reference and growing | that drone FALLBACK + LAND | tech #7 (asymmetric link), swap |
| Thrust margin | commanded vertical trim > baseline + 0.30 m/s^2 for 1 s | LAND that drone | tech #5 (battery sag, your comment) |
| Altitude deficit | > 0.15 m below its reference for 1.5 s | LAND that drone | tech #5 |
| Battery | < 3.45 V/cell warn, < 3.30 V/cell for 2 s | WARN / LAND that drone | sim report C |
| Clock sync | offset step > 20 ms or drift > 30 ms / > 80 ms since take-off | HOLD / LAND | tech #3 (highlighted), sim report B |
| Camera moved | reference-tag error > 0.05 m / > 0.15 m | HOLD / LAND | sim report B |
| No progress | 45 s cumulative ACQUIRE/RECOVERY without reaching WAVE | LAND | sim report priority 5 (livelock) |
| Airborne time | > 420 s | LAND | battery endurance |
| External disarm | drone reports disarmed (MagisV2 crash detection, pilot) | DISARMED + fall column | new |
| Internal error | any exception inside `update()` | swarm LAND (closed loop where possible); never raises | sim report D (supervisor dies) |
| Supervisor silent (ROS) | no `/swarm/formation_status` for 0.5 s in flight | controller node sends level + descent RC to every drone (dead-man) | sim report D |

All thresholds live in `SupervisorConfig`; the important ones can be set from `config/mission.yaml`, section
`failsafe:`.

Which inputs exist where:

| Input | Offline mission (`mission/executive.py`) | ROS (`v4_supervisor_node`) | Real Pluto |
|---|---|---|---|
| estimates, detections, attitude, armed | yes | yes | yes (camera + MSP_ATTITUDE) |
| own baro | yes | yes (`/swarm/<id>/baro_sample`) | MSP_ALTITUDE |
| link_ok | yes | yes (telemetry) | **hardware bridge must provide** |
| controller status / commands | yes | yes | yes |
| takeoff identity verdict | yes | not wired (v4_executive_node) | yes |
| battery, link RTT | no (no model) | read from telemetry if present | **hardware bridge must provide** (MSP_ANALOG, ping) |
| clock offset, camera reference tag | no | not wired | wire when available |

## 4. Fault matrix

`python3 tools/failsafe_matrix.py run all` (pure-Python mission simulator, 4 drones, seed 3, no ROS). These are
**single-seed simulator observations**, not hardware evidence. "Before" is the unmodified v4.1 code run through the
same harness.

| Scenario | Before (v4.1) | After (v5) | min sep [m] | First supervisor actions |
|---|---|---|---|---|
| 00_nominal | not run in this harness | completed, 57 s, worst touchdown 0.08 m/s | 0.71 | - |
| battery_sag_one_mild | fault landing, 53 s, worst touchdown 0.46 m/s | fault landing, 46 s, worst touchdown 0.10 m/s | 0.70 | THRUST_MARGIN_LOW, SWARM_LAND |
| battery_sag_one_severe | fault landing, 36 s, worst touchdown 0.62 m/s | fault landing, 34 s, worst touchdown 0.48 m/s | 0.69 | THRUST_MARGIN_LOW, SWARM_LAND |
| combo_cascade | not run in this harness | fault landing, 38 s, worst touchdown 0.08 m/s | 0.65 | EXTERNAL_HOLD, SIGMA_HIGH, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, ESTIMATE_JUMP |
| combo_vision_then_link | not run in this harness | fault landing, 37 s, worst touchdown 0.09 m/s | 0.67 | EXTERNAL_HOLD, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, PERCEPTION_LOST, SWARM_LAND, RC_LINK_GLITCH |
| combo_wind_and_motor | NOT ALL LANDED, 149 s, worst touchdown 6.16 m/s (hard: D1,D2) **survivors airborne/armed** | fault landing, 49 s, worst touchdown 0.49 m/s | 0.09 | ESTIMATE_JUMP, CONTROLLER_EMERGENCY, SEPARATION_BREACH, IDENTITY_SUSPECT, SWARM_LAND, FALLBACK_IDENTITY_SUSPECT |
| link_high_latency | completed, 58 s, worst touchdown 0.11 m/s | completed, 58 s, worst touchdown 0.11 m/s | 0.71 | - |
| link_lossy_10pct | not run in this harness | completed, 57 s, worst touchdown 0.08 m/s | 0.72 | - |
| link_rc_blackout_all | fault landing, 35 s, worst touchdown 1.14 m/s (hard: D2,D4) | fault landing, 35 s, worst touchdown 1.12 m/s (hard: D2,D4) | 0.71 | RC_LINK_GLITCH, RC_LINK_LOSS, RC_LINK_LOSS_PERSISTS, SWARM_LAND, ESTIMATE_JUMP, SIGMA_HIGH |
| link_rc_blackout_long_one | fault landing, 37 s, worst touchdown 1.24 m/s (hard: D2) | fault landing, 36 s, worst touchdown 1.24 m/s (hard: D2) | 0.65 | RC_LINK_GLITCH, RC_LINK_LOSS, RC_LINK_LOSS_PERSISTS, SWARM_LAND, ESTIMATE_JUMP, SIGMA_HIGH |
| link_rc_blackout_short_one | completed, 57 s, worst touchdown 0.08 m/s | completed, 57 s, worst touchdown 0.09 m/s | 0.72 | RC_LINK_GLITCH |
| phase_lag_command_dropout | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.72 | RC_LINK_GLITCH |
| phase_lag_motor_mild | NOT ALL LANDED, 149 s, worst touchdown 3.03 m/s (hard: D3) **survivors airborne/armed** | fault landing, 40 s, worst touchdown 2.69 m/s (hard: D3) | 0.29 | EXTERNAL_HOLD, CONTROLLER_EMERGENCY, SEPARATION_BREACH, GEOFENCE, SWARM_LAND, CONTROLLER_BLOCKED |
| phase_lag_motor_severe | NOT ALL LANDED, 149 s, worst touchdown 2.30 m/s (hard: D3) **survivors airborne/armed** | fault landing, 40 s, worst touchdown 2.32 m/s (hard: D3) | 0.37 | TILT_WARNING, ESTIMATE_JUMP, CONTROLLER_EMERGENCY, SEPARATION_BREACH, SIGMA_HIGH, PERCEPTION_GAP |
| phase_lag_tilt_kick_extreme | fault landing, 35 s, worst touchdown 4.21 m/s (hard: D3) | fault landing, 38 s, worst touchdown 0.11 m/s | 0.70 | SWARM_LAND, TILT_WARNING, ESTIMATE_JUMP |
| phase_lag_tilt_kick_large | not run in this harness | completed, 111 s, worst touchdown 0.09 m/s | 0.55 | TILT_WARNING, ESTIMATE_JUMP |
| phase_lag_tilt_kick_small | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.68 | - |
| plant_hover_rc_bias | not run in this harness | completed, 59 s, worst touchdown 0.08 m/s | 0.70 | - |
| plant_mass_heavier | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.72 | - |
| plant_slow_motors | not run in this harness | completed, 57 s, worst touchdown 0.08 m/s | 0.71 | - |
| preflight_hide_camera | not run in this harness | rejected at preflight (3 s), never armed | - | - |
| sensor_baro_jump_one | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.72 | - |
| six_drones_line_rc_blackout | not run in this harness | fault landing, 74 s, worst touchdown 1.00 m/s | 0.38 | RC_LINK_GLITCH, RC_LINK_LOSS, RC_LINK_LOSS_PERSISTS, ESTIMATE_JUMP |
| vision_camera_blackout_long | fault landing, 41 s, worst touchdown 0.15 m/s | fault landing, 35 s, worst touchdown 0.26 m/s | 0.47 | EXTERNAL_HOLD, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, PERCEPTION_LOST, SWARM_LAND |
| vision_camera_blackout_short | not run in this harness | fault landing, 36 s, worst touchdown 0.09 m/s | 0.63 | EXTERNAL_HOLD, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, PERCEPTION_LOST, SWARM_LAND |
| vision_depth_bias_step | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.70 | - |
| vision_identity_swap_at_takeoff | fault landing, 19 s, worst touchdown 0.37 m/s | fault landing, 14 s, worst touchdown 0.19 m/s | 0.84 | CONTROLLER_BLOCKED, OPEN_LOOP_TIME_LIMIT, FALLBACK_CONTROLLER_UNAVAILABLE, SWARM_LAND, CONTROLLER_RECOVERED, IDENTITY_CHECK_FAILED |
| vision_identity_swap_midflight | NOT ALL LANDED, 149 s, worst touchdown 10.22 m/s (hard: D1) **survivors airborne/armed** | fault landing, 36 s, worst touchdown 0.09 m/s | 0.68 | EXTERNAL_HOLD, SIGMA_HIGH, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, ESTIMATE_JUMP, IDENTITY_SWAP_REMAPPED |
| vision_occlusion_long_one | not run in this harness | fault landing, 39 s, worst touchdown 0.10 m/s | 0.70 | EXTERNAL_HOLD, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, PERCEPTION_LOST, SWARM_LAND |
| vision_occlusion_short_one | fault landing, 36 s, worst touchdown 0.09 m/s | fault landing, 36 s, worst touchdown 0.08 m/s | 0.66 | EXTERNAL_HOLD, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE |
| vision_outlier_packet_one | completed, 107 s, worst touchdown 0.09 m/s | fault landing, 38 s, worst touchdown 0.10 m/s | 0.62 | EXTERNAL_HOLD, SIGMA_HIGH, PERCEPTION_GAP, FALLBACK_ESTIMATE_UNUSABLE, ESTIMATE_JUMP |
| wind_from_start | not run in this harness | completed, 57 s, worst touchdown 0.08 m/s | 0.69 | - |
| wind_gusty | not run in this harness | completed, 57 s, worst touchdown 0.11 m/s | 0.64 | - |
| wind_steady | not run in this harness | completed, 57 s, worst touchdown 0.09 m/s | 0.71 | - |

How to read it:

* **Every drone ends landed and disarmed in all 34 runs.** Before v5, four runs ended with drones still in the air
  or armed after 149 s (severe and mild motor loss, wind + motor, mid-flight identity swap), and in two of them drones
  were killed in the air at 6 and 10 m/s.
* The remaining hard touchdowns are drones the ground station **cannot** fly: a drone whose motor failed (D3 in
  `phase_lag_motor_*`), and drones with **no RC link** (`link_rc_blackout_*`), which the airframe's own RC-loss
  failsafe flies. The simulator models that failsafe as "level, hover - 60" (UNVERIFIED). Section 7 shows the real
  MagisV2 is likely to come down harder.
* "fault landing" is the n = 4 policy at work (fewer than 4 flying, so the whole swarm lands softly). Section 9
  explains how to change it.
* Fault landings that used to complete: `vision_outlier_packet_one`. The planner's re-plan after the HOLD fails
  from a safe configuration (section 8, item 3); the supervisor's part (brake in place, never steer on a biased
  estimate) works.
* `link_high_latency` (120 +/- 40 ms): the audit's 150 s ACQUIRE/RECOVERY livelock is **not** reproduced by this
  harness, so before and after both complete. The no-progress watchdog that would end such a livelock is
  unit-tested (`test_no_progress_watchdog_ends_an_acquire_recovery_livelock`).
* `combo_wind_and_motor` min separation 0.09 m: D4's motor fails and it physically swerves into D1 within ~0.3 s,
  faster than any ground-side monitor can act. Everyone then lands (before v5: three drones killed in the air).
* `vision_camera_blackout_long` touches down slightly faster than before (0.26 vs 0.15 m/s). Blind drones now descend
  on their own baro in fallback instead of on a coasting estimate. Tune `fb_touchdown_sink_mps` if needed.
* "not run in this harness" = no before-run here; the audit report has single-seed observations for most of them.

## 5. Your comments on the audit, answered

**Yaw / magnetometer offset ("we read the data from the camera, low probability").** Agreed it is unlikely, with one
correction: the code does not use camera yaw today. `mission/executive.py` feeds every drone a constant heading of 0
(listed as a documented gap), and the controller rotates its commands by that heading. If a real Pluto's gyro yaw
drifts away from 0, roll and pitch cross-couple. No dedicated yaw monitor was added. The tracking-divergence monitor
catches the symptom (a drone drifting away from its HOLD/LAND point while being commanded back).

**Downwash ("drones are never over one another, refine another way").** Done as above: no vertical stacking
anywhere in the supervisor. Separation is an ellipsoid (0.36 m horizontal, 0.50 m vertical), evasive references move
horizontally only, and landing columns are spread horizontally before descent. The Z-layer evasion the report
attributes to the supervisor is actually in the planner (`planner/acquisition_safety.py`); it was not changed (out of
scope, see section 8).

**Battery sag ("try if PID is able to handle this").** Tested with a harness-only fault
(`battery_sag_one_mild/severe`: one drone's thrust falls linearly). **The PID does not absorb it.** The vertical
integrator may add only `int_accel_limit_z` = 0.30 m/s^2, about 3 % thrust. Before v5, about 5 % thrust loss ended
in a controller emergency and a fault landing (that drone touched down at 0.46 m/s), and about 10-14 % tripped the
planner's 0.52 m tracking abort (0.62 m/s touchdown). v5 adds the thrust-margin and altitude-deficit monitors, which
land the sagging drone in a controlled way before it sags into a neighbour (results in section 4). Raising
`int_accel_limit_z` would let the PID carry more sag; that is a controller tuning decision, not changed here.

**Partial marker jitter ("control heavy; would it not increase the number of ROS nodes?").** No new node would be
needed: an innovation-chatter monitor belongs inside the estimator's filter (`state_layer/filter_core.py`, already
inside `estimator_node`). It is an estimator change, so it was not done in this failsafe pass.

**Frozen camera frame (highlighted).** Implemented in the supervisor (monitor table). It needs no estimator change:
the supervisor compares raw fixes and treats a frozen label as "no detection".

**Clock skew (highlighted).** The supervisor now *detects* an in-flight step or drift of the clock-sync offset and
holds / lands. The report's slew-rate-limited clock *filter* belongs in `state_layer/clock_sync.py` (not changed). The
ROS supervisor node is not yet subscribed to the clock-sync offset: wire `SupervisorInput.clock_offset_s` when
it is.

## 6. What the hardware bridge (not yet written) must do for these failsafes to work on a real Pluto

There is no Pluto bridge in the repository yet: controller output is preview-only and nothing uses `plutocontrol`.
For the supervisor's decisions to reach real drones, the bridge must:

1. merge `/swarm/rc_candidates` from **both** the controller and the supervisor per drone (each message names only
   the drones it owns; `formation_status.rc_owner` says who owns which);
2. report `link_ok` per drone (ack / telemetry received within ~0.25 s) and, ideally, `link_rtt_s` and
   `battery_v_per_cell` in `/swarm/<id>/telemetry`;
3. keep streaming to a drone the supervisor marks `NO_LINK` (its packet is the safe probe);
4. for `actions[id] == FALLBACK_DESCEND` it may send MagisV2's own LAND command (`MSP_SET_COMMAND`, baro-based)
   instead of the supervisor's RC;
5. implement its own dead-man: no RC candidate for a drone for > 0.3 s -> onboard LAND.

## 7. MagisV2 RC-loss behaviour (checked in the firmware source)

The simulator assumes the airframe levels and descends gently (hover - 60) 0.6 s after RC loss, marked UNVERIFIED.
Reading MagisV2 (`rx/rx.cpp`, `flight/failsafe.cpp`, `config/config.cpp`, target PRIMUS_V5), losing the MSP stream
does this:

* about 0.5 s (MSP signal timeout, `DELAY_5_HZ + 300 ms`) plus 0.3 s (`MAX_INVALID_PULS_TIME`): **the last stick
  values are replayed**, so a drone in mid-wave keeps its last tilt for roughly 0.8 s;
* then roll/pitch/yaw = 1500 and **throttle = 1200** (`getRxfailValue`, "drona_failsafe"), far below hover: a fast
  descent;
* about 1.7 s after loss (`failsafe_delay` = 1 s + 200 ms on top of the 0.5 s signal timeout) the onboard `LAND`
  command starts.

So the real airframe is likely to come down **harder** than the simulator's 1.2 m/s, and it first coasts on its
last command. The supervisor's keep-out column for `NO_LINK` drones uses this 0.8 s replay window. Recommended
(firmware / config, not changed): raise the RX-fail throttle towards hover - 50 (or shorten `failsafe_delay`), and
re-check the simulator's `firmware_failsafe_s` assumption against a bench test.

## 8. Issues found outside the supervisor (reported, not changed)

1. **Shell scripts break in a Linux container built from this checkout.** Your Windows checkout converts every file
   to CRLF (`core.autocrlf`); git itself stores LF. `run_scenario.sh` / `run_v4_mission.sh` fail under bash with CRLF,
   which is the only failing test (`tests/test_cli.py`). A Docker image built with `COPY . .` from this working tree
   would have broken scripts. Fix: add `.gitattributes` with `*.sh text eol=lf`.
2. **Planner Z-layer evasion** (`planner/acquisition_safety.py`, +-0.18 m layers) stacks drones vertically, which is
   exactly the downwash situation you want to avoid. Refine it the same way as the supervisor (horizontal only).
3. **Hold and resume is expensive and fragile.** `planner.resume_after_hold` re-plans and re-acquires (about 65 s
   after a 0.5 s occlusion in the audit), and the wave phase is not kept. It also fails from perfectly safe
   configurations. In `vision_outlier_packet_one` it returns `REPLAN_REQUIRED: No reachable goal or temporary staging
   site` with every pair of drones at least 0.62 m apart. The original code only completed that run because the
   biased drone happened to coast 0.4 m further away while the controller was blocked; with v5 it brakes in place,
   the resume fails and the executive lands the swarm (softly). The same failure makes the 0.5 s occlusion and the
   short camera blackout end in a landing, in the original code as well.
4. **Six drones: executive crash (fixed, one line).** In `six_drones_line_rc_blackout` the original v4.1 crashes
   with `KeyError: 'D5'` as soon as the swarm resumes with survivors (n > 4): the evaluation-only wave logging
   in `mission/executive.py` looped over all ids instead of the planner's survivors. This is the only non-failsafe
   line changed, because the failsafe path (continue with survivors) depends on it.
5. **Wave does not slow down when tracking degrades** (slow / pause thresholds act only in ACQUIRE).
6. **Vertical integrator authority** (`int_accel_limit_z` = 0.30 m/s^2) is about 3 % thrust: battery sag beyond that
   cannot be trimmed out (section 5).
7. **Headings are a constant 0** (`mission/executive.py`): real yaw must come from the drone (MSP_ATTITUDE) or the
   marker.
8. **Clock-sync filter** has no slew-rate limit or RTT outlier rejection (tech report #3).
9. **Estimator**: no innovation-chatter monitor (tech #6).
10. **`EstimateCache.all()`** (ROS) returns `None` while any one drone has never published: the supervisor then
   waits for the whole swarm. That is fine pre-flight, but a drone whose estimator never starts blocks the mission
   start.

## 9. Decisions left to the team

* **n = 4 policy.** "Fewer than `min(4, n)` drones flying, so the whole swarm lands" is kept (`failsafe.min_flying`).
  With 4 drones any single-drone fault ends the mission. For 5 to 10 drones the executive already resumes with
  survivors. Parking a faulty drone "as if part of the plan" needs the horizontal keep-out above, not a Z-shelf.
* **Fallback landing vs firmware LAND.** In simulation, `FALLBACK_DESCEND` is the supervisor's own baro-based RC.
  On hardware the MagisV2 LAND command is the natural alternative; decide after a bench test.

## 10. Tests

* `tests/supervisor/test_failsafe_v5.py`: one test per scenario above, including a closed-loop 1-D vertical plant
  that checks a blind drone's fallback descent lands softly and disarms with a hover-throttle error of -30 / 0 / +35
  RC counts, and the open-loop (no height source) time cap.
* `tests/supervisor/test_supervisor.py`, `test_smooth_landing.py`: the original contract, unchanged and passing.
* `tools/failsafe_matrix.py`: the fault matrix of section 4.
