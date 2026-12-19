# Drona Pluto swarm — standalone Python system (v4)

One executable pure-Python package: simulated RGB-D camera → marker detection and depth reconstruction → GCS state
estimation → swarm planner → cascaded PID with safety gate → delayed RC link → 6-DoF plant, supervised by an independent
fault supervisor. **No ROS, Gazebo, nodes, launch files or DDS anywhere.** Another teammate owns ROS integration; the
Python API in `docs/API_REFERENCE.md` documents units, frames, timestamps and I/O contracts.

**This is simulation evidence only.** Pluto mass/inertia/thrust, the RC mapping, the camera and depth sensor and the
firmware failsafe are provisional or assumed (see `docs/STATUS_AND_LIMITATIONS.md`). Nothing here is flight qualified.

## Install and run

Python 3.11+ (developed and run on 3.13, NumPy 2.5, SciPy 1.18, OpenCV 5.0 with `aruco`).

```bash
python3 -m pip install -r requirements-dev.txt        # numpy scipy opencv-contrib-python pytest matplotlib

# one full mission (random ground layout → … → landing); ~1–5 min of wall time depending on n
python3 run.py --mode mission --drones 6 --task both --wave-seconds 10 --seed 1 --seconds 150 --mission-out out/mission_n6
python3 run.py --mode mission --drones 4 --task circle --wave-seconds 6 --seed 3 --seconds 60

# tests
python3 -m pytest -q -m "not slow"        # fast unit/integration tests (under 1 min)
python3 -m pytest -q                      # everything including the two full-mission tests

# diagnostics / validation (results go to validation/v4_results/)
python3 diagnostics/qp_fuzz_v4.py 300 0.50                 # controller gate fuzz
python3 diagnostics/headon_6dof_v4.py                      # head-on 6-DoF grid, supervisor on/off
python3 tools/run_validation.py list
python3 tools/run_validation.py run all --jobs 2           # whole campaign, about 1 hour on 2 vCPU
python3 tools/run_validation.py run faults --only occ_long
python3 tools/run_validation.py report                     # writes validation/v4_results/SUMMARY.md
```

`run.py --mission-out DIR` writes `mission_*.json`, `telemetry_*.csv` and the rendered RGB, depth and detection-overlay
images (preflight, first airborne frame, mid-wave).

## Mission flow (`swarm_mission/executive.py`)

random ground positions → RGB-D render → ArUco detection + depth back-projection (**estimated** camera model) →
intrinsic/extrinsic/depth-bias calibration → preflight (spacing, geofence, all markers acquired, formation in FOV) →
staggered takeoff with marker-identity check → settle → Hungarian assignment → safe acquisition (A*, quintic paths, time
reservations, local recovery) → synchronised travelling wave (circle, then line) → transition → landing. The truth
boundary is enforced structurally and tested: with the camera blacked out the mission must refuse to arm.

## Layout

| Path | Contents |
|---|---|
| `swarm_mission/` | end-to-end executive |
| `swarm_simulation/` | `rgbd_camera.py` renderer, `rigid_body.py` 6-DoF plant with link and mismatch; legacy v3 files |
| `swarm_state_layer/` | `rgbd_perception.py` (calibration + detection), Kalman fusion with latency compensation |
| `swarm_planner/` | Hungarian assignment, paths, phase coordinator, acquisition safety tier ladder |
| `swarm_cascaded_controller/` | cascaded PID, tiered safety gate (`core.py`), `supervisor.py` |
| `tests/` | original suites plus new perception, supervisor, plant, planner-ladder and mission tests (196 total) |
| `diagnostics/` | v4 fuzz and head-on grid; `audit_original/` = the auditor's unmodified scripts |
| `validation/` | `baseline_audit_original/` (pre-fix, preserved), `v4_results/` (campaign, SUMMARY.md, superseded and pre-fix runs) |
| `docs/` | API reference, status/limitations, audit-repair changelog, measurement requirements |
| `legacy/` | v3 documents and outputs as received; not maintained |

## Results (all numbers executed in this session; see `validation/v4_results/`)

See `docs/STATUS_AND_LIMITATIONS.md` for what is **not** verified and `docs/CHANGELOG_AUDIT_REPAIRS.md` for each repair.

**Tests (executed):** `pytest -m "not slow"` → 194 passed; `pytest -m slow tests/mission` → 2 passed (full 4-drone mission, long camera blackout).
Controller gate fuzz (300 random close encounters): 0 exceptions, 0 verification failures, solve time p95 15.6 ms, max 21.5 ms.
Head-on 6-DoF grid (40 cases, supervisor on/off): worst minimum separation **0.471 m**, no contact, none below 0.36 m
(the audited v3 value was 0.149 m).

**Validation campaign: 110 missions, 105 PASS, 5 FAIL, 0 body-contact ticks in any of them (lowest separation 0.356 m, in a degraded-motor fault case).**
Full table: `validation/v4_results/SUMMARY.md`; raw JSON lines per suite beside it. All of it was re-run on the final code (after the `slot_margin_m` repair); earlier results are kept in `validation/v4_results/pre_slot_margin_fix/`.

**The two assignments (`assign1.jsonl`, `assign2.jsonl`), each: random ground start → single formation → landing.**

| | Assignment 1: line + wave | Assignment 2: circle + oscillate |
|---|---|---|
| 4 drones, 20 different random layouts | **20/20 COMPLETED**, min separation 0.520 m, 0 emergency ticks | **20/20 COMPLETED**, min separation 0.631 m, 0 emergency ticks |
| 5, 6, 7, 8, 9, 10 drones (1 seed each) | 6/6 COMPLETED, min separation 0.513 m | 6/6 COMPLETED, min separation 0.586 m |

Run command: `python3 tools/run_validation.py run assign1 --jobs 2` (and `assign2`). One seed per n = 5…10 is a smoke-level result, not a reliability estimate for those sizes.

| Suite | Result |
|---|---|
| Assignment 1, line + wave (26 runs) | 26 pass |
| Assignment 2, circle + oscillate (26 runs) | 26 pass |
| Nominal circle→line, n = 4…10, random layouts (13 runs) | 13 pass (incl. n = 10 seeds 1 and 2) |
| LINE-only (6 runs, n = 4/6/8/10) | 6 pass |
| Audit replays: configurations taken from the audit, several of which aborted in v3 (8 runs, incl. n = 10 seeds 2, 3, 22, 42) | 8 pass |
| Adversarial layouts: collinear, tight grid 0.81 m, corner cluster, outer ring, two facing rows, one at the geofence edge (8 runs) | 8 pass |
| Fault battery incl. anti-leak (18 runs) | 15 pass; 3 FAIL: `identity_swap`, `motor_degrade_0p7`, `motor_degrade_0p4` |
| RC link and plant mismatch (5 runs) | 3 pass; **2 mismatch cases FAIL** |

Typical nominal run: estimation error about 10 mm mean (median across runs), minimum true separation 0.52–0.69 m, 0 emergency ticks.
The anti-leak test (camera dark from t = 0) is rejected at preflight as required.

### Failures, kept as they are (no assertion or threshold was relaxed)

None of the 5 remaining failures is in the two assignment scenarios. They are fault and model-mismatch cases.

1. **Repaired during this work (not a remaining failure): 9- and 10-drone line.** The formation end slots sat on the controller geofence
   (±2.78 m), so the tier-1 clearance rows were infeasible and the controller hit tier 2 (swarm HOLD → LAND). Fixed with `slot_margin_m`
   (slots inset 0.25 m); `nom_n10_s1`, which failed before, now completes. The horizon change was tested as the cause and ruled out
   (`validation/v4_results/n10_horizon_experiment.json`). Pre-fix results: `validation/v4_results/pre_slot_margin_fix/`.
2. **`identity_swap`** (two markers swapped in flight): estimates jump, D1 flies away to about 2.7 m and is disarmed by the flyaway rule,
   hard landings of D1 and D2. In-flight identity swaps are not detected before the drones react to the wrong position.
3. **`motor_degrade_0p7` / `_0p4`** (one motor at 70 % / 40 % thrust): the airframe cannot hold altitude; D3 lands hard
   (1.27 m/s impact for 0.7), the 0.7 case also dips to 0.356 m separation (56 ticks under 0.36 m). Physically limited, but the response is not graceful.
4. **`mismatch_tau1p3_thrust0p92`, `mismatch_hover_bias40_inertia1p3`**: the drones never lift off. The velocity-loop integrator
   has only 0.30 m/s² (about 22 RC counts) of vertical trim authority; an 8 % thrust loss or a 40-count hover offset exceeds it and
   the identity monitor aborts the takeoff after 3 s (controlled landing on the ground, no contact). Raising the integrator
   limit alone did not fix it (tested, not adopted). Hover trim needs to be learned on the ground or calibrated.

### Harness bug found and fixed during validation
The first RC-blackout runs never injected the blackout (clock-domain mismatch). They were identical to the unfaulted run, which is how
the bug was noticed; the invalid results are kept in `validation/v4_results/superseded/` and the scenarios were rerun.
The first campaign also exposed a real planner livelock (n = 5/6 circle→line stuck in RECOVERY); fixed, pre-fix results in
`validation/v4_results/pre_fix_transition_stall/`.

### Timing (2-vCPU container, wall clock)
Control tick mean about 3–5 ms, p99 below 30 ms in every run. **A blocking planner call stalled a single tick for up to 6.5 s**
(replans at transitions/hold-resume; the simulator clock pauses during it and the executive holds the last command). On hardware that
would have to run off the control thread. Perception about 20 Hz in simulation; whole-mission wall time 1–5 min.

