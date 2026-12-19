# v5 changes: optimized acquisition planner, clock sync, code clean-up

Branch `v5-optimized-planner`. Everything here is SIMULATION / offline validated only, like the rest of v4.

## 1. Optimized acquisition planner

### What changed

| File | Change |
|---|---|
| `planner/acquisition_planner.py` | NEW. The planning ladder and `plan_acquisition()`. |
| `planner/conflict_based_search.py` | NEW. CBS+ grid search (discrete solution only). |
| `planner/mission.py` | Initial acquisition (`_plan`) calls the ladder. Reports `planner_tier`. |
| `planner/geometry.py` | Formation is centred on the arena first; centroid only as a fallback. |
| `tools/planner_benchmark.py` | NEW. Offline comparison against the v4 planners. |

`paths.py`, `acquisition_safety.py`, `phase_sync.py`, `models.py`, the controller and the supervisor are
functionally untouched. The two mid-mission replans (`replan_after_recovery`, `resume_after_hold`) still use the
v4 planners on purpose: the new tiers move every drone at once, which is what `AcquisitionSafety` reacts to right
after a RECOVERY.

### The ladder

Cheapest and lowest-delay first. Nothing is returned unless every pair of routes passes
`paths.paths_clear_over_time`.

1. degraded input (drones already too close / outside the arena) -> v4 planners
2. `direct` - everyone flies straight at once
3. `cbs` - CBS+ at nine grid resolutions, 0.35 s each; first with extra clearance, then plain clearance
4. `cbs_deep` - two resolutions, 1 s each
5. `prioritized` - one drone at a time, 86 priority orders, lowest start delay wins
6. v4 `plan_transition`, then v4 `plan_transition_adaptive`

"Extra clearance" is `planning_clearance_m + safety_early_margin_m` (capped below `nominal_spacing`), which keeps
a plan outside the band in which the runtime safety layer starts intervening.

### Differences from the planner as originally delivered (optimized planner package)

- **Direct tier added.** Most layouts in the mission arena need no search at all.
- **Speed model.** The delivered code timed everything with `velocity_max`; missions fly with
  `acquisition_velocity_max = 0.22`. Reference timing and the grid search now use the acquisition envelope, and
  the 0.8 speed cap never slows a mission that already asked for a slower acquisition.
- **Leading waits kept.** A drone waiting in its start cell stays at its true start (it used to hop to the cell
  centre, which silently discarded the wait the search had chosen).
- **Goal reached when start and goal share a grid cell** (the route used to collapse to `[start, start]`).
- Only the code on the delivered planner's active path was integrated. The APF variants, the older `cbs_plan`
  and the retired `_compress` function were left out.
- The delivered `mission.py` / `geometry_FIXED.py` were NOT copied: they were based on an older snapshot and would
  have removed 1..10 drone support and the phase-fault hook.

### Measured (offline plans, `tools/planner_benchmark.py`, every plan re-verified outside the planner)

Zero unsafe plans from any planner in any suite.

| Suite | Layouts | Solved v4 / zip / integrated | Mean makespan v4 / zip / integrated | Median planning time v4 / zip / integrated |
|---|---|---|---|---|
| Mission config, random start, n=4..10 | 140 | 140 / 140 / 140 | 20.35 / 19.99 / **19.18** s | 3.50 / 7.53 / **0.87** s |
| Mission config, line<->circle, n=4..10 | 112 | 112 / 112 / 112 | 14.03 / 14.25 / **13.93** s | 4.65 / 11.20 / **2.20** s |
| Mission config, n=1..3 | 60 | 60 / 60 / 60 | 19.35 / 19.33 / **19.27** s | 0.10 / 0.66 / **0.06** s |
| Compact 3x3 m, random start, n=4..10 | 165 | 159 / 160 / 160 | 5.84 / 6.09 / **5.64** s | 3.02 / 4.33 / **2.94** s |
| Compact 3x3 m, line<->circle, n=4..10 | 64 | 61 / 61 / 61 | **4.39** / 5.37 / 4.64 s | **0.60** / 7.42 / 4.06 s |

Start delay p95 in the first suite: 16.43 s (v4), 5.38 s (zip), 2.85 s (integrated).
Planning times were measured with 12-14 planners running in parallel, so they are pessimistic in absolute terms
and only comparable to each other. Mean makespan is over the layouts all three planners solved.

Known weak spot: in the compact arena with chained formations v4 produces slightly shorter plans and plans
faster. The ladder spends its CBS budget before reaching the tier that solves those layouts.

Not measured here: closed-loop behaviour. The delivered planner's own report recorded 17/20 against v4's 18/20 on
a chained closed-loop stress test. Use the simulation tests and scenarios, and treat repeated line<->circle
switching as the case to watch.

Reproduce: `python3 tools/planner_benchmark.py --config mission` (see `--help`).

## 2. GCS <-> drone clock synchronisation

Before the mission starts, and again before arming, the GCS must be synchronised with every drone.

| File | Role |
|---|---|
| `state_layer/clock_sync.py` | NTP-style offset / link-delay estimate per drone; no ROS dependency. |
| `nodes/clock_sync_node.py` | Sends probes, collects replies, publishes `/swarm/time_sync/status`. |
| `nodes/v4_plant_node.py` | Plays the drones: answers probes; `drone_clock_offset_s` skews a drone's clock. |
| `nodes/estimator_node.py` | Converts barometer / IMU-heading stamps from drone time to GCS time. |
| `nodes/v4_executive_node.py` | `clock_sync` is a start condition; `PREFLIGHT_CLOCK_SYNC` rejects arming. |

Topics: `/swarm/time_sync/probe`, `/swarm/<id>/time_sync/reply`, `/swarm/time_sync/status`.
Offset = drone clock - GCS clock = `t_drone - (t_send + t_receive) / 2`; uncertainty = half the round trip plus one
clock tick. An offset smaller than its own uncertainty is not applied, so identical clocks are left alone.

Try it: `./run_v4_mission.sh --no-gui drone_clock_offset_s:=0.5,-0.3,1.0,0.0`

Limits: the offline executive (`mission/executive.py`) has no separate drone clocks and is unchanged. On real
Pluto hardware the reply must come from the drone link; a drone that cannot report its clock still yields the link
delay (reply without `drone_time_s`), which is what arrival-time stamping needs.

## 3. Orientation (nose not pointing at the destination)

Already handled, unchanged. The planner works in the world frame (origin on the ground under the camera centre,
z = 0 at the ground). `SwarmController._command` rotates the wanted world acceleration by the measured yaw into
the body frame before producing roll / pitch / throttle, and holds the yaw the drone had; it flies sideways or
backwards rather than turning first. `tests/controller/test_heading_alignment.py` checks this for 8 nose
directions x 6 destination directions against the plant's independent RC mapping.

## 4. Gazebo window

Any mission or scenario can be watched in Gazebo Harmonic: `./run_v4_mission.sh --gazebo` or
`VIEWER=gazebo ./run_scenario.sh <name>`. How to run it and what the window shows: README, "Watching in Gazebo".

Gazebo is render-only, like PyBullet; the physics stays in `v4_plant_node`. Replacing the plant with Gazebo physics
would drop the link model, the fault injection and the controller tuning that every result here depends on.

| File | Change |
|---|---|
| `nodes/gazebo_viewer.py` | NEW. World file (arena, flight limit, origin axes, overhead camera, drones), pose updates, trails / target balls as GUI markers, initial view. |
| `nodes/pluto_viewer.py` | Gazebo class moved out; factory passes `show_paths`, `trail_len` and the scene to both viewers. |
| `nodes/v4_plant_node.py` | `camera_height_m` parameter (drawn by Gazebo). |
| `launch/v4_mission.launch.py` | passes `camera_height_m`; documents `viewer`. |
| `run_v4_mission.sh` | `--viewer` was documented but never parsed: now parsed, plus `--gazebo`; stale Gazebo is cleaned up. |
| `run_scenario.sh` | `VIEWER=gazebo`. |
| `tests/viz/test_gazebo_viewer.py` | NEW. World file and camera maths everywhere; live round trip when Gazebo is installed. |

Things found and fixed on the way (all measured, not guessed): Gazebo applies a marker's scale to the whole line
strip, so trails need scale 1; the sun's light gizmo drew a square at the origin; the camera-move service only
answers after its ~3 s animation, so the move is confirmed from `/gui/camera/pose` instead of the reply; ~5% of
marker requests wait one render frame (p50 1.3 ms, max ~100 ms) and are not treated as a lost window; and the old
viewer started `gz sim` without its own process group, so it could survive a killed run.

## 5. Code clean-up

54 files had statements clumped with semicolons or on one line (1618 occurrences). They were reformatted with
`black --line-length 120 --skip-string-normalization`; the abstract syntax tree of every file was compared before
and after and is identical, so behaviour is unchanged. Files that were already clean were not touched.

New code uses descriptive names. Existing modules keep their file names and internal variable names: renaming
them touches every import, test, entry point and document, and the safety-critical state machines
(`SwarmPlanner.step`, `SwarmController.step`) were deliberately not restructured by hand.
