# Pluto Swarm dashboard

Browser dashboard for the swarm: simulator, hardware (read-only) and saved flight logs.

- **Live Demo** (Step 1 + 3) shows the running hardware stack, read-only, through the hardware adapter
  (labelled Hardware / Dry run / Test data). "Sample preview" plays the deterministic sample mission (seed 42).
- **Simulation** (Step 2) starts `v4_mission.launch.py` through a small local adapter and streams its ROS 2
  topics to the page, labelled "ROS Simulation".
- **Mission Setup** (Step 3) shows the effective mission and drone mapping from `mission.yaml` + `hardware.yaml`,
  with a browser-only take-off order preview.
- **Previous Flights** (Step 4) lists the runs in a local log folder and replays one.
- **Calibration preview** (Step 5, in Mission Setup) and **Fleet Health** (Step 5, under Previous Flights) work offline
  on the saved logs. They propose, they never apply.

The dashboard never commands hardware and never writes to a config file. Only the simulation adapter starts a
process (the simulator). The hardware adapter is a separate, subscribe-only process.

## Run it (Ubuntu 24.04, ROS 2 Jazzy, workspace built)

Terminal 1, the adapter. It owns the simulation process and its ROS domain:

```bash
cd <repo>
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 dashboard/adapter/run_adapter.py            # http://127.0.0.1:8765, sim on ROS_DOMAIN_ID 88
```

Terminal 2, the frontend (development server, proxies `/api` and `/ws` to the adapter):

```bash
cd <repo>/dashboard
npm install            # once
npm run dev            # http://127.0.0.1:5173/#/simulation
```

Without the dev server: run `npm run build` once, then open http://127.0.0.1:8765/#/simulation.
The adapter serves `dashboard/dist` itself.

### Adapter options

| Option | Default | |
|---|---|---|
| `--domain N` | 88 (or `DASHBOARD_SIM_DOMAIN`) | ROS domain of the simulation. 42 (live flights) is refused; tests use 77 |
| `--network-discovery` | off | Default is `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so the run stays on this PC |
| `--port`, `--host` | 8765, 127.0.0.1 | Bound to this machine only |
| `--run-root DIR` | `<repo>/sim_logs` | Each run gets `dash_<stamp>_<n>drones_<task>_seed<s>[_<scenario>]/` with `dashboard_run.json`, `console.log` and the simulator logs |
| `--allow-origin URL` | 127.0.0.1/localhost:5173 and the adapter port | Origins allowed to call Start/Stop |
| `--test-feed` | off | **No ROS.** Synthetic ROS-shaped data and a stand-in process, for UI development and tests. The page shows "Test feed (synthetic, no ROS)" |

### Start / Stop

- **Settings.** Formation, drone count, wave duration, seed and speed are checked by the adapter. It reuses the
  repo's checks (`check_drone_count`, `parse_speed`, `tools/scenario.py`). Default: 4-drone circle, 18 s wave, seed 3, 1×.
- **Scenarios.** The picker lists `scenarios/*.json`; invalid files are listed but disabled. Picking a scenario
  fills in its reference drones, task, wave and seed. Changing them afterwards gives a warning, not a refusal.
- **Launch.** The adapter runs `ros2 launch swarm_v4 v4_mission.launch.py … gui:=false exit_on_end:=true` in its
  own process group. It does not use `run_v4_mission.sh`, which `pkill`s by node name.
- **Stop.** Stop sends SIGINT to that launch only, then SIGTERM and SIGKILL to its own process group if it does not
  exit. Nothing else is touched. Closing the adapter (Ctrl-C or SIGTERM) also stops its run and waits for it to exit.
- **States.** Starting → Running (first ROS message) → Completed (outcome COMPLETED or FAULT_LANDING_COMPLETED),
  Stopped, or Failed. Failed shows the mission outcome or the exit code with the error lines, plus the console tail.
- **First start.** The first launch calibrates the simulated camera for about 2 minutes. The page shows "Waiting for data" meanwhile.

## What the Simulation tab shows

| View | Source topics | Notes |
|---|---|---|
| Drone models | `/swarm/Dn/ground_truth` | Drawn at **ground truth**. The hollow ring is the estimate (`/swarm/Dn/estimated_state`) |
| Glowing ribbon | `/swarm/desired_trajectory` | Planned wave through the **commanded** positions: circle fit plus a Fourier fit in z (wavelengths from the params file). Lines are drawn through the commands |
| Floor | effective params file | Arena and geofence from the file the launch loads (`sim_mission(_gazebo).yaml` / scaled files) |
| Altitude | gt, cmd, est | Truth solid, command dashed, estimate dotted (selected drone) |
| XY tracking error | gt vs cmd | Command interpolated at each truth stamp |
| RC transport delay | `/swarm/plant_status` | **One-way** delay (sim time − RC command stamp), mean and max over the last 500 packets of **all drones**. There is no per-drone RTT in the simulator. Bands mark a drone's `link_ok` false (`/swarm/Dn/telemetry`) |
| Camera XY obs. age | `/swarm/Dn/estimator_health` | `age_s.xy`. Bands mark status ≠ TRACKING |
| Mission timeline | `/swarm/mission_status`, `/swarm/supervisor_status` | Phase bands; executive events, supervisor faults, estimator and link changes, scheduled scenario faults. Click to jump |
| Run summary | gt / cmd / est, `/swarm/metrics`, `/swarm/plant_status` | Per drone: tracking RMS (truth vs command) and estimation RMS (estimate vs truth), from the streamed samples (~25 Hz) aligned on ROS stamps. Also the simulator's own `tracking_rmse_m`, `gcs_rmse_m`, closest true separation, real-time factor and packets lost |

- **Time.** All times are ROS simulated time minus the first sample of the run.
- **Live and browse.** The scrubber follows live data. Dragging it, clicking a chart or clicking an event browses the
  buffered telemetry; a banner says so and **Return to live** (or the `L` key) goes back.
- **New runs.** Starting a run clears everything of the previous one.
- **Connection.** If the adapter disconnects, the page shows it and keeps the buffer. A run with no new message for
  3 s is shown as stale.

## Run on hardware from the dashboard (tag hwrun)

Start the camera tracker (`./run_d455_tracker.sh`, wait for TAPE ORIGIN SET), then **`./dashboard.sh`**: it sources ROS, starts
the hardware adapter **with run control** (`run_hw_adapter.py --control`, ROS_DOMAIN_ID 42), the simulation adapter (domain 88)
and the frontend, and opens http://127.0.0.1:5173/#/live. Ctrl+C stops all three (logs in `logs/dashboard/`).
`./dashboard.sh --read-only` = the old read-only hardware view.

**Live Demo → Run on hardware** (left panel):
- **Drones:** click markers in take-off order (m3 then m2 → D1 = m3, D2 = m2). **Task** line / circle / hover (hover = 1 drone),
  **Wave** seconds. The page builds `ros2 launch swarm_v4 hardware_mission.launch.py drones:=m3,m2 task:=line wave_seconds:=18
  dry_run:=…` (dry_run last) and shows it under *Command*.
- **Dry run** is the default (never arms). **REAL FLIGHT** needs three ticks (drones placed, area clear, KILL ready) and the word
  **FLY** typed; the adapter checks the word too.
- **Refused:** another hardware launch running; camera tracker not running; for a real flight also a running simulation or a
  tracker older than 20 min (it stops publishing after ~23–30 min).
- **LAND** = the `./operator.sh land` message (supervisor lands every drone), published by the adapter on domain 42.
  **KILL** (click twice within 3 s) = `./kill.sh` (direct TCP disarm, motors stop, drones fall).
- **Stop** = Ctrl+C of that launch. Refused while a drone is armed in a real flight (it would cut the RC link mid-air):
  LAND first; a second click "Stop anyway" forces it.
- The launch console (last lines), phase, armed drones and every operator action are shown in the panel; the console is
  also written to `logs/dashboard_hw/<stamp>.log`. Flights are recorded as usual in `~/swarm_hw_logs`.

## Hardware views (Steps 3 and 4): read-only adapter

A second adapter, `run_hw_adapter.py` (port **8766**, paths under `/hw`), serves Mission Setup, Live Demo (hardware)
and Previous Flights. It is a separate process from the simulation adapter, on a separate ROS domain.

**What it never does:** start or stop nodes, publish, call services, set parameters, or write files. It creates
subscriptions only (no parameter services). It answers GET only; anything else gets 405. Its webcam relay
only issues GET requests, never `POST /control`. `tests/dashboard/test_hw_readonly.py` checks this.

```bash
# Terminal A (any time): the adapter, on the domain of the hardware launch (default $ROS_DOMAIN_ID, else 42)
cd <repo> && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=42
python3 dashboard/adapter/run_hw_adapter.py --launch-args "drones:=m3,m2 task:=circle" --log-dir ~/swarm_hw_logs
# Terminal B: frontend (proxies /hw to 127.0.0.1:8766; DASHBOARD_HW_ADAPTER=http://host:port to change)
cd <repo>/dashboard && npm run dev        # http://127.0.0.1:5173/#/mission  #/live  #/flights
```

| Option | Default | |
|---|---|---|
| `--domain N` | `$ROS_DOMAIN_ID`, else 42 | Domain of the hardware launch to listen to |
| `--launch-args "..."` | `DASHBOARD_HW_LAUNCH_ARGS` | The `key:=value` arguments you pass to `hardware_mission.launch.py`, so Mission Setup shows the effective values and marks overrides. Display only |
| `--log-dir DIR` | `DASHBOARD_LOG_DIR`, else `~/swarm_hw_logs` | Folder of run folders for Previous Flights |
| `--webcam-url` | `http://127.0.0.1:8080` | Webcam service of `vision:=browser` (GET `/status`, `/overlay.jpg` only) |
| `--tracker-preview-url` | `http://127.0.0.1:8092` | Native tracker's preview (see below) |
| `--no-ros` | off | No live connection: Mission Setup and Previous Flights only. The page says "No ROS connection" |
| `--fixture` | off | **TEST DATA, no ROS.** Synthetic hardware-shaped feed, labelled "Test data (fixture)". Options `--fixture-dry-run`, `--fixture-markers 3,2,1`, `--fixture-task`, `--fixture-reject PREFLIGHT_...`, `--fixture-stop-after S` (stale) |
| `--port`, `--host` | 8766, 127.0.0.1 | |

### Mission Setup

- **Effective values.** These are read with the repo's own loaders (`swarm_v4.params` / hardware config): arena,
  task, wave duration and period, hover height, stagger, dry run and camera mode. A value set through
  `--launch-args` carries an "override" badge.
- **Drones.** Each physical drone (hardware.yaml key) is shown with its marker ID, IP and calibration profile.
- **Take-off order preview.** Tick drones and reorder them. The page shows the run IDs D1..Dn that the launch would assign, each slot's
  offset ((k−1) × `takeoff.stagger_s`), and the equivalent `drones:=m…` argument. Marker and profile stay with
  the physical drone. **Preview only:** nothing is sent and the active mission is not changed.
- **Reported by the running stack.** Shows preflight/outcome with the stop reason, perception, camera, clock sync
  and links, plus a per-drone table (link, RTT, detections, heading, accelerometer calibration). Each row shows
  live, stale or no message.

### Live Demo (hardware)

| View | Topics |
|---|---|
| Estimated positions (arena, altitude, XY) | `/swarm/Dn/estimated_state` |
| Commanded targets (dashed) | `/swarm/desired_trajectory` (supervisor/controller reference) |
| Battery, sent throttle (`rc_sent[2]`; dry run: `rc_would_send`, labelled), RTT, link, armed | `/swarm/Dn/telemetry` |
| Tracking status | `/swarm/Dn/estimator_health` |
| Phase, events, preflight | `/swarm/mission_status`, `/swarm/supervisor_status` |
| Links, heading, accelerometer calibration | `/swarm/plant_status` |
| Tracking health, markers | `/swarm/perception/status`, `/swarm/perception/detections`, `/camera/rgbd/status`, `/swarm/time_sync/status` |

- **Armed.** "Confirmed armed" uses the firmware flag `fw_armed`. In a dry run, armed is only pretended and is labelled so.
- **Lift-off.** Shown only from executive events (SLOW_LIFTOFF, IDENTITY_MISMATCH, ALTITUDE_REACHED), never guessed.
- **Missing data.** Values older than 3 s are marked stale. Gaps stay gaps.

### Camera

- **Panels.** Video availability and tracking health are shown in separate lines. Tracking never depends on the page.
- **RGB webcam (`vision:=browser`).** The newest detection overlay of the port 8080 service, relayed by the adapter.
- **D455F RGB-D (native tracker).** An **opt-in** preview inside the tracker, `preview_stream.py`.
  - Start the tracker with `./run_d455_tracker.sh --preview-port 8092`. The default is off and the tracker is unchanged.
  - The preview reads the tracker's own latest-frame mailboxes from its own thread. It encodes only while someone watches, at most 10 fps.
  - Each viewer gets only the newest frame and old frames are dropped. A stuck viewer is cut after 2 s.
  - Endpoints, GET only: `/preview/color.mjpg`, `/preview/depth.mjpg`, `.jpg` snapshots and `/preview/status.json`.
  - Closing the page ends the stream. Tracking, ROS publishing and port 8091 (Windows TCP route) are untouched.
  - For a tracker on another machine, add `--preview-host 0.0.0.0` and start the adapter with `--tracker-preview-url http://<host>:8092`.

### Previous Flights

- **Library.** The adapter reads every run folder in `--log-dir` that has a `record.jsonl` or a `mission_v4_n*_report.json`. For each run it shows:
  - date, mission, drones, duration and outcome, each with where it came from;
  - incomplete runs, with the reason (no report, truncated);
  - whether a commanded trajectory, a manifest and video exist.
  - Summaries reuse `tools/flight_log_index.py`.
- **Replay.** Play/pause, scrub, speed and clickable events. Arena, charts and readout follow one clock. You can show the whole fleet or one drone.
  - Plots: estimated position, altitude (estimated vs commanded where recorded), XY tracking error aligned in time, tracking status, battery, sent throttle and RTT.
  - The closest estimated separation is shown with its pair and time, using fresh, aligned estimates only.
  - Runs before tag wave20 (2026-12-03) have no `/swarm/desired_trajectory`. Their command views say "not recorded". A command is **never** rebuilt from today's YAML.
  - Video was never recorded and is shown as unavailable.
- **Mapping.** Run ID → marker comes from the manifest or from the recorded detections. Physical drone names exist
  only in a manifest. Without one, they are looked up in today's hardware.yaml and marked **(uncertain)**.
- **Manifest (new runs).** `hardware_mission.launch.py` builds `pluto-run-manifest/1` (`swarm_v4/run_manifest.py`) and the recorder writes it as `<run>/manifest.json` at `/recorder/start`. It is never overwritten. It contains:
  - code revision (git hash, dirty flag), effective mission settings, launch arguments and overrides;
  - camera mode and estimator, dry run;
  - the drone mapping (run ID, marker, physical drone, IP, profile).

### Calibration preview (Mission Setup, Step 5)

Pick a **physical** drone (hardware.yaml key) and, optionally, the flights to use.
- **The fit.** The adapter runs `tools/fit_hover_throttle.py` (`fleet.py` calls it):
  - its 1 s steady-hover windows: hover need = sent throttle − 75 × vertical accel;
  - its flight choice: the newest 10 usable `live_` runs, `SKIP_LOGS`, and the marker's first log in `MARKERS`;
  - its robust fit, with the slope kept below a 0.15 V span and clipped to 50..400;
  - its YAML patcher, in pure form (`patch_entry_text`).
  - The command-line output of the tool is unchanged.
- **Identity.** Samples are taken by the **marker recorded in each flight**, never by run ID, so the take-off order cannot move samples between profiles.
  - A manifest naming another drone for that marker excludes the flight.
  - Flights without a manifest are listed as an identity limitation.
- **Reference voltage.** The fitter works at 4.13 V. The bridge uses the profile's `hover_ref_v_per_cell`. The candidate is converted to the profile's reference (`b_ref = b_4.13 + k × (4.13 − ref)`) before it is compared or exported.
- **What is shown:**
  - current and candidate curves (with the `hover_comp_max_counts` cap);
  - hover at the reference, counts/V, reference, cap and where the cap starts;
  - voltage range, samples used/total, residual sd, and RMS of both curves;
  - values at 4.20/4.00/3.80 V.
  - The chart separates **throttle sent**, **hover need** and the **hover line the bridge applied** (`hover_throttle_eff`, recorded in telemetry: smoothed voltage plus the low-pack offset).
- **Warnings:** the fitter's own (slope kept or clipped, fewer than 2 flights / 20 s, change over 40 counts), weak voltage coverage (under 0.25 V), and the cap being reached.
- **Status.** Insufficient data when there are fewer than 2 flights or 20 s.
- **Export.** A unified diff of `src/swarm_v4/config/hardware.yaml` (one drone entry plus a "PROPOSED" note), shown and downloadable as `hardware_<drone>_hover_fit.patch`, plus the fit and its samples as JSON.
  - The dashboard never writes the file. Apply by hand after review (`git apply`, or edit), and rebuild where `install/` is a copy.

### Fleet Health (Previous Flights, Step 5)

Each physical drone is compared with **its own** history (`live_` runs; dry runs left out).

| Group | Metric | From |
|---|---|---|
| Aircraft | Hover effort vs calibration | median(hover need − hover line) over the fitter's steady windows. The line is the **recorded** `hover_throttle_eff`; older logs fall back to today's profile, labelled |
| Aircraft | Battery voltage drop | V/min airborne (first vs last 3 s of FLYING, ≥ 20 s) |
| Aircraft | Take-off response | arm → 0.5 m estimated height |
| Link | Link drops, RTT p95 | `link_ok` falls per minute armed; `link_rtt_s` |
| Tracking | Not TRACKING | share of airborne `estimator_health` |

- **Status.** A flight is outside the band when it is more than max(3 × MAD × 1.4826, floor) from the median of the drone's other flights.
  - **Watch:** one of the newest 3 flights is outside.
  - **Insufficient data:** fewer than 4 flights carry the metric.
  - **Typical:** otherwise.
- **Each Watch flag** gives the metric, the baseline (median, band, rule, flights) and the triggering flights. Each flight links to `#/flights/<run>?drone=<run id>&at=<time>`, which opens the replay on that drone at the evidence.
- **Data limitations** are listed per drone: no manifest (identity by today's hardware.yaml), no recorded hover line, flights older than the marker's first log, markers on no current drone. Battery pack IDs and maintenance notes are not recorded anywhere, and that is stated.

Test data: `python -m pluto_dashboard_adapter.cal_fixture <dir>` (run from `dashboard/adapter`) writes labelled fixture logs with a known hover need per marker.

## Checks

```bash
cd dashboard && npm run lint && npm run build
python3 -m pytest -q -p no:cacheprovider tests/dashboard      # from <repo>; plain Python, no ROS needed
```

UI without ROS: `python3 dashboard/adapter/run_hw_adapter.py --fixture --log-dir <folder>` (test data, labelled).

## Layout

| Path | What |
|---|---|
| `adapter/run_adapter.py` | Adapter entry point (stdlib only: http.server + RFC 6455 WebSocket, no pip installs) |
| `adapter/pluto_dashboard_adapter/` | `launch_inputs` (validation, argv, effective config), `process` (run lifecycle), `ros_bridge` (rclpy, own context on the sim domain), `ingest` (topics → batches/events, no ROS imports), `testfeed`, `server` |
| `adapter/run_hw_adapter.py` | Read-only hardware adapter: `hw_setup` (YAML → effective values, identity), `hw_ros_bridge` (subscriptions only), `hw_ingest`, `flights` (log library + replay), `hw_fixture` (labelled test data), `hw_server` |
| `src/hw/` | Hardware store, model, client, Live Demo hardware view, camera panel |
| `src/views/MissionSetup.tsx`, `src/flights/FlightsView.tsx` | Mission Setup, Previous Flights |
| `adapter/pluto_dashboard_adapter/fleet.py`, `src/fleet/` | Step 5: calibration preview and Fleet Health (`/hw/api/calibration`, `/hw/api/health`, GET only) |
| `src/telemetry/model.ts` | View model shared by arena, charts, readout and timeline |
| `src/telemetry/fromRecording.ts` | Live Demo: sample recording → model |
| `src/sim/` | Simulation tab: `client` (WS + REST), `store` (per-run buffers: gt / est / cmd / health / link kept apart), `analysis` (time alignment, errors, fits), `fromLiveStore`, views |
| `src/data/` | Step 1 data contract and sample fixture |
| `src/components/` | Arena (React Three Fiber; Pluto meshes from `src/swarm_v4/models/pluto_1_2`), charts, readout, playback bar |

Drone colours (D1 cyan, D2 green, D3 amber, D4 magenta) are in `src/theme.ts`.
