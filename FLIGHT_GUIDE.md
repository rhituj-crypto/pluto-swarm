# Pluto 1.2 — single-drone flight and PID tuning guide (offline)

Open this file any time with:  `less ~/pluto-swarm-sim/FLIGHT_GUIDE.md`   (q = quit, / = search)
Or from Windows: `\\wsl.localhost\Ubuntu-24.04\home\<user>\<repo>\FLIGHT_GUIDE.md` in Notepad.

This code has never flown a real Pluto. Treat every flight as a test.

---------------------------------------------------------------------------------------------------------------------
## 0. Files you will edit

| What | File |
|---|---|
| Drone IP, camera, RC signs/gains, trims | `~/pluto-swarm-sim/src/swarm_v4/config/hardware.yaml` |
| PID gains, hover height, wave size | `~/pluto-swarm-sim/src/swarm_v4/config/mission.yaml` |

Edit with `nano <file>` (Ctrl+O Enter = save, Ctrl+X = exit), or from Windows Notepad via the `\\wsl.localhost\...` path.
After editing, restart the launch. If `install/` is a copy and not a symlink install, the launch defaults read the COPY: rebuild
(`colcon build --packages-select swarm_v4 --base-paths src`) or pass the files with `params_file:=` / `hardware_config:=`.

Already set for you:
* `camera.token: 'pluto'`  -> the web page shows LAND and KILL buttons at  http://localhost:8080/?token=pluto
* `rc.max_stick_counts: 150` -> limits how hard the code can tilt the drone (raise to 200-300 only after stable hovers)

---------------------------------------------------------------------------------------------------------------------
## 1. Every terminal needs this first

```bash
cd ~/pluto-swarm-sim && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```
Use THREE Ubuntu terminals:
* **T1** = the launch (the main program)
* **T2** = checks / preflight
* **T3** = emergency:  type  `./operator.sh kill`  and leave it ready (press Enter = motors OFF).
  `./operator.sh land` = controlled landing.

Emergency options, fastest first:
1. Web page **KILL motors** button (http://localhost:8080/?token=pluto)
2. T3: `./operator.sh kill`
3. T1: Ctrl+C  (the bridge tells the drone to LAND on shutdown)
4. Grab the tether / pull the battery.

---------------------------------------------------------------------------------------------------------------------
## 2. Connect the drone

### 2a. Set the drone IP (do this BEFORE switching Wi-Fi)
Open `hardware.yaml`, section `drones:` -> `D1:` -> `ip:`
* Laptop joins the **Pluto's own Wi-Fi hotspot** (usual for Pluto 1.2): `ip: 192.168.4.1`
* Pluto joined your **router** (station mode): use the IP the router shows for it (currently `192.168.0.122`)
`port: 23` stays. `marker_id: 3` must be the ArUco number on top of the drone.

### 2b. Connect
1. Put a charged battery in the Pluto, switch it on, place it on the floor under the camera.
2. Windows Wi-Fi -> connect to the Pluto network (or make sure laptop + drone are on the same router).
3. In T2, test the link (never arms):
   ```bash
   ros2 run swarm_v4 hw_preflight --config src/swarm_v4/config/hardware.yaml --skip-calibration --drones D1
   ```
   PASS = D1 link OK and a battery voltage shown.
   FAIL "timed out": wrong IP, wrong Wi-Fi, or drone off. Try the other IP from 2a.
   Still failing: in Windows PowerShell run  `Test-NetConnection 192.168.4.1 -Port 23`  (True = Windows reaches it;
   if Windows reaches it but Ubuntu does not, run `wsl --shutdown` in PowerShell, reopen Ubuntu and retry).

---------------------------------------------------------------------------------------------------------------------
## 3. Camera check (drone off or on, props irrelevant)

1. T1, start a DRY RUN (never arms, never sends sticks):
   ```bash
   ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1 \
     hardware_config:=$PWD/src/swarm_v4/config/hardware.yaml skip_calibration:=true
   ```
2. Chrome: http://localhost:8080/?token=pluto  (camera dropdown: the RGB entry)
3. "Drones" table on the page shows D1 x, y, z. Check:
   * drone right under the camera -> x ~ 0, y ~ 0, z ~ 0
   * move 50 cm along the long side of the room -> x changes ~0.50
   * move 50 cm along the short side -> y changes ~0.50
   Fixes in `hardware.yaml` -> `camera:`
   * distances scaled wrong -> measure `mount_height_m` (lens to floor) and `marker.size_m` (black square) again
   * x / y swapped or reversed -> `mount_yaw_deg` (try 90, 180, -90)
   * not ~0,0 under the camera -> `mount_x_m`, `mount_y_m`
4. The marker's TOP edge must point at the drone's NOSE (else set D1 `marker_yaw_offset_deg`, e.g. 90 / 180 / -90).
5. Keep the drone at least 0.30 m inside the arena edges (arena size is `arena:` in hardware.yaml).
Stop with Ctrl+C.

---------------------------------------------------------------------------------------------------------------------
## 4. Sign check — PROPS OFF

```bash
ros2 run swarm_v4 hw_preflight --config src/swarm_v4/config/hardware.yaml --skip-calibration --drones D1 --watch
```
Move the drone by hand:
| Do | Expect | If backwards, flip in hardware.yaml |
|---|---|---|
| roll right side down | roll goes + | `telemetry.roll_sign: -1.0` |
| nose down | pitch follows the same convention as the camera's view | `telemetry.pitch_sign: -1.0` |
| rotate the drone left (CCW from above) | heading increases | `heading.imu_sign` (flip the sign) |
Ctrl+C when done.

---------------------------------------------------------------------------------------------------------------------
## 5. Full dry run (props off)

Same command as section 3. With the drone connected and seen, the T1 log must STOP printing
`waiting for: ...` and the mission starts (in dry run nothing is armed, no sticks are sent).
If it keeps waiting, the words after `waiting for:` say what is missing:
* `camera_capturing` / `perception` -> page not open / camera not RGB / marker not seen
* `clock_sync` -> drone link down (section 2)
* preflight sigma / ground errors -> marker seen badly, or the drone is not on the floor

---------------------------------------------------------------------------------------------------------------------
## 6. First LIVE run — PROPS OFF

```bash
ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1 dry_run:=false \
  hardware_config:=$PWD/src/swarm_v4/config/hardware.yaml skip_calibration:=true
```
The log says `*** LIVE: drones WILL be armed and flown ***`.
Check:
1. The drone ARMS (motors idle).
2. Press KILL on the page -> motors stop. Test this NOW, before props go on.
3. Restart, let it "take off" (props off): hold the drone in your hand above the floor, tilt it gently away from
   where the camera expects it -> motor sounds should change in the direction that would push it BACK.
   Wrong way -> flip `rc.roll_sign` / `rc.pitch_sign` / `rc.yaw_sign` in hardware.yaml.

---------------------------------------------------------------------------------------------------------------------
## 7. First real flight — PROPS ON, TETHERED

Before every flight: full battery, props guarded, tether (light string to the floor/weight, ~1 m), clear area,
nobody under it, a second person on KILL if possible.

For the first flights make the mission gentle — in `mission.yaml`:
* `wave: amplitude_m: 0.05`   (default 0.20)  or 0.0 for pure hover
* set `hover_height_m: 0.65`  (default 1.00)

Fly (short mission):
```bash
ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1 dry_run:=false wave_seconds:=15 max_seconds:=60 \
  hardware_config:=$PWD/src/swarm_v4/config/hardware.yaml skip_calibration:=true
```
Sequence: arm -> takeoff to ~0.65 m -> moves to its slot -> wave -> lands -> disarms.
KILL immediately if: it climbs without stopping, tilts hard, drifts toward the arena edge, or loses the marker.

---------------------------------------------------------------------------------------------------------------------
## 8. Fix the MAPPING first (hardware.yaml) — before any PID change

One change per flight. Write every change down.

| Symptom | Change |
|---|---|
| Climbs slowly / never reaches height | `rc.throttle.gain` +0.25 |
| Shoots up / overshoots height | `rc.throttle.gain` -0.25 |
| Reacts weakly to position error | `rc.roll_gain`, `rc.pitch_gain` +0.2 |
| Twitchy tilting | `rc.roll_gain`, `rc.pitch_gain` -0.2 |
| Drifts steadily one way in hover | D1 `roll_trim` / `pitch_trim`, 2–5 counts at a time |

Move to section 9 only when it climbs cleanly and hovers with small drift.

---------------------------------------------------------------------------------------------------------------------
## 9. PID tuning (mission.yaml, section `pid:`)

Rules: ONE number per flight, change by 20–25 %, keep x and y equal, fresh battery for comparisons.

Defaults:
```
pos_kp: [2.0, 2.0, 0.80]     vel_kp: [1.25, 1.25, 1.2]     vel_ki: [0.30, 0.30, 0.50]
vel_kd: [0.2, 0.2, 0.4]      derivative_filter_tau_s: 0.06  yaw_kp: 1.7
```
Order:
1. HEIGHT (3rd number = z)
   * `vel_kp` z up until height holds well; bounces -> back down
   * `vel_kd` z up if it bounces up/down
   * `vel_ki` z up only to remove a steady height error
2. SIDEWAYS (1st and 2nd numbers = x, y)
   * `vel_kp` x,y up until it corrects quickly; when it starts shaking -> back off 20 %
   * `vel_kd` x,y up to remove overshoot
   * motors buzz -> `derivative_filter_tau_s` up (0.06 -> 0.08 -> 0.10)
   * `vel_ki` x,y up only to remove slow drift
3. POSITION: `pos_kp` x,y up for tighter hold; slow big swings -> down
4. HEADING: `yaw_kp` up until heading holds without hunting

| You see | Do |
|---|---|
| fast shaking | `vel_kp` down, or `vel_kd` / `derivative_filter_tau_s` up |
| slow swinging | `vel_ki` or `pos_kp` down |
| lazy / sluggish | `vel_kp` up |
| steady drift | trims (section 8), then a little `vel_ki` |

GOOD = settles within 1–2 s after a light nudge, small overshoot, wobble of a few cm, no buzzing.

After stable hovers: raise `rc.max_stick_counts` 150 -> 200 -> 300, and `wave.amplitude_m` back to 0.10.

---------------------------------------------------------------------------------------------------------------------
## 10. Logs

Each run: `~/swarm_hw_logs/live_<date_time>/record.jsonl`  (dry runs: `dry_...`).
Keep a notebook line per flight:  `time | folder | what I changed | what I saw`.
Bring the folder names when you are back online — the logs can be plotted to compare runs.

---------------------------------------------------------------------------------------------------------------------
## 11. NEVER

* change more than one number per flight
* fly without testing KILL first (section 6)
* tune PID before the mapping (section 8) is right
* fly with the marker flickering in and out of detection
* fly near people, walls, or the edge of the camera view
* fly on a low battery (behaviour changes as it drains)
* take your hand off KILL
