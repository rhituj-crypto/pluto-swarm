# Pluto + D455F: how to fly (1 drone, vertical take-off to 1 m, hover, land)

Working setup as of 2026-11-29 (flight `live_20261129_020844`: COMPLETED, hover 15 s at 0.96 m mean,
position held within 1.6 cm mean / 4.8 cm max, camera kept 1033 of 1033 frames).

Missions: `task:=hover` (straight up, hold, land) or `task:=circle` (formation circle r 0.34 m, rotating
once per 24 s, with a +-5 cm height sine wave; use `wave_seconds:=24 max_seconds:=120`).

Use **3 terminals**. Every terminal starts in the project folder with the same ROS domain.

---------------------------------------------------------------------------------------------------------------

## Before you start (every time)

1. Phone hotspot `DRONA` on, screen on, close to the drone (1-2 m).
2. Drone battery in, drone on the floor under the camera, marker **2** on top, drone not moving.
   **Battery: start only at 3.75 V per cell or more (resting)** (full pack = 4.15-4.28 V; the mission lands at 3.40 V in flight). Preflight prints it as
   `battery x.xx V`. See "Battery" below.
3. Check the drone is on the Wi-Fi and the link is fast (times should be under ~50 ms):
   ```bash
   ping -c 10 10.224.31.170
   ```
   If it says "Destination Host Unreachable" or the times are seconds long: power-cycle the drone, move the
   hotspot closer, wait 20 s, ping again. Do NOT fly with a slow link.
4. If the launch says `no link: D1 (connect: timed out)`, the hotspot may have changed subnet (it did 3 times on
   2026-11-29). Stop the launch, then find the drones by MAC and write their new IPs into the configs:
   ```bash
   ./update_ips.sh
   ```
5. Battery of every drone on the Wi-Fi (read-only; stop the mission launch first):
   ```bash
   ./battery.sh            # or: ./battery.sh --watch   (repeats every 5 s)
   ```
   Fly only when it says `OK to fly` (>= 3.75 V per cell resting).

---------------------------------------------------------------------------------------------------------------

## Terminal 1: CAMERA (start first, leave running)

```bash
cd ~/DRONA/pluto-swarm-sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
./run_d455_tracker.sh
```

* Wait until the window / text shows **TRACKING** (floor calibration takes about 8 s; nothing may move under
  the camera while it says CALIBRATING).
* In the camera window check:
  * marker **2** has a box around it;
  * the **red FRONT arrow points at the drone's nose**. If it does not, stop and fix
    `marker_yaw_offset_deg` for D1 in `src/swarm_v4/config/hardware.yaml`
    (arrow points left of the nose -> +90 / right -> -90 / backwards -> 180 ... rule: the value is the angle
    from the marker's top edge to the nose, counter-clockwise seen from above). Restart terminal 1 after a change.
* Optional settings (put in front of `./run_d455_tracker.sh`):
  `RGB_EXPOSURE=80` (less motion blur, darker), `RGB_GAIN=...`, `QUAD_TRACK=0` (turn off blur tracking),
  `SMALL_MARKER=0` (stock pose method), `CAMERA_HEIGHT=2.77`.

## Terminal 2: KILL SWITCH (open it BEFORE flying, keep your hand on Enter)

```bash
cd ~/DRONA/pluto-swarm-sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
```
Then type this, but **only press Enter in an emergency**:
```bash
./kill.sh
```
* Motors stop at once and the drone **falls**. It talks straight to the drone over Wi-Fi (works even if the
  mission has frozen) and also sends the ROS kill. It prints `ALL DISARMED` when the drone confirms.
* `./kill.sh --hold` keeps sending disarm until Ctrl+C.
* For a gentle landing instead (when there is time): `./operator.sh land`.

## Terminal 3: MISSION (take-off, hover, land)

```bash
cd ~/DRONA/pluto-swarm-sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1 task:=hover wave_seconds:=15 max_seconds:=60 dry_run:=false
```
(Defaults: D455 tracker on this PC, `config/mission.yaml`, `config/hardware.yaml`; `drones:=m3` picks a drone by marker.)

What happens: preflight -> arm -> straight up at 0.15 m/s to 1 m over the start point -> settle -> hold for
`wave_seconds` (15 s) -> land -> disarm. The whole run stops after `max_seconds` (60 s) at the latest.

* Longer hover: change `wave_seconds:=15` (keep `max_seconds` at least hover + 30).
* Test everything without the motors spinning: `dry_run:=true`.
* Ctrl+C in this terminal stops the mission (if the drone is in the air, use terminal 2).

## Two drones (D1 marker 2 + D2 marker 1, same height)

Both drones on the floor under the camera, about **1 m apart** (preflight refuses below 0.75 m: closer than ~0.65 m the
collision layer pushes one drone up and the other down, so they never hold the same height),
both batteries >= 3.75 V resting (`./battery.sh`). In the camera window: marker 2 and marker 1 both boxed, each red
FRONT arrow on its drone's nose (marker 1 uses offset 180). Same terminals 1 and 2 as above, then terminal 3:
```bash
ros2 launch swarm_v4 hardware_mission.launch.py drones:=D1,D2 task:=hover wave_seconds:=15 max_seconds:=60 dry_run:=false
```
D2 alone: `drones:=m1` (marker 1).

## Stopping

1. Wait for `MISSION_END COMPLETED` in terminal 3 (or Ctrl+C after the drone has landed).
2. Ctrl+C in terminal 1 (camera).
3. Battery out of the drone.

Flight logs are saved in `~/swarm_hw_logs/live_<date>_<time>/` (`mission_v4_n1_report.json` = summary,
`record.jsonl` = everything).

---------------------------------------------------------------------------------------------------------------

## Battery (new D1, measured 2026-11-29)

| Voltage per cell (in flight) | What happens |
|---|---|
| 4.15-4.28 (fresh) | OK. Base throttle ~1560-1585 (a fresh pack is strong: too much throttle made it climb to 2.3 m) |
| 3.95-4.10 | best range: hover and circle flown well |
| 3.82-3.90 | still flies, throttle near 1750; `BATTERY_LOW` warning below 3.82 |
| below 3.40 for 2 s | supervisor **lands** the drone (`BATTERY_CRITICAL`); warning `BATTERY_LOW` below 3.50 |
| 3.75-3.80 | with the old +-70 cap it could not hold 1 m (`ALTITUDE_DEFICIT`); cap now +-175, untested below 3.8 V |

* Hover (about 40 s) uses about 0.2 V; the circle mission (about 60 s) about 0.1-0.2 V. Start the circle at
  >= 3.95 V.
* Battery compensation (bridge, `hardware.yaml`): throttle = `hover_throttle` 1595 + 220 x (4.13 - V),
  limited to +-70 (measured on this drone: hover throttle of 6 flights within +-13). Too high on a fresh pack (climbs past 1.1 m) -> `hover_throttle` -15. Too low (does not
  reach 1 m) -> +15.
* Limits: `failsafe.batt_warn_v` / `batt_land_v` in `mission.yaml` (below ~3.8 V the throttle fit is
  extrapolated: if a drone cannot hold height, ALTITUDE_DEFICIT / THRUST_MARGIN_LOW still lands it).

## Fitting each drone's hover throttle (after flights)

Every drone needs its own `hover_throttle` + `hover_counts_per_volt` (weight, motors, battery differ). The tool reads
the flight logs, finds each drone by its **marker**, and fits the throttle that would have held height in every steady
second of flight:
```bash
./fit_throttle.sh            # show the fit and what would change (writes nothing)
./fit_throttle.sh --write    # write it into every hardware*.yaml with that marker (backups *.bak_fit_<time>)
./fit_throttle.sh --marker 3 # one drone only
```
* New drone: fly it alone 2-3 times (15 s hover), once on a full and once on a half battery, then run it.
* It refuses to write with less than 2 flights / 20 s of data, or a change of more than 40 counts (`--force` overrides).
* A new marker on a drone: add it to `MARKERS` in `tools/fit_hover_throttle.py` (with the first log it flew in).

## Common messages

| Message | Meaning / fix |
|---|---|
| `Package 'swarm_v4' not found` | terminal not set up: run the two `source` lines |
| `no link: D1 (connect: timed out / No route to host)` | drone not on Wi-Fi or wrong IP: ping, power-cycle, check `ip:` in hardware.yaml |
| `waiting for: clock_sync, heading` | same as above (no link to the drone yet) |
| `waiting for: camera_capturing, perception` | terminal 1 not running / not TRACKING / different ROS_DOMAIN_ID |
| `Device or resource busy` (camera) | another tracker is already using the camera: close it |
| `RC_LINK_LOSS` then landing | Wi-Fi dropped > 1 s: hotspot closer, phone screen on |
| `PERCEPTION_LOST` then landing | camera lost the marker: light, marker flat and clean, drone under the camera |
| `GEOFENCE` | drone left the flying area: check the FRONT arrow / drift before the next flight |
| `TAKEOFF_TIMEOUT` | did not reach 1 m in time: battery too low, or `hover_throttle` too low (+15) |
| `ALTITUDE_DEFICIT` | well below the planned height at full throttle: change the battery |
| `BATTERY_LOW` / `BATTERY_CRITICAL` | below 3.50 / 3.40 V per cell: land and change the battery |
| no messages from the D455f tracker | tracker stopped publishing: Ctrl+C terminal 1 and start it again |

## Current settings (src/swarm_v4/config/hardware.yaml)

| Item | Value |
|---|---|
| D1 IP | 10.224.31.170 (Pluto MAC 2c:f4:32:11:f7:50) |
| D1 marker | ID 2 (5.5 cm, DICT_4X4_50), `marker_yaw_offset_deg: 0` |
| Hover throttle (bridge battery compensation, max +-70) | D1: 1595 + 220 x (4.13 - V); D2: 1601 + 238 x (4.13 - V) |
| Battery limits | warn 3.50, land 3.40 V per cell (compensation cap +-175, throttle max 1880) |
| D1 trims | roll 0, pitch 0 |
| Hover height | 1.00 m (`mission.yaml`, `flight.hover_height_m`) |
| Heading fusion | `offset_tau_s: 0.8` |
| Camera | D455F, 1280x720 @ 30 fps, about 2.77 m above the floor |

Tuning hints:
* does not reach 1 m -> `hover_throttle` +15; climbs too high / bounces -> -15.
* Accelerometer calibration now runs automatically at the start of every LIVE run (hardware yaml
  `acc_calibration`, 2026-11-30): the bridge re-levels each drone as soon as it is connected, disarmed and still,
  and the mission waits for `ACC_CAL DONE` (about 5 s; the log line shows roll/pitch before and after). Put the drone
  FLAT on the floor before launching and do not touch it until DONE: whatever it stands on becomes "level".
  `ACC_CALIBRATION_FAILED` = it moved, or stood tilted, or the firmware refused; fix and relaunch.
  Turn it off with `acc_calibration: {enabled: false}`. Manual tool (mission stopped):
  `python3 tools/pluto_acc_calibrate.py --ip <drone ip>`.
* slides the same way every flight (in the drone's own frame) even after that -> `roll_trim` / `pitch_trim`
  in steps of 10, or a bent frame / weak motor.
