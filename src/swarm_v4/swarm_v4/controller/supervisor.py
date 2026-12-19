"""Independent graded fault supervisor for multi-drone swarm flight safety (v5: per-drone isolation).

WHAT THIS FILE DOES:
  Monitors swarm health, tracking quality, inter-drone distances, geofences, attitude/link/battery telemetry and the
  controller's own availability, independently of the mission planner. It commands graded failsafe actions
  (HOLD, LAND, per-drone FALLBACK, DISARM) and, since v5, decides PER DRONE who may still be flown by the closed-loop
  controller, so one bad drone can no longer freeze the commands of every other drone.

HOW IT WORKS:
  1. Inputs (all optional except t / phase / estimates / last_detection_t):
     fused estimates, camera detection times (+ positions for the frozen-frame check), controller status and
     commands, attitude, RC-link state, the drone's own barometer, battery, link round-trip time, clock-sync offset,
     camera reference-tag error, and the references being flown.
  2. Per-drone monitors (each one only ever escalates):
     perception gap / LOST / frozen camera / stale estimate  -> HOLD, then LAND that drone in FALLBACK
     estimate jump onto another drone (identity swap)         -> mutual exchange: re-map + LAND; one-sided: FALLBACK
     geofence / flyaway (persistent, trustworthy estimate)    -> LAND / DISARM that drone
     tilt 25 / 40 / 60 deg (60 must persist)                  -> HOLD / LAND / DISARM that drone
     RC link lost                                             -> drone treated as an uncommandable obstacle, LAND
     tracking divergence in HOLD/LAND                         -> that drone to FALLBACK descent
     thrust margin / altitude deficit (battery sag)           -> LAND that drone before it sags into neighbours
     battery voltage, link RTT                                -> HOLD / LAND
     crashed on the ground (tilted, or blind and low)         -> DISARM (props never left spinning)
  3. Swarm-level monitors: ellipsoidal separation (downwash: vertical radius larger than horizontal), controller
     emergency, controller blocked (time-window accumulator with hysteresis, not exact tick counts), open-loop time
     limit, clock skew, camera drift, no-progress (ACQUIRE/RECOVERY livelock) and airborne-time limit.
  4. Authority per drone (decision.authority):
       CLOSED_LOOP       flown by the controller (decision.ctrl_ids)
       FALLBACK          supervisor's own level + vertical-speed RC (decision.fallback_rc): the controller cannot use
                         this drone's estimate (blind, degraded, identity suspect, diverging)
       FALLBACK_CTRL     controller still asked, but it has been blocked too long: supervisor RC overrides it
       NO_LINK           uncommandable; the airframe's own RC-loss failsafe flies it; others keep clear
       OFF               disarmed
  5. Keep-out columns: every drone that is not CLOSED_LOOP (and every drone disarmed in the air, for its fall time)
     gets a vertical keep-out cylinder. HOLD / LAND references of the CLOSED_LOOP drones are pushed horizontally out
     of those columns. Nothing is ever separated by stacking drones vertically: drones are never parked above one
     another, landing columns are spread horizontally before a drone descends.
  6. Graded swarm escalation: CONTINUE -> HOLD -> LAND (latched). DISARM only after touchdown, for a single
     tumbling / flyaway drone, or for a drone confirmed crashed on the ground.
  7. update() never raises: an internal error lands every drone (closed loop where possible) and is logged.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from swarm_v4.swarm_size import min_flying_drones

G = 9.81
FLIGHT_PHASES = ('TAKEOFF', 'SETTLE', 'PLAN', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')
PROGRESS_PHASES = ('ACQUIRE', 'RECOVERY')
USABLE_STATUS = ('TRACKING', 'PREDICTED')


@dataclass
class SupervisorConfig:
    hard_sep_m: float = 0.36  # estimated HORIZONTAL centre separation below which HOLD is forced (see sep_r_z_m)
    # Separation is an ellipsoid, (dxy/hard_sep_m)^2 + (dz/sep_r_z_m)^2 < 1: two drones 0.4 m apart vertically but on
    # the same column are a downwash breach, while side-by-side drones keep the old 0.36 m limit.
    sep_r_z_m: float = 0.50
    breach_land_after_s: float = 0.8  # separation still breached this long after HOLD -> LAND all
    coast_s: float = 0.30  # detection gap tolerated while the estimator coasts
    hold_gap_s: float = 0.70  # gap beyond which swarm HOLDs
    lost_gap_s: float = 1.20  # gap beyond which the drone is treated as blind -> LAND (that drone)
    max_sigma_m: float = 0.12  # sigma above which the drone is treated as degraded (HOLD)
    ctrl_max_sigma_m: float = 0.30  # sigma above which the controller is no longer given this drone (-> FALLBACK)
    area: tuple = (-2.78, 2.78, -2.78, 2.78)  # nominal operating area (x0,x1,y0,y1)
    z_range: tuple = (-0.10, 2.20)
    geofence_land_tol_m: float = 0.10  # outside area by more than this -> that drone LANDs
    geofence_kill_tol_m: float = 0.80  # outside area by more than this -> that drone DISARMed (flyaway)
    flyaway_dwell_s: float = 0.30  # the flyaway condition must persist (one bad estimate never kills a motor)
    kill_tilt_rad: float = math.radians(60.0)
    kill_tilt_dwell_s: float = 0.30  # tumbling, not a recoverable kick
    land_tilt_rad: float = math.radians(40.0)
    hold_tilt_rad: float = math.radians(25.0)  # far above the 12 deg command limit: HOLD swarm, clear the airspace
    ground_tilt_rad: float = math.radians(45.0)  # tilted this much while low -> crashed on the ground -> DISARM
    ground_tilt_z_m: float = 0.25
    ground_tilt_dwell_s: float = 0.30
    emergency_hold_s: float = 0.0  # controller tier-2 emergency -> HOLD immediately
    emergency_land_after_s: float = 2.0  # emergency persisting this long -> LAND all
    hold_timeout_s: float = 6.0  # HOLD that cannot clear within this long -> LAND all
    clear_dwell_s: float = 1.0  # all fault conditions clear for this long -> HOLD may be released
    # LAND descent: a reference height integrated at a sink rate that decays with height above the ground,
    #   v(h) = touchdown + (sink - touchdown) * (1 - exp(-h / slowdown_height))
    # fast high up, smoothly slowing to the touchdown speed at the ground (no bounce). See FaultSupervisor._land_ref.
    land_sink_mps: float = 0.25  # descent rate high above the ground
    land_touchdown_sink_mps: float = 0.08  # descent rate at contact
    land_slowdown_height_m: float = 0.25  # decay length: at this height the rate has dropped 63% of the way
    land_start_ramp_s: float = 0.8  # the sink rate fades in over this time (no velocity step when LAND starts)
    land_max_lead_m: float = 0.12  # the reference never runs further than this below the drone (no dive if it lags)
    # The reference stops below the ground so the drone is held down after contact. -0.04 let a light drone with excess
    # thrust float ~2 cm back up and drop when disarmed (0.68 m/s); -0.08 kept every drone on the ground.
    land_floor_z_m: float = -0.08
    blind_sink_mps: float = 0.18  # (legacy) open-loop sink for drones with no valid camera state
    touchdown_z_m: float = 0.06
    touchdown_speed_mps: float = 0.05  # must be below land_touchdown_sink_mps: never disarm while still descending
    touchdown_dwell_s: float = 0.40
    # 2026-12-04 (tag fwland, on request): 'firmware' = the Pluto firmware's own LAND logic (Magis command.cpp land() /
    # altitudehold.cpp), flown on the CAMERA estimate: a constant descent speed (firmware 0.75 m/s; here land_fw_descent_mps)
    # whose velocity target ramps in at land_fw_accel_mps2 (firmware ALT_VEL_ACCEL 1.5 m/s^2), no slow-down phase;
    # touchdown = from land_fw_touchdown_after_s after LAND began, camera vertical speed above land_fw_touchdown_vz_mps
    # (firmware: VelocityZ > -8 cm/s) -> disarm at once; added here: only below land_fw_touchdown_max_z_m (never in mid-air);
    # land_fw_timeout_s in LAND -> disarm (firmware 30 s). 'profile' = the height-shaped descent above (default until
    # 2026-12-04; 'firmware' is the default since then, on request, tag fwdefault).
    land_style: str = 'firmware'
    land_fw_descent_mps: float = 0.50
    land_fw_accel_mps2: float = 1.5
    land_fw_touchdown_after_s: float = 2.0
    land_fw_touchdown_vz_mps: float = -0.08
    land_fw_touchdown_max_z_m: float = 0.15
    land_fw_timeout_s: float = 30.0
    # ---- RC link ---------------------------------------------------------------------------------------------------
    # link_ok already means "no uplink acknowledgement for ~0.25 s" (executive / plant telemetry). Acting on it:
    # link_ok False this long -> NO_LINK (uncommandable obstacle), swarm HOLD. 0.30 s + the ~0.25 s inside link_ok
    # = ~0.55 s after the last delivered packet: shorter blips are only logged (MagisV2 replays the last sticks for
    # ~0.8 s, so the drone barely deviates, and a HOLD costs a re-plan), longer ones are acted on before the firmware
    # cuts to throttle 1200.
    link_loss_hold_s: float = 0.30
    link_loss_land_s: float = 1.00  # link still down -> that drone is in LAND whenever the link comes back
    # MagisV2 (PRIMUS_V5) MSP RX: the last sticks are kept ~0.5 s (signal timeout) + 0.3 s (invalid-pulse hold), then
    # roll/pitch/yaw 1500 and throttle 1200; the onboard LAND command follows after ~1.7 s. Used for the keep-out.
    link_last_cmd_hold_s: float = 0.80
    no_link_presumed_down_s: float = 20.0  # never heard again: presumed landed by its own failsafe (logged WARN)
    # ---- keep-out columns (drones the swarm cannot command) ----------------------------------------------------------
    keepout_base_m: float = 0.55  # blind / no-link / landing-in-fallback drone
    keepout_hold_m: float = 0.40  # a fallback drone holding in place (estimate briefly unusable)
    keepout_max_m: float = 1.20
    keepout_margin_m: float = 0.10
    keepout_growth_mps2: float = 0.15  # unknown residual acceleration of a braking blind drone (grows its column)
    fall_column_s: float = 1.5  # a drone disarmed in the air keeps a column this long (it falls straight down)
    land_column_min_xy_m: float = 0.45  # horizontal spacing between landing columns (no drone descends onto another)
    land_align_tol_m: float = 0.08
    land_align_timeout_s: float = 4.0
    area_inset_m: float = 0.20  # pushed references stay this far inside the operating area
    # ---- controller availability ---------------------------------------------------------------------------------
    block_hold_s: float = 0.50  # leaky blocked-time accumulator thresholds (replace the exact 25 / 100 tick counts)
    block_land_s: float = 2.00
    block_decay: float = 0.50  # while unblocked the accumulator drains at this fraction of real time (flapping escalates)
    # controller continuously blocked this long -> supervisor fallback RC for everyone. 1.50 -> 0.50 (2026-11-29, F2):
    # while blocked the controller only sends damped-hold RC; 1.5 s of that let a climbing drone overshoot. Per-drone
    # problems no longer block the controller (F1), so a whole-swarm block is a real controller failure.
    open_loop_max_s: float = 0.50
    # F1/F2: a drone the controller EXCLUDES (its own state / heading / geofence check failed) for this long goes to
    # supervisor fallback (FALLBACK_CTRL: the supervisor flies it, the controller keeps evaluating it in shadow) and
    # returns once the controller has flown it again for ctrl_recover_s.
    excluded_fallback_s: float = 0.06
    ctrl_recover_s: float = 0.30
    fallback_exit_s: float = 0.50  # a FALLBACK drone's estimate must stay usable this long before closed loop resumes
    # ---- estimate integrity --------------------------------------------------------------------------------------
    est_stale_s: float = 0.30  # estimate older than this (ROS receive age) -> treated as LOST
    jump_window_s: float = 0.30
    jump_m: float = 0.30  # estimate moved this much more than its own velocity predicted within jump_window_s
    jump_settle_s: float = 1.5  # a FALLBACK drone stays out of closed loop this long after its estimate jumped
    swap_match_m: float = 0.30  # ... and landed this close to where another drone was / is -> identity suspect
    swap_window_s: float = 2.0
    coincide_m: float = 0.12  # two estimates this close: two labels on one body
    level_tilt_rad: float = math.radians(15.0)  # below this over level_window_s the drone 'stayed level'
    level_window_s: float = 0.60
    frozen_repeats: int = 3  # identical consecutive camera fixes -> frozen camera frame (treated as no detection)
    frozen_eps_m: float = 1e-6
    # ---- tracking divergence (HOLD / LAND references are the supervisor's own) -------------------------------------
    diverge_err_m: float = 0.40
    diverge_growth_m: float = 0.05  # error grew by this over diverge_window_s
    diverge_window_s: float = 0.50
    diverge_dwell_s: float = 0.30
    diverge_safety_quiet_s: float = 1.5  # no divergence verdict while / shortly after the safety QP modifies commands
    # ---- thrust margin / altitude deficit (battery sag, weak motor) -------------------------------------------------
    thrust_margin_mps2: float = 0.30  # commanded vertical trim above its post-takeoff baseline (~3 % thrust)
    thrust_ema_tau_s: float = 3.0
    thrust_dwell_s: float = 1.0
    alt_deficit_m: float = 0.15
    alt_deficit_dwell_s: float = 1.5
    # 2026-12-04 (tag altdef, on request; live_20261204_003100: D3 0.16-0.24 m below a rising wave crest for ~1.8 s while
    # climbing at 0.15 m/s with throttle 20-42 counts UNDER its line -> landed the swarm, no thrust problem at all):
    # (1) the deficit only counts while the drone is really short of thrust: its commanded vertical acceleration is
    #     >= alt_deficit_cmd_az_mps2 (near the controller's +max_accel_z cap) OR it is not rising (vz < alt_deficit_rise_mps).
    #     Without a controller command the old rule applies (counts).
    # (2) fair timer: drains at the rate it fills (was 0.5x) and is cleared once the drone is within alt_deficit_clear_m.
    alt_deficit_cmd_az_mps2: float = 0.80
    alt_deficit_rise_mps: float = 0.05
    alt_deficit_clear_m: float = 0.08
    # ---- other telemetry -----------------------------------------------------------------------------------------
    batt_warn_v: float = 3.45  # per cell, loaded (Pluto is 1S)
    batt_land_v: float = 3.30
    batt_dwell_s: float = 2.0
    rtt_hold_s: float = 0.15
    rtt_land_s: float = 0.35
    rtt_dwell_s: float = 1.0
    clock_step_s: float = 0.020  # clock-sync offset changed by more than this in one update
    clock_skew_hold_s: float = 0.030  # offset moved this far from its value at take-off
    clock_skew_land_s: float = 0.080
    cam_drift_hold_m: float = 0.05  # fixed reference tag seen this far from its surveyed position
    cam_drift_land_m: float = 0.15
    # ---- mission-level watchdogs ---------------------------------------------------------------------------------
    acquire_timeout_s: float = 45.0  # cumulative ACQUIRE/RECOVERY time without reaching WAVE -> LAND (livelock)
    max_airborne_s: float = 420.0  # battery endurance guard
    min_flying: int | None = None  # None -> swarm_size.min_flying_drones(n) (4 for n >= 4)
    # ---- supervisor fallback RC (level attitude + vertical speed loop) ----------------------------------------------
    hover_rc: float = 1500.0  # nominal; learned per drone from the controller's throttle while it flies
    rc_per_mps2: float = 75.0
    rc_per_rad: float = 350.0
    roll_sign: float = 1.0
    pitch_sign: float = 1.0
    fb_sink_mps: float = 0.30
    fb_touchdown_sink_mps: float = 0.10
    fb_slowdown_h_m: float = 0.30
    fb_kv: float = 1.6  # vertical speed loop (1/s)
    fb_ki: float = 1.2  # vertical speed loop integral (1/s^2)
    fb_i_max: float = 0.50  # integral authority (m/s^2, ~5 % thrust)
    fb_kz: float = 1.0  # altitude hold loop (1/s) in fallback HOLD
    fb_kxy: float = 1.0  # horizontal position loop when the estimate is still trustworthy
    fb_kvxy: float = 1.6
    fb_acc_max: float = 0.60
    fb_tilt_max_rad: float = math.radians(10.0)
    fb_brake_mps2: float = 0.50  # open-loop brake of the last known velocity when the drone is blind
    fb_open_loop_rc: float = 22.0  # open-loop sink (RC counts below hover) when no height source exists
    fb_open_loop_sink_s: float = 1.0
    fb_hold_max_s: float = 3.0  # a FALLBACK-HOLD drone that does not recover in this time descends
    fb_ground_z_m: float = 0.08
    fb_ground_dwell_s: float = 0.50
    fb_stall_rc: float = 30.0  # commanding this far below hover while not moving vertically = on the ground
    fb_stall_s: float = 1.5
    fb_backstop_s: float = 10.0  # with a height source: disarm anyway this long after the profile should have ended
    baro_alpha: float = 0.35
    baro_beta: float = 0.06
    baro_stale_s: float = 0.30
    baro_mismatch_m: float = 0.25  # own baro vs camera estimate: beyond this the offset is not learned (logged)
    baro_touchdown_veto_m: float = 0.25  # estimate says 'on the ground' but own baro says higher: no disarm
    baro_veto_backstop_s: float = 2.0  # ... unless the baro has not moved for this long (then the baro is wrong)


# Controller exclusion reasons (core.SwarmController._drone_check / step) that leave the estimate AND heading usable:
# the supervisor fallback may then hold the drone's xy position closed loop (else it only brakes, level).
XY_SAFE_EXCLUSIONS = ('GEOFENCE_CURRENT', 'REFERENCE_STALE', 'REFERENCE_EXECUTION_TIME_MISMATCH', 'RC_SATURATION',
                      'ATTITUDE_LIMIT')


@dataclass
class FaultRecord:
    t: float
    drone: str | None
    kind: str
    severity: str  # INFO / WARN / HOLD / LAND / DISARM
    detail: str = ''


@dataclass
class SupervisorInput:
    t: float
    phase: str
    estimates: dict  # id -> FusedState (position, velocity, pos_sigma, status)
    last_detection_t: dict  # id -> time of last accepted camera detection (or None)
    controller_diag: dict | None = None  # SwarmController.step diagnostics (needs 'emergency','tier')
    attitude: dict | None = None  # id -> (roll_rad, pitch_rad) telemetry, optional
    link_ok: dict | None = None  # id -> bool, optional
    armed: dict | None = None  # id -> bool
    # ---- v5 (all optional) -----------------------------------------------------------------------------------------
    controller_ok: bool | None = None  # did the controller's LAST step produce commands? None = unknown
    controller_reason: str = ''
    controller_excluded: dict | None = None  # id -> reason the controller left that drone out of its last step (F1)
    commands: dict | None = None  # id -> commanded world acceleration [3] of the controller's last good step
    rc: dict | None = None  # id -> (roll, pitch, yaw, throttle) the controller last sent
    refs: dict | None = None  # id -> reference position [3] being flown (planner or supervisor)
    baro: dict | None = None  # id -> (t_sample, z_m) latest barometer sample from the drone's own telemetry
    detections: dict | None = None  # id -> (t_capture, position[3]) latest raw camera fix per marker label
    estimate_age_s: dict | None = None  # id -> age of the estimate message (ROS); > est_stale_s means LOST
    z_age_s: dict | None = None  # id -> age of the newest height measurement (camera or baro)
    battery_v: dict | None = None  # id -> volts per cell
    link_rtt_s: dict | None = None  # id -> measured command round-trip time
    clock_offset_s: float | None = None  # clock-sync offset estimate (GCS <-> drones)
    camera_ref_error_m: float | None = None  # fixed reference tag error (camera bumped / moved)
    yaw: dict | None = None  # id -> heading [rad] the controller flies with (fused); None/missing = 0 (sim)
    identity_suspects: list | None = None  # drones an external identity check (takeoff rise timing) flagged


@dataclass
class SupervisorDecision:
    swarm_mode: str
    drone_mode: dict
    overrides: dict  # id -> (pos[3], vel[3], acc[3]) for HOLD/LAND drones flown by the controller
    disarm: set
    controller_phase: str  # 'HOLD' | 'LAND' | phase passthrough
    new_faults: list
    resume_ok: bool = False
    # ---- v5 ------------------------------------------------------------------------------------------------------
    ctrl_ids: list = field(default_factory=list)  # drones the closed-loop controller must command (ONLY these)
    fallback_rc: dict = field(default_factory=dict)  # id -> (roll, pitch, yaw, throttle): send INSTEAD of controller RC
    authority: dict = field(default_factory=dict)  # id -> CLOSED_LOOP / FALLBACK / FALLBACK_CTRL / NO_LINK / OFF
    actions: dict = field(default_factory=dict)  # id -> CLOSED_LOOP / FALLBACK_HOLD / FALLBACK_DESCEND / NO_LINK / OFF
    keepout: dict = field(default_factory=dict)  # id -> (x, y, radius) vertical keep-out columns
    state_remap: dict = field(default_factory=dict)  # radio id -> estimate id to use for it (identity swap)
    heartbeat: int = 0


class _Lost:
    """Stand-in for a missing / non-finite estimate."""

    def __init__(self, drone_id, position=None, velocity=None):
        self.drone_id = drone_id
        self.position = np.array(position if position is not None else (0.0, 0.0, 0.0), float)
        self.velocity = np.array(velocity if velocity is not None else (0.0, 0.0, 0.0), float)
        self.pos_sigma = np.full(3, 9.9)
        self.status = 'LOST'
        self.raw = None


class _Baro:
    """Alpha-beta filter on the drone's own barometer + its offset to the camera frame (learned while healthy).

    Independent of the fusion on purpose: a FALLBACK drone (blind, or with a swapped marker) still has a correct
    height rate from its own sensor, because the baro sample arrives over that drone's own link."""

    def __init__(self):
        self.t = None
        self.z = 0.0
        self.vz = 0.0
        self.offset = None  # baro - camera-frame z

    def add(self, ts, z, alpha, beta):
        if not math.isfinite(z) or not math.isfinite(ts):
            return
        if self.t is None:
            self.t, self.z, self.vz = ts, z, 0.0
            return
        dt = ts - self.t
        if dt <= 1e-4:
            return
        dt = min(dt, 0.5)
        zp = self.z + self.vz * dt
        r = z - zp
        self.z = zp + alpha * r
        self.vz = self.vz + beta / dt * r
        self.t = ts

    def learn(self, z_cam, rate):
        if self.t is None:
            return
        d = self.z - z_cam
        self.offset = d if self.offset is None else self.offset + rate * (d - self.offset)

    def height(self, now, stale):
        if self.t is None or self.offset is None or now - self.t > stale:
            return None
        return self.z - self.offset, self.vz


class FaultSupervisor:
    def __init__(self, ids, cfg: SupervisorConfig | None = None):
        self.cfg = cfg or SupervisorConfig()
        self.ids = list(ids)
        self.mode = {d: 'NOMINAL' for d in self.ids}
        self.swarm_mode = 'CONTINUE'
        self.hold_ref = {}
        self.land_xy = {}
        self.land_z_ref = {}
        self._land_t0 = {}
        self._land_last = {}
        self._land_align_t0 = {}
        self._land_start = {}   # when the drone entered LAND (firmware-style touchdown / timeout; not reset by a rebase)
        self.faults = []
        self._latched = set()
        self._emerg_since = None
        self._breach_since = None
        self._hold_since = None
        self._clear_since = None
        self._touch_since = {}
        self.disarmed = set()
        self.landed = set()
        self.stats = {'hold_events': 0, 'land_events': 0, 'disarm_events': 0, 'fallback_events': 0,
                      'internal_errors': 0}
        # ---- v5 state ---------------------------------------------------------------------------------------------
        self.heartbeat = 0
        self.auth = {d: 'CLOSED_LOOP' for d in self.ids}
        self.remap = {}  # radio id -> estimate id
        self.suspect = {}  # radio id -> (t, kind, partner)
        self._last_t = None
        self._was_armed = {d: False for d in self.ids}
        self._air_disarm = {}  # id -> (t, x, y) disarmed in the air: fall column
        self._good = {}  # id -> (t, pos, vel) last trustworthy estimate
        self._pre_jump = {}  # id -> (t, pos) good position just before its last jump
        self._hist = {d: deque() for d in self.ids}  # (t, pos, vel)
        self._link_down_since = {}
        self._no_link_t0 = {}
        self._kill_tilt_since = {}
        self._ground_tilt_since = {}
        self._flyaway_since = {}
        self._fb = {}  # id -> fallback bookkeeping
        self._baro = {d: _Baro() for d in self.ids}
        self._hover = {d: self.cfg.hover_rc for d in self.ids}
        self._det = {d: {'t': None, 'p': None, 'repeats': 0, 'last_change': None} for d in self.ids}
        self._block_acc = 0.0
        self._block_since = None
        self._ok_since = None
        self._ctrl_unavailable = False
        self._excl_since = {}  # id -> first tick the controller excluded it (F1)
        self._excl_active = {}  # id -> reason: flown by the supervisor fallback until the controller includes it again
        self._incl_since = {}  # id -> first tick the controller flew it again while in _excl_active
        self._err_hist = {d: deque() for d in self.ids}
        self._diverge_since = {}
        self._ref_changed_t = {}
        self._diverged = set()
        self._az_ema = {}
        self._az_base = {}
        self._thrust_since = {}
        self._deficit_acc = {d: 0.0 for d in self.ids}
        self._batt = {}
        self._batt_since = {}
        self._rtt_since = {}
        self._clock0 = None
        self._clock_prev = None
        self._acq_time = 0.0
        self._airborne_since = None
        self._swarm_land_pending = None
        self._usable_since = {}
        self._baro_ground = {}
        self._veto_still = {}
        self._safety_active_t = -1e9
        self._tilt_hist = {d: deque() for d in self.ids}  # (t, tilt): was a jump physical (tilted) or a label error?

    # ------------------------------------------------------------------ helpers
    # Records an event record to the latched fault history list.
    def _log(self, t, drone, kind, sev, detail=''):
        key = (drone, kind)
        rec = FaultRecord(t, drone, kind, sev, detail)
        if key not in self._latched:
            self._latched.add(key)
            self.faults.append(rec)
            return rec
        return None

    def _unlatch(self, drone, kind):
        self._latched.discard((drone, kind))

    # Returns list of active drone IDs that have not been disarmed.
    def _flying(self):
        return [d for d in self.ids if self.mode[d] not in ('DISARMED',)]

    # Freezes the current estimated 3D position of drone d as a stationary hold setpoint.
    def _freeze(self, d, est):
        self.hold_ref[d] = np.array(est.position, float).copy()
        self._ref_changed_t[d] = self._last_t if self._last_t is not None else 0.0

    # Transitions drone d into HOLD mode and freezes its reference position.
    def _to_hold(self, t, d, est):
        if self.mode[d] == 'NOMINAL':
            self.mode[d] = 'HOLD'
            self._freeze(d, est)

    # Transitions drone d into LAND mode with vertical descent trajectory.
    def _to_land(self, t, d, est):
        if self.mode[d] in ('NOMINAL', 'HOLD'):
            self.mode[d] = 'LAND'
            self.land_xy[d] = np.array(est.position[:2], float).copy()
            self.land_z_ref[d] = float(est.position[2])
            self._land_t0[d] = t
            self._land_start[d] = t
            self._land_align_t0[d] = t
            self._land_last[d] = (t, 0.0)  # (time, sink rate) of the previous reference update
            self._ref_changed_t[d] = t
            self.stats['land_events'] += 1

    def _rebase(self, t, d, est):
        """Soft catch: a drone that returns to closed-loop control starts from where it IS, never lunges back."""
        p = np.array(est.position, float)
        self.hold_ref[d] = p.copy()
        if self.mode[d] == 'LAND':
            self.land_xy[d] = p[:2].copy()
            self.land_z_ref[d] = float(p[2])
            self._land_t0[d] = t
            self._land_align_t0[d] = t
            self._land_last[d] = (t, 0.0)
        self._ref_changed_t[d] = t
        self._err_hist[d].clear()
        self._diverge_since.pop(d, None)

    # Smooth LAND reference: integrate the height at a sink rate that decays exponentially near the ground.
    def _land_ref(self, t, d, z_est, hold=False):
        """(z_ref, vz_ref, az_ref) for a landing drone.

        v(h) = v_td + (v_sink - v_td) * (1 - exp(-h / h0)), h = reference height above ground: fast high up, smoothly
        slowing to v_td at contact. The rate fades in over land_start_ramp_s (smoothstep) so LAND never starts with a
        velocity step, and the reference is kept within land_max_lead_m of the drone so a lagging drone is never
        dragged into a dive (the old reference sat 0.35 m below the drone, so the PID always descended at max speed).
        hold=True keeps the height (the drone is still moving sideways out of a keep-out column / onto its landing
        column) and restarts the fade-in, so the descent begins smoothly once it is aligned.
        """
        c = self.cfg
        t_prev, v_prev = self._land_last.get(d, (t, 0.0))
        dt = min(max(t - t_prev, 0.0), 0.1)
        zr = self.land_z_ref[d]
        if hold:
            self._land_t0[d] = t
            self._land_last[d] = (t, 0.0)
            return zr, 0.0, 0.0
        if c.land_style == 'firmware':
            # firmware LAND: constant descent speed, velocity target slewed at land_fw_accel_mps2, no slow-down phase;
            # the reference stops at land_floor_z_m (holds the drone down until the touchdown disarm)
            v = min(c.land_fw_descent_mps, v_prev + c.land_fw_accel_mps2 * dt)
            zr = max(zr - v * dt, c.land_floor_z_m)
            if zr <= c.land_floor_z_m:
                v = 0.0
            zr = max(zr, z_est - c.land_max_lead_m)  # never far below a lagging drone
            self.land_z_ref[d] = zr
            self._land_last[d] = (t, v)
            a = -(v - v_prev) / dt if dt > 0 else 0.0
            return zr, -v, float(np.clip(a, -c.land_fw_accel_mps2, c.land_fw_accel_mps2))
        h = max(zr, 0.0)
        u = min(max((t - self._land_t0.get(d, t)) / max(c.land_start_ramp_s, 1e-6), 0.0), 1.0)
        fade = u * u * (3 - 2 * u)
        v = fade * (c.land_touchdown_sink_mps + (c.land_sink_mps - c.land_touchdown_sink_mps)
                    * (1.0 - math.exp(-h / c.land_slowdown_height_m)))
        # taper into the floor over its last 3 cm (no velocity step when the reference stops)
        v = min(v, max(zr - c.land_floor_z_m, 0.0) * c.land_touchdown_sink_mps / 0.03)
        zr = max(zr - v * dt, c.land_floor_z_m)
        zr = max(zr, z_est - c.land_max_lead_m)  # never far below a lagging drone
        self.land_z_ref[d] = zr
        self._land_last[d] = (t, v)
        a = -(v - v_prev) / dt if dt > 0 else 0.0  # d(-v)/dt: positive while the descent slows down
        return zr, -v, float(np.clip(a, -1.0, 1.0))

    # ------------------------------------------------------------------ input conditioning
    def _estimates(self, inp):
        """Remapped, sanitised estimates: every id gets an object; missing / non-finite / stale ones are LOST."""
        c = self.cfg
        out = {}
        raw = inp.estimates or {}
        for d in self.ids:
            src = self.remap.get(d, d)
            e = raw.get(src)
            ok = e is not None
            if ok:
                try:
                    p = np.asarray(e.position, float)
                    v = np.asarray(e.velocity, float)
                    s = np.asarray(e.pos_sigma, float)
                    ok = p.shape == (3,) and v.shape == (3,) and bool(np.all(np.isfinite(p))) and bool(
                        np.all(np.isfinite(v))) and bool(np.all(np.isfinite(s)))
                except (AttributeError, TypeError, ValueError):
                    ok = False
            if ok and inp.estimate_age_s is not None:
                age = inp.estimate_age_s.get(src)
                if age is not None and age > c.est_stale_s:
                    ok = False
            if ok:
                out[d] = e
            else:
                g = self._good.get(d)
                out[d] = _Lost(d, g[1] if g else None, None)
        return out

    def _gap(self, t, d, inp):
        """Detection gap; a frozen (bit-identical, repeating) camera fix counts as no detection."""
        src = self.remap.get(d, d)
        last = inp.last_detection_t.get(src) if inp.last_detection_t else None
        st = self._det.get(src)
        if st is not None and st['repeats'] >= self.cfg.frozen_repeats - 1 and st['last_change'] is not None:
            last = st['last_change'] if last is None else min(last, st['last_change'])
        return math.inf if last is None else t - last

    def _update_detections(self, t, inp, note):
        if not inp.detections:
            return
        c = self.cfg
        for d, x in inp.detections.items():
            st = self._det.get(d)
            if st is None or x is None:
                continue
            try:
                ts, p = float(x[0]), np.asarray(x[1], float)
            except (TypeError, ValueError, IndexError):
                continue
            if st['t'] is not None and ts == st['t']:
                continue  # same fix as before (no new frame)
            if st['p'] is not None and float(np.max(np.abs(p - st['p']))) < c.frozen_eps_m:
                st['repeats'] += 1
                if st['repeats'] == c.frozen_repeats - 1:
                    note(self._log(t, d, 'CAMERA_FRAME_FROZEN', 'HOLD',
                                   f'{c.frozen_repeats} bit-identical fixes: treated as no detection'))
            else:
                if st['repeats'] >= c.frozen_repeats - 1:
                    self._unlatch(d, 'CAMERA_FRAME_FROZEN')
                st['repeats'] = 0
                st['last_change'] = ts
            st['t'], st['p'] = ts, p

    def _z_source(self, t, d, e, inp):
        """(z, vz) for the vertical fallback loop, or None. Own baro first, then a fresh fused height."""
        c = self.cfg
        b = self._baro[d].height(t, c.baro_stale_s)
        if b is not None:
            return b
        if d in self.suspect:
            return None
        za = None
        if inp.z_age_s is not None:
            za = inp.z_age_s.get(self.remap.get(d, d))
        else:
            fr = getattr(getattr(e, 'raw', None), 'freshness', None)
            if isinstance(fr, dict):
                za = min((fr[k] for k in ('cam1', 'cam2', 'baro') if k in fr), default=None)
        if za is not None and za <= c.baro_stale_s and not isinstance(e, _Lost):
            return float(e.position[2]), float(e.velocity[2])
        return None

    # ------------------------------------------------------------------ main
    # Evaluates swarm safety rules and returns supervisory decisions. Never raises.
    def update(self, inp: SupervisorInput) -> SupervisorDecision:
        try:
            return self._update(inp)
        except Exception as ex:  # noqa: BLE001  - a supervisor bug must never take the safety layer down
            return self._internal_failure(inp, ex)

    def _update(self, inp: SupervisorInput) -> SupervisorDecision:
        c = self.cfg
        t = float(inp.t)
        dt = 0.0 if self._last_t is None else min(max(t - self._last_t, 0.0), 0.2)
        self._last_t = t
        self.heartbeat += 1
        new = []

        def note(r):
            if r:
                new.append(r)

        armed_in = inp.armed or {}
        # ---- external disarm (firmware crash detection, pilot) --------------------------------------------------
        for d in self.ids:
            a = armed_in.get(d) if inp.armed is not None else None
            if a:
                self._was_armed[d] = True
            elif a is False and self._was_armed[d] and self.mode[d] != 'DISARMED':
                g = self._good.get(d)
                self.mode[d] = 'DISARMED'
                self.disarmed.add(d)
                self.stats['disarm_events'] += 1
                if g is not None and g[1][2] > 0.15:
                    self._air_disarm[d] = (t, float(g[1][0]), float(g[1][1]))
                note(self._log(t, d, 'EXTERNAL_DISARM', 'WARN', 'drone reports disarmed (firmware / pilot)'))
        if inp.attitude:
            for d, a in inp.attitude.items():
                if d in self._tilt_hist and a is not None:
                    try:
                        tl = max(abs(float(a[0])), abs(float(a[1])))
                    except (TypeError, ValueError, IndexError):
                        continue
                    if math.isfinite(tl):
                        self._tilt_hist[d].append((t, tl))
        for d in self.ids:
            th = self._tilt_hist[d]
            while th and t - th[0][0] > c.level_window_s:
                th.popleft()
        est = self._estimates(inp)
        flying = [d for d in self.ids if self.mode[d] != 'DISARMED' and (inp.armed is None or armed_in.get(d, True))]
        in_flight_phase = inp.phase in FLIGHT_PHASES
        if flying and in_flight_phase:
            self._airborne_since = self._airborne_since if self._airborne_since is not None else t
        # ---- side channels ---------------------------------------------------------------------------------------
        self._update_detections(t, inp, note)
        if inp.baro:
            for d, x in inp.baro.items():
                if d in self._baro and x is not None:
                    try:
                        self._baro[d].add(float(x[0]), float(x[1]), c.baro_alpha, c.baro_beta)
                    except (TypeError, ValueError, IndexError):
                        pass
        hold_trigger, land_trigger, kill_trigger, fallback_need = [], [], [], {}
        swarm_land_reason = None
        # ---- perception: gap, status, sigma -------------------------------------------------------------------------
        blind = {}
        for d in flying:
            e = est[d]
            gap = self._gap(t, d, inp)
            sig = float(np.max(e.pos_sigma))
            lost = isinstance(e, _Lost) or e.status == 'LOST' or gap > c.lost_gap_s
            blind[d] = lost
            if lost:
                land_trigger.append(d)
                fallback_need[d] = 'BLIND'
                note(self._log(t, d, 'PERCEPTION_LOST', 'LAND', f'gap={gap:.2f}s status={e.status}'))
            elif gap > c.hold_gap_s or e.status == 'DEGRADED':
                hold_trigger.append(d)
                note(self._log(t, d, 'PERCEPTION_GAP', 'HOLD', f'gap={gap:.2f}s status={e.status}'))
            elif gap > c.coast_s:
                note(self._log(t, d, 'PERCEPTION_COAST', 'WARN', f'gap={gap:.2f}s'))
            elif sig > c.max_sigma_m:
                hold_trigger.append(d)
                note(self._log(t, d, 'SIGMA_HIGH', 'HOLD', f'sigma={sig:.3f}'))
            if not lost and (e.status not in USABLE_STATUS or sig > c.ctrl_max_sigma_m):
                fallback_need.setdefault(d, 'ESTIMATE_UNUSABLE')  # the controller would refuse it (and block all)
            elif not lost and self.auth.get(d) == 'FALLBACK' and d in self._pre_jump and \
                    t - self._pre_jump[d][0] < c.jump_settle_s:
                fallback_need.setdefault(d, 'ESTIMATE_UNSETTLED')  # never re-base onto a still-biased estimate
        # ---- estimate integrity: jumps, identity swap, two labels on one body -------------------------------------------
        self._integrity(t, flying, est, blind, hold_trigger, land_trigger, fallback_need, note)
        for d in (inp.identity_suspects or []):
            if d in self.mode and self.mode[d] != 'DISARMED' and d not in self.suspect and d not in self.remap:
                self.suspect[d] = (t, 'IDENTITY_CHECK', None)
                note(self._log(t, d, 'IDENTITY_CHECK_FAILED', 'LAND',
                               'takeoff identity check: its marker did not rise when it was commanded'))
        for d in list(self.suspect):
            if d in flying:
                fallback_need.setdefault(d, 'IDENTITY_SUSPECT')
                land_trigger.append(d)
        # learn baro offsets / last good state only from trustworthy estimates (never inside a jump window)
        for d in flying:
            e = est[d]
            jumped = d in self._pre_jump and t - self._pre_jump[d][0] <= c.swap_window_s
            if not blind[d] and d not in self.suspect and not jumped and e.status in USABLE_STATUS and float(
                    np.max(e.pos_sigma)) <= c.max_sigma_m:
                self._good[d] = (t, np.array(e.position, float).copy(), np.array(e.velocity, float).copy())
                bb = self._baro[d]
                mism = None if bb.offset is None or bb.t is None else (bb.z - bb.offset) - float(e.position[2])
                if mism is not None and abs(mism) > c.baro_mismatch_m:
                    note(self._log(t, d, 'ESTIMATE_BARO_MISMATCH', 'WARN',
                                   f'own baro says {mism:+.2f} m vs the camera estimate (identity / baro fault)'))
                elif e.status == 'TRACKING':
                    bb.learn(float(e.position[2]), 0.02 if bb.offset is not None else 1.0)
        # ---- geofence (estimated, trustworthy only) -------------------------------------------------------------------
        x0, x1, y0, y1 = c.area
        zlo, zhi = c.z_range
        for d in flying:
            if blind[d] or d in self.suspect:
                self._flyaway_since.pop(d, None)
                continue
            x, y, z = (float(v) for v in est[d].position)
            out = max(x0 - x, x - x1, y0 - y, y - y1, 0.0)
            if (out > c.geofence_kill_tol_m or z > zhi + 0.5) and est[d].status in USABLE_STATUS:
                self._flyaway_since.setdefault(d, t)
                land_trigger.append(d)
                if t - self._flyaway_since[d] >= c.flyaway_dwell_s:
                    kill_trigger.append(d)
                    note(self._log(t, d, 'FLYAWAY', 'DISARM', f'outside by {out:.2f} m z={z:.2f}'))
                continue
            self._flyaway_since.pop(d, None)
            if out > c.geofence_land_tol_m or z > zhi or (z < zlo and self.mode[d] != 'LAND'):
                land_trigger.append(d)
                note(self._log(t, d, 'GEOFENCE', 'LAND', f'outside by {out:.2f} m z={z:.2f}'))
        # ---- attitude telemetry ---------------------------------------------------------------------------------------
        if inp.attitude:
            for d in flying:
                a = inp.attitude.get(d)
                if a is None:
                    continue
                try:
                    tilt = max(abs(float(a[0])), abs(float(a[1])))
                except (TypeError, ValueError, IndexError):
                    continue
                if not math.isfinite(tilt):
                    continue
                z_here = self._height_hint(t, d, est[d], blind[d])
                low = z_here is not None and z_here < c.ground_tilt_z_m
                if tilt > c.ground_tilt_rad and low:
                    self._ground_tilt_since.setdefault(d, t)
                    if t - self._ground_tilt_since[d] >= c.ground_tilt_dwell_s:
                        kill_trigger.append(d)
                        note(self._log(t, d, 'CRASHED_ON_GROUND', 'DISARM',
                                       f'tilt={math.degrees(tilt):.0f} deg at z~{z_here:.2f} m'))
                else:
                    self._ground_tilt_since.pop(d, None)
                if tilt > c.kill_tilt_rad:
                    self._kill_tilt_since.setdefault(d, t)
                    land_trigger.append(d)
                    if t - self._kill_tilt_since[d] >= c.kill_tilt_dwell_s:
                        kill_trigger.append(d)
                        note(self._log(t, d, 'EXTREME_TILT', 'DISARM', f'tilt={math.degrees(tilt):.0f} deg'))
                    continue
                self._kill_tilt_since.pop(d, None)
                if tilt > c.land_tilt_rad:
                    land_trigger.append(d)
                    note(self._log(t, d, 'HIGH_TILT', 'LAND', f'tilt={math.degrees(tilt):.0f} deg'))
                elif tilt > c.hold_tilt_rad:
                    hold_trigger.append(d)
                    note(self._log(t, d, 'TILT_WARNING', 'HOLD', f'tilt={math.degrees(tilt):.0f} deg'))
        # ---- RC link ----------------------------------------------------------------------------------------------------
        no_link = set()
        if inp.link_ok:
            for d in flying:
                ok = inp.link_ok.get(d)
                if ok is False:
                    self._link_down_since.setdefault(d, t)
                    down = t - self._link_down_since[d]
                    note(self._log(t, d, 'RC_LINK_GLITCH', 'WARN', 'uplink not acknowledged'))
                    if down >= c.link_loss_hold_s:
                        no_link.add(d)
                        hold_trigger.append(d)
                        self._no_link_t0.setdefault(d, t)
                        note(self._log(t, d, 'RC_LINK_LOSS', 'HOLD',
                                       'uncommandable: its own RC-loss failsafe flies it; others keep clear'))
                    if down >= c.link_loss_land_s:
                        land_trigger.append(d)
                        note(self._log(t, d, 'RC_LINK_LOSS_PERSISTS', 'LAND', f'down {down:.2f}s'))
                    if down >= c.no_link_presumed_down_s:
                        kill_trigger.append(d)
                        note(self._log(t, d, 'NO_LINK_PRESUMED_LANDED', 'WARN',
                                       'link never returned: presumed landed by the airframe failsafe'))
                elif ok is True and d in self._link_down_since:
                    self._link_down_since.pop(d, None)
                    self._no_link_t0.pop(d, None)
                    note(self._log(t, d, 'RC_LINK_RESTORED', 'INFO', ''))
                    self._unlatch(d, 'RC_LINK_RESTORED')
                    self._unlatch(d, 'RC_LINK_GLITCH')
        # ---- RTT / battery ------------------------------------------------------------------------------------------------
        self._telemetry_monitors(t, dt, flying, inp, hold_trigger, land_trigger, note)
        # ---- controller availability (leaky accumulator with hysteresis) --------------------------------------------------
        airborne_phase = bool(flying) and in_flight_phase
        if inp.controller_ok is not None and airborne_phase:
            if not inp.controller_ok:
                self._block_acc += dt
                self._block_since = self._block_since if self._block_since is not None else t
                self._ok_since = None
            else:
                self._block_acc = max(0.0, self._block_acc - c.block_decay * dt)
                self._block_since = None
                self._ok_since = self._ok_since if self._ok_since is not None else t
            if self._block_acc >= c.block_hold_s:
                hold_trigger.extend(flying)
                note(self._log(t, None, 'CONTROLLER_BLOCKED', 'HOLD', inp.controller_reason))
            if self._block_acc >= c.block_land_s:
                swarm_land_reason = swarm_land_reason or f'controller blocked persists ({inp.controller_reason})'
            if self._block_since is not None and t - self._block_since >= c.open_loop_max_s:
                if not self._ctrl_unavailable:
                    note(self._log(t, None, 'OPEN_LOOP_TIME_LIMIT', 'LAND',
                                   f'controller blocked {t - self._block_since:.1f}s: supervisor fallback RC'))
                self._ctrl_unavailable = True
            elif self._ctrl_unavailable and self._ok_since is not None and t - self._ok_since >= c.ctrl_recover_s:
                self._ctrl_unavailable = False
                self._unlatch(None, 'OPEN_LOOP_TIME_LIMIT')
                note(self._log(t, None, 'CONTROLLER_RECOVERED', 'INFO', ''))
                self._unlatch(None, 'CONTROLLER_RECOVERED')
                for d in flying:
                    if self.auth.get(d) == 'FALLBACK_CTRL':
                        self._rebase(t, d, est[d])
        # ---- per-drone controller exclusion (F1/F2) ------------------------------------------------------------------------
        excl = inp.controller_excluded or {}
        for d in self.ids:
            if airborne_phase and d in flying and d in excl:
                self._excl_since.setdefault(d, t)
                self._incl_since.pop(d, None)
                if d not in self._excl_active and t - self._excl_since[d] >= c.excluded_fallback_s:
                    self._excl_active[d] = str(excl[d])
                    note(self._log(t, d, 'CONTROLLER_EXCLUDED', 'WARN',
                                   f'{excl[d]}: supervisor fallback RC, the other drones stay under the controller'))
            else:
                self._excl_since.pop(d, None)
                if d in self._excl_active:
                    if d not in flying or not airborne_phase:
                        self._excl_active.pop(d, None)
                        self._incl_since.pop(d, None)
                    elif t - self._incl_since.setdefault(d, t) >= c.ctrl_recover_s:
                        note(self._log(t, d, 'CONTROLLER_INCLUDED', 'INFO',
                                       f'controller flies it again (was {self._excl_active[d]})'))
                        self._excl_active.pop(d, None)
                        self._incl_since.pop(d, None)
                        self._unlatch(d, 'CONTROLLER_EXCLUDED')
                        self._unlatch(d, 'CONTROLLER_INCLUDED')
        # ---- thrust margin / altitude deficit (battery sag, weak motor) -------------------------------------------------
        self._thrust_monitor(t, dt, flying, est, blind, inp, land_trigger, note)
        # ---- tracking divergence on the supervisor's own references -------------------------------------------------------
        for d in flying:
            if d in self._diverged:
                fallback_need.setdefault(d, 'DIVERGING')
                land_trigger.append(d)
        # ---- separation (ellipsoid, every drone with a usable estimate) --------------------------------------------------
        breach = False
        fl = [d for d in flying if not blind[d] and d not in self.suspect and d not in kill_trigger]
        for i, a in enumerate(fl):
            for b in fl[i + 1:]:
                dpos = np.asarray(est[a].position, float) - np.asarray(est[b].position, float)
                dxy = float(np.hypot(dpos[0], dpos[1]))
                q = (dxy / c.hard_sep_m) ** 2 + (float(dpos[2]) / c.sep_r_z_m) ** 2
                if q < 1.0:
                    breach = True
                    hold_trigger.extend([a, b])
                    note(self._log(t, a, 'SEPARATION_BREACH', 'HOLD',
                                   f'{a}/{b} dxy={dxy:.3f} dz={float(dpos[2]):.3f} (ellipsoid {c.hard_sep_m}/{c.sep_r_z_m})'))
        if breach:
            self._breach_since = self._breach_since if self._breach_since is not None else t
        else:
            self._breach_since = None
        # ---- controller emergency ----------------------------------------------------------------------------------------
        dg = inp.controller_diag or {}
        if dg.get('modified_by_safety') or dg.get('emergency') or (dg.get('tier') or 0) > 0:
            self._safety_active_t = t  # the safety QP is moving drones on purpose: not a tracking divergence
        emerg = bool(inp.controller_diag and inp.controller_diag.get('emergency'))
        if emerg:
            self._emerg_since = self._emerg_since if self._emerg_since is not None else t
            note(self._log(t, None, 'CONTROLLER_EMERGENCY', 'HOLD', 'tier-2 best-effort separation command'))
            hold_trigger.extend(flying)
        else:
            self._emerg_since = None
        # ---- swarm-level watchdogs -----------------------------------------------------------------------------------------
        r = self._swarm_watchdogs(t, dt, flying, inp, hold_trigger, note)
        swarm_land_reason = swarm_land_reason or r
        # ---- apply drone-level escalation ----------------------------------------------------------------------------------
        for d in set(kill_trigger):
            if d not in self.disarmed:
                self.disarmed.add(d)
                self.mode[d] = 'DISARMED'
                self.stats['disarm_events'] += 1
                z_here = self._height_hint(t, d, est[d], blind.get(d, True))
                if z_here is None or z_here > 0.15:
                    p = self._good.get(d, (t, np.array(est[d].position, float)))[1]
                    self._air_disarm[d] = (t, float(p[0]), float(p[1]))
        for d in set(land_trigger):
            if self.mode[d] in ('NOMINAL', 'HOLD'):
                self._to_land(t, d, self._good_or_est(d, est[d]))
        any_trigger = bool(hold_trigger or land_trigger or kill_trigger)
        if any_trigger and self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = None
            self.stats['hold_events'] += 1
        if self.swarm_mode == 'HOLD':
            for d in [x for x in self.ids if self.mode[x] == 'NOMINAL']:
                self._to_hold(t, d, est[d])
            if any_trigger:
                self._clear_since = None
            else:
                self._clear_since = self._clear_since if self._clear_since is not None else t
        # ---- escalation to swarm LAND -------------------------------------------------------------------------------------
        esc = swarm_land_reason
        if self._breach_since is not None and t - self._breach_since > c.breach_land_after_s:
            esc = 'separation breach persists'
        if self._emerg_since is not None and t - self._emerg_since > c.emergency_land_after_s:
            esc = 'controller emergency persists'
        if self.swarm_mode == 'HOLD' and self._hold_since is not None and t - self._hold_since > c.hold_timeout_s:
            esc = 'hold timeout'
        need = c.min_flying if c.min_flying is not None else min_flying_drones(len(self.ids))
        if (
            sum(1 for d in self.ids if self.mode[d] in ('LAND', 'DISARMED')) > len(self.ids) - need
            and self.swarm_mode != 'LAND'
        ):
            esc = f'fewer than {need} drones remain flying'
        if esc and self.swarm_mode != 'LAND':
            self.swarm_mode = 'LAND'
            note(self._log(t, None, 'SWARM_LAND', 'LAND', esc))
            for d in [x for x in self.ids if self.mode[x] in ('NOMINAL', 'HOLD')]:
                self._to_land(t, d, est[d])
        # ---- authority ------------------------------------------------------------------------------------------------------
        flying = [d for d in flying if self.mode[d] != 'DISARMED']
        for d in self.ids:
            prev = self.auth.get(d, 'CLOSED_LOOP')
            if self.mode[d] == 'DISARMED':
                new_auth = 'OFF'
            elif d not in flying:
                new_auth = 'CLOSED_LOOP'  # on the ground, not yet armed
            elif d in no_link:
                new_auth = 'NO_LINK'
            elif d in fallback_need:
                new_auth = 'FALLBACK'
                self._usable_since.pop(d, None)
            elif prev == 'FALLBACK' and t - self._usable_since.setdefault(d, t) < c.fallback_exit_s:
                new_auth = 'FALLBACK'  # hysteresis: the estimate must stay usable a while before closed loop resumes
            elif self._ctrl_unavailable or d in self._excl_active:
                new_auth = 'FALLBACK_CTRL'
            else:
                new_auth = 'CLOSED_LOOP'
            if new_auth != prev:
                if new_auth in ('FALLBACK', 'FALLBACK_CTRL'):
                    why = fallback_need.get(d) or ('CONTROLLER_UNAVAILABLE' if self._ctrl_unavailable or
                                                   d not in self._excl_active else 'CTRL_EXCLUDED')
                    self._enter_fallback(t, d, est[d], why, inp)
                    if why == 'CTRL_EXCLUDED':
                        # horizontal closed loop only if the exclusion is not about the heading / the estimate itself
                        # (a stale yaw would rotate the xy command the wrong way: forward runaway)
                        self._fb[d]['xy_ok'] = str(self._excl_active.get(d, '')).startswith(XY_SAFE_EXCLUSIONS)
                    self.stats['fallback_events'] += 1
                    note(self._log(t, d, 'FALLBACK_' + why, 'WARN',
                                   'supervisor level + vertical-speed RC' +
                                   ('; controller keeps it in shadow' if new_auth == 'FALLBACK_CTRL' else
                                    '; removed from the controller')))
                if new_auth == 'CLOSED_LOOP' and prev in ('FALLBACK', 'FALLBACK_CTRL', 'NO_LINK'):
                    self._rebase(t, d, est[d])
                    self._fb.pop(d, None)
                    note(self._log(t, d, 'BACK_TO_CLOSED_LOOP', 'INFO', f'from {prev}, references re-based'))
                    self._unlatch(d, 'BACK_TO_CLOSED_LOOP')
                    for k in list(self._latched):
                        if k[0] == d and k[1].startswith('FALLBACK_'):
                            self._latched.discard(k)
            self.auth[d] = new_auth
        # ---- landing / touchdown --------------------------------------------------------------------------------------------
        for d in self.ids:
            if self.mode[d] != 'LAND' or self.auth[d] != 'CLOSED_LOOP':
                self._touch_since.pop(d, None)
                continue
            e = est[d]
            z = float(e.position[2])
            if c.land_style == 'firmware':
                t_land = t - self._land_start.setdefault(d, t)
                if t_land >= c.land_fw_timeout_s:
                    self._disarm_landed(t, d, f'LAND timeout {c.land_fw_timeout_s:g} s (firmware rule), z={z:.3f}', note)
                    continue
                # firmware: stopped descending (vz > -0.08 m/s) from 2 s into LAND -> disarm; camera height must be low
                est_down = (t_land >= c.land_fw_touchdown_after_s and z < c.land_fw_touchdown_max_z_m
                            and float(e.velocity[2]) > c.land_fw_touchdown_vz_mps)
            else:
                est_down = z < c.touchdown_z_m and np.linalg.norm(e.velocity) < c.touchdown_speed_mps
            # Cross-check with the drone's OWN barometer: a camera estimate on the ground while its baro says it is
            # still well up means the estimate belongs to another body (identity) -> never disarm on it.
            b = self._baro[d].height(t, c.baro_stale_s)
            if b is not None and est_down and b[0] > c.baro_touchdown_veto_m:
                self._touch_since.pop(d, None)
                note(self._log(t, d, 'TOUCHDOWN_VETOED_BY_BARO', 'WARN', f'estimate z={z:.2f}, own baro {b[0]:.2f} m'))
                # backstop: the camera keeps it on the ground and its baro is NOT moving -> the baro is the faulty
                # one (a drone really still in the air is being commanded down, so its baro would be moving)
                if abs(b[1]) < 0.05:
                    self._veto_still.setdefault(d, t)
                    if t - self._veto_still[d] >= c.baro_veto_backstop_s:
                        self._disarm_landed(t, d, f'camera on the ground {c.baro_veto_backstop_s:.0f}s, baro static '
                                                  f'at {b[0]:.2f} m (baro fault)', note)
                        continue
                else:
                    self._veto_still.pop(d, None)
                est_down = False
            else:
                self._veto_still.pop(d, None)
            baro_down = b is not None and b[0] < c.fb_ground_z_m + 0.02 and abs(b[1]) < 0.10 and z < 0.25
            if baro_down and not est_down:
                self._baro_ground.setdefault(d, t)
                if t - self._baro_ground[d] >= 3 * c.touchdown_dwell_s:
                    self._disarm_landed(t, d, f'own baro on the ground (estimate z={z:.3f})', note)
                    continue
            else:
                self._baro_ground.pop(d, None)
            if est_down:
                self._touch_since.setdefault(d, t)
                dwell = 0.0 if c.land_style == 'firmware' else c.touchdown_dwell_s      # firmware disarms at once
                if t - self._touch_since[d] >= dwell:
                    self._disarm_landed(t, d, f'z={z:.3f} vz={float(e.velocity[2]):+.3f}'
                                        + (' (firmware rule)' if c.land_style == 'firmware' else ''), note)
            else:
                self._touch_since.pop(d, None)
        # ---- keep-out columns ----------------------------------------------------------------------------------------------
        columns = self._columns(t, est, blind)
        # ---- overrides for drones flown by the controller ------------------------------------------------------------------
        over = {}
        ctrl_ids = []
        for d in self.ids:
            if self.auth[d] not in ('CLOSED_LOOP', 'FALLBACK_CTRL') or self.mode[d] == 'DISARMED':
                continue
            if d not in flying:
                continue
            ctrl_ids.append(d)
            m = self.mode[d]
            e = est[d]
            if m == 'HOLD':
                p = self._push_out(t, d, self.hold_ref[d], columns, est)
                self.hold_ref[d] = p
                over[d] = (p.copy(), np.zeros(3), np.zeros(3))
            elif m == 'LAND':
                xy = self._push_out(t, d, np.array([*self.land_xy[d], 0.0]), columns, est, landing=True)[:2]
                self.land_xy[d] = xy
                z = float(e.position[2])
                misaligned = float(np.linalg.norm(np.asarray(e.position[:2], float) - xy)) > c.land_align_tol_m
                wait = misaligned and t - self._land_align_t0.get(d, t) < c.land_align_timeout_s
                zr, vz, az = self._land_ref(t, d, z, hold=wait)
                over[d] = (np.array([xy[0], xy[1], zr]), np.array([0.0, 0.0, vz]), np.array([0.0, 0.0, az]))
            self._divergence(t, d, e, over.get(d), inp, note)
        # ---- supervisor fallback RC -----------------------------------------------------------------------------------------
        fallback_rc, actions = {}, {}
        for d in self.ids:
            a = self.auth[d]
            if a == 'OFF':
                actions[d] = 'OFF'
            elif a == 'NO_LINK':
                # Keep streaming a SAFE packet (level, gentle sink) to the unreachable drone: it is the probe that
                # shows the link is back, and the first command the drone obeys when it is.
                h = self._hover.get(d, c.hover_rc)
                fallback_rc[d] = (1500, 1500, 1500, int(round(h - 0.7 * c.fb_open_loop_rc)))
                actions[d] = 'NO_LINK'
            elif a in ('FALLBACK', 'FALLBACK_CTRL') and d in flying:
                rc, act = self._fallback_rc(t, d, est[d], blind.get(d, False), inp, note)
                if rc is not None:
                    fallback_rc[d] = rc
                actions[d] = act
            else:
                actions[d] = 'CLOSED_LOOP'
        mode_phase = (
            'LAND'
            if self.swarm_mode == 'LAND' or any(m == 'LAND' for m in self.mode.values())
            else ('HOLD' if self.swarm_mode == 'HOLD' else inp.phase)
        )
        resume_ok = (
            self.swarm_mode == 'HOLD'
            and self._clear_since is not None
            and t - self._clear_since >= c.clear_dwell_s
            and not any(m == 'LAND' for m in self.mode.values())
            and all(self.auth[d] == 'CLOSED_LOOP' for d in flying)
            and not self.suspect
            and not self.remap
            and not self._ctrl_unavailable
        )
        return SupervisorDecision(
            self.swarm_mode, dict(self.mode), over, set(self.disarmed), mode_phase, new, resume_ok,
            ctrl_ids=ctrl_ids, fallback_rc=fallback_rc, authority=dict(self.auth), actions=actions,
            keepout={k: (float(v[0]), float(v[1]), float(v[2])) for k, v in columns.items()},
            state_remap=dict(self.remap), heartbeat=self.heartbeat,
        )

    # ------------------------------------------------------------------ monitors
    def _good_or_est(self, d, e):
        """Where a drone is best believed to be: its last trustworthy estimate for a LOST / suspect one."""
        if isinstance(e, _Lost) or d in self.suspect:
            g = self._good.get(d)
            if g is not None:
                return _Lost(d, g[1], g[2])
        return e

    def _level(self, d):
        """True: attitude telemetry says the drone stayed level (a big estimate jump is then NOT physical motion);
        False: it tilted hard (a real swerve: motor failure, kick, collision); None: no attitude telemetry."""
        th = self._tilt_hist.get(d)
        if not th:
            return None
        return max(x[1] for x in th) < self.cfg.level_tilt_rad

    def _height_hint(self, t, d, e, is_blind):
        b = self._baro[d].height(t, self.cfg.baro_stale_s)
        if b is not None:
            return b[0]
        if not is_blind and not isinstance(e, _Lost):
            return float(e.position[2])
        g = self._good.get(d)
        return None if g is None else float(g[1][2])

    def _integrity(self, t, flying, est, blind, hold_trigger, land_trigger, fallback_need, note):
        c = self.cfg
        for d in flying:
            h = self._hist[d]
            e = est[d]
            if blind[d] or isinstance(e, _Lost):
                h.clear()
                continue
            p = np.array(e.position, float)
            v = np.array(e.velocity, float)
            h.append((t, p, v))
            while h and t - h[0][0] > c.jump_window_s + 0.2:
                h.popleft()
            old = next((x for x in h if t - x[0] >= c.jump_window_s - 1e-9), None)
            if old is None:
                continue
            dt_w = t - old[0]
            jump = float(np.linalg.norm(p - (old[1] + old[2] * dt_w)))
            if jump <= c.jump_m:
                continue
            if d not in self._pre_jump or t - self._pre_jump[d][0] > c.swap_window_s:
                pre = self._good.get(d)
                pre_p = pre[1] if pre is not None else old[1]
                self._pre_jump[d] = (t, pre_p.copy())  # where this drone really was before its estimate jumped
            h.clear()
            hold_trigger.append(d)
            note(self._log(t, d, 'ESTIMATE_JUMP', 'HOLD', f'{jump:.2f} m off its own prediction in {dt_w:.2f}s'))
        # identity, checked EVERY tick inside the window after a jump (an estimate may take several frames to snap):
        #  exchange   : a now sits where b was AND b now sits where a was        -> swap confirmed, re-map, land
        #  one-sided  : a (jumped) now sits on b, which never jumped             -> a's own position unknown
        recent = {d: pj for d, pj in self._pre_jump.items() if t - pj[0] <= c.swap_window_s and d in flying}
        live = [d for d in flying if not blind[d] and not isinstance(est[d], _Lost)]
        pos = {d: np.asarray(est[d].position, float) for d in live}
        done = set()
        for a in sorted(recent):
            if a in done or a not in pos:
                continue
            for b in live:
                if b == a or b in done:
                    continue
                pb = recent.get(b)
                if pb is not None and float(np.linalg.norm(pos[a] - pb[1])) < c.swap_match_m and float(
                        np.linalg.norm(pos[b] - recent[a][1])) < c.swap_match_m:
                    self._apply_swap(t, a, b, est, blind, land_trigger, note)
                    done |= {a, b}
                    break
                gb = self._good.get(b)
                # one-sided: only when attitude telemetry shows a stayed LEVEL (a level drone cannot jump 0.3 m off
                # its own prediction; a tilted one really swerved there, and that is a separation problem instead)
                if pb is None and a not in self.suspect and gb is not None and t - gb[0] < 0.3 and self._level(
                        a) is True and float(np.linalg.norm(pos[a] - gb[1])) < c.swap_match_m:
                    self.suspect[a] = (t, 'ON_OTHER_DRONE', b)
                    note(self._log(t, a, 'IDENTITY_SUSPECT', 'LAND',
                                   f'estimate jumped onto {b}: its own position is unknown'))
        # two labels on one body: both level, and at least one estimate just jumped (else: a physical approach,
        # which the separation / tilt rules handle without taking a healthy drone out of closed-loop control)
        for i, a in enumerate(live):
            for b in live[i + 1:]:
                if (float(np.linalg.norm(pos[a] - pos[b])) < c.coincide_m and (a in recent or b in recent)
                        and self._level(a) is not False and self._level(b) is not False):
                    for d in [x for x in (a, b) if x in recent]:  # the label that jumped is the confused one
                        if d not in self.suspect:
                            self.suspect[d] = (t, 'COINCIDE', b if d == a else a)
                    note(self._log(t, a, 'ESTIMATES_COINCIDE', 'LAND', f'{a}/{b} estimates < {c.coincide_m} m apart'))
        # a pending one-sided suspect becomes a confirmed exchange if the partner's estimate jumps onto its old place
        for d, (ts, kind, b) in list(self.suspect.items()):
            if kind == 'ON_OTHER_DRONE' and b in recent and d in self._pre_jump and b in pos and float(
                    np.linalg.norm(pos[b] - self._pre_jump[d][1])) < c.swap_match_m:
                self.suspect.pop(d, None)
                self._apply_swap(t, d, b, est, blind, land_trigger, note)
        # COINCIDE suspects are never cleared: once two labels shared a body, neither identity is trusted again

    def _apply_swap(self, t, a, b, est, blind, land_trigger, note):
        ra, rb = self.remap.get(a, a), self.remap.get(b, b)
        self.remap[a], self.remap[b] = rb, ra
        if self.remap[a] == a:
            self.remap.pop(a)
        if self.remap.get(b) == b:
            self.remap.pop(b)
        # this tick's view already used the old table: swap it now, so every decision below uses the right body
        est[a], est[b] = est[b], est[a]
        blind[a], blind[b] = blind.get(b, False), blind.get(a, False)
        for d in (a, b):
            if self.mode[d] in ('HOLD', 'LAND'):
                self._rebase(t, d, est[d])
            self.suspect.pop(d, None)
            self._hist[d].clear()
            self._good.pop(d, None)
            self._pre_jump.pop(d, None)
            self._baro[d].offset = None  # learned against the wrong body: re-learn from the re-mapped estimate
            self._diverged.discard(d)
            self._err_hist[d].clear()
            land_trigger.append(d)
        note(self._log(t, f'{a},{b}', 'IDENTITY_SWAP_REMAPPED', 'LAND',
                       f'{a}<->{b} estimates exchanged; flown with the swapped table, swarm lands (re-verify IDs '
                       f'on the ground)'))
        self._swarm_land_pending = f'identity swap {a}<->{b}'

    def _telemetry_monitors(self, t, dt, flying, inp, hold_trigger, land_trigger, note):
        c = self.cfg
        if inp.link_rtt_s:
            for d in flying:
                r = inp.link_rtt_s.get(d)
                if r is None or not math.isfinite(r):
                    continue
                if r > c.rtt_hold_s:
                    self._rtt_since.setdefault(d, t)
                    if t - self._rtt_since[d] >= c.rtt_dwell_s:
                        hold_trigger.append(d)
                        note(self._log(t, d, 'LINK_LATENCY_HIGH', 'HOLD', f'rtt={r * 1e3:.0f} ms'))
                        if r > c.rtt_land_s:
                            land_trigger.append(d)
                            note(self._log(t, d, 'LINK_LATENCY_CRITICAL', 'LAND', f'rtt={r * 1e3:.0f} ms'))
                else:
                    self._rtt_since.pop(d, None)
        if inp.battery_v:
            for d in flying:
                v = inp.battery_v.get(d)
                if v is None or not math.isfinite(v) or v <= 0:
                    continue
                ema = self._batt.get(d, v)
                ema += min(dt / 1.0, 1.0) * (v - ema)
                self._batt[d] = ema
                if ema < c.batt_land_v:
                    self._batt_since.setdefault(d, t)
                    if t - self._batt_since[d] >= c.batt_dwell_s:
                        land_trigger.append(d)
                        note(self._log(t, d, 'BATTERY_CRITICAL', 'LAND', f'{ema:.2f} V/cell'))
                else:
                    self._batt_since.pop(d, None)
                    if ema < c.batt_warn_v:
                        note(self._log(t, d, 'BATTERY_LOW', 'WARN', f'{ema:.2f} V/cell'))

    def _thrust_monitor(self, t, dt, flying, est, blind, inp, land_trigger, note):
        c = self.cfg
        k = min(dt / max(c.thrust_ema_tau_s, 1e-3), 1.0)
        for d in flying:
            if self.auth.get(d) != 'CLOSED_LOOP' or blind.get(d) or self.mode[d] == 'LAND':
                self._thrust_since.pop(d, None)
                continue
            if inp.controller_ok and inp.commands and d in inp.commands:
                try:
                    az = float(np.asarray(inp.commands[d], float)[2])
                except (TypeError, ValueError, IndexError):
                    az = math.nan
                if math.isfinite(az):
                    self._az_ema[d] = az if d not in self._az_ema else self._az_ema[d] + k * (az - self._az_ema[d])
                    # learned only above ground effect (z > 0.40 m): lower down the controller's throttle carries the
                    # ground-effect offset (2026-11-29, F3) and the plant itself needs less -> a biased-low hover
                    if inp.rc and d in inp.rc and abs(float(est[d].velocity[2])) < 0.15 and abs(az) < 0.3 and \
                            float(est[d].position[2]) > 0.40:
                        try:
                            thr = float(inp.rc[d][3])
                            self._hover[d] += min(dt / 1.5, 1.0) * (thr - self._hover[d])
                            self._hover[d] = float(np.clip(self._hover[d], c.hover_rc - 150, c.hover_rc + 150))
                        except (TypeError, ValueError, IndexError):
                            pass
            if d not in self._az_base and d in self._az_ema and inp.phase in ('PLAN', 'ACQUIRE', 'WAVE', 'RECOVERY'):
                self._az_base[d] = self._az_ema[d]  # trim learned through takeoff + settle: the drone's normal
            if d in self._az_base and d in self._az_ema:
                excess = self._az_ema[d] - self._az_base[d]
                if excess > c.thrust_margin_mps2:
                    self._thrust_since.setdefault(d, t)
                    if t - self._thrust_since[d] >= c.thrust_dwell_s:
                        land_trigger.append(d)
                        note(self._log(t, d, 'THRUST_MARGIN_LOW', 'LAND',
                                       f'vertical trim +{excess:.2f} m/s^2 over its baseline (battery sag / weak '
                                       f'motor): landing it before it sags into a neighbour'))
                else:
                    self._thrust_since.pop(d, None)
            if inp.refs and d in inp.refs and inp.phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD'):
                try:
                    deficit = float(np.asarray(inp.refs[d], float)[2]) - float(est[d].position[2])
                except (TypeError, ValueError, IndexError):
                    deficit = 0.0
                short = True                                   # (1) really short of thrust? (tag altdef)
                try:
                    vz = float(est[d].velocity[2])
                    az_cmd = (float(np.asarray(inp.commands[d], float)[2])
                              if inp.controller_ok and inp.commands and d in inp.commands else math.nan)
                    if math.isfinite(az_cmd) and math.isfinite(vz):
                        short = az_cmd >= c.alt_deficit_cmd_az_mps2 or vz < c.alt_deficit_rise_mps
                except (TypeError, ValueError, IndexError, AttributeError):
                    short = True
                acc = self._deficit_acc.get(d, 0.0)
                if deficit > c.alt_deficit_m and short:
                    acc += dt
                elif deficit < c.alt_deficit_clear_m:
                    acc = 0.0                                  # (2) back near the reference: cleared
                else:
                    acc = max(0.0, acc - dt)                   # (2) drains as fast as it fills
                self._deficit_acc[d] = acc
                if acc >= c.alt_deficit_dwell_s:
                    land_trigger.append(d)
                    note(self._log(t, d, 'ALTITUDE_DEFICIT', 'LAND',
                                   f'{deficit:.2f} m below its reference (thrust limit)'))

    def _swarm_watchdogs(self, t, dt, flying, inp, hold_trigger, note):
        c = self.cfg
        reason = getattr(self, '_swarm_land_pending', None)
        self._swarm_land_pending = None
        if inp.clock_offset_s is not None and math.isfinite(inp.clock_offset_s) and flying:
            off = float(inp.clock_offset_s)
            if self._clock0 is None:
                self._clock0 = off
            step = abs(off - self._clock_prev) if self._clock_prev is not None else 0.0
            self._clock_prev = off
            skew = abs(off - self._clock0)
            if step > c.clock_step_s or skew > c.clock_skew_hold_s:
                hold_trigger.extend(flying)
                note(self._log(t, None, 'CLOCK_SKEW', 'HOLD', f'step={step * 1e3:.1f} ms skew={skew * 1e3:.1f} ms'))
            if skew > c.clock_skew_land_s:
                reason = reason or f'clock skew {skew * 1e3:.0f} ms'
        if inp.camera_ref_error_m is not None and math.isfinite(inp.camera_ref_error_m) and flying:
            if inp.camera_ref_error_m > c.cam_drift_hold_m:
                hold_trigger.extend(flying)
                note(self._log(t, None, 'CAMERA_MOVED', 'HOLD', f'reference tag off by {inp.camera_ref_error_m:.3f} m'))
            if inp.camera_ref_error_m > c.cam_drift_land_m:
                reason = reason or 'camera moved'
        if flying and inp.phase in PROGRESS_PHASES:
            self._acq_time += dt
        elif inp.phase in ('WAVE', 'COMPLETE'):
            self._acq_time = 0.0
        if self._acq_time > c.acquire_timeout_s:
            note(self._log(t, None, 'NO_PROGRESS', 'LAND',
                           f'{self._acq_time:.0f} s in ACQUIRE/RECOVERY without reaching the wave (livelock)'))
            reason = reason or 'no progress (livelock)'
        if self._airborne_since is not None and t - self._airborne_since > c.max_airborne_s and flying:
            reason = reason or 'airborne time limit'
            note(self._log(t, None, 'AIRBORNE_TIME_LIMIT', 'LAND', f'{t - self._airborne_since:.0f} s'))
        return reason

    def _divergence(self, t, d, e, over, inp, note):
        c = self.cfg
        if over is None or isinstance(e, _Lost) or not inp.controller_ok:
            self._err_hist[d].clear()
            return
        if t - self._ref_changed_t.get(d, -1e9) < 1.0 or t - self._safety_active_t < c.diverge_safety_quiet_s:
            self._err_hist[d].clear()
            self._diverge_since.pop(d, None)
            return
        err = float(np.linalg.norm(np.asarray(e.position, float) - over[0]))
        h = self._err_hist[d]
        h.append((t, err))
        while h and t - h[0][0] > c.diverge_window_s + 0.1:
            h.popleft()
        old = next((x for x in h if t - x[0] >= c.diverge_window_s - 1e-9), None)
        if old is not None and err > c.diverge_err_m and err - old[1] > c.diverge_growth_m:
            self._diverge_since.setdefault(d, t)
            if t - self._diverge_since[d] >= c.diverge_dwell_s and d not in self._diverged:
                self._diverged.add(d)
                note(self._log(t, d, 'TRACKING_DIVERGES', 'LAND',
                               f'{err:.2f} m from its {self.mode[d]} reference and growing: not obeying commands '
                               f'(wrong identity, RC not arriving, motor)'))
        else:
            self._diverge_since.pop(d, None)

    # ------------------------------------------------------------------ keep-out columns
    def _columns(self, t, est, blind):
        c = self.cfg
        cols = {}
        for d in self.ids:
            a = self.auth.get(d)
            if self.mode[d] == 'DISARMED':
                ad = self._air_disarm.get(d)
                if ad is not None and t - ad[0] <= c.fall_column_s:
                    cols[d] = (ad[1], ad[2], c.keepout_base_m)
                continue
            if a == 'CLOSED_LOOP':
                continue
            e = est[d]
            usable = not blind.get(d, True) and not isinstance(e, _Lost) and d not in self.suspect
            if a in ('FALLBACK', 'FALLBACK_CTRL') and usable and self.mode[d] != 'LAND':
                continue  # holding in place, still seen by the camera and by the separation monitor: no column
            if usable:
                p = np.array(e.position[:2], float)
                r = c.keepout_base_m
                if a == 'NO_LINK':
                    t0 = self._link_down_since.get(d, t)
                    rem = max(c.link_last_cmd_hold_s - (t - t0), 0.0)
                    p = p + np.asarray(e.velocity[:2], float) * rem
                    r += float(np.linalg.norm(np.asarray(e.velocity[:2], float))) * rem
            else:
                g = self._good.get(d) or self._pre_jump.get(d)
                if g is None:
                    continue
                ts, gp = g[0], g[1]
                gv = self._good[d][2] if d in self._good else np.zeros(3)
                age = max(t - ts, 0.0)
                p = np.array(gp[:2], float)
                sp = float(np.linalg.norm(gv[:2]))
                # a fallback drone brakes its last good velocity: it travels at most v^2/2a, plus unknown acceleration
                travel = min(sp * age, sp * sp / (2.0 * max(c.fb_brake_mps2, 1e-3)))
                blind_now = blind.get(d, True) or isinstance(e, _Lost) or d in self.suspect
                base = c.keepout_base_m if blind_now or self.mode[d] == 'LAND' else c.keepout_hold_m
                r = base + travel + 0.5 * c.keepout_growth_mps2 * age * age
            cols[d] = (float(p[0]), float(p[1]), float(min(r, c.keepout_max_m)))
        return cols

    def _push_out(self, t, d, p, columns, est, landing=False):
        """Move a reference horizontally out of every keep-out column (sticky, never pulled back in)."""
        c = self.cfg
        q = np.array(p, float).copy()
        x0, x1, y0, y1 = c.area
        moved = False
        for _ in range(4):
            changed = False
            for k, (cx, cy, r) in columns.items():
                if k == d:
                    continue
                need = r + c.keepout_margin_m
                v = q[:2] - np.array([cx, cy])
                dist = float(np.linalg.norm(v))
                if dist < need:
                    if dist < 1e-3:
                        ctr = np.mean([np.asarray(est[x].position[:2], float) for x in self.ids if x != k], axis=0)
                        v = ctr - np.array([cx, cy])
                        if float(np.linalg.norm(v)) < 1e-3:
                            v = np.array([1.0, 0.0])
                        dist = float(np.linalg.norm(v))
                    q[:2] = np.array([cx, cy]) + v / dist * need
                    changed = True
            if landing:
                for k in self.ids:
                    if k == d or self.mode[k] == 'DISARMED' or k in columns:
                        continue
                    other = self.land_xy.get(k) if self.mode[k] == 'LAND' else np.asarray(est[k].position[:2], float)
                    if other is None:
                        continue
                    v = q[:2] - np.asarray(other, float)
                    dist = float(np.linalg.norm(v))
                    if dist < c.land_column_min_xy_m and d > k:  # the later id yields: deterministic, no oscillation
                        if dist < 1e-3:
                            v, dist = np.array([1.0, 0.0]), 1.0
                        q[:2] = np.asarray(other, float) + v / dist * c.land_column_min_xy_m
                        changed = True
            q[0] = float(np.clip(q[0], x0 + c.area_inset_m, x1 - c.area_inset_m))
            q[1] = float(np.clip(q[1], y0 + c.area_inset_m, y1 - c.area_inset_m))
            moved |= changed
            if not changed:
                break
        if moved and float(np.linalg.norm(q[:2] - np.asarray(p[:2], float))) > 1e-3:
            self._ref_changed_t[d] = t
            if landing:
                self._land_align_t0[d] = t
        return q

    # ------------------------------------------------------------------ fallback RC
    def _enter_fallback(self, t, d, e, why, inp):
        c = self.cfg
        g = self._good.get(d)
        base = g[1] if g is not None else np.array(e.position, float)
        v0 = g[2] if g is not None else np.zeros(3)
        if not isinstance(e, _Lost) and e.status in USABLE_STATUS and d not in self.suspect:
            base, v0 = np.array(e.position, float), np.array(e.velocity, float)
        zs = self._z_source(t, d, e, inp)
        h0 = float(zs[0]) if zs is not None else float(base[2])
        # open-loop time cap: how long the vertical profile needs from h0 (+ margin); after it the drone is presumed down
        hh, tt = max(h0, 0.0), 0.0
        while hh > 0.0 and tt < 60.0:
            v = c.fb_touchdown_sink_mps + (c.fb_sink_mps - c.fb_touchdown_sink_mps) * (1 - math.exp(-hh / c.fb_slowdown_h_m))
            hh -= v * 0.05
            tt += 0.05
        self._fb[d] = dict(t0=t, why=why, xy=np.array(base[:2], float), z_hold=h0, v0=np.array(v0, float),
                           t_cap=t + c.fb_open_loop_sink_s + tt + 3.0, ground_since=None, stall_since=None,
                           descend_t0=None)

    def _fallback_rc(self, t, d, e, is_blind, inp, note):
        c = self.cfg
        fb = self._fb.get(d)
        if fb is None:
            self._enter_fallback(t, d, e, 'CONTROLLER_UNAVAILABLE', inp)
            fb = self._fb[d]
        hover = self._hover.get(d, c.hover_rc)
        descend = self.mode[d] == 'LAND' or t - fb['t0'] > c.fb_hold_max_s
        if descend and self.mode[d] != 'LAND':
            self._to_land(t, d, self._good_or_est(d, e))
        if descend and fb['descend_t0'] is None:
            fb['descend_t0'] = t
        # ---- horizontal: closed loop ONLY when the estimate is known good (the controller, not the estimate, is the
        # problem); a drone whose estimate was flagged (degraded / jumped / suspect / diverging) must not be steered by
        # it -- that would move it by the estimate error (vision_outlier_packet_one). It brakes its last good velocity
        # open loop and stays level.
        usable_xy = ((fb['why'] == 'CONTROLLER_UNAVAILABLE' or fb.get('xy_ok', False)) and not is_blind and not isinstance(e, _Lost)
                     and d not in self.suspect and e.status in USABLE_STATUS and self._gap(t, d, inp) < 0.25)
        if usable_xy:
            pxy = np.asarray(e.position[:2], float)
            vxy = np.asarray(e.velocity[:2], float)
            axy = c.fb_kxy * (fb['xy'] - pxy) - c.fb_kvxy * vxy
        else:
            v0 = fb['v0'][:2]
            sp = float(np.linalg.norm(v0))
            t_brake = sp / max(c.fb_brake_mps2, 1e-3)
            axy = -v0 / sp * c.fb_brake_mps2 if sp > 0.02 and t - fb['t0'] < t_brake else np.zeros(2)
        n = float(np.linalg.norm(axy))
        if n > c.fb_acc_max:
            axy = axy / n * c.fb_acc_max
        # ---- vertical ----------------------------------------------------------------------------------------------
        zs = self._z_source(t, d, e, inp)
        if zs is not None:
            z, vz = zs
            if descend:
                u = min(max((t - fb['descend_t0']) / 0.8, 0.0), 1.0)
                h = max(z, 0.0)
                vref = -(u * u * (3 - 2 * u)) * (c.fb_touchdown_sink_mps + (c.fb_sink_mps - c.fb_touchdown_sink_mps)
                                                 * (1 - math.exp(-h / c.fb_slowdown_h_m)))
            else:
                vref = float(np.clip(c.fb_kz * (fb['z_hold'] - z), -0.25, 0.25))
            # PI on vertical speed: the integral absorbs a wrong hover-throttle guess, so the drone can never stall
            # in mid-air while being told to descend (a P-only loop would).
            tp = fb.get('t_prev')
            dtf = min(max(t - tp, 0.0), 0.1) if tp is not None else 0.0
            fb['t_prev'] = t
            fb['iz'] = float(np.clip(fb.get('iz', 0.0) + c.fb_ki * (vref - vz) * dtf, -c.fb_i_max, c.fb_i_max))
            az = float(np.clip(c.fb_kv * (vref - vz) + fb['iz'], -c.fb_acc_max, c.fb_acc_max))
            thr = hover + c.rc_per_mps2 * az
            act = 'FALLBACK_DESCEND' if descend else 'FALLBACK_HOLD'
            # ground: low and still, or stalled (told to descend, thrust reduction saturated, not moving any more)
            if descend and z < c.fb_ground_z_m and abs(vz) < 0.12:
                fb['ground_since'] = fb['ground_since'] if fb['ground_since'] is not None else t
            else:
                fb['ground_since'] = None
            stalled = vref < -0.04 and abs(vz) < 0.04 and (thr < hover - c.fb_stall_rc
                                                            or fb['iz'] <= -0.9 * c.fb_i_max)
            if descend and stalled:
                fb['stall_since'] = fb['stall_since'] if fb['stall_since'] is not None else t
            else:
                fb['stall_since'] = None
            if (fb['ground_since'] is not None and t - fb['ground_since'] >= c.fb_ground_dwell_s) or (
                    fb['stall_since'] is not None and t - fb['stall_since'] >= c.fb_stall_s):
                self._disarm_landed(t, d, f'fallback touchdown z~{z:.2f}', note)
                return (1500, 1500, 1500, 1000), 'OFF'
            if descend and t > fb['t_cap'] + c.fb_backstop_s:
                note(self._log(t, d, 'FALLBACK_TIME_LIMIT', 'WARN', 'descent took far longer than its profile'))
                self._disarm_landed(t, d, 'fallback time limit (presumed on the ground)', note)
                return (1500, 1500, 1500, 1000), 'OFF'
        else:
            # no height source at all: gentle open-loop sink around the learned hover throttle, time-capped
            if descend:
                ts = t - fb['descend_t0']
                thr = hover - (c.fb_open_loop_rc if ts < c.fb_open_loop_sink_s else 0.25 * c.fb_open_loop_rc)
            else:
                thr = hover
            act = 'FALLBACK_DESCEND' if descend else 'FALLBACK_HOLD'
            if descend and t > fb['t_cap']:
                self._disarm_landed(t, d, 'open-loop descent time elapsed (presumed on the ground)', note)
                return (1500, 1500, 1500, 1000), 'OFF'
        # ---- accel -> attitude (same convention as controller/core.py _command) --------------------------------------
        # axy is WORLD frame: rotate it into the body frame with the drone's heading. (Until 2026-11-29 this assumed
        # yaw = 0: at a ~180 deg heading the 'brake' pushed the drone ALONG its motion -> forward runaways on hardware.)
        psi = float((inp.yaw or {}).get(d, 0.0))
        if not math.isfinite(psi):
            psi = 0.0
        cy, sy = math.cos(psi), math.sin(psi)
        w = np.array([cy * axy[0] + sy * axy[1], -sy * axy[0] + cy * axy[1], G])
        T = float(np.linalg.norm(w))
        phi = float(np.clip(math.asin(float(np.clip(-w[1] / T, -1.0, 1.0))), -c.fb_tilt_max_rad, c.fb_tilt_max_rad))
        theta = float(np.clip(math.atan2(w[0], w[2]), -c.fb_tilt_max_rad, c.fb_tilt_max_rad))
        rc = (int(round(1500 + c.roll_sign * c.rc_per_rad * phi)), int(round(1500 + c.pitch_sign * c.rc_per_rad * theta)),
              1500, int(round(float(np.clip(thr, max(1000.0, hover - 150.0), min(1900.0, hover + 80.0))))))
        return rc, act

    def _disarm_landed(self, t, d, detail, note):
        if self.mode[d] == 'DISARMED':
            return
        self.mode[d] = 'DISARMED'
        self.disarmed.add(d)
        self.landed.add(d)
        self.auth[d] = 'OFF'
        self.stats['disarm_events'] += 1
        note(self._log(t, d, 'TOUCHDOWN_DISARM', 'INFO', detail))

    # ------------------------------------------------------------------ internal failure
    def _internal_failure(self, inp, ex):
        """Any exception inside the monitors: land every drone, closed loop where an override can still be built."""
        t = float(getattr(inp, 't', 0.0) or 0.0)
        self.stats['internal_errors'] += 1
        rec = self._log(t, None, 'SUPERVISOR_INTERNAL_ERROR', 'LAND', f'{type(ex).__name__}: {ex}')
        self.swarm_mode = 'LAND'
        over, fb_rc, ctrl, auth = {}, {}, [], {}
        raw = getattr(inp, 'estimates', None) or {}
        for d in self.ids:
            if self.mode.get(d) == 'DISARMED':
                auth[d] = 'OFF'
                continue
            e = raw.get(self.remap.get(d, d))
            try:
                p = np.asarray(e.position, float)
                okp = p.shape == (3,) and bool(np.all(np.isfinite(p))) and e.status in USABLE_STATUS
            except Exception:  # noqa: BLE001
                okp = False
            if okp:
                if d not in self.land_z_ref:
                    self.land_xy[d] = p[:2].copy()
                    self.land_z_ref[d] = float(p[2])
                self.mode[d] = 'LAND'
                zr = max(self.land_z_ref[d] - self.cfg.land_sink_mps * 0.02, self.cfg.land_floor_z_m, float(p[2]) - 0.12)
                self.land_z_ref[d] = zr
                over[d] = (np.array([*self.land_xy[d], zr]), np.array([0.0, 0.0, -self.cfg.land_sink_mps * 0.6]),
                           np.zeros(3))
                ctrl.append(d)
                auth[d] = 'CLOSED_LOOP'
            else:
                self.mode[d] = 'LAND'
                h = self._hover.get(d, self.cfg.hover_rc)
                fb_rc[d] = (1500, 1500, 1500, int(round(h - 0.5 * self.cfg.fb_open_loop_rc)))
                auth[d] = 'FALLBACK'
        return SupervisorDecision('LAND', dict(self.mode), over, set(self.disarmed), 'LAND', [rec] if rec else [],
                                  False, ctrl_ids=ctrl, fallback_rc=fb_rc, authority=auth,
                                  actions={d: ('CLOSED_LOOP' if a == 'CLOSED_LOOP' else
                                               ('OFF' if a == 'OFF' else 'FALLBACK_DESCEND')) for d, a in auth.items()},
                                  keepout={}, state_remap=dict(self.remap), heartbeat=self.heartbeat)

    # ------------------------------------------------------------------ external requests
    # External interface commanding the entire swarm to transition to position HOLD mode.
    def request_hold(self, t, estimates, reason):
        """Mission manager / executive asks for a swarm HOLD (planner fault, controller block, timeout)."""
        rec = self._log(t, None, 'EXTERNAL_HOLD', 'HOLD', reason)
        if self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = t
            self.stats['hold_events'] += 1
            for d in self.ids:
                if self.mode[d] == 'NOMINAL':
                    self._to_hold(t, d, self._est_for(d, estimates))
        return rec

    # External interface commanding specified drones or the entire swarm to execute controlled landing.
    def request_land(self, t, estimates, reason, drones=None):
        """Land (and disarm at touchdown) the given drones, or all flying ones."""
        rec = self._log(t, None if drones is None else ','.join(drones), 'LAND_REQUEST', 'LAND', reason)
        targets = (
            [d for d in self.ids if self.mode[d] in ('NOMINAL', 'HOLD')]
            if drones is None
            else [d for d in drones if d in self.mode and self.mode[d] in ('NOMINAL', 'HOLD')]
        )
        if drones is None:
            self.swarm_mode = 'LAND'
        elif self.swarm_mode == 'CONTINUE':
            self.swarm_mode = 'HOLD'
            self._hold_since = t
            self._clear_since = None
            self.stats['hold_events'] += 1
        for d in targets:
            self._to_land(t, d, self._est_for(d, estimates))
        if self.swarm_mode == 'HOLD':
            for d in self.ids:
                if self.mode[d] == 'NOMINAL':
                    self._to_hold(t, d, self._est_for(d, estimates))
        return rec

    def _est_for(self, d, estimates):
        e = (estimates or {}).get(self.remap.get(d, d))
        try:
            p = np.asarray(e.position, float)
            if p.shape == (3,) and bool(np.all(np.isfinite(p))):
                return e
        except (AttributeError, TypeError, ValueError):
            pass
        g = self._good.get(d)
        return _Lost(d, g[1] if g else None)

    # Resumes nominal mission execution from HOLD after replanning and clearing conditions.
    def release_hold(self):
        """Executive calls this after it has re-planned (resume_after_hold) successfully."""
        if self.swarm_mode == 'HOLD':
            self.swarm_mode = 'CONTINUE'
            for d in self.ids:
                if self.mode[d] == 'HOLD':
                    self.mode[d] = 'NOMINAL'
            self._hold_since = None
            self._clear_since = None
            self._latched = {k for k in self._latched if k[1] in ('SWARM_LAND',)}

    # ------------------------------------------------------------------ status for logs / ROS
    def status(self):
        """JSON-friendly snapshot (published by v4_supervisor_node)."""
        return {
            'swarm_mode': self.swarm_mode, 'drone_mode': dict(self.mode), 'authority': dict(self.auth),
            'state_remap': dict(self.remap), 'suspect': {d: v[1] for d, v in self.suspect.items()},
            'controller_blocked_s': round(self._block_acc, 3), 'controller_unavailable': self._ctrl_unavailable,
            'controller_excluded': dict(self._excl_active),
            'hover_rc_learned': {d: round(v, 1) for d, v in self._hover.items()},
            'heartbeat': self.heartbeat, 'stats': dict(self.stats),
        }
