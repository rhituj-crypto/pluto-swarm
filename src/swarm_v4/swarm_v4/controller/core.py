"""Hardware-independent offboard cascaded controller and coupled swarm safety.

WHAT THIS FILE DOES:
  Provides the core cascaded PID feedback control loops and centralized Quadratic Programming (QP)
  safety gate for a multi-quadrotor swarm in offboard flight. It bridges trajectory references
  from the planner to low-level RC candidate preview commands sent to the drone plant.

HOW IT WORKS:
  1. Cascaded PID Architecture:
     - Outer Loop (10 Hz): Compares 3D trajectory position references against estimated states
       to generate target velocity vectors using proportional control with saturation clamping.
     - Inner Loop (50 Hz): Tracks velocity errors using proportional-integral (PI) control to
       compute nominal 3D Cartesian accelerations. Anti-windup with decay protects against saturation.
  2. Centralized Safety Gate (SafetyGateQP):
     - Formulates a coupled quadratic program across all active drones subject to maximum acceleration,
       geofence boundaries, and pairwise minimum collision separation constraints.
     - Projects nominal accelerations onto the safe feasible set.
     - Uses tiered relaxation (Tier 0 nominal down to emergency braking) if constraints tighten.
  3. RC Command Synthesis:
     - Converts safe Cartesian accelerations into normalized RC commands (roll, pitch, yaw rate, throttle)
       accounting for vehicle mass, gravity, hover throttle baseline, and transmission latency.

INPUTS & OUTPUTS:
  - Inputs: State estimates (pos, vel, covariance), Reference trajectory setpoints, Heading measurements.
  - Outputs: DroneCommand objects containing normalized RC pulses (1000-2000 us) and control status telemetry.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from typing import Dict, Optional
import math, time
import numpy as np
from scipy.optimize import minimize, linprog
from swarm_v4.swarm_size import MIN_DRONES, MAX_DRONES, min_pairwise_distance

G = 9.80665


# Validates and converts input into a finite 3-element float NumPy array.
def v3(x):
    y = np.asarray(x, dtype=float)
    if y.shape != (3,) or not np.isfinite(y).all():
        raise ValueError('Expected finite 3-vector')
    return y


# Clamps a vector to a maximum Euclidean magnitude while preserving its direction.
def limit_norm(v, m):
    n = float(np.linalg.norm(v))
    return v.copy() if n <= m else v * (m / max(n, 1e-12))


# Wraps an angular value in radians into the symmetric interval [-pi, pi).
def wrap(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class State:
    drone_id: str
    p: np.ndarray
    v: np.ndarray
    stamp: float  # predicted estimate time; may be in future relative to receive time
    receive_stamp: float
    sigma: float  # maximum POSITION std in XYZ
    flight_ready: bool = True
    status: str = 'TRACKING'
    vel_sigma: float = 0.05  # derived from twist covariance; conservative std in m/s

    def __post_init__(self):
        object.__setattr__(self, 'p', v3(self.p))
        object.__setattr__(self, 'v', v3(self.v))
        if (
            not math.isfinite(self.stamp)
            or not math.isfinite(self.receive_stamp)
            or not math.isfinite(self.sigma)
            or self.sigma < 0
            or not math.isfinite(self.vel_sigma)
            or self.vel_sigma < 0
        ):
            raise ValueError('Invalid state quality/time')

    # Predicts drone position at target timestamp t using linear constant-velocity extrapolation.
    def at(self, t, max_forward=0.18):
        dt = t - self.stamp
        if dt < -0.005 or dt > max_forward:
            raise ValueError('Estimator timestamp not aligned with actuation time')
        # Future-dated state already predicted by GCS: do NOT apply second command-delay extrapolation.
        # Reject an estimate substantially LATER than actuation time; never use a later pose as an earlier pose.
        return self.p + max(0.0, dt) * self.v

    # Computes conservative position uncertainty bound at time t from velocity and acceleration noise.
    def uncertainty_at(self, t, accel_noise=0.6, clock_sigma=0.005):
        # Conservative bound when pose/twist cross covariance is unavailable in Odometry.
        dt = max(0.0, t - self.stamp)
        return (
            self.sigma + dt * self.vel_sigma + 0.5 * accel_noise * dt * dt + clock_sigma * float(np.linalg.norm(self.v))
        )


@dataclass(frozen=True)
class Reference:
    drone_id: str
    p: np.ndarray
    v: np.ndarray
    a: np.ndarray
    stamp: float  # exact intended execution timestamp (setpoint header stamp)
    receive_stamp: float

    def __post_init__(self):
        for k in ('p', 'v', 'a'):
            object.__setattr__(self, k, v3(getattr(self, k)))


@dataclass(frozen=True)
class Heading:
    yaw: float
    stamp: float
    receive_stamp: float


@dataclass
class Config:
    # Gains tuned in simulation (v4 RigidBodyQuad + SwarmFusion RGB-D/baro estimator), 2026-11-13.
    # The estimator's velocity lags truth by ~0.16 s (xy) and ~0.30 s (z), so the old gains (pos 1.25/1.15,
    # vel 2.1/1.8, ki 0.5, kd 0) over/undershot: a sustained ~+-5 cm, ~2.2 s altitude limit cycle and xy overshoot.
    # xy: stiffer position loop on the (lag-free, predicted) position, softer velocity loop on the lagged velocity.
    # z : damping from the measured-acceleration D term instead of more velocity gain.
    # Stand-in plant -> MUST be re-tuned on hardware.
    pos_kp: np.ndarray = field(default_factory=lambda: np.array([2.0, 2.0, 1.1]))  # 1/s
    pos_ki: np.ndarray = field(default_factory=lambda: np.zeros(3))
    vel_kp: np.ndarray = field(default_factory=lambda: np.array([1.25, 1.25, 1.9]))  # 1/s
    # Velocity-loop integral (hover/thrust trim, tilt trim, wind). 1/s^2.
    vel_ki: np.ndarray = field(default_factory=lambda: np.array([0.15, 0.15, 0.45]))
    # D on the MEASURED (filtered, derivative_filter_tau_s) acceleration: no derivative kick from reference steps.
    vel_kd: np.ndarray = field(default_factory=lambda: np.array([0.2, 0.2, 0.4]))  # s
    # Independent update cadence: outer 25 Hz / inner 50 Hz (was 10 Hz: the 100 ms hold added lag to the outer loop).
    outer_hz: float = 25.0
    inner_hz: float = 50.0
    max_inner_gap_s: float = 0.050  # deadline/interruption guard; never silently clip actual dt
    max_outer_gap_s: float = 0.160
    outer_schedule_tolerance_s: float = 0.001
    # Integrator bleed ONLY for a drone that is itself saturated / modified by safety.
    # (was 0.19 s and applied swarm-wide, which erased trim within a second of any intervention)
    integral_decay_tau_s: float = 5.0
    # Authority of the velocity integrator, as an ACCELERATION contribution (m/s^2).
    # The old clip limited the integral STATE (0.30 m) -> only 0.036 m/s^2 = 2.7 RC counts of trim.
    int_accel_limit_xy: float = 0.25
    int_accel_limit_z: float = 0.30
    # Integrators survive short blocks / phase changes (they hold plant trim); cleared if idle longer.
    integral_keep_s: float = 1.0
    derivative_filter_tau_s: float = 0.06
    prediction_accel_sigma: float = 0.6
    prediction_clock_sigma_s: float = 0.005
    integral_limit: float = 0.30
    # Planner V2 limits. Start conservative, tune ONLY after calibration.
    max_vel: float = 0.55
    max_accel_xy: float = 0.70
    max_accel_z: float = 0.55
    # Downward limit (m/s^2, positive number). None = same as max_accel_z (symmetric, the old behaviour).
    # 2026-11-30: cutting thrust is the safe direction; +-75 counts could not stop a take-off climb on a drone whose
    # hover fit read high (live_20261130_034007 / 035719: pinned at -75, climbed through the 1.38 m geofence).
    max_accel_z_down: float | None = None
    min_xyz: tuple = (-2.78, -2.78, 0.42)
    max_xyz: tuple = (2.78, 2.78, 2.18)
    # LAST-RESORT hard separation + margin (planner physical_sep_m=0.35 + 0.07). It must stay well
    # below the planner's slot spacing (line 0.56 m, circle chord >= 0.578 m): with the old 0.50
    # the controller blocked a swarm sitting exactly on the planner's slots once sigma >= 1.5 cm.
    nominal_sep: float = 0.42
    # v4 tier-1 (hard) clearance: planner physical_sep 0.35 + margin; tier-1 uses a smaller sigma multiplier.
    hard_sep: float = 0.36
    tier1_uncertainty_k: float = 1.0
    # HOLD / LAND phases: estimator may be coasting after a perception gap. Sigma above hold_max_sigma_m
    # is refused; sigma used for separation is capped at hold_sigma_cap_m because the drones are
    # stationary (documented assumption, NOT validated).
    hold_max_sigma_m: float = 0.35
    hold_sigma_cap_m: float = 0.04
    hold_max_extrapolation_s: float = 2.5
    hold_max_packet_age_s: float = 2.5
    landing_min_z: float = -0.10  # TAKEOFF/SETTLE floor tolerance
    landing_phase_min_z: float = -1.0  # LAND: the floor is the target; descent speed is limited by the reference
    command_quantization_margin_m: float = 0.004
    uncertainty_k: float = 3.0
    delay_uncertainty_s: float = 0.015
    # v4: 0.40 -> 0.80 s. A 0.4 s look-ahead cannot brake a 0.55 m/s per-drone closing speed at 0.7 m/s^2
    # (needs ~0.8 s); head-on min separation rose from 0.15-0.22 m to >=0.41 m in the audit grid.
    prediction_horizon_s: float = 0.80
    actuator_lag_s: float = 0.025
    max_extrapolation_s: float = 0.18
    max_packet_age_s: float = 0.15
    max_reference_age_s: float = 0.12
    max_heading_age_s: float = 0.15
    # Must be consistent with nominal_sep and formation spacing:
    # spacing - nominal_sep >= uncertainty_k*hypot(sigma,sigma)  ->  sigma <= ~3 cm for 0.56 m spacing.
    max_sigma_m: float = 0.03
    intended_command_delay_s: float = 0.03  # measured/estimated; not a Pluto specification
    dt_min_s: float = 0.003
    dt_max_s: float = 0.050  # retained for compatibility; enforced as a gap limit
    max_tilt_rad: float = math.radians(12.0)
    # NOT hardware calibrations: preview mapping ONLY
    hover_rc: float = 1500.0
    hover_rc_overrides: dict = field(default_factory=dict)  # calibrated per-drone values, NOT default assumptions
    rc_per_rad_roll: float = 350.0
    rc_per_rad_pitch: float = 350.0
    rc_per_radps_yaw: float = 100.0
    rc_per_mps2_thrust: float = 75.0
    roll_sign: float = 1.0
    pitch_sign: float = 1.0
    yaw_sign: float = 1.0
    yaw_kp: float = 1.7
    yaw_rate_max: float = 0.7
    rc_min: int = 1150
    rc_max: int = 1850
    # geometric proximity / downwash; enforce XY clearance if vertical paths can overlap
    downwash_vertical_m: float = 0.80
    safe_coast_s: float = 0.0
    qp_max_iter: int = 65
    qp_ftol: float = 1e-7
    constraint_tol: float = 1e-5
    allowed_execution_mismatch_s: float = 0.07
    require_flight_ready: bool = True
    # Half-count of RC rounding. Used to TIGHTEN the safety QP so the post-quantization re-check
    # cannot fail merely because the QP solution sits on a constraint boundary.
    quantization_tighten: bool = True
    # ---- per-drone isolation (2026-11-29, fault F1) -------------------------------------------------------------
    # One drone failing ITS OWN checks (stale state / heading, uncertain estimate, outside the geofence, ...) used to
    # block the step for every drone (live_20261129_191743: D3's heading went stale for 0.4 s -> all three coasted on
    # bare hover RC; 192208 / 193820: GEOFENCE_CURRENT of one drone blocked the others for 2.5-3.4 s). Now that drone
    # is EXCLUDED: the others keep flying, and the excluded drone is kept in the safety QP as an obstacle (its last
    # state, zero assumed acceleration, sigma clipped to [obstacle_sigma_m, obstacle_sigma_max_m]).
    obstacle_sigma_m: float = 0.03
    obstacle_sigma_max_m: float = 0.06
    obstacle_max_age_s: float = 1.0  # an excluded drone's last state older than this is not used as an obstacle
    # ---- take-off (2026-11-29, fault F3) ------------------------------------------------------------------------
    # Ground effect: throttle offset (RC counts, preview space) vs estimated height, piecewise linear [(z, counts)].
    # On hardware a Pluto needs ~88 counts less than its 1 m hover throttle at 0.05-0.15 m and ~35 less at 0.15-0.30 m
    # (61 lift-offs, live_20261129_16* - 19*): every lift-off shot up at 0.5-1.3 m/s against a 0.15 m/s reference.
    # () = off (the simulated plant has no ground effect). Set per site in mission.yaml (takeoff.ground_effect_rc).
    ground_effect_rc: tuple = ()
    ground_effect_phases: tuple = ('TAKEOFF', 'SETTLE', 'HOLD')
    ground_effect_land_fade_s: float = 2.0  # in LAND the offset fades out (landing behaviour unchanged after 2 s)
    ground_effect_climb_mps: float = 0.05  # in the zone the height integrator only runs while vz is below this
    # TAKEOFF: the velocity setpoint never climbs faster than the profile velocity + this (no catch-up sprint).
    takeoff_vz_margin_mps: float = 0.15
    takeoff_down_windup_gain: float = 0.25  # TAKEOFF: height integrator winds DOWN at this fraction (see step())
    # 2026-12-01: the same slow down-windup also covers the first N s of SETTLE (a drone reaches +-0.10 m mid-leap; the
    # hover task stays in SETTLE for the whole hover, so it is limited in time). 0 = TAKEOFF only (old behaviour).
    settle_slow_windup_s: float = 6.0
    # 2026-12-01 (F2): take-off base offset in RC counts (<= 0). Applied in TAKEOFF and the first takeoff_base_hold_s of
    # SETTLE, then faded out over takeoff_base_fade_s; changes are moved into the height integrator (bumpless). The lift-off
    # base was 10-50 counts too high (post-arm battery jump, pack spread, ground effect) -> leaps to 1.05-1.50 m
    # (live_20261201_0722..0732). Too low is harmless: the height integrator winds UP at full rate in TAKEOFF. 0 = off.
    takeoff_base_offset_rc: float = 0.0
    takeoff_base_hold_s: float = 3.0
    takeoff_base_fade_s: float = 3.0
    # 2026-12-02 (tag liftfix, on request): floor assist. +floor_assist_rc counts per drone while it is still on the floor
    # (TAKEOFF / SETTLE / HOLD, never yet above floor_assist_until_m), ramped out over floor_assist_fade_s once it passes
    # that height (latched per drone; LAND / full reset re-arms it). Replaces the bridge full-pack +20 (which only helped
    # packs >= 4.10 V, for the whole flight): every pack now gets the full-pack lift-off, and the climb above 0.20 m
    # keeps the -20 base offset -> no extra climb surplus (overshoot guard: 23:09 full packs leapt to 1.18-1.25 m with +20
    # all the way up). NOT moved into the integrator (no bumpless transfer): the surplus really goes away. 0 = off.
    floor_assist_rc: float = 0.0
    floor_assist_until_m: float = 0.20
    floor_assist_fade_s: float = 0.5
    # 2026-12-05 (tag d3assist, on request): per-drone overrides of floor_assist_rc / floor_assist_until_m, keyed by drone
    # id (hardware.yaml drones.Dn.floor_assist_rc / floor_assist_until_m, passed by the hardware launch). Empty = global.
    # For D3 (marker 3): hops to 0.21 m, the +20 switches off at 0.20 m and it falls back to 0.10-0.17 m (020200, 021056).
    floor_assist_rc_overrides: dict = field(default_factory=dict)
    floor_assist_until_overrides: dict = field(default_factory=dict)
    # 2026-12-03 (tag lift4, on request): re-arm the floor assist when a drone that had passed floor_assist_until_m falls
    # back below this height in TAKEOFF / SETTLE / HOLD (a hop that fell back lost the +20 for good: D3, 8 flights 21:06-22:55).
    # 0 = off (old latch).
    floor_assist_rearm_below_m: float = 0.0
    # 2026-12-03 (tag lift4, on request): adaptive floor push. In TAKEOFF / SETTLE a drone below floor_push_below_m whose
    # reference is >= floor_push_gap_m above it for floor_push_delay_s is STUCK: it gets extra throttle that grows at
    # floor_push_rate_rc_s up to floor_push_max_rc. Once it is at/above floor_push_below_m (or not stuck) it fades out at
    # floor_push_max_rc / floor_push_fade_s per second. NOT moved into the integrator. A drone that lifts normally (~1 s)
    # never gets it (the ramp is only 0.15 m above a drone still on the floor ~1.6 s after the ramp starts, + the delay).
    # The re-lift push (relift_rc) counts against it: push = max(0, floor push - relift). 0 = off.
    floor_push_max_rc: float = 0.0
    floor_push_rate_rc_s: float = 40.0
    floor_push_below_m: float = 0.15
    floor_push_gap_m: float = 0.15
    floor_push_delay_s: float = 0.5
    floor_push_fade_s: float = 0.5
    floor_push_reset_above_m: float = 0.30  # the stuck delay starts again only after the drone flew above this
    # 2026-12-03 (tag lift4, on request): fold the ground-effect table change into the height integrator while a drone
    # climbs in TAKEOFF / SETTLE, but only out of POSITIVE integrator (trim wound up on the floor, which also cancelled the
    # table's -30) and never below 0; the folded amount is given back if the drone sinks into the zone again. Without it
    # a drone stuck on the floor kept that trim AND lost the -30 on the way up -> overshoot (223418 1.27 m, 225517 ~2 m).
    ground_effect_fold: bool = False
    # 2026-12-03 (tag lift4, on request): where the height integrator would wind down at takeoff_down_windup_gain
    # (TAKEOFF / first settle_slow_windup_s of SETTLE), it winds down at FULL rate while the drone is more than this above
    # its target AND still climbing (vz > 0). 0 = off (always the slow rate there).
    takeoff_full_down_windup_above_m: float = 0.0
    # 2026-12-01 (on request): re-lift push. A drone that has flown above relift_arm_z_m and then drops below
    # relift_trigger_z_m (any phase except LAND) gets +relift_push_rc throttle counts as feed-forward (on top of the
    # controller's +75 cap) until it is back above relift_release_z_m, then faded out over relift_fade_s. One episode
    # lasts at most relift_max_s; after that it needs to fly above relift_arm_z_m again first. Drones that sank after
    # the lift-off boost faded sat stuck at 0.06-0.16 m (live_20261201_122259 m2, 124158 m0). 0 = off (simulator).
    relift_push_rc: float = 0.0
    # 2026-12-01 (on request): sink catch. While a drone is more than sink_catch_below_m below its target AND falling
    # faster than sink_catch_min_mps (any phase but LAND), add sink_catch_kv x (fall speed - sink_catch_min_mps) m/s^2
    # to its z command (still inside the +max_accel_z limit). Hover / climbing / slow drift stay on the soft gains.
    # Sinks were caught late: 0.25 m low at -0.3 m/s gave only ~+35 counts (live_20261201_133623). 0 = off.
    sink_catch_kv: float = 0.0
    sink_catch_below_m: float = 0.03
    sink_catch_min_mps: float = 0.05
    relift_arm_z_m: float = 0.40
    # 2026-12-01 19:3x (on request, fix b): the re-lift push also helps a drone STUCK near the floor during TAKEOFF /
    # SETTLE that never flew high: below relift_trigger_z_m while its reference is >= relift_takeoff_gap_m above it for
    # relift_takeoff_stuck_s -> same push, release, fade and max time. One such episode per drone until it has flown above
    # relift_arm_z_m. Marker 3 sat at 0-0.23 m for 13-17 s on full packs (live_20261201_192120, 192212). Needs relift_push_rc > 0.
    relift_takeoff_gap_m: float = 0.20
    relift_takeoff_stuck_s: float = 2.0
    # 2026-12-01 19:3x (on request, fix c): in TAKEOFF / SETTLE / HOLD (floor tolerance min_z < 0) the geofence FLOOR row is
    # skipped for a drone below this height. A drone hopping on the floor (z 0.02 m, vz -0.79 m/s) made 'never below
    # -0.10 m within 0.8 s' demand +1.2..+1.7 m/s^2 > the +1.0 cap -> tier-2 'emergency' -> supervisor HOLD of the whole
    # swarm -> take-off ramps restarted (live_20261201_191858, 192120, 192212). The real floor stops it anyway. 0 = off.
    floor_row_free_below_m: float = 0.0
    relift_trigger_z_m: float = 0.30
    relift_release_z_m: float = 0.45
    relift_fade_s: float = 1.5
    relift_max_s: float = 8.0
    # 2026-11-30: low-pass (time constant, s) on the requested z acceleration in TAKEOFF / SETTLE only. At 0.2-0.8 m the
    # camera height bounces (0.32 -> 0.25 -> 0.22 -> 0.36 m while climbing, live_20261130_183126) and the height loop
    # answered with 100-170 count throttle jumps within 0.2 s (jerky lift-off). Safety projection acts after it. 0 = off.
    takeoff_az_smoothing_s: float = 0.0
    takeoff_az_smoothing_phases: tuple = ('TAKEOFF', 'SETTLE')
    # 2026-12-01: in SETTLE only for the first N s (the hover task holds in SETTLE for the whole hover; the 0.2 s lag
    # there made the height swing +-0.1-0.2 m, live_20261201_072348/072518). None = whole SETTLE (old behaviour).
    settle_az_smoothing_window_s: Optional[float] = 6.0
    # ---- damped hold RC (2026-11-29, fault F2) ------------------------------------------------------------------
    # RC for a drone the controller cannot fly this tick (blocked / excluded) until the supervisor takes it over:
    # learned trim + velocity damping instead of bare hover RC (which let a climbing drone keep climbing).
    hold_kv_z: float = 1.2  # 1/s
    hold_kv_xy: float = 0.8  # 1/s
    hold_acc_max: float = 0.50  # m/s^2
    hold_state_max_age_s: float = 0.30  # no damping from a state older than this

    def __post_init__(self):
        for k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
            setattr(self, k, v3(getattr(self, k)))
        if (
            not math.isfinite(self.outer_hz)
            or not math.isfinite(self.inner_hz)
            or self.outer_hz <= 0
            or self.inner_hz < self.outer_hz
            or abs(self.inner_hz / self.outer_hz - round(self.inner_hz / self.outer_hz)) > 1e-6
        ):
            raise ValueError('Outer/inner Hz must form a positive integer rate ratio')
        if (
            self.max_inner_gap_s <= 1 / self.inner_hz
            or self.max_outer_gap_s <= 1 / self.outer_hz
            or self.dt_min_s <= 0
            or self.dt_min_s >= 1 / self.inner_hz
            or self.integral_decay_tau_s <= 0
            or self.max_extrapolation_s <= 0
            or self.intended_command_delay_s < 0
            or self.max_packet_age_s <= 0
        ):
            raise ValueError('Invalid timing or latency limits')


@dataclass
class Command:
    drone_id: str
    accel: np.ndarray
    tilt_roll: float
    tilt_pitch: float
    yaw_rate: float
    thrust_over_mass: float
    rc: tuple[int, int, int, int]  # roll, pitch, yaw, throttle (candidate only)
    predicted_quantized_accel: np.ndarray  # inversion of PREVIEW RC mapping (not a measured plant response)


@dataclass
class Result:
    status: str
    commands: dict[str, Command]
    reason: str = ''
    diagnostics: dict = field(default_factory=dict)
    # drone -> reason it was left out of this step (F1). A SAFE_CANDIDATE has commands only for the others.
    excluded: dict = field(default_factory=dict)


class _DroneFault(ValueError):
    """A per-drone failure inside the safety / command stage: exclude that drone, retry the others."""

    def __init__(self, drone_id, reason):
        super().__init__(reason)
        self.drone_id = drone_id
        self.reason = reason


class CoupledSafety:
    """Linearised, sampled prospective-clearance gate (v4: tiered, never raises on infeasibility).

    NOT a control barrier function and NOT a proof of collision avoidance:
      * it constrains four future instants (t = 0.10, 0.22, 0.45, horizon = 0.80 s) under a constant-acceleration
        prediction, so a pair can close up between samples;
      * each sampled constraint nd.(r + v t + a te^2/2) >= clearance uses the CURRENT line of sight nd
        (unit vector), which is a sound inner approximation of |r + ...| >= clearance at that instant
        (Cauchy-Schwarz) but is not re-linearised over the horizon.
    v4 repairs the audited failure mode (B2): an infeasible constraint set no longer ends the mission.
      tier 0  comfort clearance (nominal_sep, uncertainty_k sigma)       -> minimum-deviation projection
      tier 1  hard clearance (hard_sep, tier1_uncertainty_k sigma)       -> minimum-deviation projection
      tier 2  best effort: LP maximises the minimum margin, then project -> flagged EMERGENCY, the
              independent supervisor must escalate (it is NOT silently accepted).
    The problem is split into independent conflict clusters (drones linked by an active row), so
    unconflicted drones keep their PID command and solve time is bounded by cluster size.
    """

    def __init__(self, cfg: Config):
        self.c = cfg

    def z_limits(self):
        """(lowest, highest) vertical acceleration the controller may command."""
        c = self.c
        down = c.max_accel_z if c.max_accel_z_down is None else c.max_accel_z_down
        return -float(down), float(c.max_accel_z)

    def _quant_bound(self, n):
        """Per-component worst-case world-acceleration error from rounding RC to integers
        (half a count): tilt error ~ T*dphi*sqrt(2) in xy, thrust error in z."""
        c = self.c
        dphi = 0.5 / min(c.rc_per_rad_roll, c.rc_per_rad_pitch)
        qxy = 1.05 * (G + c.max_accel_z) * math.sqrt(2.0) * dphi
        qz = 1.05 * 0.5 / c.rc_per_mps2_thrust
        return np.tile(np.array([qxy, qxy, qz]), n)

    # Retrieves safety parameters (nominal/hard separation distance and uncertainty scaling) for a given tier.
    def _tier_params(self, tier):
        c = self.c
        return (c.nominal_sep, c.uncertainty_k) if tier == 0 else (c.hard_sep, c.tier1_uncertainty_k)

    # Formulates linear collision-avoidance, boundary, and actuation constraint inequalities (A x >= b).
    def _constraints(self, ids, pos, vel, sigma, tier=0, min_z=None, obstacles=None):
        """Rows of A x >= b over x=[a_0,a_1,...] plus the drones each row involves.
        Returns A,b,tags,owners,unsafe_pairs. Already-unsafe pairs are reported, not raised.
        obstacles: [(name, pos[3], vel[3], sigma)] drones that are NOT commanded (excluded this step): they get
        separation rows against every commanded drone with an assumed zero acceleration (no columns of their own)."""
        c = self.c
        n = len(ids)
        dim = 3 * n
        base_sep, ukk = self._tier_params(tier)
        rows = []
        bs = []
        tags = []
        owners = []
        unsafe = []
        ts = (0.10, 0.22, 0.45, c.prediction_horizon_s)

        def pair(i, j, pj, vj, sj, name_j):
            """Separation rows between commanded drone i and drone j (index, or None for an obstacle)."""
            r = pos[i] - pj
            vrel = vel[i] - vj
            uncertainty = ukk * math.hypot(sigma[i], sj)
            delay_buffer = c.delay_uncertainty_s * (np.linalg.norm(vel[i]) + np.linalg.norm(vj))
            clearance = base_sep + c.command_quantization_margin_m + uncertainty + delay_buffer
            dist = float(np.linalg.norm(r))
            if dist < clearance - 1e-7:
                unsafe.append((i, j if j is not None else name_j, dist, clearance))
            for plane in ('xyz', 'xy'):
                if plane == 'xy':
                    if abs(r[2]) - abs(vrel[2]) * c.prediction_horizon_s > c.downwash_vertical_m + uncertainty:
                        continue
                    dims = (0, 1)
                else:
                    dims = (0, 1, 2)
                rd = r[list(dims)]
                vd = vrel[list(dims)]
                nrd = float(np.linalg.norm(rd))
                if (
                    nrd
                    > clearance
                    + np.linalg.norm(vd) * c.prediction_horizon_s
                    + c.max_accel_xy * c.prediction_horizon_s**2
                    + 0.10
                ):
                    continue
                nd = rd / max(nrd, 1e-12)
                if nrd < 1e-9:
                    nd = np.zeros(len(dims))
                    nd[0] = 1.0
                for t in ts:
                    te = max(0.0, t - c.actuator_lag_s)
                    coeff = 0.5 * te * te
                    row = np.zeros(dim)
                    for k, ax in enumerate(dims):
                        row[3 * i + ax] = coeff * nd[k]
                        if j is not None:
                            row[3 * j + ax] = -coeff * nd[k]
                    rows.append(row)
                    bs.append(clearance - float(np.dot(nd, rd + vd * t)))
                    tags.append(f'{ids[i]}/{name_j}:{plane}:{t}')
                    owners.append((i, j) if j is not None else (i,))

        for i in range(n):
            for j in range(i + 1, n):
                pair(i, j, pos[j], vel[j], sigma[j], ids[j])
            for name, po, vo, so in obstacles or ():
                pair(i, None, np.asarray(po, float), np.asarray(vo, float), float(so), f'{name}(excluded)')
        zmin = c.min_xyz[2] if min_z is None else min_z
        for i in range(n):
            # fix c (2026-12-01): no floor row for a drone close to the floor while the floor tolerance applies
            free_floor = bool(c.floor_row_free_below_m > 0 and min_z is not None and min_z < 0
                              and pos[i, 2] < c.floor_row_free_below_m)
            for ax in range(3):
                # 2026-12-01: the geofence is FIXED. Position uncertainty no longer moves its walls (it used to subtract
                # uncertainty_k * sigma, sigma = max of the x/y/z sigmas, so a noisy height shrank x/y). Sigma still
                # widens drone-to-drone clearances above.
                lo_lim = float(zmin if ax == 2 else c.min_xyz[ax])
                up_lim = float(c.max_xyz[ax])
                if not lo_lim - 0.15 <= pos[i, ax] <= up_lim + 0.15:
                    raise ValueError(f'GEOFENCE_CURRENT {ids[i]}')
                for t in ts:
                    te = max(0.0, t - c.actuator_lag_s)
                    coeff = 0.5 * te * te
                    if coeff <= 0:
                        continue
                    row = np.zeros(dim)
                    row[3 * i + ax] = coeff
                    if not (ax == 2 and free_floor):
                        rows.append(row)
                        bs.append(lo_lim - pos[i, ax] - vel[i, ax] * t)
                        tags.append('geofence_low')
                        owners.append((i,))
                    rows.append(-row)
                    bs.append(pos[i, ax] + vel[i, ax] * t - up_lim)
                    tags.append('geofence_high')
                    owners.append((i,))
            sides = 16
            for k in range(sides):
                angle = 2 * math.pi * (k + 0.5) / sides
                row = np.zeros(dim)
                row[3 * i] = -math.cos(angle)
                row[3 * i + 1] = -math.sin(angle)
                rows.append(row)
                bs.append(-c.max_accel_xy * math.cos(math.pi / sides))
                tags.append('accel_xy')
                owners.append((i,))
        A = np.vstack(rows) if rows else np.empty((0, dim))
        return A, np.array(bs, dtype=float), tags, owners, unsafe

    def constraints(self, ids, pos, vel, sigma, tighten=False, tier=0, obstacles=None):
        """A x >= b. tighten=True shrinks each row by the worst-case effect of RC quantisation."""
        A, b, tags, _, _ = self._constraints(ids, pos, vel, sigma, tier, obstacles=obstacles)
        if tighten and len(b):
            b = b + np.abs(A) @ self._quant_bound(len(ids))
        return A, b, tags

    # ------------------------------------------------------------------ cluster solver
    # Solves the convex quadratic program for an interacting cluster of drones minimizing modification from nominal.
    def _solve_cluster(self, A, b, u0, lo, hi, qb):
        """min 0.5|x-u0|^2 s.t. A x >= b, lo<=x<=hi.  Returns (x,status) or (None,'infeasible').
        status: fast | qp | witness.  Tightened rows first, then untightened (half-count slack)."""
        c = self.c
        tol = c.constraint_tol

        def feas(x, bb):
            return np.all(x <= hi + tol) and np.all(x >= lo - tol) and (not len(bb) or np.min(A @ x - bb) >= -tol)

        bt = b + np.abs(A) @ qb if len(b) else b
        if feas(u0, bt):
            return u0.copy(), 'fast'
        for bb, label in ((bt, ''), (b, '_untightened')):
            w = linprog(np.zeros(len(u0)), A_ub=-A, b_ub=-bb, bounds=list(zip(lo, hi)), method='highs')
            if w.status != 0:
                continue
            x0 = w.x
            r = minimize(
                lambda x: 0.5 * np.dot(x - u0, x - u0),
                x0,
                jac=lambda x: x - u0,
                bounds=list(zip(lo, hi)),
                constraints=[{'type': 'ineq', 'fun': lambda x: A @ x - bb, 'jac': lambda x: A}],
                method='SLSQP',
                options={'maxiter': c.qp_max_iter, 'ftol': c.qp_ftol},
            )
            if feas(r.x, bb) and (0.5 * np.dot(r.x - u0, r.x - u0) <= 0.5 * np.dot(x0 - u0, x0 - u0) + 1e-9):
                return r.x, 'qp' + label
            return x0, 'witness' + label
        return None, 'infeasible'

    # Solves a relaxed linear program maximizing soft constraint safety margins when QP is infeasible (Tier 2).
    def _best_effort(self, A, b, u0, lo, hi, soft):
        """Tier 2: maximise the minimum margin t over the SOFT rows (separation, geofence) while the HARD
        rows (actuator-envelope polygon) stay strictly satisfied; then project u0 onto the relaxed set."""
        m, d = A.shape
        soft = np.asarray(soft, bool)
        # variables [x, t]; maximise t  ->  minimise -t ;  soft rows: A x - t >= b  ->  -A x + t <= -b
        cost = np.zeros(d + 1)
        cost[-1] = -1.0
        tcol = np.where(soft, 1.0, 0.0).reshape(-1, 1)
        Aub = np.hstack([-A, tcol])
        bub = -b
        res = linprog(cost, A_ub=Aub, b_ub=bub, bounds=list(zip(lo, hi)) + [(-5.0, 5.0)], method='highs')
        if res.status != 0:
            return np.clip(np.zeros(d), lo, hi), -5.0
        x = res.x[:d]
        t = float(res.x[-1])
        bb = b + np.where(soft, min(t, 0.0) - 1e-6, 0.0)
        r = minimize(
            lambda z: 0.5 * np.dot(z - u0, z - u0),
            x,
            jac=lambda z: z - u0,
            bounds=list(zip(lo, hi)),
            constraints=[{'type': 'ineq', 'fun': lambda z: A @ z - bb, 'jac': lambda z: A}],
            method='SLSQP',
            options={'maxiter': self.c.qp_max_iter, 'ftol': self.c.qp_ftol},
        )
        ok = np.all(r.x <= hi + 1e-6) and np.all(r.x >= lo - 1e-6) and np.min(A @ r.x - bb) >= -1e-5
        return (r.x if ok else x), t, bb

    # Projects nominal accelerations onto collision-free set using tiered QP optimization.
    def project(self, ids, pos, vel, sigma, nominal, min_z=None, obstacles=None):
        """Returns (safe_accel (n,3), modified, diag). Never raises on infeasibility.
        Outer loop: after the cluster solves, ALL tier-1 rows are re-checked on the assembled command;
        a violated row merges its drones into a cluster and the solve repeats (max 4 passes)."""
        c = self.c
        n = len(ids)
        d = 3 * n
        A0, b0, tg0, own0, uns0 = self._constraints(ids, pos, vel, sigma, 0, min_z, obstacles)
        z_lo, z_hi = self.z_limits()
        lo = np.tile([-c.max_accel_xy, -c.max_accel_xy, z_lo], n)
        hi = np.tile([c.max_accel_xy, c.max_accel_xy, z_hi], n)
        u0 = np.clip(nominal.reshape(d), lo, hi)
        qb_full = self._quant_bound(n)
        b0t = (b0 + np.abs(A0) @ qb_full) if len(b0) else b0
        slack0 = (A0 @ u0 - b0t) if len(b0) else np.empty(0)
        react = 0.30
        base_work = set(np.where(slack0 < react)[0].tolist()) if len(b0) else set()
        unsafe0 = [(ids[i], ids[j] if isinstance(j, int) else j, dd, cc) for i, j, dd, cc in uns0]
        if not len(b0) or np.all(slack0 >= -c.constraint_tol):
            return (
                nominal.copy(),
                False,
                {
                    'constraints': len(b0),
                    'solver': 'fast_path',
                    'tier': 0,
                    'emergency': False,
                    'unsafe_pairs': unsafe0,
                    'verify_rows': None,
                    'verify': (A0, b0),
                    'min_z': min_z,
                    'obstacles': obstacles,
                },
            )
        A1 = b1 = own1 = None
        extra = set()
        for outer in range(4):
            work = sorted(base_work | extra)
            parent = list(range(n))

            def find(x):
                while parent[x] != x:
                    parent[x] = parent[parent[x]]
                    x = parent[x]
                return x

            for k in work:
                o = own0[k]
                for q in o[1:]:
                    ra, rb = find(o[0]), find(q)
                    if ra != rb:
                        parent[rb] = ra
            violated = [k for k in work if slack0[k] < -c.constraint_tol]
            clusters = {}
            for k in violated:
                clusters.setdefault(find(own0[k][0]), set())
            for k in work:
                r_ = find(own0[k][0])
                if r_ in clusters:
                    clusters[r_].update(own0[k])
            x = u0.copy()
            tier_used = 0
            emergency = False
            solvers = []
            vrows = []
            emerg_drones = set()
            for members in clusters.values():
                mem = sorted(members)
                ms = set(mem)
                idx = np.array([3 * i + k for i in mem for k in range(3)])
                sel0 = [k for k, o in enumerate(own0) if all(q in ms for q in o) and (k in work or slack0[k] < react)]
                xc = None
                for it in range(4):
                    Ac = A0[np.ix_(sel0, idx)]
                    bc = b0[sel0]
                    xc, status = self._solve_cluster(Ac, bc, u0[idx], lo[idx], hi[idx], qb_full[idx])
                    if xc is None:
                        break
                    full = u0.copy()
                    full[idx] = xc
                    bad = [
                        k
                        for k, o in enumerate(own0)
                        if all(q in ms for q in o) and k not in sel0 and (A0[k] @ full - b0[k]) < -c.constraint_tol
                    ]
                    if not bad:
                        break
                    sel0 = sel0 + bad
                if xc is not None:
                    x[idx] = xc
                    solvers.append(status)
                    vrows.append((idx, Ac, bc))
                    continue
                if A1 is None:
                    A1, b1, tg1, own1, _ = self._constraints(ids, pos, vel, sigma, 1, min_z, obstacles)
                sel1 = [k for k, o in enumerate(own1) if all(q in ms for q in o)]
                Ac1 = A1[np.ix_(sel1, idx)]
                bc1 = b1[sel1]
                xc, status = self._solve_cluster(Ac1, bc1, u0[idx], lo[idx], hi[idx], qb_full[idx])
                if xc is not None:
                    x[idx] = xc
                    tier_used = max(tier_used, 1)
                    solvers.append('tier1_' + status)
                    vrows.append((idx, Ac1, bc1))
                    continue
                soft = [tg1[k] != 'accel_xy' for k in sel1]
                xc, t_star, bbr = self._best_effort(Ac1, bc1, u0[idx], lo[idx], hi[idx], soft)
                x[idx] = xc
                tier_used = 2
                emergency = True
                emerg_drones.update(mem)
                solvers.append(f'tier2_best_effort(margin={t_star:.4f})')
                vrows.append((idx, Ac1, bbr))
            # global re-check of the assembled command against ALL hard-tier rows
            if A1 is None:
                A1, b1, tg1, own1, _ = self._constraints(ids, pos, vel, sigma, 1, min_z, obstacles)
            viol = A1 @ x - b1 + np.abs(A1) @ qb_full if len(b1) else np.empty(0)
            bad1 = [k for k in range(len(b1)) if viol[k] < -c.constraint_tol and not (set(own1[k]) & emerg_drones)]
            if not bad1:
                break
            extra_before = len(extra)
            for k in bad1:
                for k0, o in enumerate(own0):
                    if set(o) == set(own1[k]) or (len(o) == 2 and len(own1[k]) == 2 and set(o) == set(own1[k])):
                        extra.add(k0)
            if len(extra) == extra_before:
                break
        sel = [k for k in range(len(b1)) if not (set(own1[k]) & emerg_drones)] if len(b1) else []
        if len(sel):
            vrows.append((np.arange(d), A1[sel], b1[sel]))
        diag = {
            'constraints': len(b0),
            'working_rows': len(work),
            'solver': '+'.join(solvers) if solvers else 'unconflicted',
            'tier': tier_used,
            'emergency': emergency,
            'clusters': [sorted(m) for m in clusters.values()],
            'unsafe_pairs': unsafe0,
            'verify_rows': vrows,
            'verify': None,
            'passes': outer + 1,
            'min_z': min_z,
            'obstacles': obstacles,
        }
        modified = bool(np.linalg.norm(x - u0) > 1e-9) or bool(np.linalg.norm(u0 - nominal.reshape(d)) > 1e-9)
        return x.reshape((n, 3)), modified, diag

    # Verifies that commanded accelerations satisfy pairwise clearance and workspace limits post-quantization.
    def verify(self, ids, pos, vel, sigma, accel, diag=None):
        """Post-quantisation re-check against the SAME rows the projection used (including any
        tier relaxation). Allowance = half-count RC rounding only; motor response is NOT modelled here."""
        c = self.c
        z_lo, z_hi = self.z_limits()
        if np.any(np.linalg.norm(accel[:, :2], axis=1) > c.max_accel_xy + 0.02) or np.any(
            (accel[:, 2] > z_hi + 0.02) | (accel[:, 2] < z_lo - 0.02)
        ):
            raise ValueError('POST_MAPPING_ACCEL_ENVELOPE_VIOLATION')
        flat = accel.flatten()
        qb = self._quant_bound(len(ids))
        if diag is not None and diag.get('verify_rows') is not None:
            for idx, Ac, bc in diag['verify_rows']:
                if len(bc) and float(np.min(Ac @ flat[idx] - bc + np.abs(Ac) @ qb[idx])) < -c.constraint_tol:
                    raise ValueError('POST_MAPPING_SAFETY_VIOLATION')
            return
        mz = None if diag is None else diag.get('min_z')
        ob = None if diag is None else diag.get('obstacles')
        A, b, _, _, _ = self._constraints(ids, pos, vel, sigma, 0, mz, ob)
        if diag is not None and diag.get('tier', 0) > 0:
            A, b, _, _, _ = self._constraints(ids, pos, vel, sigma, 1, mz, ob)
        if len(b) and float(np.min(A @ flat - b + np.abs(A) @ qb)) < -c.constraint_tol:
            raise ValueError('POST_MAPPING_SAFETY_VIOLATION')


class SwarmController:
    def __init__(self, cfg: Optional[Config] = None):
        self.cfg = cfg or Config()
        self.safety = CoupledSafety(self.cfg)
        self.int_p: Dict[str, np.ndarray] = {}
        self.int_v: Dict[str, np.ndarray] = {}
        self.last_t: Optional[float] = None
        self.last_outer_t: Optional[float] = None
        self.next_outer_due: Optional[float] = None
        self.held_position_correction: Dict[str, np.ndarray] = {}
        self.outer_update_count = 0
        self.inner_update_count = 0
        self.last_phase: Optional[str] = None
        self.held_yaw: Dict[str, float] = {}
        self.last_velocity: Dict[str, np.ndarray] = {}
        self.filtered_measured_accel: Dict[str, np.ndarray] = {}
        self.smoothed_az: Dict[str, float] = {}  # take-off z command low-pass state (takeoff_az_smoothing_s)
        self.last_good_t: Optional[float] = None  # last time the integrators were valid
        self.land_t0: Optional[float] = None  # when the current LAND phase began (ground-effect fade); not reset()
        self.settle_t0: Optional[float] = None  # when the current SETTLE phase began (settle_slow_windup_s); not reset()
        self.last_base_off: Optional[float] = None  # F2 take-off base offset applied on the previous tick; not reset()
        self.relift: Dict[str, dict] = {}  # re-lift push state per drone (relift_rc); cleared by a full reset()
        self.floor_assist: Dict[str, dict] = {}  # floor assist state per drone (floor_assist_rc); cleared by a full reset()
        self.floor_push: Dict[str, dict] = {}  # adaptive floor push state per drone (floor_push_rc); cleared by a full reset()
        self.ge_fold: Dict[str, dict] = {}  # ground-effect fold state per drone (ground_effect_fold); cleared by a full reset()

    # Resets controller integrators, loop timing, and held state (optionally retaining hover trim).
    def reset(self, keep_trim: bool = False):
        """keep_trim=True: timing/held-output state is dropped but the integrators (plant trim)
        and the yaw hold survive; they are cleared by step() if no good tick for integral_keep_s."""
        self.last_t = None
        self.last_outer_t = None
        self.next_outer_due = None
        self.held_position_correction.clear()
        self.last_velocity.clear()
        self.filtered_measured_accel.clear()
        self.smoothed_az.clear()
        if not keep_trim:
            self.int_p.clear()
            self.int_v.clear()
            self.held_yaw.clear()
            self.last_good_t = None
            self.relift.clear()
            self.floor_assist.clear()
            self.floor_push.clear()
            self.ge_fold.clear()
        self.last_phase = None

    def _forget_drone(self, d):
        """Excluded this step: its held output / derivative state re-initialises when it comes back; trim is kept."""
        self.held_position_correction.pop(d, None)
        self.last_velocity.pop(d, None)
        self.filtered_measured_accel.pop(d, None)
        self.smoothed_az.pop(d, None)

    # Ground-effect throttle offset (RC counts, preview space) at height z (F3).
    def takeoff_base_offset(self, phase, now=None):
        """F2 (2026-12-01): RC counts added to the throttle base right after lift-off (see takeoff_base_offset_rc)."""
        c = self.cfg
        off = float(c.takeoff_base_offset_rc)
        if off == 0.0:
            return 0.0
        if phase == 'TAKEOFF':
            return off
        if phase == 'SETTLE' and self.settle_t0 is not None and now is not None:
            el = float(now) - self.settle_t0
            if el < c.takeoff_base_hold_s:
                return off
            if c.takeoff_base_fade_s > 0 and el < c.takeoff_base_hold_s + c.takeoff_base_fade_s:
                return off * (1.0 - (el - c.takeoff_base_hold_s) / c.takeoff_base_fade_s)
        return 0.0

    def ground_effect_rc(self, z, phase, now=None):
        """Throttle feed-forward in RC counts: ground-effect table + F2 take-off base offset."""
        return self._ground_effect_table(z, phase, now) + self.takeoff_base_offset(phase, now)

    def floor_assist_rc(self, d, z, phase, now):
        """Floor assist in RC counts for drone d at height z (see floor_assist_rc). Safe to call more than once per tick."""
        c = self.cfg
        add = float(c.floor_assist_rc_overrides.get(d, c.floor_assist_rc))               # tag d3assist
        until = float(c.floor_assist_until_overrides.get(d, c.floor_assist_until_m))
        if add <= 0.0 or z is None or now is None or not math.isfinite(float(z)):
            return 0.0
        z, now = float(z), float(now)
        st = self.floor_assist.setdefault(d, {'lifted': None, 'last': 0.0})
        if phase == 'LAND':
            st.update(lifted=None, last=0.0)
            return 0.0
        if (st['lifted'] is not None and c.floor_assist_rearm_below_m > 0.0
                and phase in ('TAKEOFF', 'SETTLE', 'HOLD') and z < c.floor_assist_rearm_below_m):
            st['lifted'] = None                              # fell back to the floor: assist on again (tag lift4)
        if st['lifted'] is None:
            if phase not in ('TAKEOFF', 'SETTLE', 'HOLD'):
                st['last'] = 0.0
                return 0.0
            if z <= until:
                st['last'] = add
                return add
            st['lifted'] = now
        k = 1.0 - (now - st['lifted']) / c.floor_assist_fade_s if c.floor_assist_fade_s > 0 else 0.0
        st['last'] = add * k if k > 0.0 else 0.0
        return st['last']

    def floor_push_rc(self, d, z, phase, now, ref_z=None):
        """Adaptive floor push in RC counts for drone d (see floor_push_max_rc). Call once per drone per tick.
        Before the re-lift push is subtracted (step() does that)."""
        c = self.cfg
        top = float(c.floor_push_max_rc)
        if top <= 0.0 or z is None or now is None or not math.isfinite(float(z)):
            return 0.0
        z, now = float(z), float(now)
        st = self.floor_push.setdefault(d, {'v': 0.0, 'stuck': None, 't': None})
        dt = 0.0 if st['t'] is None else max(0.0, min(now - st['t'], 0.2))
        st['t'] = now
        fade = (top / c.floor_push_fade_s) * dt if c.floor_push_fade_s > 0 else top
        ok_phase = phase in ('TAKEOFF', 'SETTLE')
        stuck = (ok_phase and z < c.floor_push_below_m and ref_z is not None and math.isfinite(float(ref_z))
                 and float(ref_z) - z >= c.floor_push_gap_m)
        if stuck:
            if st['stuck'] is None:
                st['stuck'] = now
            grow_dt = min(dt, now - st['stuck'] - c.floor_push_delay_s)   # growth starts exactly at the delay
            if grow_dt > 0.0:
                st['v'] = min(top, st['v'] + c.floor_push_rate_rc_s * grow_dt)
        else:
            st['v'] = max(0.0, st['v'] - fade)
            # the stuck timer survives a hop up to reset height (kept >= below + 0.15 m, tag pushA)
            reset_z = max(c.floor_push_reset_above_m, c.floor_push_below_m + 0.15)
            if not ok_phase or z > reset_z or z < c.floor_push_below_m:
                st['stuck'] = None          # (low but not stuck = ramp not started / HOLD; a hop keeps the timer)
        return st['v']

    def _ge_fold_step(self, d, z, phase):
        """ground_effect_fold: move a climb-out change of the ground-effect table into the height integrator (tag lift4)."""
        c = self.cfg
        if not c.ground_effect_fold or not c.ground_effect_rc or c.vel_ki[2] <= 0 or z is None:
            return
        g = self._ground_effect_table(z, phase)          # phase-independent part is fine: only used in TAKEOFF / SETTLE
        st = self.ge_fold.setdefault(d, {'g': None, 'folded': 0.0})
        if phase not in ('TAKEOFF', 'SETTLE') or not math.isfinite(g):
            st['g'] = None
            if phase == 'LAND':
                st['folded'] = 0.0
            return
        prev, st['g'] = st['g'], g
        if prev is None or g == prev or d not in self.int_v:
            return
        k = c.rc_per_mps2_thrust * c.vel_ki[2]            # RC counts per unit of integrator state
        iz_rc = float(self.int_v[d][2]) * k
        dg = g - prev                                      # > 0: climbing out (table -> 0), < 0: sinking back
        if dg > 0:
            take = min(dg, max(0.0, iz_rc))
            st['folded'] += take
            iz_rc -= take
        else:
            back = min(-dg, st['folded'])
            st['folded'] -= back
            iz_rc += back
        lim = c.int_accel_limit_z * c.rc_per_mps2_thrust
        self.int_v[d][2] = float(np.clip(iz_rc, -lim, lim)) / k

    def relift_rc(self, d, z, phase, now, ref_z=None):
        """Re-lift push in RC counts for drone d at height z (see relift_push_rc). Call once per drone per tick.
        ref_z: the drone's reference height (enables the TAKEOFF / SETTLE stuck-near-the-floor trigger, fix b)."""
        c = self.cfg
        push = float(c.relift_push_rc)
        if push <= 0.0 or z is None or now is None or not math.isfinite(float(z)):
            return 0.0
        z, now = float(z), float(now)
        st = self.relift.setdefault(d, {'high': False, 'on': None, 'off': None, 'stuck': None, 'tk_used': False})
        if phase == 'LAND':
            st.update(high=False, on=None, off=None, stuck=None, tk_used=False)
            return 0.0
        if z > c.relift_arm_z_m:
            st['high'] = True
            st['tk_used'] = False
        # fix b: stuck near the floor in TAKEOFF / SETTLE (never flew high), reference well above it
        stuck = (phase in ('TAKEOFF', 'SETTLE') and not st['high'] and not st.get('tk_used') and ref_z is not None
                 and math.isfinite(float(ref_z)) and z < c.relift_trigger_z_m
                 and float(ref_z) - z >= c.relift_takeoff_gap_m)
        if not stuck:
            st['stuck'] = None
        elif st.get('stuck') is None:
            st['stuck'] = now
        if st['on'] is None:
            if st['high'] and z < c.relift_trigger_z_m:
                st['on'], st['off'] = now, None
            elif stuck and now - st['stuck'] >= c.relift_takeoff_stuck_s:
                st['on'], st['off'], st['tk_used'] = now, None, True
        elif z > c.relift_release_z_m:
            st['on'], st['off'] = None, now
        elif now - st['on'] > c.relift_max_s:
            st.update(high=False, on=None, off=now)          # give up until it has flown high again
        st['last'] = 0.0
        if st['on'] is not None:
            st['last'] = push
            return push
        if st['off'] is not None:
            k = 1.0 - (now - st['off']) / c.relift_fade_s if c.relift_fade_s > 0 else 0.0
            if k > 0.0:
                st['last'] = push * k
                return push * k
            st['off'] = None
        return 0.0

    def _ground_effect_table(self, z, phase, now=None):
        c = self.cfg
        if not c.ground_effect_rc or z is None or not math.isfinite(float(z)):
            return 0.0
        g = float(np.interp(float(z), [p[0] for p in c.ground_effect_rc], [p[1] for p in c.ground_effect_rc]))
        if phase in c.ground_effect_phases:
            return g
        if phase == 'LAND' and self.land_t0 is not None and now is not None and c.ground_effect_land_fade_s > 0:
            return g * max(0.0, 1.0 - (now - self.land_t0) / c.ground_effect_land_fade_s)
        return 0.0

    # Inverts nominal quadrotor flight kinematics to translate 3D acceleration and yaw into 4-channel RC commands.
    def _command(self, drone_id, accel, yaw, yaw_ref, extra_rc=0.0):
        """extra_rc: plant feed-forward in RC counts (ground effect). It changes the throttle that produces `accel`,
        not the acceleration model, so the quantised-acceleration inversion removes it again."""
        c = self.cfg
        # R = Rz(yaw) Ry(pitch) Rx(roll), body FLU. The desired thrust vector is m(a + ge_z).
        w = accel + np.array([0.0, 0.0, G])
        T = float(np.linalg.norm(w))
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        bx = cy * w[0] + sy * w[1]
        by = -sy * w[0] + cy * w[1]
        phi = math.asin(float(np.clip(-by / T, -1.0, 1.0)))
        theta = math.atan2(bx, w[2])
        if max(abs(phi), abs(theta)) > c.max_tilt_rad + 1e-9:
            raise ValueError('ATTITUDE_LIMIT - command would saturate')
        yawrate = float(np.clip(c.yaw_kp * wrap(yaw_ref - yaw), -c.yaw_rate_max, c.yaw_rate_max))
        hover = float(c.hover_rc_overrides.get(drone_id, c.hover_rc))
        raw = np.array(
            [
                1500 + c.roll_sign * c.rc_per_rad_roll * phi,
                1500 + c.pitch_sign * c.rc_per_rad_pitch * theta,
                1500 + c.yaw_sign * c.rc_per_radps_yaw * yawrate,
                hover + float(extra_rc) + c.rc_per_mps2_thrust * (T - G),
            ],
            dtype=float,
        )
        if not np.all(np.isfinite(raw)) or np.any(raw < c.rc_min) or np.any(raw > c.rc_max):
            raise ValueError('RC_SATURATION - calibration/flight envelope invalid')
        # Quantize to actual RC integer values, then invert the *nominal* mapping
        # so final safety checks include integer quantization. This is still
        # NOT a validated motor/plant response model.
        rc = tuple(int(round(v)) for v in raw)
        phi_q = (rc[0] - 1500) / (c.roll_sign * c.rc_per_rad_roll)
        theta_q = (rc[1] - 1500) / (c.pitch_sign * c.rc_per_rad_pitch)
        Tq = G + (rc[3] - hover - float(extra_rc)) / c.rc_per_mps2_thrust
        vx = Tq * math.sin(theta_q) * math.cos(phi_q)
        vy = -Tq * math.sin(phi_q)
        vz = Tq * math.cos(theta_q) * math.cos(phi_q)
        aq = np.array([cy * vx - sy * vy, sy * vx + cy * vy, vz - G])
        return Command(drone_id, accel.copy(), phi, theta, yawrate, T, rc, aq)

    # F2: RC for a drone the controller cannot fly this tick (blocked step / excluded drone).
    def damped_hold_rc(self, drone_id, state=None, heading=None, now=None, phase='HOLD'):
        """Learned trim + velocity damping (stop where it is) instead of bare hover RC.
        state needs .p .v .receive_stamp (core State or the node's raw estimate); heading .yaw .receive_stamp.
        Without a fresh state: trim only (level). Without a fresh heading: level, vertical damping only.
        Never raises. The supervisor's fallback (altitude hold) takes the drone over within ~0.1-0.5 s."""
        c = self.cfg
        hover = float(c.hover_rc_overrides.get(drone_id, c.hover_rc))
        iv = self.int_v.get(drone_id)
        acc = np.zeros(3) if iv is None else np.asarray(c.vel_ki * iv, float).copy()  # learned trim (m/s^2)
        z = None
        level = True
        try:
            fresh = (
                state is not None
                and now is not None
                and now - float(state.receive_stamp) <= c.hold_state_max_age_s
                and np.all(np.isfinite(state.v))
                and np.all(np.isfinite(state.p))
            )
            if fresh:
                v = np.asarray(state.v, float)
                z = float(state.p[2])
                acc[2] += float(np.clip(-c.hold_kv_z * v[2], -c.hold_acc_max, c.hold_acc_max))
                if (
                    heading is not None
                    and math.isfinite(float(heading.yaw))
                    and now - float(heading.receive_stamp) <= c.hold_state_max_age_s
                ):
                    acc[:2] = limit_norm(acc[:2] + limit_norm(-c.hold_kv_xy * v[:2], c.hold_acc_max), c.hold_acc_max)
                    level = False
        except (TypeError, ValueError, AttributeError):
            pass
        acc[2] = float(np.clip(acc[2], *self.safety.z_limits()))
        extra = self.ground_effect_rc(z, phase, now)
        if not level:
            try:
                yaw = float(heading.yaw)
                return tuple(self._command(drone_id, acc, yaw, yaw, extra).rc)
            except (ValueError, TypeError):
                pass
        thr = hover + extra + c.rc_per_mps2_thrust * float(acc[2])
        return (1500, 1500, 1500, int(round(float(np.clip(thr, c.rc_min, c.rc_max)))))

    def _drone_check(self, d, now, t_exec, st, ref, hd, degraded_phase):
        """Per-drone input checks (the old swarm-wide blocks). Returns a reason string or None."""
        c = self.cfg
        if st is None or hd is None:
            return 'MISSING_STATE_OR_HEADING'
        if abs(ref.stamp - t_exec) > c.allowed_execution_mismatch_s:
            return 'REFERENCE_EXECUTION_TIME_MISMATCH'
        if now - ref.receive_stamp > c.max_reference_age_s or now - ref.receive_stamp < -0.05:
            return 'REFERENCE_STALE'
        if c.require_flight_ready and not st.flight_ready:
            return 'ESTIMATOR_NOT_FLIGHT_READY'
        if st.status not in ('TRACKING', 'PREDICTED'):
            return 'ESTIMATOR_UNHEALTHY'
        if st.sigma > (c.hold_max_sigma_m if degraded_phase else c.max_sigma_m):
            return 'ESTIMATOR_UNCERTAIN'
        pkt_age_limit = c.hold_max_packet_age_s if degraded_phase else c.max_packet_age_s
        if now - st.receive_stamp > pkt_age_limit or now - hd.receive_stamp > c.max_heading_age_s:
            return 'STATE_OR_YAW_STALE'
        if not math.isfinite(hd.yaw) or not math.isfinite(hd.stamp):
            return 'INVALID_YAW'
        # No demand to use estimator quaternion: its orientation is a deliberate dummy.
        if abs(t_exec - hd.stamp) > c.max_heading_age_s + c.intended_command_delay_s:
            return 'HEADING_TIME_MISMATCH'
        return None

    def _obstacle(self, d, st, now, t_exec):
        """(name, pos, vel, sigma) of an excluded drone for the safety QP, or None if its state is unusable."""
        c = self.cfg
        if st is None or now - st.receive_stamp > c.obstacle_max_age_s:
            return None
        p, v = np.asarray(st.p, float), np.asarray(st.v, float)
        if not (np.all(np.isfinite(p)) and np.all(np.isfinite(v))):
            return None
        dt = float(np.clip(t_exec - st.stamp, 0.0, 0.30))
        s = float(np.clip(st.sigma if math.isfinite(st.sigma) else c.obstacle_sigma_max_m, c.obstacle_sigma_m,
                          c.obstacle_sigma_max_m))
        return (d, p + v * dt, v, s)

    # Computes one synchronous cascaded control cycle across outer position loop, inner velocity loop, and safety gate.
    def step(
        self,
        now: float,
        states: dict[str, State],
        refs: dict[str, Reference],
        headings: dict[str, Heading],
        phase: str = 'WAVE',
        exclude: Optional[dict] = None,
    ) -> Result:
        """exclude: {drone: reason} the caller already knows cannot be flown this tick (estimator health stale ...).
        Per-drone failures exclude only that drone (Result.excluded); the step is BLOCKED only by swarm-wide
        problems (no references, loop timing, coupled safety verification) or when every drone is excluded."""
        c = self.cfg
        excluded: Dict[str, str] = {}

        def block(msg):
            # A rejected cycle must not leave an old velocity setpoint or a large
            # unintegrated dt to be silently reused after recovery. Trim (integrators) is kept
            # for short interruptions so one late tick does not discard the learned hover trim.
            self.reset(keep_trim=True)
            return Result('BLOCKED', {}, msg, excluded=dict(excluded))

        if not refs:
            return block('NO_PLANNER_REFERENCES')
        all_ids = sorted(refs)
        if not (MIN_DRONES <= len(all_ids) <= MAX_DRONES):
            return block(f'REQUIRES_{MIN_DRONES}_TO_{MAX_DRONES}_DRONES')
        if self.last_phase is not None and self.last_phase != phase:
            self.reset(keep_trim=True)  # held position output re-initialises; trim and yaw hold kept
        self.last_phase = phase
        if phase == 'LAND':
            self.land_t0 = self.land_t0 if self.land_t0 is not None else now
        else:
            self.land_t0 = None
        if phase == 'SETTLE':
            self.settle_t0 = self.settle_t0 if self.settle_t0 is not None else now
        else:
            self.settle_t0 = None
        slow_down_windup = phase == 'TAKEOFF' or (
            phase == 'SETTLE' and self.settle_t0 is not None and now - self.settle_t0 < c.settle_slow_windup_s)
        if self.last_good_t is not None and now - self.last_good_t > c.integral_keep_s:
            self.int_p.clear()
            self.int_v.clear()
            self.held_yaw.clear()
            self.last_good_t = None
        # F2: when the take-off base offset changes (fade, phase change) move the step into the height integrator so the
        # throttle does not jump; the integrator then corrects it at its normal rate.
        base_off = self.takeoff_base_offset(phase, now)
        if self.last_base_off is not None and base_off != self.last_base_off and c.vel_ki[2] > 0:
            dz = (base_off - self.last_base_off) / (c.rc_per_mps2_thrust * c.vel_ki[2])
            for iv in self.int_v.values():
                iv[2] -= dz
        self.last_base_off = base_off
        t_exec = now + c.intended_command_delay_s
        degraded_phase = phase in ('HOLD', 'LAND')
        # ---- per-drone checks (F1): a failing drone is excluded, the others are still flown ----------------------
        for d, why in (exclude or {}).items():
            if d in refs:
                excluded[d] = str(why)
        for d in all_ids:
            if d not in excluded:
                why = self._drone_check(d, now, t_exec, states.get(d), refs[d], headings.get(d), degraded_phase)
                if why:
                    excluded[d] = why
        min_z = (
            c.landing_phase_min_z
            if phase == 'LAND'
            # HOLD too: a hold called during take-off (supervisor ESTIMATE_JUMP etc.) holds the drone where it
            # is, often below the cruise floor min_xyz z (0.42 m on hardware). With the cruise floor the
            # controller raised GEOFENCE_CURRENT and dropped control exactly when the drone had to be stopped
            # (live_20261119_233224: hold at 0.3 m -> blocked -> fallback -> land).
            else (c.landing_min_z if phase in ('TAKEOFF', 'SETTLE', 'HOLD') else None)
        )
        zmin = c.min_xyz[2] if min_z is None else min_z
        pos_d, sig_d = {}, {}
        for d in all_ids:
            if d in excluded:
                continue
            try:
                pos_d[d] = states[d].at(t_exec, c.hold_max_extrapolation_s if degraded_phase else c.max_extrapolation_s)
            except ValueError as ex:
                excluded[d] = str(ex)
                continue
            s = states[d].uncertainty_at(t_exec, c.prediction_accel_sigma, c.prediction_clock_sigma_s)
            sig_d[d] = min(s, c.hold_sigma_cap_m) if degraded_phase else s
            # current-position geofence (same test as CoupledSafety._constraints, tier 0): outside by > 0.15 m means
            # the QP cannot bring it back within its horizon -> this drone is the supervisor's (fallback), not ours
            for ax in range(3):
                lo_lim = float(zmin if ax == 2 else c.min_xyz[ax])      # fixed fence: no sigma (2026-12-01)
                up_lim = float(c.max_xyz[ax])
                if not lo_lim - 0.15 <= pos_d[d][ax] <= up_lim + 0.15:
                    excluded[d] = f'GEOFENCE_CURRENT {d}'
                    break
        ids = [d for d in all_ids if d not in excluded]
        for d in excluded:
            self._forget_drone(d)
        if not ids:
            return block(excluded[all_ids[0]])
        # ---- swarm-wide loop timing ---------------------------------------------------------------------------------
        # The inner loop runs at the caller's 50 Hz cadence. The outer loop is
        # scheduled by the actual clock, not by counting calls, to avoid drift.
        if self.last_t is None:
            dt = 0.0
        else:
            dt = now - self.last_t
            if not math.isfinite(dt) or dt <= 0:
                return block('CONTROL_CLOCK_NOT_MONOTONIC')
            if dt < c.dt_min_s:
                return block('CONTROL_LOOP_TOO_FAST')
            if dt > min(c.dt_max_s, c.max_inner_gap_s):
                return block('CONTROL_LOOP_GAP')
        outer_due = self.next_outer_due is None or now + c.outer_schedule_tolerance_s >= self.next_outer_due
        dt_outer = 0.0
        if outer_due and self.last_outer_t is not None:
            dt_outer = now - self.last_outer_t
            if dt_outer > c.max_outer_gap_s or dt_outer <= 0:
                return block('OUTER_LOOP_GAP')
        self.last_t = now
        if outer_due:
            self.last_outer_t = now
            if self.next_outer_due is None:
                self.next_outer_due = now + 1 / c.outer_hz
            else:
                while self.next_outer_due <= now + c.outer_schedule_tolerance_s:
                    self.next_outer_due += 1 / c.outer_hz
            self.outer_update_count += 1
        self.inner_update_count += 1
        # ---- nominal PID per drone ----------------------------------------------------------------------------------
        nom = {}
        ep = {}
        ev = {}
        saturated = {}
        z_block = {}  # height integrator held this tick (conditional anti-windup, z axis)
        full_down = {}  # tag lift4: full-rate down-windup this tick
        fresh_outer = set()
        for d in ids:
            r = refs[d]
            p = pos_d[d]
            v = states[d].v
            self._ge_fold_step(d, float(p[2]), phase)       # tag lift4 (no-op unless ground_effect_fold)
            # Predicted execution reference at r.stamp. Small <70ms mismatch
            # adjusted by local Taylor model, without changing phase identity.
            tau = t_exec - r.stamp
            pt = r.p + r.v * tau + 0.5 * r.a * tau * tau
            vt = r.v + r.a * tau
            position_error = pt - p
            # The setpoint correction is held between outer updates, but the planner's 50 Hz velocity
            # feedforward is never held: this keeps the traveling-wave reference live. A drone that joins (or
            # returns) between outer updates gets its correction now (was POSITION_HOLD_UNINITIALIZED, which
            # blocked every drone for ~0.2 s each time one drone joined during take-off).
            if outer_due or d not in self.held_position_correction:
                if not outer_due:
                    fresh_outer.add(d)
                self.held_position_correction[d] = c.pos_kp * position_error + c.pos_ki * self.int_p.get(
                    d, np.zeros(3)
                )
            vp = vt + self.held_position_correction[d]
            if phase == 'TAKEOFF':
                # F3: never climb faster than the take-off profile + margin, whatever the position error says
                vp[2] = min(vp[2], vt[2] + c.takeoff_vz_margin_mps)
            sat_v = bool(np.linalg.norm(vp) > c.max_vel)
            vp = limit_norm(vp, c.max_vel)
            velocity_error = vp - v
            # Optional D on MEASURED velocity, filtered. No derivative kick from reference steps.
            # With D gain at zero (default), this term is disabled in noisy vision tests.
            prev = self.last_velocity.get(d)
            prev_da = self.filtered_measured_accel.get(d, np.zeros(3))
            if prev is None or dt == 0:
                acc_meas_f = np.zeros(3)
            else:
                alpha = math.exp(-dt / max(c.derivative_filter_tau_s, 1e-3))
                acc_meas_f = alpha * prev_da + (1 - alpha) * (v - prev) / dt
            self.filtered_measured_accel[d] = acc_meas_f
            self.last_velocity[d] = v.copy()
            aa = r.a + c.vel_kp * velocity_error + c.vel_ki * self.int_v.get(d, np.zeros(3)) - c.vel_kd * acc_meas_f
            if (c.sink_catch_kv > 0 and phase != 'LAND' and position_error[2] > c.sink_catch_below_m
                    and -float(v[2]) > c.sink_catch_min_mps):
                aa[2] += c.sink_catch_kv * (-float(v[2]) - c.sink_catch_min_mps)   # sink catch (see Config)
            z_lo, z_hi = self.safety.z_limits()
            sat_a = bool(np.linalg.norm(aa[:2]) > c.max_accel_xy or not z_lo <= aa[2] <= z_hi)
            # 2026-11-30: z gets its own conditional anti-windup. It used to share `saturated` with xy and with the
            # velocity-setpoint limit, so a drone that had sunk > 0.6 m below its target (setpoint at max_vel) BLED its
            # height trim away exactly when it needed it and could not climb back (live_20261130_001250: hung at
            # 0.6 m for ~6 s on a weakening battery). Now the height integrator only pauses while the z command is
            # clipped in the SAME direction as the z velocity error, and it never bleeds for that.
            z_block[d] = bool(not z_lo <= aa[2] <= z_hi and aa[2] * velocity_error[2] > 0)
            aa[:2] = limit_norm(aa[:2], c.max_accel_xy)
            aa[2] = float(np.clip(aa[2], z_lo, z_hi))
            smooth_window_ok = (phase != 'SETTLE' or c.settle_az_smoothing_window_s is None or (
                self.settle_t0 is not None and now - self.settle_t0 < c.settle_az_smoothing_window_s))
            if c.takeoff_az_smoothing_s > 0 and phase in c.takeoff_az_smoothing_phases and smooth_window_ok:
                prev_az = self.smoothed_az.get(d)
                if prev_az is not None and dt > 0:     # smooth the throttle swings; stays inside [z_lo, z_hi]
                    aa[2] = prev_az + (1.0 - math.exp(-dt / c.takeoff_az_smoothing_s)) * (aa[2] - prev_az)
            self.smoothed_az[d] = float(aa[2])          # tracked in every phase: no step when TAKEOFF begins
            nom[d] = aa
            ep[d] = position_error
            ev[d] = velocity_error
            saturated[d] = sat_v or sat_a
            # tag lift4: above the target by more than takeoff_full_down_windup_above_m and still climbing -> the
            # height integrator winds down at full rate even where it would use takeoff_down_windup_gain
            full_down[d] = bool(c.takeoff_full_down_windup_above_m > 0
                                and position_error[2] < -c.takeoff_full_down_windup_above_m and float(v[2]) > 0.0)
        # ---- coupled safety + RC mapping; a per-drone mapping failure excludes that drone and retries -------------
        while True:
            obstacles = [o for o in (self._obstacle(d, states.get(d), now, t_exec) for d in sorted(excluded)) if o]
            pos = np.stack([pos_d[d] for d in ids])
            vel = np.stack([states[d].v for d in ids])
            sig = np.array([sig_d[d] for d in ids])
            requested = np.stack([nom[d] for d in ids])
            try:
                safe, modified, diag = self.safety.project(
                    ids, pos, vel, sig, requested, min_z=min_z, obstacles=obstacles or None
                )
                # Which drones did safety ACTUALLY change? Only those must stop integrating.
                touched = [bool(np.linalg.norm(safe[i] - requested[i]) > 1e-6) for i in range(len(ids))]
                # Safety solution must fit actuator envelope BEFORE publishing.
                commands = {}
                relift = {d: self.relift_rc(d, pos_d[d][2], phase, now,
                                            float(refs[d].p[2]) if d in refs else None) for d in ids}
                fpush = {d: max(0.0, self.floor_push_rc(d, pos_d[d][2], phase, now,
                                                        float(refs[d].p[2]) if d in refs else None) - relift[d])
                         for d in ids}
                for d in ids:
                    if d in self.floor_push:
                        self.floor_push[d]['last'] = fpush[d]
                for i, d in enumerate(ids):
                    hd = headings[d]
                    self.held_yaw.setdefault(d, hd.yaw)
                    try:
                        commands[d] = self._command(
                            d, safe[i], hd.yaw, self.held_yaw[d],
                            self.ground_effect_rc(pos_d[d][2], phase, now) + relift[d] + fpush[d]
                            + self.floor_assist_rc(d, pos_d[d][2], phase, now),
                        )
                    except ValueError as ex:
                        raise _DroneFault(d, str(ex)) from None
                # Recheck prospective constraints using *quantized RC preview* inversion.
                # Actual actuator nonlinearities, delays and tilt tracking are NOT proven.
                self.safety.verify(
                    ids, pos, vel, sig, np.stack([commands[d].predicted_quantized_accel for d in ids]), diag
                )
                break
            except _DroneFault as f:
                excluded[f.drone_id] = f.reason
                self._forget_drone(f.drone_id)
                ids = [d for d in ids if d != f.drone_id]
                if not ids:
                    return block(f.reason)
            except (ValueError, RuntimeError) as ex:
                return block(str(ex))
        decay = math.exp(-dt / c.integral_decay_tau_s) if dt > 0 else 1.0
        # Clip the integral so that its ACCELERATION contribution is bounded (not its raw state).
        ilim_v = np.array([c.int_accel_limit_xy, c.int_accel_limit_xy, c.int_accel_limit_z]) / np.maximum(
            c.vel_ki, 1e-9
        )
        for i, d in enumerate(ids):
            can_integrate = (
                dt > 0
                and phase in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')
                and not touched[i]
                and not saturated[d]
            )
            if not can_integrate and dt > 0 and not touched[i] and saturated[d] and phase in (
                'TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND'
            ):
                # saturated (xy / velocity setpoint): xy bleeds as before; z keeps integrating unless z itself is clipped
                iv = self.int_v.get(d, np.zeros(3))
                self.int_p[d] = decay * self.int_p.get(d, np.zeros(3))
                new_v = decay * iv
                if not z_block[d]:
                    ez = float(ev[d][2])
                    if slow_down_windup and ez < 0.0 and not full_down[d]:   # 2026-12-01: TAKEOFF + first settle_slow_windup_s of SETTLE
                        ez *= c.takeoff_down_windup_gain
                    new_v[2] = float(np.clip(iv[2] + ez * dt, -ilim_v[2], ilim_v[2]))
                else:
                    new_v[2] = iv[2]  # hold, never bleed
                self.int_v[d] = new_v
                continue
            if can_integrate:
                if outer_due and dt_outer > 0:
                    self.int_p[d] = np.clip(
                        self.int_p.get(d, np.zeros(3)) + ep[d] * dt_outer, -c.integral_limit, c.integral_limit
                    )
                ev_i = ev[d].copy()
                if (
                    c.ground_effect_rc
                    and phase in c.ground_effect_phases
                    and pos_d[d][2] < c.ground_effect_rc[-1][0]
                    and states[d].v[2] > c.ground_effect_climb_mps
                ):
                    # F3: no height integration while CLIMBING through the ground-effect zone. The feed-forward only
                    # approximates the floor's lift; trim wound up there is wrong one metre up (= overshoot). A drone
                    # that is stuck (not climbing) still integrates, so a low hover fit cannot keep it on the floor.
                    ev_i[2] = 0.0
                # 2026-12-01: also in SETTLE. A drone reaches +-0.10 m mid-leap, the phase flips to SETTLE and the integrator
                # learned -70 counts during the overshoot -> dip to 0.29 m (live_20261201_071306). Limited to the first
                # settle_slow_windup_s of SETTLE because the hover task holds in SETTLE for the whole hover.
                if slow_down_windup and ev_i[2] < 0.0 and not full_down[d]:
                    # 2026-11-30 (live_20261130_000717): a drone that leaps ahead of the climb ramp wound the height
                    # integrator negative and then sagged 15 cm below 1 m for ~5 s in SETTLE. In TAKEOFF it winds down
                    # only at this fraction of the rate (a persistent excess thrust is still learned, a leap is not);
                    # it still winds UP at full rate, so a drone stuck below the ramp gets the throttle to lift off.
                    ev_i[2] *= c.takeoff_down_windup_gain
                self.int_v[d] = np.clip(self.int_v.get(d, np.zeros(3)) + ev_i * dt, -ilim_v, ilim_v)
            else:
                # Only a drone that is itself saturated / altered by safety bleeds slowly.
                self.int_p[d] = decay * self.int_p.get(d, np.zeros(3))
                self.int_v[d] = decay * self.int_v.get(d, np.zeros(3))
        self.last_good_t = now
        diag.pop('verify_rows', None)
        diag.pop('obstacles', None)
        diag.update(
            {
                'modified_by_safety': modified,
                'n': len(ids),
                'controlled': list(ids),
                'excluded': dict(excluded),
                'obstacles': [o[0] for o in obstacles],
                'joined_between_outer_updates': sorted(fresh_outer),
                't_exec': t_exec,
                'min_distance_m': min_pairwise_distance(pos),  # None for a single drone
                'max_position_error_m': max(float(np.linalg.norm(ep[d])) for d in ids),
                'position_outer_updated': outer_due,
                'outer_hz': c.outer_hz,
                'inner_hz': c.inner_hz,
                'dt_inner_s': dt,
                'dt_outer_s': dt_outer if outer_due else None,
                'outer_updates_total': self.outer_update_count,
                'inner_updates_total': self.inner_update_count,
                'max_state_prediction_s': max(t_exec - states[d].stamp for d in ids),
                'max_state_uncertainty_m': float(max(sig)),
                'ground_effect_rc': {d: round(self.ground_effect_rc(pos_d[d][2], phase, now), 1) for d in ids}
                if c.ground_effect_rc
                else {},
                'relift_rc': {d: round(v['last'], 1) for d, v in self.relift.items() if 'last' in v},
                'floor_assist_rc': {d: round(v['last'], 1) for d, v in self.floor_assist.items()},
                'floor_push_rc': {d: round(v.get('last', 0.0), 1) for d, v in self.floor_push.items()},
            }
        )
        return Result('SAFE_CANDIDATE', commands, diagnostics=diag, excluded=dict(excluded))
