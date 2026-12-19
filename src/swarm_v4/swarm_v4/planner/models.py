"""Common world-frame, SI-unit data contracts. No ROS dependency.

WHAT THIS FILE DOES:
  Defines the plain data objects exchanged between the estimator, the planner and the controller:
  DroneState (estimate in), Setpoint (reference out), PlannerConfig (every tunable number),
  Formation (chosen slot geometry) and PlannerOutput (status + setpoints + info).

HOW IT WORKS:
  - All values are world-frame, SI units (metres, seconds, radians). No ROS types are used,
    so the planner can be unit-tested and simulated without ROS.
  - DroneState / Setpoint are frozen dataclasses that validate their vectors on construction
    (finite, shape (3,)), so bad data fails loudly at the boundary rather than deep in the planner.
  - PlannerConfig.check() asserts that the numbers are mutually consistent (e.g. runtime safety gate
    stays below the planning clearance) and must be called before a config is used.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Optional
import math
import numpy as np
from ..swarm_size import MIN_DRONES, MAX_DRONES


# Validate and return a finite 3-element float array; raises ValueError otherwise.
def vec3(x):
    a = np.asarray(x, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all():
        raise ValueError('Expected finite 3-vector')
    return a


@dataclass(frozen=True)
class DroneState:
    drone_id: str
    position: np.ndarray
    velocity: np.ndarray
    stamp: float
    sigma_m: float = 0.012
    status: str = 'TRACKING'

    def __post_init__(self):
        object.__setattr__(self, 'position', vec3(self.position))
        object.__setattr__(self, 'velocity', vec3(self.velocity))
        if not math.isfinite(self.stamp) or not math.isfinite(self.sigma_m) or self.sigma_m < 0:
            raise ValueError('Invalid timestamp/sigma')

    # Extrapolate position to `stamp` with constant velocity; rejects stamps outside the prediction window.
    def position_at(self, stamp: float, limit_s: float = 0.15) -> np.ndarray:
        dt = stamp - self.stamp
        if dt < -0.05 or dt > limit_s:
            raise ValueError('State timestamp is outside prediction window')
        return self.position + max(0.0, dt) * self.velocity


@dataclass(frozen=True)
class Setpoint:
    drone_id: str
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    stamp: float
    phase: float
    mission_state: str

    def __post_init__(self):
        for attr in ('position', 'velocity', 'acceleration'):
            object.__setattr__(self, attr, vec3(getattr(self, attr)))

    # Serialise a setpoint to plain JSON-friendly types (used by logs and ROS messages).
    def as_dict(self):
        return {'drone_id':self.drone_id, 't_execution':round(self.stamp,6),
                'position_m':self.position.tolist(), 'velocity_m_s':self.velocity.tolist(),
                'acceleration_m_s2':self.acceleration.tolist(), 'phase_rad':self.phase,
                'mission_state':self.mission_state}


@dataclass
class PlannerConfig:
    n_min: int = MIN_DRONES
    n_max: int = MAX_DRONES
    x_min: float = -3.0
    x_max: float = 3.0
    y_min: float = -3.0
    y_max: float = 3.0
    z_min: float = 0.20
    z_max: float = 2.4
    boundary_margin: float = 0.22
    # 2026-12-01: x/y inset of the in-flight arena limit (inside(), safety rows, path grids). None = boundary_margin
    # (simulation / legacy). Hardware params set 0.0: the x/y limit is the arena edge (fixed 3 x 3 m fence); z keeps
    # boundary_margin, so the z limits (0.42..2.00 m on hardware) are unchanged.
    boundary_margin_xy: float | None = None
    # Fixed LINE pose (task 'line' only). Both None = search angles / centres. If either is set there is no search and
    # planning fails when the line does not fit: angle 0 deg = along world x (the default when only the centre is set),
    # 90 = along world y; centre default (0, 0).
    line_angle_deg: float | None = None
    line_center_xy: tuple | None = None
    # 2026-12-01 (on request): lower bound for the AUTO circle radius (m); 0 = off. The auto radius is
    # spacing/(2 sin(pi/n)) + 0.03 = 0.405 m for 2 drones at 0.75 m spacing -> slots 0.81 m apart, too close to the
    # runtime hard separation (~0.55-0.61 m): ACTUAL_SEPARATION_EMERGENCY, landed (live_20261201_132555).
    # Use: the nominal radius; it grows automatically only if N drones need more room.
    min_circle_radius_m: float = 0.0
    # Preferred circle centre (task 'circle' only). None = the arena centre. Same search around it as before.
    circle_center_xy: tuple | None = None
    # v4: extra inset applied ONLY to formation slots / orbit (not to start positions). The controller geofence is
    # +-2.78 m, equal to this arena minus boundary_margin, so a slot on the arena edge sits ON the geofence and the
    # tier-1 gate cannot be satisfied (found by the 9-drone LINE failure). Default 0 keeps legacy behaviour.
    slot_margin_m: float = 0.0
    hover_z: float = 0.90
    nominal_spacing: float = 0.56
    # Provisional engineering distances, NOT an official 20 cm PS number
    physical_sep_m: float = 0.35
    planning_clearance_m: float = 0.50
    downwash_xy_m: float = 0.33
    downwash_dz_m: float = 0.80
    safety_sigma_factor: float = 3.0
    # Runtime (measured) separation gate. It MUST sit well below the planned
    # clearance/spacing, otherwise sensor noise + normal PID error latches BLOCKED.
    runtime_gate_pad_m: float = 0.06
    sep_soft_debounce_s: float = 0.10
    reaction_time_s: float = 0.05
    velocity_max: float = 0.55
    accel_max: float = 0.70
    # Optional slower acquisition envelopes; leave nominal wave envelope intact.
    acquisition_velocity_max: float | None = None
    acquisition_accel_max: float | None = None
    wave_amplitude: float = 0.12
    wave_period_s: float = 6.0
    # Whole wavelengths spread over the formation: per-slot phase step = 2*pi*wave_cycles/n.
    # 1.0 = one wave over all drones (original behaviour). Circle formations need a whole number.
    wave_cycles: float = 1.0
    rotation_period_s: float = 18.0
    wave_ramp_s: float = 3.0
    # 2026-12-03 (tag wavelead): WAVE height reference sampled this many seconds AHEAD (z position, velocity and
    # acceleration of the sine only; xy, envelope and rotation unchanged). Compensates the height loop's lag
    # (motors + soft gains, ~0.3-0.5 s on the Plutos) that shrank the real wave to 55-90 %. 0 = off (simulator default).
    wave_z_lead_s: float = 0.0
    # Centralized *relative*, never global, phase corrections.
    enable_local_phase_sync: bool = True
    local_exp_gain: float = 3.5
    local_speed_fraction: float = 0.24
    local_max_offset_s: float = 0.15
    local_speed_slew_per_s: float = 0.55
    rotation_ramp_s: float = 5.0
    max_planner_gap_s: float = 0.30
    tracking_slow_m: float = 0.075
    tracking_pause_m: float = 0.24
    tracking_abort_m: float = 0.52
    max_start_speed_m_s: float = 0.15  # Require near-hover before planning
    actual_prediction_horizon_s: float = 0.15  # Provisional; tune from measured latency
    settle_tol_m: float = 0.09
    settle_speed_m_s: float = 0.10
    settle_dwell_s: float = 0.5
    # Wave start gate for task 'circle'. None = settle_tol_m / settle_speed_m_s (see start_gate()).
    circle_settle_tol_m: float | None = None
    circle_settle_speed_m_s: float | None = None
    localization_timeout_s: float = 0.20
    max_sigma_m: float = 0.065
    # Optional calibrated camera-visible XY rectangle at maximum wave height.
    # (xmin, xmax, ymin, ymax) in map meters, already shrunk for marker half-width.
    # If None, previous planner behavior is preserved; the caller must populate it from calibration.
    camera_wave_bounds_xy: tuple[float,float,float,float] | None = None
    control_lead_s: float = 0.03
    grid_step_m: float = 0.18
    max_astar_nodes: int = 2500  # Actual default search budget; configurable
    phase_dt_cap_s: float = 0.10
    path_validation_dt_s: float = 0.025
    # Layer-1 acquisition safety: all provisional until measured on hardware.
    acquisition_schedule: str = 'parallel'  # use sequential for a conservative baseline
    transition_gap_s: float = 0.25
    safety_preview_s: float = 0.40
    safety_clearance_m: float = 0.15  # user sketch: model assumption only
    safety_body_radius_m: float = 0.08*math.sqrt(2)  # user sketch, UNMEASURED
    safety_extra_delay_s: float = 0.02
    safety_relative_brake_m_s2: float = 0.70
    safety_speed_buffer_s: float = 0.0  # hand-drawn beta term unresolved, disabled
    safety_early_margin_m: float = 0.06
    safety_velocity_warning_m_s: float = 0.09
    safety_unplanned_closing_m_s: float = 0.08
    safety_replan_margin_m: float = 0.025
    safety_track_kp: float = 0.85
    safety_track_kd: float = 1.35
    safety_velocity_damping: float = 2.2
    safety_cbf_k1: float = 2.0
    safety_cbf_k2: float = 2.0
    safety_z_accel_max: float = 0.50
    safety_reference_lead_s: float = 0.15
    recovery_local_s: float = 0.8
    recovery_group_stop_s: float = 1.6
    recovery_settle_dwell_s: float = 0.35
    # 2026-12-01: True = a drone braked in RECOVERY also steers back to its planned (nominal) height instead of only
    # damping its vertical speed. False (default, simulation) = old behaviour: a slow sag became the new height
    # (live_20261201_035030: D2 0.79 -> 0.34 m in RECOVERY -> RESUME_FAILED outside operating area).
    recovery_hold_z: bool = False

    # Sanity-check the whole config for internal consistency; returns self so it can be chained.
    def check(self):
        assert MIN_DRONES <= self.n_min <= self.n_max <= MAX_DRONES
        assert self.planning_clearance_m >= self.structural_sep() > 0
        if self.camera_wave_bounds_xy is not None:
            assert len(self.camera_wave_bounds_xy)==4
            xmin,xmax,ymin,ymax=self.camera_wave_bounds_xy
            assert all(math.isfinite(v) for v in (xmin,xmax,ymin,ymax)) and xmin<xmax and ymin<ymax
        assert self.nominal_spacing > self.planning_clearance_m
        assert self.boundary_margin_xy is None or self.boundary_margin_xy >= 0
        assert self.line_angle_deg is None or math.isfinite(self.line_angle_deg)
        assert math.isfinite(self.min_circle_radius_m) and self.min_circle_radius_m >= 0
        assert self.line_center_xy is None or (len(self.line_center_xy) == 2
                                               and all(math.isfinite(float(v)) for v in self.line_center_xy))
        assert self.circle_center_xy is None or (len(self.circle_center_xy) == 2
                                                 and all(math.isfinite(float(v)) for v in self.circle_center_xy))
        assert all(v is None or (math.isfinite(v) and v > 0)
                   for v in (self.circle_settle_tol_m, self.circle_settle_speed_m_s))
        assert self.velocity_max > 0 and self.accel_max > 0
        assert self.hover_z-self.wave_amplitude > self.z_min+self.boundary_margin
        assert self.hover_z+self.wave_amplitude < self.z_max-self.boundary_margin
        assert self.wave_period_s > 0 and self.rotation_period_s > 0 and self.rotation_ramp_s>0
        assert self.wave_cycles > 0 and self.wave_ramp_s > 0
        assert 0 <= self.wave_z_lead_s <= 0.25 * self.wave_period_s   # at most a quarter wave ahead
        assert 0<self.local_speed_fraction<1 and self.local_max_offset_s>0
        assert self.grid_step_m > 0 and self.control_lead_s >= 0
        assert self.max_astar_nodes>0 and self.max_start_speed_m_s>0
        assert 0<self.actual_prediction_horizon_s<=0.5
        assert self.acquisition_schedule in ('parallel','sequential')
        assert self.transition_gap_s>=0 and self.safety_preview_s>0
        assert self.safety_relative_brake_m_s2>0 and self.safety_z_accel_max>0
        assert self.safety_reference_lead_s>self.control_lead_s
        assert self.recovery_group_stop_s>self.recovery_local_s>0
        assert self.runtime_gate_pad_m >= 0 and self.sep_soft_debounce_s >= 0
        # runtime gate (at nominal sigma) must leave real headroom under the planned separations
        gate=self.structural_sep()+self.runtime_gate_pad_m+self.safety_sigma_factor*math.sqrt(2)*0.012
        assert gate <= self.planning_clearance_m, 'runtime gate above planning clearance'
        return self

    # Hard minimum drone-to-drone distance (never lets a sketch value reduce physical_sep_m).
    def structural_sep(self) -> float:
        # Never let an unverified sketch *reduce* the original hard separation.
        return max(self.physical_sep_m,
                   self.safety_clearance_m+2*self.safety_body_radius_m)

    # (position tolerance m, speed limit m/s) every drone must meet before the wave of this task starts.
    def start_gate(self, task: str | None) -> tuple[float, float]:
        tol, speed = self.settle_tol_m, self.settle_speed_m_s
        if task == 'circle':
            if self.circle_settle_tol_m is not None:
                tol = self.circle_settle_tol_m
            if self.circle_settle_speed_m_s is not None:
                speed = self.circle_settle_speed_m_s
        return tol, speed

    # x/y inset of the in-flight arena limit (boundary_margin unless boundary_margin_xy is set).
    def xy_margin(self) -> float:
        return self.boundary_margin if self.boundary_margin_xy is None else self.boundary_margin_xy

    # True if point p lies inside the arena box. Default: x/y shrunk by xy_margin(), z by boundary_margin.
    # An explicit `margin` shrinks every side by that amount (formation slots use this to stay inset).
    def inside(self, p: np.ndarray, margin: float | None=None) -> bool:
        mxy = self.xy_margin() if margin is None else margin
        mz = self.boundary_margin if margin is None else margin
        x,y,z = p
        return (self.x_min+mxy <= x <= self.x_max-mxy and
                self.y_min+mxy <= y <= self.y_max-mxy and
                self.z_min+mz <= z <= self.z_max-mz)


@dataclass(frozen=True)
class Formation:
    task: str
    slots: np.ndarray
    center_xy: np.ndarray
    radius: float
    angle: float
    score: float


@dataclass
class PlannerOutput:
    status: str
    setpoints: dict[str, Setpoint] = field(default_factory=dict)
    info: dict = field(default_factory=dict)

    def as_dict(self):
        return {'status':self.status,'info':self.info,
                'setpoints':{k:v.as_dict() for k,v in self.setpoints.items()}}
