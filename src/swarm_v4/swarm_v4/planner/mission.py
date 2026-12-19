"""Swarm trajectory reference coordinator; never directly commands motors/PID.

Pipeline: validated states -> Hungarian slots -> collision-checked transition
-> formation-ready gate -> COMMON moving wave -> bounded PER-DRONE phase recovery.

Small errors belong to cascaded PID. Moderate along-trajectory timing lag can
be addressed locally by a centralized relative-phase allocation (no collective
pause). Safety overrides remain a separate, required flight-control subsystem.

WHAT THIS FILE DOES:
  The brain of the planner. SwarmPlanner is a state machine that turns drone state estimates into
  timestamped position/velocity/acceleration references for every drone. It never talks to motors
  or the PID - the cascaded controller consumes its output.

HOW IT WORKS (status flow):
  IDLE -> request(task) -> NEEDS_PLAN -> ACQUIRE -> WAVE -> (stop()) -> COMPLETE
                                           |  ^
                                    RECOVERY (local braking when a pair gets too close)
  - NEEDS_PLAN/_plan: health check, pick formation (geometry.py), plan safe routes (paths.py).
  - ACQUIRE: follow the planned routes; AcquisitionSafety may switch to RECOVERY and later re-plan.
  - WAVE: all drones share one mission clock; each flies a sinusoidal Z wave (plus slow rotation for a
    circle). LocalPhaseCoordinator applies small per-drone time corrections to keep them in sync.
  - COMPLETE: wave and rotation are ramped to zero and the final formation is held.
  - BLOCKED / REPLAN_REQUIRED: unsafe or stale data - emits no setpoints and waits for an external supervisor.
  Every output is validated (speed, acceleration, arena bounds, predicted pair separation) before release.
"""

from __future__ import annotations
import math
from typing import Optional
import numpy as np
from .models import DroneState, PlannerConfig, Setpoint, PlannerOutput
from .geometry import choose_formation
from .paths import plan_transition, plan_transition_adaptive, quintic, valid_pair
from .acquisition_planner import plan_acquisition_with_tier
from .phase_sync import LocalPhaseCoordinator, PhaseSyncConfig, CoordinationInfeasible
from .acquisition_safety import AcquisitionSafety


# Quintic 0->1 envelope and its derivatives (used to fade the wave in/out smoothly).
def smooth_ramp(t, duration):
    x = float(np.clip(t / max(duration, 1e-6), 0, 1))
    p, dp, ddp = quintic(x)
    if not 0 < t < duration:
        return float(p), 0.0, 0.0
    return float(p), float(dp / duration), float(ddp / duration**2)


# Circle rotation angle and derivatives with a true zero-speed start.
def smooth_rotation(t, duration, omega):
    """Angle and first two time derivatives, with a true zero-speed start."""
    if t <= 0:
        return 0.0, 0.0, 0.0
    if t >= duration:
        return omega * (t - duration / 2), omega, 0.0
    u = t / duration
    integral = 2.5 * u**4 - 3 * u**5 + u**6
    p, dp, _ = smooth_ramp(t, duration)
    return omega * duration * integral, omega * p, omega * dp


def nominal_wave_peaks(c: PlannerConfig, task: str, radius: float = 0.0, phases: int = 36):
    """Exact peak speed and acceleration of the nominal wave reference (same closed form as _wave_reference).

    Samples the start-up (amplitude ramp + rotation spin-up) and one steady period for every slot phase, so the
    result is the true maximum the drones will be asked to fly - the old bound summed the per-term maxima
    (A*(r''+2r'w+w^2)) as if they peaked together, which refused feasible waves (0.32 m / 6 s: bound 0.98 m/s^2,
    true peak ~0.4 m/s^2). The stop ramp mirrors the start ramp, so it has the same peaks.
    """
    w = 2 * math.pi / c.wave_period_s
    Tw = c.wave_ramp_s
    rot = task == 'circle' and radius > 0
    Tr = c.rotation_ramp_s if rot else 0.0
    t = np.arange(0.0, max(Tw, Tr) + c.wave_period_s + 0.02, 0.01)
    x = np.clip(t / Tw, 0, 1)
    inside = (t > 0) & (t < Tw)
    r = 10 * x**3 - 15 * x**4 + 6 * x**5
    rd = np.where(inside, (30 * x**2 - 60 * x**3 + 30 * x**4) / Tw, 0.0)
    rdd = np.where(inside, (60 * x - 180 * x**2 + 120 * x**3) / Tw**2, 0.0)
    if rot:
        omega = 2 * math.pi / c.rotation_period_s
        u = np.clip(t / Tr, 0, 1)
        in_r = (t > 0) & (t < Tr)
        wrot = omega * (10 * u**3 - 15 * u**4 + 6 * u**5)
        arot = np.where(in_r, omega * (30 * u**2 - 60 * u**3 + 30 * u**4) / Tr, 0.0)
        v_xy = radius * wrot
        a_xy = radius * np.hypot(wrot**2, arot)  # centripetal and tangential parts are perpendicular
    else:
        v_xy = a_xy = np.zeros_like(t)
    vmax = amax = 0.0
    A = c.wave_amplitude
    for phi in np.linspace(0, 2 * math.pi, phases, endpoint=False):
        sa, ca = np.sin(w * t - phi), np.cos(w * t - phi)
        vz = A * (rd * sa + r * ca * w)
        az = A * (rdd * sa + 2 * rd * ca * w - r * sa * w * w)
        vmax = max(vmax, float(np.max(np.hypot(vz, v_xy))))
        amax = max(amax, float(np.max(np.hypot(az, a_xy))))
    return vmax, amax


class SwarmPlanner:
    def __init__(self, cfg: PlannerConfig | None = None):
        self.cfg = (cfg or PlannerConfig()).check()
        self.states: dict[str, DroneState] = {}
        self.task: Optional[str] = None
        self.status = 'IDLE'
        self.reason = ''
        self.paths = {}
        self.formation = None
        self.drone_slot = {}
        self.ids = []
        self.recovery_replans = 0
        self.last_now = None
        self.motion_tau = 0.0
        self.wave_tau = 0.0
        self.settle_since = None
        self.last_refs = {}
        self.sync: LocalPhaseCoordinator | None = None
        self.last_sync = None
        # Fault-injection hook (simulation only): per-drone wave time shift in seconds, added to that drone's
        # outgoing WAVE reference ON TOP of the phase coordinator's correction, AFTER the planner's reference
        # validation. The nominal used to estimate lags is untouched, so the coordinator sees the drone as genuinely
        # out of phase. Empty = no effect.
        self.phase_fault_s: dict[str, float] = {}
        self._injected = {}
        self.req_radius = None
        self.req_spacing = None
        self.plan_tier = None  # which acquisition_planner tier produced the current routes (for logs/reports)
        self.stop_tau = None
        self.hold_xy = None
        self.prev_hold = None
        self._sep_since = {}
        self._after_plan = False
        self.safety = AcquisitionSafety(self.cfg)
        self.recovery_since = None
        self.recovery_safe_since = None
        self.recovery_detail = {}

    # Store the latest state estimate for one drone.
    def update(self, state: DroneState):
        self.states[state.drone_id] = state

    # Start a new line/circle task (only allowed when idle/complete/blocked).
    def request(
        self, task: str, ids: list[str] | None = None, radius: float | None = None, spacing: float | None = None
    ):
        """radius [m]: circle radius override (validated against N and arena at plan time).
        spacing [m]: line slot spacing override (or minimum chord for auto-radius circle)."""
        if task not in ('line', 'circle'):
            raise ValueError('Choose line or circle')
        if self.status not in ('IDLE', 'BLOCKED', 'COMPLETE', 'REPLAN_REQUIRED'):
            raise RuntimeError('Cannot switch formation during active choreography')
        self.ids = sorted(ids or self.states)
        if not self.cfg.n_min <= len(self.ids) <= self.cfg.n_max:
            raise ValueError('Require 4 to 10 drones')
        if len(set(self.ids)) != len(self.ids):
            raise ValueError('Duplicate drone ID')
        if radius is not None:
            import math as _m

            if task != 'circle':
                raise ValueError('radius only applies to circle')
            chord = 2 * float(radius) * _m.sin(_m.pi / len(self.ids))
            if chord < self.cfg.planning_clearance_m + 0.02:
                raise ValueError(f'radius {radius} m too small for N={len(self.ids)} (chord {chord:.3f} m)')
        self.req_radius = None if radius is None else float(radius)
        self.req_spacing = None if spacing is None else float(spacing)
        self.prev_hold = self.hold_xy
        self.stop_tau = None
        self.hold_xy = None
        self._sep_since = {}
        self.task = task
        self.status = 'NEEDS_PLAN'
        self.reason = ''
        self.paths = {}
        self.last_refs = {}
        self.last_now = None
        self.motion_tau = self.wave_tau = 0.0
        self.settle_since = None
        self.sync = None
        self.last_sync = None
        self.recovery_since = None
        self.recovery_safe_since = None
        self.recovery_detail = {}

    # Gate: all states present, fresh, certain, inside arena, and pairs safely separated.
    def _health(self, now, pair_checks=True):
        c = self.cfg
        for d in self.ids:
            if d not in self.states:
                return f'Missing {d} state'
            st = self.states[d]
            if st.status not in ('TRACKING', 'PREDICTED'):
                return f'{d} estimator status: {st.status}'
            age = now - st.stamp
            if age > c.localization_timeout_s or age < -0.15:
                return f'{d} state stale/future: {age:.3f}s'
            if st.sigma_m > c.max_sigma_m:
                return f'{d} uncertainty too large'
            if not c.inside(st.position):
                return f'{d} outside operating area'
        if not pair_checks:
            return None
        for k, d in enumerate(self.ids):
            for e in self.ids[:k]:
                a, b = self.states[d], self.states[e]
                diff = b.position - a.position
                dst = float(np.linalg.norm(diff))
                closing = max(0.0, float(np.dot(a.velocity - b.velocity, diff / max(dst, 1e-9))))
                sigma = math.sqrt(a.sigma_m**2 + b.sigma_m**2)
                hard = c.structural_sep() + c.safety_sigma_factor * sigma + closing * c.reaction_time_s
                # Runtime gate is deliberately BELOW planned clearance (see PlannerConfig):
                # measured separation includes sensor noise and normal PID error.
                soft = hard + c.runtime_gate_pad_m
                key = (d, e)
                if dst < hard:
                    return f'Unsafe actual separation {d}/{e}: {dst:.3f}m < hard {hard:.3f}m'
                if not valid_pair(a.position, b.position, c, soft):
                    t0 = self._sep_since.setdefault(key, now)
                    if now - t0 >= c.sep_soft_debounce_s:
                        return f'Unsafe actual separation {d}/{e}: {dst:.3f}m < {soft:.3f}m ' f'for {now-t0:.2f}s'
                else:
                    self._sep_since.pop(key, None)
                # Constant-velocity closest approach is an additional basic
                # actual-motion gate, not a certified collision predictor.
                rel = a.position - b.position
                rel_v = a.velocity - b.velocity
                speed2 = float(rel_v @ rel_v)
                horizon = c.actual_prediction_horizon_s
                t_closest = float(np.clip(-float(rel @ rel_v) / speed2, 0.0, horizon)) if speed2 > 1e-12 else 0.0
                for h in (t_closest, horizon):
                    future_a = a.position + h * a.velocity
                    future_b = b.position + h * b.velocity
                    if not valid_pair(future_a, future_b, c, hard):
                        return f'Predicted actual collision risk {d}/{e} ' f'in {h:.3f}s (constant velocity)'
        return None

    # Choose formation + slot assignment and plan collision-free time-scheduled routes.
    def _plan(self, now: float):
        c = self.cfg
        # Chained task: start the acquisition from the last COMMANDED hold pose (noise-free)
        # when the measurement agrees with it, so the reference stream has no seam.
        start_pos = {}
        for d in self.ids:
            st = self.states[d]
            if np.linalg.norm(st.velocity) > c.max_start_speed_m_s:
                raise ValueError(f'{d} not settled before acquisition: ' f'{np.linalg.norm(st.velocity):.3f} m/s')
            # GCS V3 estimates must share one planning timestamp. For a recent
            # past stamp, project with the estimated world-frame velocity.
            # Future-dated predicted states are already advanced to their stamp;
            # health check bounds them, but cannot rewind reliably.
            m = st.position_at(now, limit_s=c.localization_timeout_s) if st.stamp <= now else st.position
            h = (self.prev_hold or {}).get(d)
            start_pos[d] = h.copy() if h is not None and np.linalg.norm(h - m) < 0.15 else m
        self.prev_hold = None
        starts = np.array([start_pos[d] for d in self.ids])
        formation, assignment = choose_formation(starts, self.task, c, radius=self.req_radius, spacing=self.req_spacing)
        goals = {d: formation.slots[int(assignment[i])].copy() for i, d in enumerate(self.ids)}
        # Initial acquisition uses the optimized ladder (direct -> CBS+ -> prioritized -> v4 strict ->
        # v4 adaptive). Failure semantics are unchanged: ValueError only if every tier, v4's two
        # planners included, fails. Every returned route set has passed paths_clear_over_time.
        routes, self.plan_tier = plan_acquisition_with_tier(start_pos, goals, c)
        self.recovery_replans = 0  # first post-RECOVERY replan of this acquisition uses the optimized ladder
        self.formation = formation
        self.drone_slot = {d: int(assignment[i]) for i, d in enumerate(self.ids)}
        self.paths = routes
        self.status = 'ACQUIRE'
        self.motion_tau = self.wave_tau = 0.0
        self.last_refs = {}
        # Planning may block for seconds of wall time. That stall is NOT mission time and
        # must not trip the planner-gap watchdog: the first step after planning treats an
        # oversized dt as a planning stall (dt=0). Normal-size dt is left untouched.
        self._after_plan = True
        self.settle_since = None

    # Run health check and planning outside the real-time loop so step() never blocks.
    def plan_now(self, now: float):
        """Optional: run health check + planning OUTSIDE the real-time control loop
        (drones hovering). step() then never blocks on planning."""
        if self.status != 'NEEDS_PLAN':
            raise RuntimeError('plan_now requires a pending request()')
        bad = self._health(now)
        if bad:
            self.status = 'BLOCKED'
            self.reason = bad
            return PlannerOutput('BLOCKED', {}, {'reason': bad})
        try:
            self._plan(now)
        except ValueError as e:
            self.status = 'BLOCKED'
            self.reason = str(e)
            return PlannerOutput('BLOCKED', {}, {'reason': self.reason})
        return PlannerOutput(
            'ACQUIRE',
            {},
            {
                'planned': True,
                'planning_radius_m': round(self.formation.radius, 4),
                'slot_assignment': self.drone_slot.copy(),
                'planner_tier': self.plan_tier,
                'planned_transition_end_s': round(max(p.finish for p in self.paths.values()), 2),
            },
        )

    # After RECOVERY settles, re-plan routes to the SAME slots from the current positions.
    def replan_after_recovery(self, now: float):
        """Non-real-time mission-manager call after RECOVERY settle is confirmed.

        Preserve each drone's assigned slot. Never run graph search in the 50Hz
        PID callback; the caller owns the planning stall and must hold the last
        externally validated safe command until it returns.
        """
        if self.status != 'RECOVERY' or not self.recovery_detail.get('replan_ready'):
            raise RuntimeError('Recovery not settled; cannot replan')
        c = self.cfg
        bad = self._health(now, pair_checks=True)
        if bad:
            self.status = 'REPLAN_REQUIRED'
            self.reason = bad
            return PlannerOutput('REPLAN_REQUIRED', {}, {'reason': bad})
        starts = {
            d: (
                self.states[d].position_at(now, limit_s=c.localization_timeout_s)
                if self.states[d].stamp <= now
                else self.states[d].position.copy()
            )
            for d in self.ids
        }
        goals = {d: self.formation.slots[self.drone_slot[d]].copy() for d in self.ids}
        # FIRST replan of an acquisition: the optimized ladder (direct -> CBS detours -> ...), so drones keep flying
        # their own (branched) routes instead of one waiting while another moves. Every route set it returns
        # has passed paths_clear_over_time. A REPEATED recovery in the same acquisition means simultaneous
        # motion keeps provoking AcquisitionSafety, so from the second replan on we fall back to v4's staggered
        # planners (fewer simultaneously closing pairs). Measured at 0.14 s pipeline latency (planner_sim): the
        # staggered-only policy livelocked in 1/8 runs (28 recoveries, never waved); ladder-first finished 8/8.
        routes = None
        self.recovery_replans += 1
        if self.recovery_replans == 1:
            try:
                routes, tier = plan_acquisition_with_tier(starts, goals, c)
                self.plan_tier = f'recovery:{tier}'
            except ValueError:
                routes = None
        if routes is None:
            try:
                routes = plan_transition(starts, goals, c)
                self.plan_tier = 'recovery:staggered'
            except ValueError:
                try:
                    routes = plan_transition_adaptive(starts, goals, c)
                    self.plan_tier = 'recovery:staggered-adaptive'
                except ValueError as ex:
                    self.status = 'REPLAN_REQUIRED'
                    self.reason = str(ex)
                    return PlannerOutput('REPLAN_REQUIRED', {}, {'reason': self.reason})
        self.paths = routes
        self.motion_tau = 0.0
        self.settle_since = None
        self.status = 'ACQUIRE'
        self.recovery_since = None
        self.recovery_safe_since = None
        self.recovery_detail = {}
        self.last_refs = {}
        self._after_plan = True
        return PlannerOutput(
            'ACQUIRE',
            {},
            {
                'replanned': True,
                'planner_tier': self.plan_tier,
                'same_slot_assignments': self.drone_slot.copy(),
                'planned_transition_end_s': max(p.finish for p in routes.values()),
            },
        )

    # Restart the mission after an external HOLD (optionally with fewer drones).
    def resume_after_hold(self, now: float, ids: list[str] | None = None):
        """Mission-manager call after an externally imposed HOLD (fault, supervisor action).

        Re-plans a collision-free transition from the CURRENT estimated positions to the formation slots.
        If `ids` is a strict subset of the current swarm (a drone landed/failed) the formation is recomputed
        for the survivors (must remain 4..10); otherwise the previous slot assignment is kept.
        The wave phase is restarted (wave_tau=0): phase continuity across a hold is NOT preserved.
        Never call from the 50 Hz callback: planning may take hundreds of milliseconds.
        """
        c = self.cfg
        if self.task is None or self.formation is None:
            raise RuntimeError('no mission to resume')
        keep = sorted(ids) if ids is not None else list(self.ids)
        if not c.n_min <= len(keep) <= c.n_max:
            self.status = 'BLOCKED'
            self.reason = f'{len(keep)} drones remain; need {c.n_min}..{c.n_max}'
            return PlannerOutput('BLOCKED', {}, {'reason': self.reason})
        bad = None
        old_ids = self.ids
        self.ids = keep  # health only over survivors
        bad = self._health(now, pair_checks=True)
        if bad:
            self.status = 'REPLAN_REQUIRED'
            self.reason = bad
            return PlannerOutput('REPLAN_REQUIRED', {}, {'reason': bad})
        task = self.task
        rad = self.req_radius
        spc = self.req_spacing
        if len(keep) != len(old_ids):
            self.status = 'IDLE'
            self.request(task, ids=keep, radius=rad if (rad is not None and task == 'circle') else None, spacing=spc)
            res = self.plan_now(now)
            if res.status != 'ACQUIRE':
                return res
        else:
            starts = {d: self.states[d].position.copy() for d in self.ids}
            goals = {d: self.formation.slots[self.drone_slot[d]].copy() for d in self.ids}
            try:
                routes = plan_transition(starts, goals, c)
            except ValueError:
                try:
                    routes = plan_transition_adaptive(starts, goals, c)
                except ValueError as ex:
                    self.status = 'REPLAN_REQUIRED'
                    self.reason = str(ex)
                    return PlannerOutput('REPLAN_REQUIRED', {}, {'reason': self.reason})
            self.paths = routes
        self.recovery_replans = 0
        self.motion_tau = 0.0
        self.wave_tau = 0.0
        self.settle_since = None
        self.status = 'ACQUIRE'
        self.recovery_since = None
        self.recovery_safe_since = None
        self.recovery_detail = {}
        self.last_refs = {}
        self._after_plan = True
        self.last_now = None
        self._sep_since = {}
        self.stop_tau = None
        self.sync = None
        self.last_sync = None
        return PlannerOutput(
            'ACQUIRE',
            {},
            {'resumed': True, 'ids': self.ids, 'planned_transition_end_s': max(p.finish for p in self.paths.values())},
        )

    # Begin graceful wave shutdown; status becomes COMPLETE when the ramp-down finishes.
    def stop(self):
        """Graceful end of WAVE: Z amplitude and circle rotation are ramped to zero with
        quintic profiles, then status -> COMPLETE and the final formation is held.
        After COMPLETE, request() may start the next task (e.g. line -> circle)."""
        if self.status != 'WAVE':
            raise RuntimeError('stop() is only valid during WAVE')
        if self.stop_tau is None:
            c = self.cfg
            self.stop_tau = max(self.wave_tau + c.control_lead_s + 0.1, c.wave_ramp_s, c.rotation_ramp_s)

    # References along the planned acquisition routes at the current path time.
    def _acquire(self, elapsed: float, t_exec: float):
        refs = {}
        for d in self.ids:
            p, v, a = self.paths[d].sample(elapsed + self.cfg.control_lead_s)
            refs[d] = Setpoint(d, p, v, a, t_exec, 0.0, 'ACQUIRE')
        return refs

    # Closed-form Z-wave (+ circle rotation) position/velocity/acceleration for one drone.
    def _wave_reference(
        self, d: str, base_t: float, t_exec: float, offset_s: float = 0.0, rate: float = 1.0, rate_dot: float = 0.0
    ):
        c = self.cfg
        n = len(self.ids)
        j = self.drone_slot[d]
        local_t = base_t + offset_s
        # The envelope is shared so drone-specific phase corrections cannot
        # make individual drones start the wave at different times.
        r, rd, rdd = smooth_ramp(base_t, c.wave_ramp_s)
        if self.stop_tau is not None:  # envelope = ramp_up * (1 - ramp_down)
            s_, sd, sdd = smooth_ramp(base_t - self.stop_tau, c.wave_ramp_s)
            r, rd, rdd = r * (1 - s_), rd * (1 - s_) - r * sd, rdd * (1 - s_) - 2 * rd * sd - r * sdd
        w = 2 * math.pi / c.wave_period_s
        arg = w * local_t - 2 * math.pi * c.wave_cycles * j / n  # wave_cycles wavelengths over the formation
        # 2026-12-03 (tag wavelead): height sine sampled wave_z_lead_s ahead (at the current phase-sync rate) to
        # compensate the height loop's lag. Same shift for every drone -> relative phases and phase sync unchanged.
        arg += w * rate * c.wave_z_lead_s
        adot = w * rate
        addot = w * rate_dot
        sa = math.sin(arg)
        ca = math.cos(arg)
        z = c.hover_z + c.wave_amplitude * r * sa
        vz = c.wave_amplitude * (rd * sa + r * ca * adot)
        az = c.wave_amplitude * (rdd * sa + 2 * rd * ca * adot + r * (-sa * adot**2 + ca * addot))
        if self.task == 'line':
            xy = self.formation.slots[j, :2]
            vxy = np.zeros(2)
            axy = np.zeros(2)
        else:
            omega = 2 * math.pi / c.rotation_period_s
            ang, wrot, arot = smooth_rotation(local_t, c.rotation_ramp_s, omega)
            if self.stop_tau is not None and local_t > self.stop_tau:
                Td = c.rotation_ramp_s
                tt = local_t - self.stop_tau
                u = min(tt / Td, 1.0)
                p_, dp_, _ = smooth_ramp(tt, Td)
                ang = omega * (self.stop_tau - c.rotation_ramp_s / 2) + omega * Td * (
                    u - (2.5 * u**4 - 3 * u**5 + u**6)
                )
                wrot = omega * (1 - p_)
                arot = -omega * dp_
            theta = self.formation.angle + 2 * math.pi * j / n + ang
            theta_dot = wrot * rate
            theta_ddot = arot * rate**2 + wrot * rate_dot
            R = self.formation.radius
            cs = math.cos(theta)
            sn = math.sin(theta)
            xy = self.formation.center_xy + R * np.array([cs, sn])
            vxy = R * theta_dot * np.array([-sn, cs])
            axy = R * np.array([-cs * theta_dot**2 - sn * theta_ddot, -sn * theta_dot**2 + cs * theta_ddot])
        return Setpoint(d, np.array([*xy, z]), np.array([*vxy, vz]), np.array([*axy, az]), t_exec, arg, 'WAVE')

    # Check the nominal wave fits the speed/accel limits before starting it.
    def _nominal_wave_valid(self):
        c = self.cfg
        if self.task == 'circle' and len(self.ids) > 1:  # a single drone has no neighbour chord
            if 2 * self.formation.radius * math.sin(math.pi / len(self.ids)) < c.planning_clearance_m:
                return False, 'Circle chord spacing insufficient'
            if abs(c.wave_cycles - round(c.wave_cycles)) > 1e-9:
                return False, f'wave_cycles={c.wave_cycles:g}: a circle needs a whole number of wavelengths'
        v, a = nominal_wave_peaks(c, self.task, self.formation.radius if self.task == 'circle' else 0.0)
        if v > c.velocity_max + 1e-9 or a > c.accel_max + 1e-9:
            return False, (f'Nominal wave exceeds configured speed/acceleration: peak {v:.3f} m/s, {a:.3f} m/s^2 '
                           f'(limits {c.velocity_max:g} m/s, {c.accel_max:g} m/s^2)')
        return True, ''

    # Switch to WAVE and create a fresh phase coordinator.
    def _begin_wave(self):
        self.status = 'WAVE'
        self.wave_tau = 0.0
        self.sync = LocalPhaseCoordinator(
            self.ids,
            PhaseSyncConfig(
                max_speed_delta=self.cfg.local_speed_fraction,
                max_offset_s=self.cfg.local_max_offset_s,
                speed_slew_per_s=self.cfg.local_speed_slew_per_s,
                exp_gain=self.cfg.local_exp_gain,
            ),
        )
        self.last_sync = None
        self.last_refs = {}

    # Estimate lags, run the phase-sync QP, and build the shifted wave references.
    def _wave(self, t_exec: float, dt: float):
        c = self.cfg
        future_t = self.wave_tau + c.control_lead_s
        if dt > 1e-6 and c.enable_local_phase_sync:
            lag = {}
            for d in self.ids:
                nominal = self._wave_reference(d, future_t, t_exec)
                st = self.states[d]
                lag[d] = self.sync.estimate_lag(nominal, st, t_exec, st.sigma_m)
            self.last_sync = self.sync.update(
                lag,
                min(dt, 0.15),
                circle_radius=self.formation.radius if self.task == 'circle' else None,
                rotation_omega=(2 * math.pi / c.rotation_period_s if self.task == 'circle' else 0.0),
                horizontal_clearance=c.planning_clearance_m,
                circle_order=(
                    [d for d, _ in sorted(self.drone_slot.items(), key=lambda pair: pair[1])]
                    if self.task == 'circle'
                    else None
                ),
            )
        refs = {}
        self._injected = {}
        for d in self.ids:
            if self.sync is None:
                delta, rate, dr = 0.0, 1.0, 0.0
            else:
                k = self.sync.ids.index(d)
                delta = float(self.sync.offset[k])
                rate = float(1 + self.sync.delta_rate[k])
                dr = float(self.last_sync.accelerations[d]) if self.last_sync else 0.0
            # Predict the locally shifted trajectory to actuator execution time.
            # Bounded slew provides approximate acceleration feedforward.
            delta_future = delta + (rate - 1) * c.control_lead_s + 0.5 * dr * c.control_lead_s**2
            rate_future = rate + dr * c.control_lead_s
            refs[d] = self._wave_reference(d, future_t, t_exec, delta_future, rate_future, dr)
            fs = self.phase_fault_s.get(d, 0.0)
            if fs:
                self._injected[d] = self._wave_reference(d, future_t, t_exec, delta_future + fs, rate_future, dr)
        return refs

    # Final safety check of outgoing references: limits, bounds and predicted pair spacing.
    def _reference_validation(self, refs, recovery=False):
        c = self.cfg
        for d, r in refs.items():
            # Normal planner references obey a 3D total-acceleration envelope.
            # Recovery's QP (like the final cascaded controller) instead has
            # separate horizontal and vertical acceleration authority. Do not
            # reject a valid XY+Z command using the wrong 3D norm envelope.
            accel_bad = (
                (
                    np.linalg.norm(r.acceleration[:2]) > c.accel_max + 1e-6
                    or abs(r.acceleration[2]) > c.safety_z_accel_max + 1e-6
                )
                if recovery
                else (np.linalg.norm(r.acceleration) > c.accel_max + 1e-6)
            )
            if np.linalg.norm(r.velocity) > c.velocity_max + 1e-6 or accel_bad or not c.inside(r.position):
                return f'Infeasible velocity/acceleration/boundary for {d}: v={np.linalg.norm(r.velocity):.3f}, axy={np.linalg.norm(r.acceleration[:2]):.3f}, az={r.acceleration[2]:.3f}, p={r.position.round(3).tolist()}'
        for i, d in enumerate(self.ids):
            for e in self.ids[:i]:
                a, b = refs[d], refs[e]
                for h in (0.0, 0.06, 0.12):
                    pa = a.position + a.velocity * h + 0.5 * a.acceleration * h * h
                    pb = b.position + b.velocity * h + 0.5 * b.acceleration * h * h
                    # During recovery, the nominal PLANNING clearance might
                    # already be crossed. Use the hard structural+uncertainty
                    # envelope, not an impossible instantaneous reset to the
                    # larger nominal path-planning clearance.
                    sep = (
                        c.structural_sep()
                        + c.safety_sigma_factor * math.hypot(self.states[d].sigma_m, self.states[e].sigma_m)
                        if recovery
                        else c.planning_clearance_m
                    )
                    if not valid_pair(pa, pb, c, sep):
                        return f'Unsafe predicted reference separation {d}/{e} at +{h:.2f}s'
        return None

    # Main tick: health -> state-machine branch -> validated references (call at the control rate).
    def step(self, now: float) -> PlannerOutput:
        if not math.isfinite(now):
            raise ValueError('now must be finite')
        if self.status == 'IDLE':
            return PlannerOutput('IDLE', {}, {'reason': 'No task requested'})
        if self.status in ('BLOCKED', 'REPLAN_REQUIRED'):
            return PlannerOutput(
                self.status, {}, {'reason': self.reason, 'action': 'external safety supervisor required'}
            )
        # COMPLETE/HOLD still needs current localization, separation and
        # workspace checks. Do not skip safety when the choreography stops.
        if self.status == 'COMPLETE' and self.hold_xy:
            if self.last_now is not None and now < self.last_now - 1e-6:
                self.status = 'BLOCKED'
                self.reason = 'Clock jumped backwards'
                return PlannerOutput('BLOCKED', {}, {'reason': self.reason})
            self.last_now = now
            bad = self._health(now)
            if bad:
                self.status = 'BLOCKED'
                self.reason = bad
                return PlannerOutput('BLOCKED', {}, {'reason': bad, 'action': 'external safety supervisor required'})
            te = now + self.cfg.control_lead_s
            z3 = np.zeros(3)
            refs = {d: Setpoint(d, p, z3, z3, te, 0.0, 'HOLD') for d, p in self.hold_xy.items()}
            unsafe = self._reference_validation(refs)
            if unsafe:
                self.status = 'REPLAN_REQUIRED'
                self.reason = unsafe
                return PlannerOutput(self.status, {}, {'reason': unsafe})
            self.last_refs = refs
            return PlannerOutput(
                'COMPLETE', refs, {'reason': 'wave stopped; holding final formation', 'task': self.task}
            )
        if self.status == 'COMPLETE':
            return PlannerOutput('COMPLETE', {}, {'reason': self.reason})
        if self.last_now is not None and now < self.last_now - 1e-6:
            self.status = 'BLOCKED'
            self.reason = 'Clock jumped backwards'
            return PlannerOutput(self.status, {}, {'reason': self.reason})
        dt = 0.0 if self.last_now is None else now - self.last_now
        if self._after_plan:
            self._after_plan = False
            if dt > self.cfg.max_planner_gap_s:
                dt = 0.0
        self.last_now = now
        if dt > self.cfg.max_planner_gap_s:
            self.status = 'BLOCKED'
            self.reason = 'Planner execution gap exceeded watchdog limit'
            return PlannerOutput(self.status, {}, {'reason': self.reason})
        # During acquisition, a predicted collision is a CAUTION/RECOVERY event,
        # not a command blackout. The CBF supervisor generates fresh bounded
        # references; true estimator/geofence failure still blocks immediately.
        bad = self._health(now, pair_checks=self.status not in ('ACQUIRE', 'RECOVERY'))
        if bad:
            self.status = 'BLOCKED'
            self.reason = bad
            return PlannerOutput('BLOCKED', {}, {'reason': bad, 'action': 'external safety supervisor REQUIRED'})
        if self.status == 'NEEDS_PLAN':
            try:
                self._plan(now)
            except ValueError as e:
                self.status = 'BLOCKED'
                self.reason = str(e)
                return PlannerOutput('BLOCKED', {}, {'reason': self.reason})
        t_exec = now + self.cfg.control_lead_s
        if self.status in ('ACQUIRE', 'RECOVERY'):
            # Recovery reference governor is tracking a temporary local safe
            # trajectory. The original acquisition path clock MUST NOT keep
            # running while it is overridden: otherwise after ~1.5 seconds
            # the nominal path is >0.5 m ahead, causing a false tracking abort.
            # Wave time is handled separately below and never frozen here.
            if self.status == 'ACQUIRE':
                self.motion_tau += dt
            refs = self._acquire(self.motion_tau, t_exec)
            risks = self.safety.assess(self.states, self.ids)
            critical = [r for r in risks if r.critical]
            if critical:
                r = critical[0]
                self.status = 'BLOCKED'
                self.reason = f'ACTUAL_SEPARATION_EMERGENCY {r.a}/{r.b}: {r.distance_m:.3f}m'
                return PlannerOutput(
                    self.status, {}, {'reason': self.reason, 'action': 'independent emergency supervisor required'}
                )
            warning = [r for r in risks if r.warning]
            tracking = max(float(np.linalg.norm(self.states[d].position - refs[d].position)) for d in self.ids)
            # Gross tracking loss exceeds the validity of this local CBF model.
            # Preserve the previous hard-abort contract rather than allowing
            # RECOVERY to mask a multi-decimetre position error.
            if tracking > self.cfg.tracking_abort_m:
                self.status = 'REPLAN_REQUIRED'
                self.reason = f'Extreme tracking error during acquisition: {tracking:.3f}m'
                return PlannerOutput(
                    self.status,
                    {},
                    {'reason': self.reason, 'action': 'independent external safety supervisor required'},
                )

            # Only the pair involved in a predicted conflict may trigger an
            # early intervention. An unrelated fast-moving D4 must not force
            # D1/D2 into RECOVERY because of its own harmless velocity error.
            def should_yield(r):
                pair = (r.a, r.b)
                err_p = max(np.linalg.norm(self.states[d].position - refs[d].position) for d in pair)
                err_v = max(np.linalg.norm(self.states[d].velocity - refs[d].velocity) for d in pair)
                # Only closing that the collision-free reference plan does NOT already contain is a
                # trigger; planned fast crossings are covered by time reservations + the controller QP.
                cu, req_u, hard, viab_u = self.safety.unplanned(r, self.states, refs)
                # Unplanned closing only matters inside the early-warning envelope (stopping distance for that
                # closing + early margin). Without this distance gate a drone lagging a planned CBS corner by
                # ~0.14 m/s tripped RECOVERY with its neighbour still 0.63 m away (needed ~0.48 m; the pair's planned
                # closest approach is ~0.62 m), and the post-recovery staggered replan then made a drone wait
                # instead of flying its detour.
                unexpected_headon = (
                    err_v > c.safety_velocity_warning_m_s
                    and cu > c.safety_unplanned_closing_m_s
                    and r.distance_m < req_u + c.safety_early_margin_m
                )
                return (
                    r.critical
                    or viab_u
                    or
                    # v4: a pair that is NOT closing (stopped, or separating under the plan) cannot be helped by
                    # yielding; braking it only freezes the proximity (livelock found by the n=5/6 campaign).
                    (r.distance_m < req_u + c.safety_early_margin_m and (cu > 0.02 or r.closing_m_s > 0.02))
                    or err_p > c.tracking_slow_m
                    or unexpected_headon
                )

            c = self.cfg
            trigger = any(should_yield(r) for r in warning)
            if self.status == 'ACQUIRE' and (trigger or tracking > self.cfg.tracking_pause_m):
                self.status = 'RECOVERY'
                self.recovery_since = now
                self.recovery_safe_since = None
                # 2026-12-01: record WHY (logged by the executive as PLANNER_RECOVERY ... "trigger")
                self.recovery_trigger = {
                    'tracking_m': round(float(tracking), 3),
                    'tracking_pause_m': self.cfg.tracking_pause_m,
                    'pairs': [f'{r.a}/{r.b} d={r.distance_m:.2f} closing={r.closing_m_s:+.2f}'
                              + (' critical' if r.critical else '') for r in warning if should_yield(r)],
                }
            if self.status == 'RECOVERY':
                elapsed = max(0.0, now - self.recovery_since)
                # Local resolution first: only the conflicting drones yield.
                # Persistent drift escalates to a coordinated group settle so
                # replanning can use a well-defined stationary start snapshot.
                brake = {d for r in warning for d in (r.a, r.b)}
                if elapsed >= self.cfg.recovery_group_stop_s or not warning:
                    brake = set(self.ids)
                try:
                    refs, detail = self.safety.project(self.states, refs, self.ids, risks, brake)
                except ValueError as e:
                    self.status = 'REPLAN_REQUIRED'
                    self.reason = str(e)
                    return PlannerOutput(
                        self.status,
                        {},
                        {
                            'reason': self.reason,
                            'action': 'independent emergency supervisor; no feasible model-based command',
                        },
                    )
                stable = all(np.linalg.norm(self.states[d].velocity) < self.cfg.max_start_speed_m_s for d in self.ids)
                # v4 (found by the nominal n=5/6 campaign: circle->line transition sat in RECOVERY forever):
                # once the whole group has been braked to rest, a PURELY STATIC proximity warning (stopped pair
                # closer than the comfort margin, not critical, not closing) cannot clear by waiting - nothing is
                # moving apart - so it must not block the re-plan, which is exactly what separates them.
                # Critical / viability / closing warnings still block.
                dyn = [r for r in warning if r.critical or r.viability_warning or r.closing_m_s > 0.05]
                settled = (not warning) or (elapsed >= self.cfg.recovery_group_stop_s and not dyn)
                if settled and stable:
                    if self.recovery_safe_since is None:
                        self.recovery_safe_since = now
                else:
                    self.recovery_safe_since = None
                ready = (
                    self.recovery_safe_since is not None
                    and now - self.recovery_safe_since >= self.cfg.recovery_settle_dwell_s
                )
                detail.update(
                    {
                        'safety_mode': 'RECOVERY',
                        'trigger': getattr(self, 'recovery_trigger', None),
                        'replan_ready': ready,
                        'recovery_elapsed_s': round(elapsed, 3),
                        'max_nominal_tracking_error_m': round(tracking, 4),
                    }
                )
                self.recovery_detail = detail
            else:
                maxfinish = max(p.finish for p in self.paths.values())
                if self.motion_tau >= maxfinish:
                    gate_tol, gate_speed = self.cfg.start_gate(self.task)
                    stable = all(
                        np.linalg.norm(self.states[d].velocity) < gate_speed
                        and np.linalg.norm(self.states[d].position - self.formation.slots[self.drone_slot[d]])
                        < gate_tol
                        for d in self.ids
                    )
                    if stable:
                        if self.settle_since is None:
                            self.settle_since = now
                        if now - self.settle_since >= self.cfg.settle_dwell_s:
                            ok, why = self._nominal_wave_valid()
                            if not ok:
                                self.status = 'BLOCKED'
                                self.reason = why
                                return PlannerOutput('BLOCKED', {}, {'reason': why})
                            self._begin_wave()
                            refs = self._wave(t_exec, 0.0)
                    else:
                        self.settle_since = None
        elif self.status == 'WAVE':
            self.wave_tau += dt  # NEVER gate shared time with tracking error
            try:
                refs = self._wave(t_exec, dt)
            except CoordinationInfeasible as e:
                self.status = 'REPLAN_REQUIRED'
                self.reason = str(e)
                return PlannerOutput(self.status, {}, {'reason': self.reason, 'action': 'safety watchdog'})
            c = self.cfg
            if self.stop_tau is not None:
                ramp = max(c.wave_ramp_s, c.rotation_ramp_s)
                if self.wave_tau >= self.stop_tau + ramp + c.local_max_offset_s + 0.2:
                    fin = self.stop_tau + ramp + 1.0
                    self.hold_xy = {d: self._wave_reference(d, fin, t_exec).position.copy() for d in self.ids}
                    self.status = 'COMPLETE'
                    self.reason = 'wave stopped'
                    z3 = np.zeros(3)
                    return PlannerOutput(
                        'COMPLETE',
                        {d: Setpoint(d, p, z3, z3, t_exec, 0.0, 'HOLD') for d, p in self.hold_xy.items()},
                        {'task': self.task},
                    )
        else:
            return PlannerOutput('BLOCKED', {}, {'reason': 'Unknown mission state'})
        # Gross loss of control is NOT a phase-correction problem. Enforce
        # this in ACQUIRE too: the precomputed time reservations are only safe
        # when drones track their assigned corridors.
        if self.status in ('ACQUIRE', 'WAVE'):
            worst = max(np.linalg.norm(self.states[d].position - r.position) for d, r in refs.items())
            if worst > self.cfg.tracking_abort_m:
                phase_name = self.status
                self.status = 'REPLAN_REQUIRED'
                self.reason = f'Extreme tracking error during {phase_name}: {worst:.3f}m'
                return PlannerOutput(
                    self.status, {}, {'reason': self.reason, 'action': 'external safety supervisor required'}
                )
        unsafe = self._reference_validation(refs, recovery=self.status == 'RECOVERY')
        if unsafe:
            self.status = 'REPLAN_REQUIRED'
            self.reason = unsafe
            return PlannerOutput(self.status, {}, {'reason': self.reason, 'action': 'independent recovery'})
        # Fault injection AFTER the planner's own checks: a phase-shifted reference on a circle is rejected by
        # _reference_validation (separation), so injecting before it would test the planner, not the controller.
        if self._injected and self.status == 'WAVE':
            for d, r in self._injected.items():
                refs[d] = r
        self.last_refs = refs
        phase = 2 * math.pi / self.cfg.wave_period_s * self.wave_tau
        info = {
            'task': self.task,
            'N': len(self.ids),
            'phase_rad': round(phase, 5),
            'global_wave_time_s': round(self.wave_tau, 4),
            'nominal_wave_speed_fraction': 1.0,
            'planned_transition_end_s': round(max((p.finish for p in self.paths.values()), default=0), 2),
            'planning_radius_m': None if self.formation is None else round(self.formation.radius, 4),
            'slot_assignment': self.drone_slot.copy(),
        }
        if self.status == 'RECOVERY':
            info.update(self.recovery_detail)
        if any(self.phase_fault_s.values()):
            info['injected_phase_fault_s'] = dict(self.phase_fault_s)
        if self.last_sync:
            info.update(
                {
                    'local_phase_rates': self.last_sync.rates,
                    'local_time_offsets_s': self.last_sync.offset_seconds,
                    'phase_lags_s': self.last_sync.raw_lag_seconds,
                    'relative_lags_s': self.last_sync.relative_lag_seconds,
                    'sync_degraded': self.last_sync.saturated,
                    'phase_solver': self.last_sync.solver,
                }
            )
        return PlannerOutput(self.status, refs, info)
