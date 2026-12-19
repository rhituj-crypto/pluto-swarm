"""Uncalibrated motor/attitude/6-DoF quadrotor demo plant.

Not Pluto specifications. Use measurements from a weighed airframe, thrust stand,
firmware RC response and timing tests before interpreting as flight validation.
Body frame: x forward, y left, z up. World frame: ENU.

WHAT THIS FILE DOES:
  A 6-degree-of-freedom quadrotor "plant" (the simulated drone body). It takes RC stick commands in and
  produces position, velocity, attitude and motor states out, so the controller can be tested in closed loop.

HOW IT WORKS (RigidBodyQuad.step):
  1. RC packets arrive through a LinkModel (delay, jitter, loss, blackout); the last delivered packet is used.
  2. A stand-in angle-mode loop converts roll/pitch/yaw/throttle RC into body torques and total thrust.
  3. A mixer matrix splits thrust+torques into 4 motor commands; motors follow with a first-order lag.
  4. Rigid-body dynamics integrate angular rates, Euler angles, then translational acceleration
     (thrust rotated to the world frame, gravity, linear drag, wind/gusts).
  5. Ground contact: clamps z at 0, records impact speed/tilt, applies friction.
  PlantMismatch lets the "true" plant differ from what the controller assumes (mass, thrust, wind, hover trim...).
  All default numbers are illustrative, NOT measured Pluto values.
"""

from dataclasses import dataclass, field
import math
import numpy as np

G = 9.80665


# Body->world rotation matrix from (roll, pitch, yaw) Euler angles.
def rotation(angles):
    phi, theta, psi = angles
    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(psi), math.sin(psi)
    return np.array(
        [
            [cy * ct, cy * st * sp - sy * cp, cy * st * cp + sy * sp],
            [sy * ct, sy * st * sp + cy * cp, sy * st * cp - cy * sp],
            [-st, ct * sp, ct * cp],
        ]
    )


@dataclass
class QuadParameters:
    # Illustrative, explicitly UNMEASURED values, not Pluto or Crazyflie specs.
    mass_kg: float = 0.050
    arm_radius_m: float = 0.069
    inertia_kg_m2: tuple = (1.2e-4, 1.2e-4, 2.2e-4)
    k_thrust: float = 1.7e-7
    k_drag: float = 2.6e-9
    motor_time_constant_s: float = 0.075
    max_motor_rad_s: float = 1350.0
    linear_drag_n_per_mps: float = 0.005
    angular_damping_nm_per_radps: float = 1.2e-5
    # Stand-in angle-mode inner loop, not firmware emulation.
    attitude_kp_s2: float = 90.0
    attitude_kd_s: float = 16.0
    yaw_rate_kp_s: float = 9.0
    rc_per_rad: float = 350.0
    rc_per_mps2: float = 75.0
    assumed_hover_rc: float = 1500.0
    marker_height_above_com_m: float = 0.015

    # Reject non-finite/non-positive parameters or ones that cannot hover.
    def validate(self):
        if not all(
            np.isfinite(
                [
                    self.mass_kg,
                    self.arm_radius_m,
                    *self.inertia_kg_m2,
                    self.k_thrust,
                    self.k_drag,
                    self.motor_time_constant_s,
                    self.max_motor_rad_s,
                ]
            )
        ):
            raise ValueError('Non-finite parameters')
        if (
            min(
                self.mass_kg,
                self.arm_radius_m,
                *self.inertia_kg_m2,
                self.k_thrust,
                self.k_drag,
                self.motor_time_constant_s,
                self.max_motor_rad_s,
            )
            <= 0
        ):
            raise ValueError('Plant parameters must be positive')
        if self.mass_kg * G > 4 * self.k_thrust * self.max_motor_rad_s**2:
            raise ValueError('Model cannot hover under the chosen motor limits')
        return self


PROVISIONAL_PARAMETER_NOTE = (
    'ALL QuadParameters defaults are PROVISIONAL, ILLUSTRATIVE values (mass .050 kg, arm .069 m, inertia, '
    'k_thrust, k_drag, motor tau .075 s, rc_per_rad 350, rc_per_mps2 75, hover RC 1500). None is a measured '
    'Pluto parameter. Replace via a JSON with calibration_status=measured_and_reviewed.'
)


@dataclass
class LinkModel:
    """RC command uplink between the GCS and the airframe (stochastic delay, loss, hold-last-value)."""

    delay_s: float = 0.0  # nominal one-way delay (0 keeps legacy behaviour)
    jitter_s: float = 0.0  # uniform +/- jitter around delay_s
    loss_prob: float = 0.0  # independent packet loss probability
    blackout: tuple = ()  # ((t0,t1),...) windows in which every packet is lost
    seed: int = 0


@dataclass
class PlantMismatch:
    """Deterministic or random model error: the controller assumes q-nominal, the plant uses these."""

    mass_scale: float = 1.0
    thrust_scale: tuple = (1.0, 1.0, 1.0, 1.0)  # per-motor effectiveness (battery sag, damaged prop...)
    motor_tau_scale: float = 1.0
    drag_scale: float = 1.0
    hover_rc_bias: float = 0.0  # true hover RC minus the controller's assumed hover RC
    rc_per_mps2_scale: float = 1.0  # true throttle sensitivity / assumed
    rc_per_rad_scale: float = 1.0
    wind_mps: tuple = (0.0, 0.0, 0.0)
    gust_sd_mps: float = 0.0  # Ornstein-Uhlenbeck gust (tau 1.0 s)
    inertia_scale: float = 1.0


@dataclass
class RigidBodyQuad:
    p: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    angles: np.ndarray = field(default_factory=lambda: np.zeros(3))
    rates: np.ndarray = field(default_factory=lambda: np.zeros(3))
    motors: np.ndarray = field(default_factory=lambda: np.zeros(4))
    rc: tuple = (1500, 1500, 1500, 1000)
    armed: bool = False
    q: QuadParameters = field(default_factory=QuadParameters)
    link: LinkModel = field(default_factory=LinkModel)
    mismatch: PlantMismatch = field(default_factory=PlantMismatch)
    seed: int = 0
    failsafe_timeout_s: float | None = (
        None  # ASSUMED firmware RC-loss failsafe (level + gentle descent); UNVERIFIED on Pluto
    )

    def __post_init__(self):
        self.last_delivered_t = 0.0
        self.t = 0.0
        self._queue = []
        self._rng = np.random.default_rng(self.seed)
        self.packets_sent = 0
        self.packets_lost = 0
        self.on_ground = True
        self.max_impact_speed = 0.0
        self.last_impact_speed = 0.0
        self.impact_count = 0
        self.touchdown_events = []
        self._gust = np.zeros(3)
        self._airborne = False
        self.hard_landing = False
        # realism hooks (simulation/realism.py, tag simreal 2026-12-04). Neutral defaults = the old plant.
        self.thrust_gain = 1.0          # x actual motor thrust (ground effect, thrust-loss events)
        self.max_thrust_scale = 1.0     # x motor thrust limit (pack voltage)
        self.hover_bias_rc = 0.0        # true hover need minus the RC the controller assumes (+ = short of thrust)
        self.rc_per_mps2_gain = 1.0     # x throttle sensitivity
        self.angle_bias = np.zeros(2)   # rad: the FC 'level' is tilted (lean)
        self.yawrate_bias = 0.0         # rad/s heading drift at centred yaw stick
        self.ext_accel = np.zeros(3)    # world m/s^2 (wake / downwash / gusts)
        self.ext_ang_acc = np.zeros(3)  # body rad/s^2 (wake shake)
        self.throttle_tau_s = 0.0       # firmware / ESC throttle lag
        self.throttle_backlash_rc = 0.0  # firmware / ESC throttle backlash (small changes are partly lost)
        self.attitude_tau_s = 0.0       # slower real angle loop: roll/pitch set-point lag
        self._att_f = np.zeros(2)
        self._thr_b = None
        self.link_down = []             # [(t0, t1)] extra uplink outages (Wi-Fi stalls / drops)
        self._thr_f = None
        self.p = np.array(self.p, float).copy()
        for name in ('v', 'angles', 'rates', 'motors'):
            setattr(self, name, np.array(getattr(self, name), float).copy())
        self.q.validate()
        arm = self.q.arm_radius_m / math.sqrt(2)
        # alternating spin directions, independent torques about x/y/z
        self.mixer = np.array(
            [[1, 1, 1, 1], [arm, arm, -arm, -arm], [-arm, arm, arm, -arm], [1, -1, 1, -1]], dtype=float
        )
        self.mixer[3] *= self.q.k_drag / self.q.k_thrust

    # Queue an RC packet; applies link loss/blackout and delay before it reaches the plant.
    def set_rc(self, rc):
        """Queue an RC packet at the CURRENT plant time; delivered after link delay/jitter, or lost."""
        if len(rc) != 4 or not all(np.isfinite(rc)):
            raise ValueError('Malformed RC packet')
        pk = tuple(float(np.clip(x, 1000, 2000)) for x in rc)
        L = self.link
        self.packets_sent += 1
        if L.loss_prob > 0 and self._rng.random() < L.loss_prob:
            self.packets_lost += 1
            return
        if any(a <= self.t < b for a, b in L.blackout) or any(a <= self.t < b for a, b in self.link_down):
            self.packets_lost += 1
            return
        delay = max(0.0, L.delay_s + (self._rng.uniform(-L.jitter_s, L.jitter_s) if L.jitter_s > 0 else 0.0))
        if delay <= 0:
            self.rc = pk
            self.last_delivered_t = self.t
        else:
            self._queue.append((self.t + delay, pk))

    # Deliver the latest RC packet whose delay has elapsed.
    def _deliver(self):
        if not self._queue:
            return
        due = [x for x in self._queue if x[0] <= self.t + 1e-12]
        if due:
            due.sort(key=lambda x: x[0])
            self.rc = due[-1][1]
            self.last_delivered_t = self.t
            self._queue = [x for x in self._queue if x[0] > self.t + 1e-12]

    # Advance the full 6-DoF dynamics by dt seconds; returns the world acceleration.
    def step(self, dt):
        q = self.q
        mm = self.mismatch
        if dt <= 0:
            raise ValueError('Positive dt required')
        self.t += dt
        self._deliver()
        if (
            self.armed
            and self.failsafe_timeout_s
            and self.t - self.last_delivered_t > self.failsafe_timeout_s
            and self.t > self.failsafe_timeout_s + 1.0
        ):
            self.rc = (1500.0, 1500.0, 1500.0, q.assumed_hover_rc - 60.0)
        if not self.armed:
            self.motors *= math.exp(-dt / (q.motor_time_constant_s * mm.motor_tau_scale))
            force = np.zeros(4)
        else:
            roll_rc, pitch_rc, yaw_rc, thr_rc = self.rc
            rpr = q.rc_per_rad * mm.rc_per_rad_scale
            desired = np.array(
                [np.clip((roll_rc - 1500.0) / rpr, -0.35, 0.35), np.clip((pitch_rc - 1500.0) / rpr, -0.35, 0.35)]
            ) + self.angle_bias
            if self.attitude_tau_s > 0:
                self._att_f += (1 - math.exp(-dt / self.attitude_tau_s)) * (desired - self._att_f)
                desired = self._att_f.copy()
            err = desired - self.angles[:2]
            inertia = np.array(q.inertia_kg_m2) * mm.inertia_scale
            # Simplified angle-mode PID and rate-loop surrogate in motor torque domain.
            torque_xy = inertia[:2] * (q.attitude_kp_s2 * err - q.attitude_kd_s * self.rates[:2])
            desired_yawrate = np.clip((yaw_rc - 1500.0) / 100.0, -1.5, 1.5) + self.yawrate_bias
            torque_z = inertia[2] * q.yaw_rate_kp_s * (desired_yawrate - self.rates[2])
            if self.throttle_backlash_rc > 0:
                h = 0.5 * self.throttle_backlash_rc
                if self._thr_b is None:
                    self._thr_b = thr_rc
                elif thr_rc > self._thr_b + h:
                    self._thr_b = thr_rc - h
                elif thr_rc < self._thr_b - h:
                    self._thr_b = thr_rc + h
                thr_rc = self._thr_b
            if self.throttle_tau_s > 0:
                self._thr_f = thr_rc if self._thr_f is None else                     self._thr_f + (1 - math.exp(-dt / self.throttle_tau_s)) * (thr_rc - self._thr_f)
                thr_rc = self._thr_f
            throttle_accel = (thr_rc - q.assumed_hover_rc - mm.hover_rc_bias - self.hover_bias_rc) / (
                q.rc_per_mps2 * mm.rc_per_mps2_scale * self.rc_per_mps2_gain)
            total_force = q.mass_kg * mm.mass_scale * max(0.0, G + throttle_accel)
            mix = np.array([total_force, *torque_xy, torque_z])
            requested = np.linalg.solve(self.mixer, mix)
            requested = np.clip(requested, 0.0, q.k_thrust * q.max_motor_rad_s**2 * self.max_thrust_scale)
            omega_req = np.sqrt(requested / q.k_thrust)
            alpha = 1 - math.exp(-dt / (q.motor_time_constant_s * mm.motor_tau_scale))
            self.motors += alpha * (omega_req - self.motors)
            force = q.k_thrust * np.asarray(mm.thrust_scale) * self.motors**2 * self.thrust_gain
        loads = self.mixer @ force
        torque = loads[1:]
        J = np.array(q.inertia_kg_m2) * mm.inertia_scale
        self.rates += dt * (
            (torque - np.cross(self.rates, J * self.rates) - q.angular_damping_nm_per_radps * self.rates) / J
            + (self.ext_ang_acc if self.armed else 0.0)
        )
        # Small-attitude, full Euler kinematic transformation (angles kept < ~20deg).
        phi, theta, _ = self.angles
        cp, sp = math.cos(phi), math.sin(phi)
        ct = max(0.2, math.cos(theta))
        tt = math.tan(theta)
        p, r, s = self.rates
        eulerdot = np.array([p + sp * tt * r + cp * tt * s, cp * r - sp * s, (sp * r + cp * s) / ct])
        self.angles += dt * eulerdot
        self.angles[:2] = np.clip(self.angles[:2], -0.65, 0.65)
        thrust_world = rotation(self.angles) @ np.array([0.0, 0.0, loads[0]])
        if mm.gust_sd_mps > 0:
            self._gust += (-self._gust / 1.0) * dt + mm.gust_sd_mps * math.sqrt(2 * dt) * self._rng.standard_normal(3)
        wind = np.asarray(mm.wind_mps) + self._gust
        mass = q.mass_kg * mm.mass_scale
        acc = (
            thrust_world / mass
            - np.array([0.0, 0.0, G])
            - (q.linear_drag_n_per_mps * mm.drag_scale / mass) * (self.v - wind)
            + (self.ext_accel if self.armed else 0.0)
        )
        if self.on_ground and not self.armed:
            acc = np.zeros(3)
        self.v += acc * dt
        self.p += self.v * dt
        if self.p[2] > 0.02:
            self._airborne = True
        if self.p[2] <= 0.0:
            if self.v[2] < -1e-9 and self._airborne:
                self.last_impact_speed = float(-self.v[2])
                self.max_impact_speed = max(self.max_impact_speed, self.last_impact_speed)
                self.impact_count += 1
                tilt = float(np.max(np.abs(self.angles[:2])))
                self.touchdown_events.append((self.t, self.last_impact_speed, tilt))
                if self.last_impact_speed > 1.0 or tilt > 0.6:
                    self.hard_landing = True
                self._airborne = False
            self.p[2] = 0.0
            if self.v[2] < 0:
                self.v[2] = 0.0
            self.on_ground = True
            # ground friction: stop sliding and flatten rates/attitude
            self.v[:2] *= math.exp(-dt / 0.08)
            if not self.armed or self.rc[3] < q.assumed_hover_rc - 60:
                self.rates *= math.exp(-dt / 0.05)
                self.angles[:2] *= math.exp(-dt / 0.1)
        else:
            self.on_ground = False
        return acc
