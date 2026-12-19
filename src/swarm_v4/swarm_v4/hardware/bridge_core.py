"""ROS-free logic of the Pluto bridge: who owns a drone's RC, and its heading in the map frame.

RcArbiter
    /swarm/rc_candidates carries messages from TWO publishers: the controller (no `source` field) and the
    supervisor (`source: supervisor`, its fallback RC). /swarm/formation_status.rc_owner says, per drone, whose RC
    must reach the airframe: controller | supervisor | shadow (supervisor flies, controller only computes) | none.
    A candidate from the wrong publisher is dropped. If the supervisor's formation_status goes silent, the
    controller's own dead-man message (level, gentle descent for every drone) is accepted for all drones.

HeadingFusion
    The firmware's heading is a compass angle with an unknown offset to the map frame (indoors it is also
    disturbed). The overhead camera sees each marker's yaw in the map frame, but late and at camera rate.
    `fused` mode publishes  imu_sign * heading + offset,  where the offset is learnt on the ground from the marker
    yaw (compared with the IMU heading AT THE FRAME'S CAPTURE TIME) and then follows it slowly. No heading is
    published before `min_fixes` marker fixes: the controller then blocks, which is the safe direction.
    `marker` mode publishes the marker yaw itself, stamped with its capture time.
"""
from __future__ import annotations

import math
from collections import deque


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class RcArbiter:
    def __init__(self, ids, owner_timeout_s: float = 0.5):
        self.ids = list(ids)
        self.owner_timeout = float(owner_timeout_s)
        self.owner = None              # {drone: owner} from the latest formation_status
        self.owner_t = None
        self.dropped = {'wrong_owner': 0, 'unknown_drone': 0, 'malformed': 0}

    def on_formation_status(self, obj, now: float):
        own = obj.get('rc_owner') if isinstance(obj, dict) else None
        if isinstance(own, dict):
            self.owner = {str(k): str(v) for k, v in own.items()}
            self.owner_t = now

    def owner_of(self, drone: str, now: float) -> str:
        """controller | supervisor | none. A silent supervisor hands every drone to the controller's dead-man."""
        if self.owner is None or self.owner_t is None or now - self.owner_t > self.owner_timeout:
            return 'controller'
        o = self.owner.get(drone, 'none')
        return 'supervisor' if o in ('supervisor', 'shadow') else o if o == 'controller' else 'none'

    def accept(self, obj, now: float) -> dict:
        """One /swarm/rc_candidates message -> {drone: candidate} for the drones this publisher owns."""
        if not isinstance(obj, dict) or not isinstance(obj.get('rc_preview'), dict):
            self.dropped['malformed'] += 1
            return {}
        source = 'supervisor' if obj.get('source') == 'supervisor' else 'controller'
        out = {}
        for d, candidate in obj['rc_preview'].items():
            if d not in self.ids:
                self.dropped['unknown_drone'] += 1
            elif self.owner_of(d, now) != source:
                self.dropped['wrong_owner'] += 1
            else:
                out[d] = candidate
        return out


class HeadingFusion:
    OUTLIER_RAD = math.radians(35.0)     # marker yaw this far from the fused heading is not blended in
    OUTLIER_REINIT = 15                  # ... unless it persists for this many consecutive fixes

    def __init__(self, cfg: dict, marker_yaw_offset_deg: float = 0.0):
        h = cfg['heading']
        self.mode = h['source']
        self.sign = float(h['imu_sign'])
        self.tau = float(h['offset_tau_s'])
        self.min_fixes = int(h['min_fixes'])
        self.max_marker_age = float(h['max_marker_age_s'])
        self.imu = deque(maxlen=400)       # (t, yaw_imu) history to look up the heading at a frame's capture time
        self.offset = None
        self.fixes = 0
        self._first = []
        self.last_fix_t = None
        self.last_residual = None
        self.outliers = 0
        self.reinits = 0
        self._outlier_run = []

    def _imu_at(self, t):
        """IMU yaw at time t (linear interpolation over the short history), or None."""
        if not self.imu:
            return None
        if t >= self.imu[-1][0]:
            return self.imu[-1][1] if t - self.imu[-1][0] < 0.2 else None
        prev = None
        for sample in reversed(self.imu):
            if sample[0] <= t:
                if prev is None:
                    return sample[1]
                span = prev[0] - sample[0]
                w = 0.0 if span <= 0 else (t - sample[0]) / span
                return wrap(sample[1] + w * wrap(prev[1] - sample[1]))
            prev = sample
        return None

    def update_marker(self, yaw_map: float, t_capture: float, now: float):
        """Marker yaw fix. Returns (yaw, stamp) to publish in `marker` mode, else None."""
        if not (math.isfinite(yaw_map) and math.isfinite(t_capture)) or not 0.0 <= now - t_capture <= self.max_marker_age:
            return None
        if self.mode == 'marker':
            self.fixes += 1
            self.last_fix_t = t_capture
            return (wrap(yaw_map), t_capture) if self.fixes >= self.min_fixes else None
        imu = self._imu_at(t_capture)
        if imu is None:
            return None
        raw = wrap(yaw_map - imu)
        self.fixes += 1
        if self.offset is None:
            self._first.append(raw)
            if len(self._first) >= self.min_fixes:
                # circular mean of the first fixes
                self.offset = math.atan2(sum(math.sin(a) for a in self._first), sum(math.cos(a) for a in self._first))
        else:
            dt = 0.05 if self.last_fix_t is None else max(0.0, min(0.5, t_capture - self.last_fix_t))
            self.last_residual = wrap(raw - self.offset)
            if abs(self.last_residual) > self.OUTLIER_RAD:
                # a marker read 90 / 180 degrees wrong (or a wrong pose) must not drag the offset. Only a
                # disagreement that persists (the compass really shifted) re-initialises it.
                self.outliers += 1
                self._outlier_run.append(raw)
                if len(self._outlier_run) >= self.OUTLIER_REINIT:
                    self.offset = math.atan2(sum(math.sin(a) for a in self._outlier_run),
                                             sum(math.cos(a) for a in self._outlier_run))
                    self._outlier_run = []
                    self.reinits += 1
            else:
                self._outlier_run = []
                self.offset = wrap(self.offset + min(1.0, dt / self.tau) * self.last_residual)
        self.last_fix_t = t_capture
        return None

    def update_imu(self, heading_deg: float, t: float):
        """Firmware heading sample. Returns the map-frame yaw to publish (fused mode, offset known), else None."""
        if not math.isfinite(heading_deg):
            return None
        yaw = wrap(self.sign * math.radians(heading_deg))
        if self.imu and t <= self.imu[-1][0]:
            return None
        self.imu.append((t, yaw))
        if self.mode != 'fused' or self.offset is None:
            return None
        return wrap(yaw + self.offset)

    def status(self) -> dict:
        return {'mode': self.mode, 'fixes': self.fixes, 'ready': self.fixes >= self.min_fixes
                and (self.mode == 'marker' or self.offset is not None),
                'offset_deg': None if self.offset is None else round(math.degrees(self.offset), 2),
                'residual_deg': None if self.last_residual is None else round(math.degrees(self.last_residual), 2),
                'outliers': self.outliers, 'reinits': self.reinits}


class LineVoltage:
    """Per-cell voltage used for the hover line (F1, 2026-12-01).

    The Pluto battery reading jumps UP 0.02-0.12 V (median 0.05) within ~3 s of arming; with plain 3 s smoothing the
    pre-arm (low) value was still used during lift-off -> hover line 5-30 counts too high -> leap. Disarmed: reading +
    liftoff_v_jump_per_cell. First post_arm_fast_s after arming: max(reading, reading at arming + jump), tracked with
    post_arm_tau_s. Afterwards: the plain reading with the old ~3 s smoothing (0.017 per tick at 20 Hz).
    Only the hover line uses this; failsafes use the raw reading."""

    SLOW_ALPHA = 0.017   # default of hardware.yaml telemetry.line_v_slow_alpha (tag slowalpha)

    def __init__(self, telemetry_cfg: dict, dt: float):
        self.slow_alpha = float(telemetry_cfg.get('line_v_slow_alpha', self.SLOW_ALPHA))
        self.jump = float(telemetry_cfg.get('liftoff_v_jump_per_cell', 0.0))
        self.fast_s = float(telemetry_cfg.get('post_arm_fast_s', 0.0))
        self.fast_alpha = 1.0 - math.exp(-float(dt) / max(float(telemetry_cfg.get('post_arm_tau_s', 0.5)), 1e-3))
        self.value = {}
        self.arm_t = {}
        self.v_arm = {}

    def update(self, d, v, armed, now):
        old = self.value.get(d)
        if not armed:
            self.arm_t.pop(d, None)
            self.v_arm.pop(d, None)
            target, alpha = v + self.jump, self.slow_alpha
        else:
            if d not in self.arm_t:
                self.arm_t[d], self.v_arm[d] = now, v
            if now - self.arm_t[d] < self.fast_s:
                target, alpha = max(v, self.v_arm[d] + self.jump), self.fast_alpha
            else:
                target, alpha = v, self.slow_alpha
        new = target if old is None else old + alpha * (target - old)
        self.value[d] = new
        return new


class LowPackOffset:
    """Per-drone low-pack throttle offset (2026-12-02). While disarmed, remembers the latest RAW per-cell reading
    (the resting pack voltage). At arming that value is latched: below low_pack_below_v the drone gets
    low_pack_counts + low_pack_counts_per_volt * (low_pack_below_v - V_rest) extra throttle counts for the whole flight
    (constant, no fade); at or above the threshold, or with low_pack_below_v None, nothing changes. Reset on disarm.
    The post-arm reading jump (+0.02..0.12 V) does not matter: the decision uses the pre-arm value.
    FULL-PACK branch (2026-12-02, tag fullpack): resting V >= full_pack_above_v -> +full_pack_counts for the whole flight
    (same latch / no fade / reset on disarm). It cancels the controller's -20 take-off offset on full packs, where the hover
    line is only ~+15 over the need (marker 2 hopped 4 s, live_20261202_050045); in hover the integrator removes it."""

    MAX_COUNTS = 120

    def __init__(self, drones_cfg: dict):
        self.cfg = {}
        self.full = {}
        for d, c in drones_cfg.items():
            knee = c.get('low_pack_below_v')
            if knee is not None:
                self.cfg[d] = (float(knee), float(c.get('low_pack_counts', 0) or 0),
                               float(c.get('low_pack_counts_per_volt', 0.0) or 0.0))
            top, add = c.get('full_pack_above_v'), c.get('full_pack_counts', 0) or 0
            if top is not None and add:
                self.full[d] = (float(top), float(add))
        self.v_rest = {}
        self.latched = {}

    def update(self, d, v_raw, armed):
        """Call with every telemetry sample (raw per-cell volts or None). Returns the active offset in counts."""
        if d not in self.cfg and d not in self.full:
            return 0
        if not armed:
            self.latched.pop(d, None)
            if v_raw is not None and 2.5 < v_raw < 4.5:
                self.v_rest[d] = float(v_raw)
            return 0
        if d not in self.latched:
            v = self.v_rest.get(d)
            extra = 0.0
            if v is not None and d in self.cfg:
                knee, base, slope = self.cfg[d]
                if v < knee:
                    extra = min(base + slope * (knee - v), self.MAX_COUNTS)
            if v is not None and d in self.full and v >= self.full[d][0]:
                extra = self.full[d][1]
            self.latched[d] = int(round(extra))
        return self.latched[d]

    def counts(self, d):
        return self.latched.get(d, 0)


class LiftoffBoost:
    """Per-drone lift-off throttle boost (2026-12-01). Starts at the first throttle above lift_threshold while armed,
    held for liftoff_boost_s, then faded linearly to 0 over liftoff_boost_fade_s; reset when disarmed."""

    LIFT_THRESHOLD = 1300

    def __init__(self, drones_cfg: dict):
        self.cfg = {d: (float(c.get('liftoff_boost_counts', 0) or 0), float(c.get('liftoff_boost_s', 0.0)),
                        float(c.get('liftoff_boost_fade_s', 0.0))) for d, c in drones_cfg.items()}
        self.t_lift = {}

    def counts(self, d, throttle, armed, now):
        boost, hold, fade = self.cfg.get(d, (0.0, 0.0, 0.0))
        if not armed:
            self.t_lift.pop(d, None)
            return 0
        if boost <= 0:
            return 0
        if d not in self.t_lift:
            if throttle <= self.LIFT_THRESHOLD:
                return 0
            self.t_lift[d] = now
        el = now - self.t_lift[d]
        if el < hold:
            return int(round(boost))
        if fade > 0 and el < hold + fade:
            return int(round(boost * (1.0 - (el - hold) / fade)))
        return 0

