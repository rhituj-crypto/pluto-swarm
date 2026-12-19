"""Real-drone effects for the simulated plant (SIMULATION ONLY, 2026-12-04, tag simreal).

Every number here comes from the real-flight log analyses (Pluto drones + D455
camera), see config/sim_realism.yaml for the values and where each one was measured. Each effect has its own
`enabled` switch so it can be turned on and checked one at a time:

  physics      measured airframe (SDF: 54 g, inertia, arm) and thrust headroom from the throttle data
               (hover ~1650 of 2000 at 75 counts per m/s^2 -> thrust/weight ~1.5), firmware/ESC throttle lag
  ground_effect extra lift near the floor (mirror of the controller's -30/-15/0 counts table), fades by ~0.4 m
  drones       per-drone hover need vs its throttle line (fitted lines), erratic thrust (needed-throttle sd),
               lean, yaw drift, wobble level, occasional thrust-loss events (marker 4)
  battery      pack drain during flight, steeper need below ~3.85 V, collapse below ~3.6 V, firmware disarm
  battery_jump reported voltage jumps +0.03..0.13 V after arming; the bridge's LineVoltage (F1) logic is mirrored
  turbulence   wake shake from neighbouring drones (adds up with more drones) + vertical downwash under a drone
  room_air     slow air drift carrying the wakes: the downstream drone wobbles most
  link         shared Wi-Fi stalls/drops on one global ~15.36 s cycle + single-drone drops at motor spin-up

The controller in the simulation still assumes hover RC 1500 (as the real bridge adds the drone's line), so the
plant receives  need(V) - line(V_reported)  as a hover bias: exactly the error the real controller has to trim.
All hooks act through attributes of RigidBodyQuad whose defaults are neutral (realism off = the old plant).
"""
import math
import os

import numpy as np

V_PIVOT = 4.13          # hover line pivot voltage (hardware.yaml lines: base + slope x (4.13 - V))


def default_realism_file():
    cands = []
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory('swarm_v4'), 'config', 'sim_realism.yaml'))
    except Exception:  # noqa: BLE001
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    cands.append(os.path.abspath(os.path.join(here, '..', '..', 'config', 'sim_realism.yaml')))
    for c in cands:
        if os.path.exists(c):
            return c
    raise FileNotFoundError('config/sim_realism.yaml not found')


def load_realism(path=''):
    import yaml
    path = path or default_realism_file()
    with open(path) as fh:
        cfg = yaml.safe_load(fh) or {}
    cfg['_path'] = path
    return cfg


def _on(cfg, section):
    return bool((cfg.get(section) or {}).get('enabled', False))


def physics_overrides(cfg):
    """QuadParameters field overrides from the physics section ({} when off)."""
    if not _on(cfg, 'physics'):
        return {}
    p = cfg['physics']
    keys = ('mass_kg', 'arm_radius_m', 'inertia_kg_m2', 'k_thrust', 'motor_time_constant_s',
            'linear_drag_n_per_mps', 'angular_damping_nm_per_radps')
    out = {k: (tuple(p[k]) if isinstance(p[k], list) else float(p[k])) for k in keys if k in p}
    twr = p.get('thrust_to_weight')
    if twr:
        m = out.get('mass_kg', 0.050)
        k = out.get('k_thrust', 1.7e-7)
        out['max_motor_rad_s'] = math.sqrt(float(twr) * m * 9.80665 / (4 * k))
    return out


class _OU:
    """Unit-variance Ornstein-Uhlenbeck noise, vectorised."""

    def __init__(self, rng, shape, tau):
        self.rng, self.tau = rng, float(tau)
        self.x = rng.standard_normal(shape)

    def step(self, dt):
        a = dt / self.tau
        self.x += -a * self.x + math.sqrt(2 * a) * self.rng.standard_normal(self.x.shape)
        return self.x


class Realism:
    def __init__(self, cfg, ids, seed=0):
        self.cfg = cfg
        self.ids = list(ids)
        n = len(self.ids)
        self.rng = np.random.default_rng(seed + 9001)
        self.on = {k: _on(cfg, k) for k in ('physics', 'ground_effect', 'drones', 'battery', 'battery_jump',
                                            'turbulence', 'room_air', 'link')}
        # ---------------------------------------------------------------- per-drone profiles (drone_ids order)
        dcfg = cfg.get('drones') or {}
        generic = dcfg.get('generic') or {}
        profs = dcfg.get('profiles') or []
        self.prof = []
        for i in range(n):
            p = dict(generic)
            if self.on['drones'] and profs:
                p.update(profs[i % len(profs)])
                if i >= len(profs):             # 5-10 drone runs: reuse the profiles, name them apart
                    p['name'] = f"{p.get('name', 'drone')}#{i // len(profs) + 1}"
            self.prof.append(p)
        g = lambda k, dflt: np.array([float(p.get(k, dflt)) for p in self.prof])
        self.line_base, self.line_slope = g('line_base', 1660.0), g('line_slope', 260.0)
        self.need_base, self.need_slope = g('need_base', 1660.0), g('need_slope', 260.0)
        self.need_sd = g('need_sd_rc', 0.0) if self.on['drones'] else np.zeros(n)
        self.rc_gain = g('rc_per_mps2_gain', 1.0) if self.on['drones'] else np.ones(n)
        if self.on['physics']:      # counts per m/s^2 the real drones need / the 75 the controller assumes
            self.rc_gain = self.rc_gain * float((cfg.get('physics') or {}).get('rc_per_mps2_gain', 1.0))
        self.vz_damp = float((cfg.get('physics') or {}).get('vertical_damping_per_s', 0.0)) if self.on['physics'] else 0.0
        self.lean = np.radians(np.c_[g('roll_lean_deg', 0.0), g('pitch_lean_deg', 0.0)]) if self.on['drones'] \
            else np.zeros((n, 2))
        self.yaw_drift = np.radians(g('yaw_drift_deg_s', 0.0)) if self.on['drones'] else np.zeros(n)
        self.wobble = g('wobble_scale', 1.0) if self.on['drones'] else np.ones(n)
        self.loss_rate = g('thrust_loss_per_min', 0.0) / 60.0 if self.on['drones'] else np.zeros(n)
        self.need_ou = _OU(self.rng, n, float(dcfg.get('need_tau_s', 1.5)))
        self.loss_until = np.zeros(n)
        self.loss_frac = np.zeros(n)
        self.loss_events = []
        # ---------------------------------------------------------------- battery
        b = cfg.get('battery') or {}
        if self.on['battery']:
            sv = b.get('start_v_per_cell', [4.10, 0.04])
            v0 = (np.array([float(x) for x in sv[:n]]) if isinstance(sv, list) and len(sv) >= n and b.get('start_v_list')
                  else float(sv[0]) + float(sv[1]) * self.rng.standard_normal(n))
            self.v_true = np.clip(v0, 3.3, 4.25)
        else:
            self.v_true = np.full(n, float(b.get('fixed_v_per_cell', 4.00)))
        self.drain = float(b.get('drain_v_per_s', 0.0024))
        self.knee_v, self.knee_slope = float(b.get('knee_v', 3.85)), float(b.get('knee_extra_rc_per_v', 170.0))
        self.collapse_v, self.collapse_k = float(b.get('collapse_v', 3.62)), float(b.get('collapse_rc_per_v2', 20000.0))
        self.disarm_v = float(b.get('firmware_disarm_v', 3.55))
        self.read_sd = float(b.get('reading_sd_v', 0.004))
        j = cfg.get('battery_jump') or {}
        self.jump_full = (self.rng.uniform(*j.get('jump_v', [0.03, 0.13]), n) if self.on['battery_jump']
                          else np.zeros(n))
        self.jump_t = self.rng.uniform(*j.get('arrives_after_s', [2.0, 4.0]), n)
        self.f1_jump, self.f1_s, self.f1_tau = (float(j.get('bridge_liftoff_v_jump', 0.05)),
                                                float(j.get('bridge_post_arm_fast_s', 6.0)),
                                                float(j.get('bridge_post_arm_tau_s', 0.5)))
        self.t_arm = np.full(n, np.nan)
        self.v_arm = np.zeros(n)
        self.v_line = self.v_true.copy()
        self.v_rep = self.v_true.copy()
        self.fw_disarmed = [False] * n
        # ---------------------------------------------------------------- ground effect
        ge = cfg.get('ground_effect') or {}
        self.ge_k, self.ge_h = float(ge.get('gain_at_floor', 0.08)), float(ge.get('decay_height_m', 0.15))
        # ---------------------------------------------------------------- turbulence / room air
        tb = cfg.get('turbulence') or {}
        self.solo_tilt = float(tb.get('solo_tilt_sd_deg', 0.35))
        self.wake_k, self.wake_L = float(tb.get('wake_tilt_deg', 1.8)), float(tb.get('wake_length_m', 1.2))
        self.tilt_to_alpha = float(tb.get('alpha_per_tilt_deg', 1.0))
        self.lat_per_tilt = float(tb.get('lateral_mps2_per_tilt_deg', 0.05))
        self.vert_per_tilt = float(tb.get('vertical_mps2_per_tilt_deg', 0.03))
        self.dw_push, self.dw_r0, self.dw_spread = (float(tb.get('downwash_push_mps2', 2.0)),
                                                    float(tb.get('downwash_core_m', 0.08)),
                                                    float(tb.get('downwash_spread_per_m', 0.25)))
        self.ang_ou = _OU(self.rng, (n, 3), float(tb.get('tau_s', 0.35)))
        # high-pass: real wobble is fast tilt with little sideways drift (tilt sd ~1 deg at xy 4-6 cm, 224622)
        self.ang_hp_tau = float(tb.get('highpass_s', 0.0))
        self.yaw_shake = float(tb.get('yaw_shake_frac', 0.3))
        self.ang_lp = np.zeros((n, 3))
        self.lat_ou = _OU(self.rng, (n, 3), float(tb.get('lateral_tau_s', 1.0)))
        ra = cfg.get('room_air') or {}
        u = np.array(ra.get('velocity_mps', [0.0, 0.15, 0.0]), float)
        self.air = u if self.on['room_air'] else np.zeros(3)
        self.air_dir = u / max(np.linalg.norm(u), 1e-9) if self.on['room_air'] else np.zeros(3)
        self.downstream_gain = float(ra.get('downstream_gain', 0.8)) if self.on['room_air'] else 0.0
        self.tilt_target = np.full(n, self.solo_tilt)
        # ---------------------------------------------------------------- link
        lk = cfg.get('link') or {}
        self.cycle = float(lk.get('cycle_s', 15.358))
        self.cycle_phase = self.rng.uniform(0, self.cycle)
        self.next_cycle = None
        self.stall_p, self.stall_s = float(lk.get('stall_prob', 0.85)), lk.get('stall_s', [0.05, 0.105])
        self.drop_p = float(lk.get('drop_per_cycle', 0.066))
        self.drop_multi_p = float(lk.get('drop_multi_drone_prob', 0.53))
        self.drop_med, self.drop_max = float(lk.get('drop_median_s', 0.25)), float(lk.get('drop_max_s', 0.6))
        self.spin_p, self.spin_s = float(lk.get('spinup_drop_prob', 0.06)), lk.get('spinup_drop_s', [0.2, 0.6])
        self.link_events = []
        self.t = 0.0

    # ------------------------------------------------------------------------------------------------ helpers
    def summary(self):
        on = [k for k, v in self.on.items() if v]
        drones = ', '.join(f"{d}={p.get('name', '-')}" for d, p in zip(self.ids, self.prof)) if self.on['drones'] else 'generic'
        return (f"realism ON: {on or 'nothing'} | drones {drones} | packs "
                + ', '.join(f'{v:.2f}' for v in self.v_true) + ' V')

    def _need(self, v):
        """Throttle a drone needs to hover at (reported, post-jump) per-cell voltage v."""
        need = self.need_base + self.need_slope * (V_PIVOT - v)
        if self.on['battery']:
            need = need + self.knee_slope * np.clip(self.knee_v - v, 0, None) \
                   + self.collapse_k * np.clip(self.collapse_v - v, 0, None) ** 2
        return need

    def on_arm(self, i, t):
        self.t_arm[i] = t
        self.v_arm[i] = self.v_rep[i]
        if self.on['link'] and self.rng.random() < self.spin_p:
            t0 = t + 0.2 + self.rng.uniform(0, 0.4)
            self.link_events.append((round(t0, 2), self.ids[i], round(float(self.rng.uniform(*self.spin_s)), 2), 'spinup'))
            return (t0, t0 + self.link_events[-1][2])
        return None

    def on_disarm(self, i):
        self.t_arm[i] = np.nan

    # ------------------------------------------------------------------------------------------------ main step
    def step(self, t, dt, bodies):
        """Set every body's realism hooks for the next physics step. bodies: list in self.ids order.
        Returns a list of (index, message) for drones the firmware disarmed (empty battery)."""
        self.t = t
        n = len(bodies)
        P = np.array([b.p for b in bodies])
        armed = np.array([b.armed for b in bodies])
        flying = armed & (P[:, 2] > 0.08)
        msgs = []
        # ---- battery: drain while armed, reported value with the post-arm jump, the bridge's line voltage (F1)
        newly = armed & np.isnan(self.t_arm)        # armed without on_arm(): treat as armed now
        self.t_arm[newly] = t
        self.v_arm[newly] = self.v_rep[newly]
        since = np.nan_to_num(t - self.t_arm, nan=0.0)
        if self.on['battery']:
            # load = thrust / hover thrust (1 in hover)
            load = np.array([max(0.3, min(1.6, (b.motors ** 2).sum() * b.q.k_thrust / (b.q.mass_kg * 9.80665)))
                             for b in bodies])
            self.v_true = self.v_true - armed * self.drain * load * dt
        jump = np.where(armed, self.jump_full * np.clip((since - 0.5) / np.maximum(self.jump_t - 0.5, 0.1), 0, 1), 0.0)
        self.v_rep = self.v_true + jump + self.read_sd * self.rng.standard_normal(n) * self.on['battery']
        v_ref = self.v_true + self.jump_full                   # what the lines / need fits were made against
        fast = armed & (since < self.f1_s)
        target = np.where(fast, np.maximum(self.v_rep, self.v_arm + self.f1_jump),
                          np.where(armed, self.v_rep, self.v_rep + self.f1_jump))
        a = dt / (self.f1_tau + dt)
        self.v_line = np.where(fast, self.v_line + a * (target - self.v_line), target)
        if not self.on['battery_jump']:
            self.v_line = v_ref.copy()
        need = self._need(v_ref) + self.need_sd * self.need_ou.step(dt)
        line = self.line_base + self.line_slope * (V_PIVOT - self.v_line)
        bias = need - line if (self.on['drones'] or self.on['battery']) else np.zeros(n)
        self.last_bias = bias
        # ---- thrust-loss events (marker 4: thrust drops with a tilt for ~1 s, link fine)
        start = flying & (self.loss_until < t) & (self.rng.random(n) < self.loss_rate * dt)
        for i in np.where(start)[0]:
            dur = float(self.rng.uniform(0.5, 1.5))
            self.loss_until[i], self.loss_frac[i] = t + dur, float(self.rng.uniform(0.08, 0.15))
            self.loss_events.append((round(t, 2), self.ids[i], round(dur, 2), round(self.loss_frac[i], 2)))
            bodies[i].rates[0] += float(self.rng.choice([-1, 1])) * 0.8     # sudden roll, as in the logs
        losing = self.loss_until > t
        # ---- turbulence: solo wobble + wakes of the other drones (+ room air direction) + downwash under a drone
        wake = np.zeros(n)
        down = np.zeros(n)
        if self.on['turbulence']:
            for j in range(n):
                if not flying[j]:
                    continue
                for i in range(n):
                    if i == j or not flying[i]:
                        continue
                    dvec = P[j] - P[i]                        # from the wake source i to drone j
                    d = float(np.linalg.norm(dvec))
                    along = float(dvec @ self.air_dir) / max(d, 1e-6)
                    wake[j] += math.exp(-(d / self.wake_L) ** 2) * max(0.0, 1.0 + self.downstream_gain * along)
                    dz = P[i, 2] - P[j, 2]
                    if dz > 0.05:
                        r = math.hypot(dvec[0], dvec[1])
                        sig = self.dw_r0 + self.dw_spread * dz
                        down[j] += self.dw_push * math.exp(-0.5 * (r / sig) ** 2) * (0.15 / (0.15 + dz))
            self.tilt_target = np.sqrt((self.solo_tilt * self.wobble) ** 2 + (self.wake_k * wake) ** 2)
        ang = self.ang_ou.step(dt)
        if self.ang_hp_tau > 0:
            self.ang_lp += (dt / (self.ang_hp_tau + dt)) * (ang - self.ang_lp)
            ang = ang - self.ang_lp
        lat = self.lat_ou.step(dt)
        for i, bd in enumerate(bodies):
            # hooks (all neutral when the corresponding effect is off)
            bd.hover_bias_rc = float(bias[i])
            bd.rc_per_mps2_gain = float(self.rc_gain[i])
            bd.angle_bias = self.lean[i]
            bd.yawrate_bias = float(self.yaw_drift[i])
            gain = 1.0
            if self.on['ground_effect'] and armed[i]:
                gain += self.ge_k * math.exp(-max(0.0, P[i, 2]) / self.ge_h)
            if losing[i]:
                gain *= 1.0 - self.loss_frac[i]
            bd.thrust_gain = gain
            bd.max_thrust_scale = float(np.clip(self.v_true[i] / 4.0, 0.5, 1.1) ** 2) if self.on['battery'] else 1.0
            ext = np.zeros(3)
            if self.on['turbulence'] and flying[i]:
                tt = self.tilt_target[i]
                bd.ext_ang_acc = np.array([ang[i, 0], ang[i, 1], self.yaw_shake * ang[i, 2]]) * tt * self.tilt_to_alpha
                ext += np.array([lat[i, 0] * tt * self.lat_per_tilt, lat[i, 1] * tt * self.lat_per_tilt,
                                 lat[i, 2] * tt * self.vert_per_tilt - down[i]])
            else:
                bd.ext_ang_acc = np.zeros(3)
            if self.vz_damp > 0 and flying[i]:
                ext[2] -= self.vz_damp * bd.v[2]          # rotor thrust lapse with climb speed (inflow)
            bd.ext_accel = ext
            if self.on['battery'] and armed[i] and self.v_rep[i] < self.disarm_v and not self.fw_disarmed[i]:
                self.fw_disarmed[i] = True
                bd.armed = False
                msgs.append((i, f'FIRMWARE DISARM: battery {self.v_rep[i]:.2f} V/cell'))
        # ---- link: one global cycle (AP periodic event) -> short stalls, sometimes a longer shared drop
        if self.on['link']:
            if self.next_cycle is None:
                self.next_cycle = t + self.cycle_phase
            if t >= self.next_cycle:
                self.next_cycle += self.cycle
                long_hit = self.rng.random() < self.drop_p
                multi = self.rng.random() < self.drop_multi_p
                victims = set()
                if long_hit:
                    k = int(self.rng.integers(2, n + 1)) if (multi and n > 1) else 1
                    victims = set(self.rng.choice(n, size=k, replace=False).tolist())
                    dur = float(np.clip(self.drop_med * math.exp(0.8 * self.rng.standard_normal()), 0.04, self.drop_max))
                for i, bd in enumerate(bodies):
                    if i in victims:
                        t0 = t + float(self.rng.uniform(0, 0.15))
                        bd.link_down.append((t0, t0 + dur))
                        self.link_events.append((round(t0, 2), self.ids[i], round(dur, 2), 'shared drop'))
                    elif self.rng.random() < self.stall_p:
                        t0 = t + float(self.rng.uniform(0, 0.3))
                        bd.link_down.append((t0, t0 + float(self.rng.uniform(*self.stall_s))))
                for bd in bodies:
                    bd.link_down = [w for w in bd.link_down if w[1] > t - 1.0]
        return msgs

    # ------------------------------------------------------------------------------------------------ outputs
    def telemetry(self, i):
        out = {'battery_v_per_cell': round(float(self.v_rep[i]), 3)}
        if self.on['drones'] or self.on['battery']:
            # throttle the drone needs minus what its line gives (+ = short of thrust), like 'needed vs line' in logs
            out['sim_need_minus_line_rc'] = round(float(getattr(self, 'last_bias', np.zeros(len(self.ids)))[i]), 1)
        return out

    def status(self):
        return {'realism': [k for k, v in self.on.items() if v],
                'realism_battery_v': {d: round(float(v), 3) for d, v in zip(self.ids, self.v_rep)},
                'realism_link_events': self.link_events[-20:],
                'realism_thrust_loss_events': self.loss_events[-10:],
                'realism_tilt_target_deg': {d: round(float(v), 2) for d, v in zip(self.ids, self.tilt_target)}}


class CameraRealism:
    """(7) D455 problems for v4_rgbd_camera_node: resting tags that fail to decode for a while, a tag lost right after
    motor spin-up, and optional periodic camera stalls (no frames). Occlusion of one drone by another needs no model:
    the renderer z-buffers every airframe disc, so a drone between the camera and a marker already hides it."""

    def __init__(self, cfg, ids, seed=0):
        c = cfg.get('camera') or {}
        self.on = bool(c.get('enabled', False))
        self.rng = np.random.default_rng(seed + 7331)
        self.ids = list(ids)
        self.floor_rate = float(c.get('floor_miss_per_s', 0.05))
        self.floor_s = c.get('floor_miss_s', [0.3, 1.5])
        self.spin_p, self.spin_s = float(c.get('spinup_loss_prob', 0.08)), c.get('spinup_loss_s', [0.3, 0.8])
        self.stall_period = float(c.get('stall_period_s', 0.0))
        self.stall_s = c.get('stall_s', [0.30, 0.45])
        self.hide_until = {d: -1.0 for d in self.ids}
        self.hide_from = {d: -1.0 for d in self.ids}
        self.last_t = None
        self.next_stall = None
        self.stall_until = -1.0
        self.events = []

    def arm(self, d, t):
        if self.on and d in self.hide_until and self.rng.random() < self.spin_p:
            t0 = t + 0.2
            self.hide_from[d] = t0
            self.hide_until[d] = t0 + float(self.rng.uniform(*self.spin_s))
            self.events.append((round(t0, 2), d, 'spin-up tag loss', round(self.hide_until[d] - t0, 2)))

    def update(self, t, heights):
        """heights: drone -> z (m) at time t (simulated seconds)."""
        if not self.on:
            return
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        for d, z in heights.items():
            if z < 0.05 and self.hide_until[d] < t and self.rng.random() < self.floor_rate * dt:
                self.hide_from[d] = t
                self.hide_until[d] = t + float(self.rng.uniform(*self.floor_s))
                self.events.append((round(t, 2), d, 'floor tag not decoded', round(self.hide_until[d] - t, 2)))
        if self.stall_period > 0:
            if self.next_stall is None:
                self.next_stall = t + float(self.rng.uniform(0, self.stall_period))
            if t >= self.next_stall:
                self.stall_until = t + float(self.rng.uniform(*self.stall_s))
                self.next_stall += self.stall_period
                self.events.append((round(t, 2), 'all', 'camera stall', round(self.stall_until - t, 2)))

    def hidden(self, d, t):
        return self.on and self.hide_from.get(d, -1.0) <= t < self.hide_until.get(d, -1.0)

    def stalled(self, t):
        return self.on and t < self.stall_until
