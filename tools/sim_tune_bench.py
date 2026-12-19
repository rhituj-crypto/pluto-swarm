#!/usr/bin/env python3
"""Offline tuning bench: the real controller core (controller/core.py, gains from a params YAML) flying the realism
plant (simulation/realism.py + config/sim_realism.yaml, unchanged) on the 4 line slots with a hover + wave reference.

    python3 tools/sim_tune_bench.py [--params src/swarm_v4/config/sim_mission.yaml] [--set pid.vel_kp=1.6,1.6,1.2 ...]
                                    [--seconds 40] [--seeds 1,2,3]

The camera is approximated (20 Hz, 40 ms latency, xy 4 mm / z 8 mm noise, alpha-beta velocity), so absolute numbers
differ a little from the full ROS simulation; use it to compare gain sets, then confirm in ROS (run_v4_mission.sh).
Prints per gain set: z / xy RMS (cm), wave amplitude (%), tilt sd (deg), neighbour closing-speed sd and p99 (m/s,
the planner pauses on closing > ~0.2 m/s at 0.6-0.7 m), and the worst |z error|.
"""
import argparse
import copy
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'swarm_v4'))

from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController  # noqa: E402
from swarm_v4.params import controller_overrides, load_params  # noqa: E402
from swarm_v4.simulation.realism import Realism, load_realism, physics_overrides  # noqa: E402
from swarm_v4.simulation.rigid_body import LinkModel, QuadParameters, RigidBodyQuad  # noqa: E402

IDS = ['D1', 'D2', 'D3', 'D4']


def set_key(p, dotted, value):
    sec, key = dotted.split('.', 1)
    vals = [float(x) for x in value.split(',')]
    p.setdefault(sec, {})[key] = vals if len(vals) > 1 else vals[0]


class Camera:
    """20 Hz fixes, 40 ms old, noisy; alpha-beta filter predicted to 'now' (like the GCS estimator)."""

    def __init__(self, rng, n, hz=20.0, latency=0.04, sxy=0.004, sz=0.008):
        self.rng, self.period, self.lat = rng, 1.0 / hz, latency
        self.sig = np.array([sxy, sxy, sz])
        self.hist = []
        self.next_t = 0.0
        self.p = None
        self.v = np.zeros((n, 3))
        self.t_est = 0.0

    def record(self, t, P):
        self.hist.append((t, P.copy()))
        if len(self.hist) > 50:
            self.hist.pop(0)

    def update(self, t):
        if t + 1e-9 < self.next_t:
            return
        self.next_t += self.period
        tc = t - self.lat
        meas = next((P for (tt, P) in reversed(self.hist) if tt <= tc), self.hist[0][1])
        z = meas + self.sig * self.rng.standard_normal(meas.shape)
        if self.p is None:
            self.p, self.t_est = z.copy(), tc
            return
        dt = tc - self.t_est
        pred = self.p + self.v * dt
        r = z - pred
        a, b = 0.5, 0.15                                  # alpha-beta gains (smooth like the estimator)
        self.p = pred + a * r
        self.v = self.v + (b / max(dt, 1e-3)) * r
        self.t_est = tc

    def state(self, t):
        return self.p + self.v * (t - self.t_est), self.v


def circle_ref(params, i, t, hover, A, w, n=4):
    """Slot i of the rotating circle with the wave: (p, v, a) like the planner (radius, rotation, phase per slot)."""
    r = float(params['formation']['circle']['radius_m'])
    om = 2 * math.pi / float(params['rotation']['period_s'])
    ramp = float(params['rotation'].get('ramp_s', 5.0))
    t0 = 5.0
    # rotation speed ramps linearly in over `ramp` seconds after t0 -> angle = integral
    if t < t0:
        ang, rate, acc_t = 0.0, 0.0, 0.0
    elif t < t0 + ramp:
        ang, rate, acc_t = 0.5 * om * (t - t0) ** 2 / ramp, om * (t - t0) / ramp, om / ramp
    else:
        ang, rate, acc_t = 0.5 * om * ramp + om * (t - t0 - ramp), om, 0.0
    th = ang + 2 * math.pi * i / n
    c, s_ = math.cos(th), math.sin(th)
    env = min(1.0, max(0.0, (t - t0) / 3.0))
    ph = 2 * math.pi * i / n
    z = hover + env * A * math.sin(w * t - ph)
    vz = env * A * w * math.cos(w * t - ph)
    az = -env * A * w * w * math.sin(w * t - ph)
    p = [r * c, r * s_, z]
    v = [-r * rate * s_, r * rate * c, vz]
    a = [-r * rate ** 2 * c - r * acc_t * s_, -r * rate ** 2 * s_ + r * acc_t * c, az]
    return p, v, a


def run(params, rcfg, seconds, seed, wave=True, physics='plant', task='line'):
    cfg = Config(**controller_overrides(params))
    ctl = SwarmController(cfg)
    rng = np.random.default_rng(seed)
    q = QuadParameters(**physics_overrides(rcfg)).validate()
    ph = rcfg.get('physics') or {}
    hover = float(params['flight']['hover_height_m'])
    ys = [-1.125, -0.375, 0.375, 1.125]
    bodies = []
    Body = RigidBodyQuad
    if physics == 'gazebo':
        from swarm_v4.simulation.gz_physics import GzBody as Body
    if task == 'circle':
        starts = [circle_ref(params, i, 0.0, hover, 0.0, 1.0)[0] for i in range(4)]
    else:
        starts = [[0.05, y, hover] for y in ys]
    for i, y in enumerate(ys):
        b = Body(np.array([starts[i][0], starts[i][1], 0.0 if physics == 'gazebo' else hover]), q=q, link=LinkModel(delay_s=0.03, jitter_s=0.01, seed=seed * 10 + i),
                          seed=seed * 10 + i)
        b.armed, b.on_ground = True, False
        b.throttle_tau_s = float(ph.get('throttle_tau_s', 0.0)) if ph.get('enabled') else 0.0
        b.throttle_backlash_rc = float(ph.get('throttle_backlash_rc', 0.0)) if ph.get('enabled') else 0.0
        b.attitude_tau_s = float(ph.get('attitude_tau_s', 0.0)) if ph.get('enabled') else 0.0
        b.failsafe_timeout_s = 0.6
        bodies.append(b)
    gzs = None
    if physics == 'gazebo':
        from swarm_v4.simulation.gz_physics import GazeboSwarm
        gzs = GazeboSwarm({d: b for d, b in zip(IDS, bodies)}, IDS, q, log=lambda *a: None)
        # lift every drone to hover height first (simple height loop, then the controller takes over at t = 0)
        for _ in range(400):
            for i, b in enumerate(bodies):
                ez = hover - b.p[2]
                b.set_rc((1500, 1500, 1500, float(np.clip(1500 + 75 * (2.5 * ez - 2.0 * b.v[2]), 1000, 2000))))
                b.step(0.01)
            gzs.step(0.01)
    R = Realism(rcfg, IDS, seed=seed)
    for i in range(4):
        R.on_arm(i, -5.0)                                 # armed a while ago (post-arm transients over)
    cam = Camera(rng, 4)
    W = params['wave']
    A, per = float(W['amplitude_m']), float(W['period_s'])
    w = 2 * math.pi / per
    dt, ctl_dt = 0.01, 1.0 / float(params['pid'].get('outer_hz', 25.0))
    t, next_ctl = 0.0, 0.0
    log = {k: [] for k in ('t', 'p', 'ref', 'ang', 'vt')}
    while t < seconds:
        R.step(t, dt, bodies)
        P = np.array([b.p for b in bodies])
        cam.record(t, P)
        cam.update(t)
        if t >= next_ctl and cam.p is not None:
            next_ctl += ctl_dt
            pe, ve = cam.state(t)
            env = min(1.0, max(0.0, (t - 5.0) / 3.0)) if wave else 0.0
            states, refs, heads = {}, {}, {}
            for i, d in enumerate(IDS):
                phs = 2 * math.pi * i / 4
                z = hover + env * A * math.sin(w * t - phs)
                vz = env * A * w * math.cos(w * t - phs)
                az = -env * A * w * w * math.sin(w * t - phs)
                states[d] = State(d, pe[i], ve[i], t, t, 0.02)
                if task == 'circle':
                    rp, rv, ra = circle_ref(params, i, t, hover, A if wave else 0.0, w)
                    refs[d] = Reference(d, rp, rv, ra, t, t)
                else:
                    refs[d] = Reference(d, [0.05, ys[i], z], [0, 0, vz], [0, 0, az], t, t)
                heads[d] = Heading(float(bodies[i].angles[2]), t, t)
            res = ctl.step(t, states, refs, heads, 'WAVE')
            for i, d in enumerate(IDS):
                c = res.commands.get(d)
                if c is not None:
                    bodies[i].set_rc(tuple(float(x) for x in c.rc))
            if t > 10.0:
                log['t'].append(t)
                log['p'].append(P.copy())
                if task == 'circle':
                    log['ref'].append(np.array([circle_ref(params, i, t, hover, A if wave else 0.0, w)[0] for i in range(4)]))
                else:
                    log['ref'].append(np.array([[0.05, ys[i], hover + env * A * math.sin(w * t - 2 * math.pi * i / 4)]
                                                for i in range(4)]))
                log['ang'].append(np.degrees(np.array([b.angles[:2] for b in bodies])))
                log['vt'].append(np.array([b.v.copy() for b in bodies]))
        for b in bodies:
            b.step(dt)
        if gzs is not None:
            gzs.step(dt)
        t += dt
    T = np.array(log['t'])
    Pp, Rr, Ang, V = (np.array(log[k]) for k in ('p', 'ref', 'ang', 'vt'))
    e = Pp - Rr
    out = dict(z_rms=100 * np.sqrt(np.mean(e[:, :, 2] ** 2)), xy_rms=100 * np.sqrt(np.mean(e[:, :, 0] ** 2 + e[:, :, 1] ** 2)),
               z_max=100 * np.max(np.abs(e[:, :, 2])), tilt=float(np.mean(Ang.std(axis=0))))
    clos = []
    for i in range(3):                                     # neighbour closing speed along the line
        clos.append(V[:, i + 1, 1] - V[:, i, 1])
    clos = np.concatenate(clos)
    out['close_sd'], out['close_p99'] = float(clos.std()), float(np.percentile(np.abs(clos), 99))
    if wave:
        amps = []
        for i in range(4):
            M = np.c_[np.sin(w * T), np.cos(w * T), np.ones_like(T)]
            cz, *_ = np.linalg.lstsq(M, Pp[:, i, 2], rcond=None)
            cr, *_ = np.linalg.lstsq(M, Rr[:, i, 2], rcond=None)
            amps.append(100 * math.hypot(*cz[:2]) / math.hypot(*cr[:2]))
        out['amp'] = float(np.mean(amps))
        out['amp_min'] = float(np.min(amps))
    if task == 'circle':          # tangential error: + = ahead of the slot, - = behind (cm)
        tang = []
        for i in range(4):
            th = np.arctan2(Rr[:, i, 1], Rr[:, i, 0])
            tvec = np.stack([-np.sin(th), np.cos(th)], 1)
            tang.append(100 * np.sum(e[:, i, :2] * tvec, 1))
        out['along_cm'] = float(np.mean(tang))
    if gzs is not None:
        gzs.close()
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', default=os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'mission.yaml'))
    ap.add_argument('--realism', default='')
    ap.add_argument('--set', action='append', default=[], help='section.key=v[,v,v] (repeatable)')
    ap.add_argument('--seconds', type=float, default=40.0)
    ap.add_argument('--seeds', default='1,2,3')
    ap.add_argument('--hover', action='store_true', help='hover only (no wave)')
    ap.add_argument('--physics', default='plant', choices=['plant', 'gazebo'])
    ap.add_argument('--task', default='line', choices=['line', 'circle'])
    a = ap.parse_args()
    params = load_params(a.params)
    for s in a.set:
        k, v = s.split('=', 1)
        set_key(params, k, v)
    rcfg = load_realism(a.realism)
    rows = [run(copy.deepcopy(params), rcfg, a.seconds, int(s), wave=not a.hover, physics=a.physics, task=a.task)
            for s in a.seeds.split(',')]
    m = {k: float(np.mean([r[k] for r in rows])) for k in rows[0]}
    print(' '.join(a.set) or '(file values)', '|',
          ' '.join(f'{k} {v:.2f}' for k, v in m.items()))


if __name__ == '__main__':
    main()
