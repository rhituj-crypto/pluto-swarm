"""TEST DATA for the calibration preview and Fleet Health (Step 5): flight-log folders whose telemetry follows a KNOWN
hover-throttle need per marker, so a fit can be checked against the truth and against tools/fit_hover_throttle.py.

Nothing here is real flight data. Each drone (by MARKER) has a true need  b + k x (4.13 - V)  plus noise; the throttle
sent is that need plus the controller's 75 counts per m/s^2 of the commanded vertical acceleration; telemetry also
carries the bridge's own hover line (hover_throttle_eff) from a given profile, so "sent" and "effective" differ.
Drones fly in different take-off orders (run ids), which the identity tests rely on.

    python -m pluto_dashboard_adapter.cal_fixture <log_dir>     # writes the set below (labelled fixture logs)
"""
from __future__ import annotations

import datetime
import math
import os
import sys

from .hw_fixture import FixtureFlight, write_recording

REF_V = 4.13
COUNTS_PER_MPS2 = 75.0


def _line(p, v):
    """Bridge hover line (swarm_v4.hardware.rc_map.hover_throttle) of profile p at smoothed V."""
    comp = p['k'] * (p.get('ref', REF_V) - v)
    cap = p.get('cap', 150)
    return p['b'] + max(-cap, min(cap, comp))


class CalFlight(FixtureFlight):
    """FixtureFlight with physically consistent hover telemetry. drones[marker] = dict(b, k, sd, v0, drain, shift,
    lag, drops=[(t0, t1)], coast=[(t0, t1)], profile=dict(b, k, ref, cap)); times are seconds since the start."""

    def __init__(self, markers, drones, **kw):
        super().__init__(markers=markers, **kw)
        self.spec = drones

    def _z(self, i, t):
        lag = self.spec[self.markers[i]].get('lag', 0.0)
        c = self.cmd(i, t - 0.3 - lag)
        return self.home(i)[2] if c is None or self.dry_run else c[2]

    def tick(self, t):
        out = []
        for topic, kind, payload in super().tick(t):
            parts = topic.split('/')
            if len(parts) == 4 and parts[2].startswith('D'):
                i = self.ids.index(parts[2])
                sp = self.spec[self.markers[i]]
                if parts[3] == 'estimated_state':
                    h = 0.05
                    z, zp, zm = self._z(i, t), self._z(i, t + h), self._z(i, t - h)
                    payload = {**payload, 'p': [payload['p'][0], payload['p'][1], round(z + self.rng.gauss(0, 0.003), 4)],
                               'v': [0.0, 0.0, round((zp - zm) / (2 * h), 4)]}
                elif parts[3] == 'telemetry':
                    payload = self._telemetry(i, t, sp, payload)
                elif parts[3] == 'estimator_health':
                    if any(a <= t < b for a, b in sp.get('coast', ())):
                        payload = {**payload, 'status': 'COAST', 'age_s': {'xy': 0.4, 'cam1': 0.4}}
            out.append((topic, kind, payload))
        return out

    def _telemetry(self, i, t, sp, payload):
        armed = self.armed(i, t)
        t_arm = self.t_arm + i * self.stagger
        v = sp['v0'] - (sp.get('drain', 0.004) * (t - t_arm) if armed else 0.0)
        vs = v + 0.005
        h = 0.05
        az = (self._z(i, t + h) - 2 * self._z(i, t) + self._z(i, t - h)) / (h * h)
        flying = armed and self._z(i, t) > 0.06
        need = sp['b'] + sp['k'] * (REF_V - v) + sp.get('shift', 0.0)
        thr = int(round(need + COUNTS_PER_MPS2 * az + self.rng.gauss(0, sp.get('sd', 8.0)))) if armed else 1000
        thr = max(1100, min(1940, thr)) if armed else thr
        link_ok = not any(a <= t < b for a, b in sp.get('drops', ()))
        rtt = sp.get('rtt_ms', 20.0) / 1000.0 + (0.25 if not link_ok else 0.0)
        p = sp.get('profile')
        return {**payload, 'battery_v_per_cell': round(v, 3), 'battery_v_per_cell_smoothed': round(vs, 3),
                'rc_sent': None if self.dry_run else [1500, 1500, thr, 1500], 'link_ok': link_ok,
                'link_rtt_s': round(rtt, 4), 'state': 'FLYING' if flying else ('ARMED_IDLE' if armed else 'DISARMED'),
                'roll': round(self.rng.gauss(0, 0.015), 4), 'pitch': round(self.rng.gauss(0, 0.015), 4),
                'hover_throttle_eff': None if p is None else round(_line(p, vs), 1), 'low_pack_counts': 0}


# The truth per marker (today's hardware.yaml: D1 = marker 2, D2 = marker 1, D3 = marker 3, D4 = marker 4).
TRUTH = {3: dict(b=1641, k=353), 2: dict(b=1617, k=237), 1: dict(b=1598, k=283), 4: dict(b=1637, k=220), 0: dict(b=1600, k=250)}
PROFILES = {3: dict(b=1660, k=360, ref=4.13, cap=175), 2: dict(b=1625, k=256, ref=4.13, cap=175),
            1: dict(b=1625, k=250, ref=4.13, cap=230), 4: dict(b=1632, k=220, ref=4.13, cap=175),
            0: dict(b=1605, k=267, ref=4.13, cap=175)}
PHYSICAL = {2: 'D1', 1: 'D2', 3: 'D3', 4: 'D4'}

# (folder, markers in run-id order, first-drone resting V, per-marker changes, manifest?)
FLIGHTS = [
    ('live_20261128_100000', (3,), 4.10, {}, False),           # before marker 3's first log in fit_hover_throttle.MARKERS
    ('live_20261201_101000', (3, 2, 1), 4.18, {}, False),
    ('live_20261201_141000', (2, 3, 1), 4.02, {}, False),
    ('live_20261202_101000', (1, 2, 3), 3.92, {}, False),
    ('live_20261202_151000', (3, 1, 2), 4.10, {}, False),
    ('live_20261203_101000', (2, 1, 3), 3.98, {}, False),
    ('live_20261203_151000', (3, 2, 1, 4), 4.15, {}, False),   # marker 4's only flight -> insufficient data
    ('live_20261204_101000', (1, 3, 2), 4.05, {3: dict(shift=45, lag=1.8)}, True),
    ('live_20261204_151000', (3, 1, 2), 3.95, {3: dict(shift=50, lag=2.0), 1: dict(drops=[(30, 30.8), (34, 34.6), (38, 38.5)])}, True),
    ('dry_20261204_160000', (3, 2), 4.12, {}, False),           # dry run: never used
    ('live_20261204_170000', (0,), 4.10, {}, False),           # marker 0: in no profile today
]


def epoch_of(name):
    d, t = name.split('_')[1:3]
    return datetime.datetime(int(d[:4]), int(d[4:6]), int(d[6:]), int(t[:2]), int(t[2:4]), int(t[4:])).timestamp()


def write_set(log_dir, flights=FLIGHTS, seed=11):
    os.makedirs(log_dir, exist_ok=True)
    out = []
    for n, (name, markers, v0, changes, manifest) in enumerate(flights):
        drones = {}
        for j, m in enumerate(markers):
            sp = dict(TRUTH[m], sd=8.0, v0=round(v0 - 0.03 * j, 3), drain=0.004, rtt_ms=18 + 4 * j, profile=PROFILES[m])
            sp.update(changes.get(m, {}))
            drones[m] = sp
        f = CalFlight(markers, drones, epoch=epoch_of(name), seed=seed + n, dry_run=name.startswith('dry_'))
        write_recording(os.path.join(log_dir, name), flight=f, with_manifest=manifest, physical=PHYSICAL)
        out.append(name)
    return out


if __name__ == '__main__':
    print('\n'.join(write_set(sys.argv[1])))
