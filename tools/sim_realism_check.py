#!/usr/bin/env python3
"""Compare a simulation run with the numbers measured on the real drones (flight-log analyses).

    python3 tools/sim_realism_check.py sim_logs/<run_dir> [<run_dir> ...]

Reads <run_dir>/timeseries.csv (10 Hz truth + reference, written by logger_node) and mission_v4_n*_report.json.
Per drone: lift-off time (TAKEOFF start -> first above 0.15 m and 0.50 m, minus its stagger), take-off peak, tilt
sd in ACQUIRE/WAVE, z / xy / 3-D RMS vs the reference in WAVE, % of WAVE within 10 cm (3-D), wave amplitude
(sine fit of z vs the reference's sine fit) and sinks (> 0.20 m below the reference). The REAL column is the range
seen in real flights (best LINE + WAVE runs 052000 / 223418 / 213417, circle 012756 / 051649).
"""
import csv
import glob
import json
import math
import os
import sys

import numpy as np

REAL = {  # metric: (low, high, note)
    'liftoff_005_s': (0.5, 1.1, 'arm -> leaves floor, 5 cm (lift4 flights 0.53-0.86 s)'),
    'liftoff_050_s': (1.1, 5.2, 'arm -> 0.5 m (normal 1.1-2.9, m3 up to ~5)'),
    'takeoff_peak_m': (0.90, 1.27, 'peak in TAKEOFF/SETTLE at hover 1.0'),
    'tilt_sd_deg': (0.4, 1.9, 'roll/pitch sd in formation (solo 0.2-0.8, +y/trio up to 2.8)'),
    'z_rms_cm': (3.0, 9.0, 'WAVE z RMS vs ref (line 3-5, circle 5.6-11)'),
    'xy_rms_cm': (2.0, 7.6, 'WAVE xy RMS (circle 4.1-7.6)'),
    'within10_pct': (60, 100, 'WAVE time within 10 cm 3-D (line 96-100, circle 61-88)'),
    'wave_amp_pct': (55, 97, 'wave amplitude vs ref (line 74-97, circle 40-82)'),
}


def load(run):
    rows = list(csv.DictReader(open(os.path.join(run, 'timeseries.csv'))))
    rep = None
    for p in glob.glob(os.path.join(run, 'mission_v4_n*_report.json')):
        rep = json.load(open(p))
    ids = sorted({k.split('_')[0] for k in rows[0] if k.startswith('D') and k.endswith('_z')})
    t = np.array([float(r['t_s']) for r in rows])
    ph = np.array([r['phase'] for r in rows])

    def col(d, k):
        return np.array([float(r[f'{d}_{k}']) if r.get(f'{d}_{k}', '') not in ('', 'nan') else np.nan for r in rows])
    return t, ph, ids, col, rep


def sine_amp(t, y, period):
    w = 2 * math.pi / period
    A = np.c_[np.sin(w * t), np.cos(w * t), np.ones_like(t), t - t.mean()]
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    return math.hypot(c[0], c[1])


def best_period(t, y):
    ps = np.arange(3.0, 12.01, 0.05)
    return float(ps[int(np.argmax([sine_amp(t, y, p) for p in ps]))])


def analyse(run):
    t, ph, ids, col, rep = load(run)
    out = {'run': os.path.basename(run.rstrip('/')),
           'outcome': (rep or {}).get('outcome'), 'stop': (rep or {}).get('stop_reason'),
           'phase_s': {k: round(v, 1) for k, v in ((rep or {}).get('phase_seconds') or {}).items()},
           'events': [e[1] for e in (rep or {}).get('events', []) if e[1] not in
                      ('MISSION_START', 'CLOCK_SYNC_OK', 'PLANNING_STARTED', 'WAVE_STOP_REQUESTED')],
           'drones': {}}
    tk = t[ph == 'TAKEOFF']
    t_to = tk[0] if len(tk) else None
    wave = ph == 'WAVE'
    steady = (ph == 'ACQUIRE') | wave
    zr_all = None
    for i, d in enumerate(ids):
        z, x, y = col(d, 'z'), col(d, 'x'), col(d, 'y')
        rx, ry, rz = col(d, 'refx'), col(d, 'refy'), col(d, 'refz')
        r = {}
        if t_to is not None:
            after = t >= t_to
            z0 = np.nanmin(z[after][:5]) if after.any() else 0.0
            for h, key in ((0.05, 'liftoff_005_s'), (0.50, 'liftoff_050_s')):
                hit = np.where(after & (z > z0 + h))[0]
                # stagger: drones arm one after another (takeoff.stagger_s, 2 s in mission.yaml) in id order
                r[key] = round(float(t[hit[0]] - t_to) - 2.0 * i, 2) if len(hit) else None
            pk = (ph == 'TAKEOFF') | (ph == 'SETTLE')
            r['takeoff_peak_m'] = round(float(np.nanmax(z[pk])), 2) if pk.any() else None
        if steady.any():
            rl, pt = col(d, 'roll_deg')[steady], col(d, 'pitch_deg')[steady]
            r['tilt_sd_deg'] = round(float((np.nanstd(rl) + np.nanstd(pt)) / 2), 2)
        if wave.sum() > 20:
            ez = (z - rz)[wave]
            exy = np.hypot(x - rx, y - ry)[wave]
            e3 = np.sqrt(ez ** 2 + exy ** 2)
            r['z_rms_cm'] = round(100 * float(np.sqrt(np.nanmean(ez ** 2))), 1)
            r['xy_rms_cm'] = round(100 * float(np.sqrt(np.nanmean(exy ** 2))), 1)
            r['within10_pct'] = round(100 * float(np.nanmean(e3 < 0.10)), 0)
            tw = t[wave]
            per = best_period(tw, rz[wave])
            ar = sine_amp(tw, rz[wave], per)
            r['wave_amp_pct'] = round(100 * sine_amp(tw, z[wave], per) / ar, 0) if ar > 0.03 else None
        fly = np.isin(ph, ['SETTLE', 'ACQUIRE', 'WAVE', 'HOVER'])
        below = fly & (rz - z > 0.20)
        r['sinks'] = int(np.sum(np.diff(below.astype(int)) == 1))
        out['drones'][d] = r
    pl = (rep or {}).get('plant') or {}
    out['rc_lost'] = f"{pl.get('rc_packets_lost')}/{pl.get('rc_packets_sent')}"
    out['max_tilt_deg'] = pl.get('max_tilt_deg')
    return out


def show(a):
    print(f"\n=== {a['run']}: {a['outcome']} ({a['stop']})  rc lost {a['rc_lost']}")
    print('    phases:', a['phase_s'])
    print('    events:', ', '.join(a['events']))
    ids = list(a['drones'])
    print(f"    {'metric':16s}" + ''.join(f'{d:>8s}' for d in ids) + '    REAL range')
    for k, (lo, hi, note) in REAL.items():
        vals = [a['drones'][d].get(k) for d in ids]
        cells = ''
        for v in vals:
            flag = ' ' if v is None or lo <= v <= hi else '*'
            cells += f"{'-' if v is None else v:>7}{flag}"
        print(f'    {k:16s}{cells}    {lo}-{hi}  {note}')
    print(f"    {'sinks >0.20 m':16s}" + ''.join(f"{a['drones'][d]['sinks']:>7} " for d in ids))
    print('    (* = outside the real range)')


if __name__ == '__main__':
    for run in sys.argv[1:]:
        show(analyse(run))
