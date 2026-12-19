#!/usr/bin/env python3
"""Fit each drone's hover throttle (and its battery slope) from the flight logs, and write it into the configs.

    ./fit_throttle.sh                 # show the fit per drone + the changes it would make (nothing written)
    ./fit_throttle.sh --write         # write them (backups *.bak_fit_<time>)
    ./fit_throttle.sh --marker 1      # one drone only
    ./fit_throttle.sh --last 6        # use the 6 newest flights per drone (default 10)
    ./fit_throttle.sh --skip live_..  # leave a flight out (hand-push tests etc.; see SKIP_LOGS)

How (the same method used by hand on 2026-11-29):
  * Drones are identified by their ARUCO MARKER id (logs record it; IPs and D-numbers change between configs).
  * In every steady airborne second (SETTLE / HOVER / WAVE ..., z > 0.4 m, tilt < 6 deg, not at a throttle limit) the
    throttle that would have held height = throttle sent - measured vertical acceleration x 75 counts per m/s^2
    (the controller's thrust gain).
  * Fit  need = hover_throttle + counts_per_volt x (4.13 - V)  over those seconds (robust: 3-sigma outliers dropped).
    If the flights cover less than 0.15 V the slope is kept from the config and only hover_throttle is fitted.
  * Written only to drone entries with that marker and an ip in hardware.yaml.
Safety: refuses (unless --force) with fewer than 2 flights / 20 seconds of data, or a change of more than 40 counts.
"""
import argparse
import datetime
import glob
import json
import os
import re
import shutil
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CFG_DIR = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config')
LOG_DIR = os.path.expanduser('~/swarm_hw_logs')
REF_V = 4.13
COUNTS_PER_MPS2 = 75.0        # controller thrust gain (hardware.yaml rc.throttle: 75 counts per m/s^2)
STEADY_PHASES = {'SETTLE', 'PLAN', 'HOVER', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION'}
# marker -> (physical drone, first log in which this marker was on it). Older logs with that marker are ignored.
MARKERS = {
    2: ('MAC ..f7:50 (D1)', 'live_20261129_020134'),
    1: ('MAC ..af:29 (D2)', 'live_20261129_031348'),
    0: ('MAC ..a9:69 (marker-0 drone)', 'live_20261129_000000'),
    3: ('MAC ..af:b7 (new drone)', 'live_20261129_190000'),
}


# Logs NOT used for the fit (hand pushes / tests that are not free hover). Add with --skip too.
SKIP_LOGS = {
    'live_20261129_185926', 'live_20261129_185959',   # marker-0 drone pushed by hand on purpose
}


def flight_windows(path, detail=False):
    """{marker: [(volts, hover_need), ...]} from one log (1 s windows).

    detail=True (dashboard, 2026-12-05 tag dashboard5): the same windows as dicts with the run id, window start, sent
    throttle, vertical accel, the bridge's own hover line (telemetry hover_throttle_eff, None in older logs), smoothed
    voltage and low-pack counts. The selection is identical; only more is returned."""
    t0 = None
    phase = None
    marker_of = {}
    est, tel = {}, {}
    try:
        f = open(os.path.join(path, 'record.jsonl'))
    except OSError:
        return {}
    with f:
        for line in f:
            try:
                x = json.loads(line)
            except ValueError:
                continue
            tp, d = x.get('topic', ''), x.get('data') or {}
            if tp == '/swarm/mission_status':
                phase = d.get('phase')
                t0 = t0 or d.get('mission_t0')
            elif tp == '/swarm/perception/detections':
                for q in d.get('detections') or []:
                    if q.get('marker_id') is not None:
                        marker_of[q['drone_id']] = int(q['marker_id'])
            if t0 is None or phase not in STEADY_PHASES:
                continue
            m = re.match(r'/swarm/(D\d+)/(estimated_state|telemetry)$', tp)
            if not m:
                continue
            dr, kind = m.groups()
            if kind == 'estimated_state':
                est.setdefault(dr, []).append((x['t'], d['p'][2], d['v'][2]))
            elif d.get('state') == 'FLYING' and d.get('rc_sent') and d.get('battery_v_per_cell'):
                tilt = max(abs(d.get('roll') or 0.0), abs(d.get('pitch') or 0.0))
                eff, vs, lp = d.get('hover_throttle_eff'), d.get('battery_v_per_cell_smoothed'), d.get('low_pack_counts')
                tel.setdefault(dr, []).append((x['t'], d['rc_sent'][2], d['battery_v_per_cell'], tilt,
                                               np.nan if eff is None else eff, np.nan if vs is None else vs,
                                               np.nan if lp is None else lp))
    out = {}
    for dr, e in est.items():
        if dr not in tel or dr not in marker_of:
            continue
        e, t = np.array(e), np.array(tel[dr])
        rows = []
        for s in np.arange(e[0, 0], e[-1, 0] - 1.0, 1.0):
            ee = e[(e[:, 0] >= s) & (e[:, 0] < s + 1)]
            tt = t[(t[:, 0] >= s) & (t[:, 0] < s + 1)]
            if len(ee) < 3 or len(tt) < 2 or ee[:, 1].min() < 0.4:
                continue
            if np.degrees(tt[:, 3].max()) > 6.0 or tt[:, 1].max() >= 1875 or tt[:, 1].min() <= 1100:
                continue
            accel = np.polyfit(ee[:, 0] - s, ee[:, 2], 1)[0]
            if abs(accel) > 0.8:
                continue
            if not detail:
                rows.append((float(tt[:, 2].mean()), float(tt[:, 1].mean() - accel * COUNTS_PER_MPS2)))
                continue
            nm = lambda col: None if np.isnan(tt[:, col]).all() else float(np.nanmean(tt[:, col]))
            rows.append({'runId': dr, 't': float(s), 'v': float(tt[:, 2].mean()),
                         'need': float(tt[:, 1].mean() - accel * COUNTS_PER_MPS2), 'sent': float(tt[:, 1].mean()),
                         'accel': float(accel), 'eff': nm(4), 'vSmoothed': nm(5), 'lowPack': nm(6)})
        if rows:
            out.setdefault(marker_of[dr], []).extend(rows)
    return out


def select_flights(marker, last=10, skip=(), log_dir=None, windows=None):
    """The flights main() uses for one marker: newest first, at most `last`, not in SKIP_LOGS / skip, not older than the
    marker's first log in MARKERS, with >= 3 usable seconds. Returns [(log name, rows)], newest first.
    `windows(path)` defaults to flight_windows (the dashboard passes a cached detail=True reader)."""
    skip = SKIP_LOGS | {os.path.basename(x.rstrip('/')) for x in skip}
    windows = windows or flight_windows
    out = []
    logs = sorted(p for p in glob.glob(os.path.join(log_dir or LOG_DIR, 'live_*')) if os.path.isdir(p))
    for p in reversed(logs):                # newest first
        name = os.path.basename(p)
        if name in skip or len(out) >= last or name < MARKERS.get(marker, ('', ''))[1]:
            continue
        rows = windows(p).get(marker) or []
        if len(rows) >= 3:
            out.append((name, rows))
    return out


def fit_marker(v, need, cur_k=None):
    """main()'s fit: slope kept from the config if the flights span < 0.15 V, slope clipped to 50..400.
    Returns b, k (rounded counts, at REF_V), sd, keep mask, slope_fixed, warnings."""
    warnings = []
    span = float(v.max() - v.min())
    slope_fixed = span < 0.15
    b, k, sd, keep = robust_fit(v, need, slope=float(cur_k) if (slope_fixed and cur_k) else None)
    if slope_fixed and cur_k:
        warnings.append(f'slope kept from the config: voltage range {span:.2f} V < 0.15 V')
    elif slope_fixed:
        warnings.append(f'voltage range {span:.2f} V < 0.15 V and no config slope: slope fitted on weak coverage')
    if not slope_fixed and not (50 <= k <= 400):
        warnings.append(f'fitted slope {k:.0f} outside 50..400 counts/V: clipped to {float(np.clip(k, 50, 400)):.0f}')
        b, k, sd, keep = robust_fit(v, need, slope=float(np.clip(k, 50, 400)))
        slope_fixed = True
    return int(round(b)), int(round(k)), sd, keep, slope_fixed, warnings


def robust_fit(v, need, slope=None):
    """need = b + k (REF_V - v). Returns b, k, residual sd, kept mask."""
    keep = np.ones(len(v), bool)
    for _ in range(3):
        x = REF_V - v[keep]
        if slope is None:
            A = np.c_[np.ones(keep.sum()), x]
            b, k = np.linalg.lstsq(A, need[keep], rcond=None)[0]
        else:
            k = slope
            b = float(np.median(need[keep] - k * x))
        res = need - (b + k * (REF_V - v))
        sd = res[keep].std() if keep.sum() > 2 else 0.0
        new = np.abs(res) <= max(3 * sd, 8.0)
        if (new == keep).all():
            break
        keep = new
    return float(b), float(k), float(sd), keep


def config_entries(marker):
    """[(file, drone key, entry dict)] for drones with this marker and an ip."""
    out = []
    for path in [os.path.join(CFG_DIR, 'hardware.yaml')]:
        try:
            drones = (yaml.safe_load(open(path)) or {}).get('drones') or {}
        except yaml.YAMLError:
            continue
        for key, d in drones.items():
            if d and d.get('ip') and d.get('marker_id') == marker:
                out.append((path, key, d))
    return out


def patch_entry_text(s, key, b, k, note):
    """hardware.yaml text with drones.<key> hover_throttle / hover_counts_per_volt set and a note line: (new, None) or
    (None, error). Pure: reads and writes nothing (the dashboard uses it to show a diff for manual review)."""
    m = re.search(rf'^  {key}:.*?(?=^  D\d+:|\n\n)', s, re.S | re.M)
    if not m:
        return None, 'entry not found'
    blk = m.group(0)
    nb, n1 = re.subn(r'hover_throttle: \d+', f'hover_throttle: {b}', blk, count=1)
    nb, n2 = re.subn(r'hover_counts_per_volt: \d+', f'hover_counts_per_volt: {k}', nb, count=1)
    if n1 != 1 or n2 != 1:
        return None, 'hover_throttle / hover_counts_per_volt not found in the entry'
    first, rest = nb.split('\n', 1) if '\n' in nb else (nb, '')
    indent = '       ' if '{' in first else '    '
    nb = first + f'\n{indent}# {note}\n' + rest
    new = s[:m.start()] + nb + s[m.end():]
    d = (yaml.safe_load(new).get('drones') or {}).get(key) or {}
    if d.get('hover_throttle') != b or d.get('hover_counts_per_volt') != k:
        return None, 'verification failed (nothing written)'
    return new, None


def write_entry(path, key, b, k, note):
    new, err = patch_entry_text(open(path).read(), key, b, k, note)
    if err:
        return err
    shutil.copy(path, path + '.bak_fit_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    open(path, 'w').write(new)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--write', action='store_true', help='write the fitted values into the configs')
    ap.add_argument('--marker', type=int, action='append', help='only this marker (repeatable)')
    ap.add_argument('--last', type=int, default=10, help='newest flights per drone to use (default 10)')
    ap.add_argument('--force', action='store_true', help='write even with little data or a change > 40 counts')
    ap.add_argument('--skip', action='append', default=[], help='log folder name (live_...) to leave out (repeatable)')
    a = ap.parse_args()
    markers = a.marker or sorted(MARKERS)
    cache = {}
    windows = lambda p: cache[p] if p in cache else cache.setdefault(p, flight_windows(p))
    per = {m: select_flights(m, a.last, a.skip, windows=windows) for m in markers}   # marker -> [(log, rows)]
    stamp = datetime.date.today().isoformat()
    for m in markers:
        label = MARKERS.get(m, (f'marker {m}', ''))[0]
        flights = per[m]
        print(f'\n=== marker {m}: {label}')
        if not flights:
            print('    no usable flight data yet: fly it alone 2-3 times (15 s hover, full and half battery)')
            continue
        v = np.array([r[0] for _, rows in flights for r in rows])
        need = np.array([r[1] for _, rows in flights for r in rows])
        entries = config_entries(m)
        cur = entries[0][2] if entries else {}
        cur_b, cur_k = cur.get('hover_throttle'), cur.get('hover_counts_per_volt')
        b, k, sd, keep, slope_fixed, _w = fit_marker(v, need, cur_k)
        print(f'    {len(flights)} flights ({flights[-1][0][-6:]} .. {flights[0][0][-6:]}), {int(keep.sum())} of {len(v)} '
              f'seconds used, battery {v.min():.2f}-{v.max():.2f} V')
        print(f'    fit: hover = {b} + {k} x (4.13 - V)   residual sd {sd:.0f} counts'
              + ('   (slope kept: voltage range < 0.15 V)' if slope_fixed and cur_k and k == cur_k else ''))
        if cur_b is not None and cur_k is not None:
            err = need[keep] - (cur_b + cur_k * (REF_V - v[keep]))
            print(f'    current config {cur_b} + {cur_k} x (4.13 - V): its error on these flights mean {err.mean():+.0f}, '
                  f'range {err.min():+.0f}..{err.max():+.0f} counts')
            print('    at 4.20 / 4.00 / 3.80 V: current ' + ' / '.join(f'{cur_b + cur_k * (REF_V - x):.0f}' for x in (4.2, 4.0, 3.8))
                  + '   new ' + ' / '.join(f'{b + k * (REF_V - x):.0f}' for x in (4.2, 4.0, 3.8)))
        if not entries:
            print('    no config entry with this marker and an ip: nothing to write')
            continue
        problems = []
        if len(flights) < 2 or keep.sum() < 20:
            problems.append(f'only {len(flights)} flight(s) / {int(keep.sum())} s of data (need 2 / 20)')
        if cur_b is not None and abs(b - cur_b) > 40:
            problems.append(f'change of {b - cur_b:+d} counts is more than 40')
        for path, key, d in entries:
            tag = f'{os.path.basename(path)} {key}'
            if d.get('hover_throttle') == b and d.get('hover_counts_per_volt') == k:
                print(f'    {tag}: already {b} + {k}')
                continue
            change = f"{d.get('hover_throttle')} + {d.get('hover_counts_per_volt')} -> {b} + {k}"
            if not a.write:
                print(f'    {tag}: would change {change}')
                continue
            if problems and not a.force:
                print(f'    {tag}: NOT written ({"; ".join(problems)}); use --force to override')
                continue
            note = (f'hover fitted {stamp} by fit_hover_throttle.py: {b} + {k} x (4.13 - V), {len(flights)} flights, '
                    f'sd {sd:.0f} counts (was {d.get("hover_throttle")} + {d.get("hover_counts_per_volt")})')
            err = write_entry(path, key, b, k, note)
            print(f'    {tag}: ' + (f'written {change}' if err is None else f'NOT written: {err}'))
        if problems and not a.write:
            print('    note: ' + '; '.join(problems) + ' -> --write will skip it unless --force')
    if not a.write:
        print('\nNothing written. Run with --write to apply (backups *.bak_fit_<time>).')
    return 0


if __name__ == '__main__':
    sys.exit(main())
