"""Calibration preview (Mission Setup) and Fleet Health (Previous Flights), Step 5. OFFLINE and READ-ONLY.

Both read the saved flight logs only. Nothing here writes a file, sets a parameter or talks to a drone: a candidate
fit is returned as data plus a unified diff of hardware.yaml for MANUAL review (the browser downloads it). Applying
it stays manual (edit hardware.yaml, or tools/fit_hover_throttle.py --write after review).

Calibration reuses tools/fit_hover_throttle.py: its 1 s steady-hover windows (flight_windows), its flight selection
(select_flights: newest --last flights, SKIP_LOGS, the marker's first log in MARKERS, >= 3 usable seconds), its fit
(fit_marker: robust_fit + slope kept below 0.15 V + slope clipped to 50..400) and its YAML patcher (patch_entry_text).

Reference voltage: the fitter works at REF_V (4.13 V); the bridge applies
    hover = hover_throttle + hover_counts_per_volt x (hover_ref_v_per_cell - V), within +-hover_comp_max_counts
with the PROFILE's hover_ref_v_per_cell. The candidate is converted to the profile's reference before it is compared
or exported:  b_ref = b_4.13 + k x (4.13 - ref).  (Identical while every profile uses 4.13.)

Identity: a fit belongs to a PHYSICAL drone (hardware.yaml key) through its marker. Samples are taken by the marker
recorded for each run id in that flight (detections), never by run id, so take-off order cannot move samples between
profiles. A manifest that names another physical drone for that marker excludes the flight. Without a manifest the
physical drone is today's hardware.yaml owner of the marker: shown as a data limitation.
"""
from __future__ import annotations

import difflib
import json
import os
import re
import statistics
import threading

import numpy as np

from . import repo  # noqa: F401  (puts tools/ and src/swarm_v4 on sys.path)
import fit_hover_throttle as FHT
from . import flights
from .hw_setup import _load_hw

HARDWARE_YAML = os.path.join(FHT.CFG_DIR, 'hardware.yaml')
_cache: dict = {}
_lock = threading.Lock()

# Fleet Health thresholds: a flight is outside its drone's own history when |value - median| > max(3 x 1.4826 x MAD,
# floor). Floors stop a very steady history from flagging noise. direction: +1 = only higher is worse, 0 = both.
HEALTH_METRICS = {
    # aircraft health
    'hoverEffort': dict(group='aircraft', label='Hover effort vs calibration', unit='counts', floor=15.0, direction=0,
                        what='median of (hover need - calibrated hover line) over steady 1 s hover windows'),
    'batteryDrop': dict(group='aircraft', label='Battery voltage drop', unit='V/min', floor=0.015, direction=1,
                        what='per-cell voltage drop per minute airborne (first vs last 3 s of FLYING)'),
    'takeoffS': dict(group='aircraft', label='Take-off response', unit='s', floor=0.8, direction=1,
                     what='time from arming to 0.5 m estimated height'),
    # link and tracking (kept apart from aircraft health)
    'linkDropsPerMin': dict(group='link', label='Link drops', unit='/min', floor=0.5, direction=1,
                            what='link_ok true -> false changes per minute armed'),
    'rttP95Ms': dict(group='link', label='Link RTT p95', unit='ms', floor=20.0, direction=1,
                     what='95th percentile of link_rtt_s while armed'),
    'trackingLossPct': dict(group='tracking', label='Tracking not TRACKING', unit='%', floor=5.0, direction=1,
                            what='share of airborne estimator_health messages with status other than TRACKING'),
}
MIN_BASELINE = 3          # flights in the comparison baseline (the drone's other flights)
RECENT = 3                # a drone is Watch when one of its newest RECENT flights is outside the band
MIN_HOVER_WINDOWS = 5
MIN_AIRBORNE_S = 20.0


class FleetError(ValueError):
    pass


# ------------------------------------------------------------------------------------------------ shared readers
def _sig(path):
    rec = os.path.join(path, 'record.jsonl')
    return (os.path.getsize(rec), os.path.getmtime(rec)) if os.path.exists(rec) else None


def _cached(kind, path, fn):
    sig = _sig(path)
    key = (kind, path)
    with _lock:
        hit = _cache.get(key)
        if hit and hit[0] == sig:
            return hit[1]
    val = fn(path)
    with _lock:
        _cache[key] = (sig, val)
    return val


def windows_detail(path):
    """fit_hover_throttle.flight_windows(detail=True), cached: {marker: [window dicts]}."""
    return _cached('windows', path, lambda p: FHT.flight_windows(p, detail=True))


def profiles():
    """Today's hardware.yaml drones through the repo loader: {physical: entry}."""
    cfg = _load_hw('', '', False)
    return cfg['drones']


def _profile_view(name, e):
    return {'physical': name, 'markerId': e.get('marker_id'), 'hoverThrottle': e.get('hover_throttle'),
            'refV': e.get('hover_ref_v_per_cell'), 'countsPerVolt': e.get('hover_counts_per_volt'),
            'capCounts': e.get('hover_comp_max_counts'), 'lowPackBelowV': e.get('low_pack_below_v'),
            'lowPackCounts': e.get('low_pack_counts'), 'lowPackCountsPerVolt': e.get('low_pack_counts_per_volt')}


def curve(b, k, ref, cap, v):
    """Hover line of a profile at V (rc_map.hover_throttle without low-pack): flat when ref is None."""
    if b is None:
        return None
    if ref is None:
        return float(b)
    comp = float(k or 0.0) * (float(ref) - v)
    lim = float(cap if cap is not None else 150)
    return float(b) + max(-lim, min(lim, comp))


def _manifest_physical(path):
    """{marker: physical} recorded in the run's manifest (None when there is no manifest)."""
    try:
        _entry, extra = flights.summarize(path)
    except Exception:  # noqa: BLE001
        return None
    man = extra.get('manifest')
    if not man or not man.get('drones'):
        return None
    return {int(d['markerId']): d.get('physical') for d in man['drones'] if d.get('markerId') is not None}


def _live_dirs(log_dir):
    return sorted((p for p in flights.run_dirs(log_dir) if os.path.basename(p).startswith('live_')),
                  key=os.path.basename, reverse=True)


# ------------------------------------------------------------------------------------------------ calibration
def calibration(log_dir, physical, selected=None, last=10, skip=()):
    """Calibration preview of one PHYSICAL drone. selected=None: the fitter's own flight choice."""
    profs = profiles()
    if physical not in profs:
        raise FleetError(f'no drone {physical!r} in hardware.yaml (have {", ".join(sorted(profs))})')
    prof = profs[physical]
    marker = prof.get('marker_id')
    pv = _profile_view(physical, prof)
    ref = pv['refV']
    gate = FHT.MARKERS.get(marker, ('', ''))[1]
    skip_set = FHT.SKIP_LOGS | set(skip)

    # every run folder with usable windows for this marker, and why it is (not) usable
    candidates = []
    eligible = {}
    for p in flights.run_dirs(log_dir):
        name = os.path.basename(p)
        rows = windows_detail(p).get(marker) or [] if name.startswith('live_') else []
        man = _manifest_physical(p)
        why = None
        if not name.startswith('live_'):
            why = 'not a live_ run (dry run or other): the fitter reads live_ runs only'
        elif name in skip_set:
            why = 'in the fitter\'s skip list'
        elif name < gate:
            why = f'older than marker {marker}\'s first log on this drone ({gate}, fit_hover_throttle.MARKERS)'
        elif man is not None and marker in man and man[marker] != physical:
            why = f'manifest: marker {marker} was on {man[marker]}, not {physical}'
        elif len(rows) < 3:
            why = f'{len(rows)} usable hover second(s) (needs 3)'
        if not rows and why and not name.startswith('live_'):
            continue                                   # a dry run without this marker: not worth listing
        if not rows and why and 'usable' in why and not (man and marker in man):
            # only list flights in which this marker flew at all
            if not _flew(p, marker):
                continue
        identity = 'manifest' if (man is not None and man.get(marker) == physical) else 'marker (today\'s hardware.yaml)'
        vs = [r['v'] for r in rows]
        c = {'id': name, 'windows': len(rows), 'runIds': sorted({r['runId'] for r in rows}),
             'vMin': round(min(vs), 3) if vs else None, 'vMax': round(max(vs), 3) if vs else None,
             'effRecorded': any(r['eff'] is not None for r in rows), 'identity': identity,
             'identityCertain': identity == 'manifest', 'excluded': why}
        candidates.append(c)
        if why is None:
            eligible[name] = rows
    default = [n for n, _rows in FHT.select_flights(marker, last, list(skip), log_dir=log_dir,
                                                     windows=lambda p: _eligible_rows(p, eligible, marker))]
    for c in candidates:
        c['default'] = c['id'] in default
    use = default if selected is None else [n for n in selected if n in eligible]
    rejected = [] if selected is None else [n for n in selected if n not in eligible]

    out = {'type': 'calibration', 'physical': physical, 'markerId': marker, 'profile': pv,
           'refFitter': FHT.REF_V, 'countsPerMps2': FHT.COUNTS_PER_MPS2, 'logDir': log_dir,
           'candidates': candidates, 'defaultFlights': default, 'usedFlights': use, 'rejectedSelection': rejected,
           'selection': 'fitter default (newest %d usable flights)' % last if selected is None else 'manual',
           'limitations': [], 'warnings': [], 'samples': [], 'fit': None, 'status': 'insufficient', 'export': None}
    if ref is None:
        out['limitations'].append(f'{physical} has no hover_ref_v_per_cell: the bridge flies a flat hover_throttle '
                                  f'({pv["hoverThrottle"]}) without battery compensation')
    uncertain = [c['id'] for c in candidates if c['id'] in use and not c['identityCertain']]
    if uncertain:
        out['limitations'].append(f'{len(uncertain)} of {len(use)} flight(s) have no manifest: their samples belong to '
                                  f'{physical} only because marker {marker} is on {physical} in today\'s hardware.yaml')
    if not any(c['effRecorded'] for c in candidates if c['id'] in use):
        out['limitations'].append('no recorded hover_throttle_eff in these flights: the line the bridge actually '
                                  'applied is unknown, only today\'s profile can be drawn')
    if not use:
        out['warnings'].append('no usable flight for this drone' + (f' (marker {marker})' if marker is not None else ''))
        out['statusReason'] = 'Insufficient data: no usable steady-hover seconds'
        return out

    rows = [r | {'flight': n} for n in use for r in eligible[n]]
    v = np.array([r['v'] for r in rows])
    need = np.array([r['need'] for r in rows])
    cur_b, cur_k, cap = pv['hoverThrottle'], pv['countsPerVolt'], pv['capCounts']
    b413, k, sd, keep, slope_fixed, fit_warn = FHT.fit_marker(v, need, cur_k)
    out['warnings'] += fit_warn
    ref_used = FHT.REF_V if ref is None else float(ref)
    b_ref = int(round(b413 + k * (FHT.REF_V - ref_used)))
    if abs(ref_used - FHT.REF_V) > 1e-9:
        out['warnings'].append(f'fitter reference {FHT.REF_V} V converted to the profile reference {ref_used:g} V: '
                               f'{b413} at {FHT.REF_V} V = {b_ref} at {ref_used:g} V (same line)')
    span = float(v.max() - v.min())
    if span < 0.25:
        out['warnings'].append(f'weak voltage coverage: samples span {v.min():.2f}-{v.max():.2f} V ({span:.2f} V); '
                               'the candidate is extrapolated outside it')
    n_flights, n_used = len(use), int(keep.sum())
    problems = []
    if n_flights < 2 or n_used < 20:
        problems.append(f'only {n_flights} flight(s) / {n_used} s of data (the fitter needs 2 / 20)')
    if cur_b is not None and abs(b_ref - cur_b) > 40:
        problems.append(f'change of {b_ref - cur_b:+d} counts at the reference is more than 40 '
                        '(fit_hover_throttle.py --write refuses this without --force)')
    out['warnings'] += problems
    insufficient = n_flights < 2 or n_used < 20
    vgrid = [round(x, 2) for x in np.arange(3.40, 4.36, 0.02)]
    cand = lambda x: curve(b_ref, k, ref_used, cap, x)
    cur = lambda x: curve(cur_b, cur_k, ref, cap, x)
    res_cur = need[keep] - np.array([cur(x) for x in v[keep]]) if cur_b is not None else None
    res_new = need[keep] - np.array([cand(x) for x in v[keep]])
    clip_v = None
    if cap is not None and k:
        clip_v = round(ref_used - float(cap) / float(k), 3)          # below this V the compensation is at its cap
        if clip_v > 3.5:
            out['warnings'].append(f'candidate compensation reaches the cap ({cap} counts) below {clip_v:.2f} V '
                                   '(hover_comp_max_counts): flat below that')
    eff = [r for r in rows if r['eff'] is not None]
    out['fit'] = {
        'hoverAtRef': b_ref, 'countsPerVolt': k, 'refV': ref_used, 'capCounts': cap, 'hoverAt413': b413,
        'slopeFixed': slope_fixed, 'residualSd': round(sd, 1), 'samplesUsed': n_used, 'samplesTotal': int(len(v)),
        'flights': n_flights, 'vMin': round(float(v.min()), 3), 'vMax': round(float(v.max()), 3),
        'rmsCandidate': round(float(np.sqrt(np.mean(res_new ** 2))), 1),
        'rmsCurrent': None if res_cur is None else round(float(np.sqrt(np.mean(res_cur ** 2))), 1),
        'meanErrCurrent': None if res_cur is None else round(float(res_cur.mean()), 1),
        'capFromV': clip_v,
        'at': {str(x): {'current': None if cur(x) is None else round(cur(x)), 'candidate': round(cand(x))}
               for x in (4.20, 4.00, 3.80)},
        'curveCurrent': [[x, None if cur(x) is None else round(cur(x), 1)] for x in vgrid],
        'curveCandidate': [[x, round(cand(x), 1)] for x in vgrid],
        'effMinusProfile': None if not eff else round(float(np.mean([r['eff'] - cur(r['vSmoothed'] or r['v'])
                                                                       for r in eff])), 1) if cur_b is not None else None,
    }
    if out['fit']['effMinusProfile'] is not None and abs(out['fit']['effMinusProfile']) > 5:
        out['warnings'].append(f'the hover line recorded in flight differs from today\'s profile by '
                               f'{out["fit"]["effMinusProfile"]:+.0f} counts on average (profile changed since, or '
                               'low-pack / full-pack offsets were active)')
    out['samples'] = [{'flight': r['flight'], 'runId': r['runId'], 't': round(r['t'], 2), 'v': round(r['v'], 3),
                       'sent': round(r['sent'], 1), 'need': round(r['need'], 1),
                       'eff': None if r['eff'] is None else round(r['eff'], 1), 'kept': bool(kp)}
                      for r, kp in zip(rows, keep)]
    out['status'] = 'insufficient' if insufficient else 'candidate'
    out['statusReason'] = ('Insufficient data: ' + problems[0]) if insufficient else None
    out['export'] = _export(physical, pv, b_ref, k, ref_used, n_flights, sd, use, insufficient, ref)
    return out


def _flew(path, marker):
    try:
        _e, extra = flights.summarize(path)
    except Exception:  # noqa: BLE001
        return False
    return marker in set(extra.get('markers', {}).values())


def _eligible_rows(path, eligible, marker):
    rows = eligible.get(os.path.basename(path))
    return {marker: rows} if rows else {}


def _export(physical, pv, b, k, ref, n_flights, sd, used, insufficient, profile_ref):
    """Unified diff of hardware.yaml for MANUAL review. Never written by the dashboard."""
    if insufficient:
        return {'available': False, 'reason': 'Insufficient data: no export'}
    if profile_ref is None:
        return {'available': False, 'reason': f'{physical} has no hover_ref_v_per_cell; set the reference first'}
    if b == pv['hoverThrottle'] and k == pv['countsPerVolt']:
        return {'available': False, 'reason': f'the candidate equals the current profile ({b} + {k})'}
    try:
        with open(HARDWARE_YAML, 'r', encoding='utf-8') as fh:
            text = fh.read()
    except OSError as e:
        return {'available': False, 'reason': f'cannot read {HARDWARE_YAML}: {e}'}
    note = (f'PROPOSED (dashboard calibration preview, review before applying): {b} + {k} x ({ref:g} - V), '
            f'{n_flights} flights ({used[-1]} .. {used[0]}), sd {sd:.0f} counts '
            f'(was {pv["hoverThrottle"]} + {pv["countsPerVolt"]})')
    new, err = FHT.patch_entry_text(text, physical, b, k, note)
    if err:
        return {'available': False, 'reason': f'cannot build the change: {err}'}
    rel = 'src/swarm_v4/config/hardware.yaml'
    diff = ''.join(difflib.unified_diff(text.splitlines(True), new.splitlines(True), f'a/{rel}', f'b/{rel}', n=2))
    return {'available': True, 'file': rel, 'diff': diff, 'note': note,
            'filename': f'hardware_{physical}_hover_fit.patch',
            'apply': f'review, then: git apply --check hardware_{physical}_hover_fit.patch && git apply ... '
                     '(or edit hardware.yaml by hand); rebuild on PCs with a copied install/'}


# ------------------------------------------------------------------------------------------------ fleet health
def _metrics(path):
    """Per run id of one flight: health metrics + evidence times (cached)."""
    lines, _bad = flights._lines(os.path.join(path, 'record.jsonl'))
    lines.sort(key=lambda x: x.get('t') or 0)
    per = {}
    marker_of = {}

    def d_(dr):
        return per.setdefault(dr, {'arm': None, 'z05': None, 'fly': [], 'linkPrev': True, 'drops': [],
                                   'armedT': [], 'rtt': [], 'health': [0, 0], 'healthBadFirst': None})
    for x in lines:
        tp, d, t = x.get('topic', ''), x.get('data') or {}, x.get('t')
        if not isinstance(d, dict) or not isinstance(t, (int, float)):
            continue
        if tp == '/swarm/perception/detections':
            for q in d.get('detections') or []:
                if q.get('drone_id') and q.get('marker_id') is not None:
                    marker_of[q['drone_id']] = int(q['marker_id'])
            continue
        m = re.match(r'/swarm/(D\d+)/(telemetry|estimated_state|estimator_health)$', tp)
        if not m:
            continue
        dr, kind = m.groups()
        s = d_(dr)
        if kind == 'telemetry':
            if d.get('dry_run'):
                s['dry'] = True
            armed = bool(d.get('armed'))
            if armed and s['arm'] is None:
                s['arm'] = t
            if armed:
                s['armedT'].append(t)
                if d.get('link_rtt_s') is not None:
                    s['rtt'].append(float(d['link_rtt_s']) * 1000.0)
                ok = bool(d.get('link_ok', True))
                if s['linkPrev'] and not ok:
                    s['drops'].append(t)
                s['linkPrev'] = ok
            if d.get('state') == 'FLYING' and d.get('battery_v_per_cell'):
                s['fly'].append((t, float(d['battery_v_per_cell'])))
        elif kind == 'estimated_state':
            p = d.get('p') or []
            if s['arm'] is not None and s['z05'] is None and len(p) >= 3 and p[2] >= 0.5:
                s['z05'] = t
        else:
            if s['fly'] and (not s['fly'] or t <= s['fly'][-1][0] + 1.0):
                s['health'][0] += 1
                if d.get('status') != 'TRACKING':
                    s['health'][1] += 1
                    s['healthBadFirst'] = s['healthBadFirst'] or t
    out = {}
    for dr, s in per.items():
        r = {'marker': marker_of.get(dr), 'dry': s.get('dry', False), 'values': {}, 'at': {}}
        fly = s['fly']
        air = (fly[-1][0] - fly[0][0]) if len(fly) > 1 else 0.0
        if air >= MIN_AIRBORNE_S:
            v0 = statistics.median(v for t, v in fly if t <= fly[0][0] + 3.0)
            v1 = statistics.median(v for t, v in fly if t >= fly[-1][0] - 3.0)
            r['values']['batteryDrop'] = round((v0 - v1) / (air / 60.0), 4)
            r['at']['batteryDrop'] = fly[0][0]
            r['batteryStartV'] = round(v0, 3)
        if s['arm'] is not None and s['z05'] is not None:
            r['values']['takeoffS'] = round(s['z05'] - s['arm'], 2)
            r['at']['takeoffS'] = s['arm']
        armed_s = (s['armedT'][-1] - s['armedT'][0]) if len(s['armedT']) > 1 else 0.0
        if armed_s >= MIN_AIRBORNE_S:
            r['values']['linkDropsPerMin'] = round(len(s['drops']) / (armed_s / 60.0), 2)
            r['at']['linkDropsPerMin'] = s['drops'][0] if s['drops'] else s['armedT'][0]
            if s['rtt']:
                r['values']['rttP95Ms'] = round(float(np.percentile(s['rtt'], 95)), 1)
                r['at']['rttP95Ms'] = s['armedT'][0]
        if s['health'][0] >= 20:
            r['values']['trackingLossPct'] = round(100.0 * s['health'][1] / s['health'][0], 1)
            r['at']['trackingLossPct'] = s['healthBadFirst'] or (fly[0][0] if fly else None)
        out[dr] = r
    return out


def _flight_rows(path, profs, marker_to_phys):
    """Per physical drone of one flight: metric values with evidence, identity, calibration source."""
    name = os.path.basename(path)
    entry, extra = flights.summarize(path)
    man = _manifest_physical(path)
    mets = _cached('metrics', path, _metrics)
    wins = windows_detail(path)
    rows = []
    for dr, r in mets.items():
        mk = r['marker']
        if mk is None:
            continue
        if man is not None and mk in man:
            phys, certain = man[mk], True
        else:
            phys, certain = marker_to_phys.get(mk), False
        if phys is None:
            rows.append({'flight': name, 'runId': dr, 'marker': mk, 'physical': None, 'unmapped': True})
            continue
        gate = FHT.MARKERS.get(mk, ('', ''))[1]
        vals, at = dict(r['values']), dict(r['at'])
        calsrc = None
        w = [x for x in (wins.get(mk) or []) if x['runId'] == dr]
        if len(w) >= MIN_HOVER_WINDOWS:
            prof = profs.get(phys) or {}
            if all(x['eff'] is not None for x in w):
                eff = [x['need'] - x['eff'] for x in w]
                calsrc = 'recorded (bridge hover_throttle_eff in this flight)'
            else:
                pv = _profile_view(phys, prof)
                eff = [x['need'] - curve(pv['hoverThrottle'], pv['countsPerVolt'], pv['refV'], pv['capCounts'],
                                         x['vSmoothed'] or x['v']) for x in w if pv['hoverThrottle'] is not None]
                calsrc = "today's profile (calibration at flight time not recorded)"
            if eff:
                vals['hoverEffort'] = round(float(np.median(eff)), 1)
                at['hoverEffort'] = w[0]['t']
        rows.append({'flight': name, 'date': entry.get('date'), 'outcome': entry.get('outcome'), 'runId': dr,
                     'marker': mk, 'physical': phys, 'identityCertain': certain, 'dry': r['dry'] or bool(entry.get('dryRun')),
                     'beforeMarkerGate': bool(gate and name < gate), 'values': vals, 'at': at, 'calibrationSource': calsrc,
                     'batteryStartV': r.get('batteryStartV')})
    return rows


def _band(values, floor):
    med = statistics.median(values)
    mad = statistics.median(abs(x - med) for x in values)
    return med, max(3 * 1.4826 * mad, floor)


def fleet_health(log_dir):
    profs = profiles()
    marker_to_phys = {int(e['marker_id']): n for n, e in profs.items() if e.get('marker_id') is not None}
    all_rows, skipped = [], []
    for p in _live_dirs(log_dir):
        try:
            all_rows += _flight_rows(p, profs, marker_to_phys)
        except Exception as exc:  # noqa: BLE001  one damaged folder must not hide the others
            skipped.append(f'{os.path.basename(p)}: {exc}')
    drones = []
    for phys in sorted(profs):
        rows = [r for r in all_rows if r.get('physical') == phys and not r.get('dry') and not r.get('beforeMarkerGate')]
        rows.sort(key=lambda r: r['flight'])                          # oldest first
        limits = []
        unc = [r['flight'] for r in rows if not r['identityCertain']]
        if unc:
            limits.append({'kind': 'identity', 'text': f'{len(unc)} of {len(rows)} flight(s) have no manifest: '
                           f'attributed to {phys} by marker {profs[phys].get("marker_id")} in today\'s hardware.yaml',
                           'flights': unc})
        nocal = [r['flight'] for r in rows if r['calibrationSource'] and r['calibrationSource'].startswith('today')]
        if nocal:
            limits.append({'kind': 'calibration', 'text': f'{len(nocal)} flight(s) without a recorded hover line: hover '
                           "effort compared with today's profile", 'flights': nocal})
        gated = [r['flight'] for r in all_rows if r.get('physical') == phys and r.get('beforeMarkerGate')]
        if gated:
            limits.append({'kind': 'identity', 'text': f'{len(gated)} older flight(s) with this marker predate its first log on '
                           'this drone (fit_hover_throttle.MARKERS) and are left out', 'flights': gated})
        limits.append({'kind': 'records', 'text': 'battery pack IDs and maintenance notes are not recorded in these logs',
                       'flights': []})
        metrics = []
        for key, spec in HEALTH_METRICS.items():
            have = [r for r in rows if key in r['values']]
            m = {'key': key, **{k: spec[k] for k in ('group', 'label', 'unit', 'what')}, 'floor': spec['floor'],
                 'series': [{'flight': r['flight'], 'runId': r['runId'], 'value': r['values'][key], 'at': r['at'].get(key),
                             'identityCertain': r['identityCertain']} for r in have]}
            if len(have) < MIN_BASELINE + 1:
                m.update(status='insufficient', reason=f'{len(have)} flight(s) with this metric; needs '
                         f'{MIN_BASELINE + 1} ({MIN_BASELINE} for the baseline + 1)')
                metrics.append(m)
                continue
            triggers = []
            for r in have[-RECENT:]:
                base = [x for x in have if x is not r]
                med, band = _band([x['values'][key] for x in base], spec['floor'])
                dv = r['values'][key] - med
                out = dv > band if spec['direction'] > 0 else abs(dv) > band
                if out:
                    triggers.append({'flight': r['flight'], 'runId': r['runId'], 'value': r['values'][key],
                                     'deviation': round(dv, 3), 'at': r['at'].get(key),
                                     'baselineMedian': round(med, 3), 'band': round(band, 3),
                                     'baselineFlights': [x['flight'] for x in base]})
            med, band = _band([x['values'][key] for x in have], spec['floor'])
            m.update(status='watch' if triggers else 'typical', triggers=triggers,
                     baseline={'median': round(med, 3), 'band': round(band, 3), 'flights': [x['flight'] for x in have],
                               'rule': f'|value - median of the drone\'s other flights| > max(3 x MAD x 1.4826, '
                                       f'{spec["floor"]:g} {spec["unit"]})' + ('' if spec['direction'] == 0 else
                                                                               ', higher only')})
            metrics.append(m)
        groups = {}
        for g in ('aircraft', 'link', 'tracking'):
            st = [m['status'] for m in metrics if m['group'] == g]
            groups[g] = 'watch' if 'watch' in st else 'typical' if 'typical' in st else 'insufficient'
        drones.append({'physical': phys, 'markerId': profs[phys].get('marker_id'), 'flights': len(rows),
                       'flightIds': [r['flight'] for r in rows], 'metrics': metrics, 'groups': groups,
                       'limitations': limits})
    unmapped = sorted({(r['flight'], r['marker']) for r in all_rows if r.get('unmapped')})
    return {'type': 'fleetHealth', 'logDir': log_dir, 'drones': drones, 'skipped': skipped,
            'unmapped': [{'flight': f, 'marker': m, 'text': f'marker {m} is on no drone in today\'s hardware.yaml'}
                         for f, m in unmapped],
            'rules': {'baselineMin': MIN_BASELINE, 'recent': RECENT, 'metrics': HEALTH_METRICS},
            'excludedKinds': 'dry runs (never flew) and non-live_ folders are left out'}


def calibration_json(log_dir, physical, flights_csv=None, last=10):
    sel = None if flights_csv is None else [x for x in flights_csv.split(',') if x]
    return calibration(log_dir, physical, sel, last=last)


if __name__ == '__main__':          # quick look: python -m pluto_dashboard_adapter.fleet <log_dir> D3
    import sys
    r = calibration(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'D3')
    print(json.dumps({k: r[k] for k in ('physical', 'markerId', 'usedFlights', 'warnings', 'limitations', 'status')}, indent=1))
    print(json.dumps({k: v for k, v in (r['fit'] or {}).items() if not k.startswith('curve')}, indent=1))
