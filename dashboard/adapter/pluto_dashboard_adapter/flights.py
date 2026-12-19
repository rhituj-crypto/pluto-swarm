"""Previous Flights (Step 4): the run folders of hardware_mission.launch.py, READ-ONLY.

A run folder (default ~/swarm_hw_logs/<dry|live>_<YYYYmmdd_HHMMSS>) holds what the stack wrote:
  record.jsonl                 hw_recorder_node: {"t", "topic", "data"} per line. High-rate topics thinned to 5 Hz.
                               /swarm/desired_trajectory only since 2026-12-03 (tag wave20): older runs have no command.
  mission_v4_n<N>_report.json  v4_executive_node.write_report at the end (missing when the run was aborted)
  manifest.json                (since 2026-12-05, tag dashboard3_111346) code revision, effective settings, camera mode,
                               drone mapping, written by hw_recorder_node from the launch's values
Replay feeds record.jsonl through the same HwIngest as the live hardware view, so both are drawn by the same code.
Nothing here writes into the log folder. Commands are only ever taken from the recording, never rebuilt from YAML.

Drone identity: run ids (D1..) are the ids of THAT run. The marker behind each run id comes from manifest.json, else
from the recorded /swarm/perception/detections (drone_id, marker_id), else it is unknown. A physical name is only
"recorded" from a manifest; otherwise it can only be looked up in TODAY's hardware.yaml and is labelled uncertain.
"""
from __future__ import annotations

import glob
import json
import os
import re
import threading
import time

from . import repo  # noqa: F401
from .hw_fixture import feed
from .hw_ingest import HwIngest

DEFAULT_LOG_DIR = os.path.expanduser('~/swarm_hw_logs')
_NAME_RE = re.compile(r'^(?P<kind>[a-z]+)_(?P<date>\d{8})_(?P<time>\d{6})')
_SAFE_RE = re.compile(r'^[A-Za-z0-9_.\-]+$')
_cache: dict = {}
_cache_lock = threading.Lock()


class FlightError(ValueError):
    pass


def _read_json(path):
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            v = json.load(fh)
        return v if isinstance(v, dict) else None
    except (OSError, ValueError):
        return None


def _lines(path):
    """Decoded record lines; a damaged line (crash mid-write) is skipped and counted."""
    bad = 0
    out = []
    try:
        with open(path, 'r', encoding='utf-8', errors='replace') as fh:
            for line in fh:
                line = line.strip()
                if not line:
                    continue
                try:
                    x = json.loads(line)
                except ValueError:
                    bad += 1
                    continue
                if isinstance(x, dict) and 'topic' in x:
                    out.append(x)
    except OSError:
        return [], 0
    return out, bad


def run_dirs(log_dir):
    if not os.path.isdir(log_dir):
        return []
    out = []
    for p in glob.glob(os.path.join(log_dir, '*')):
        if os.path.isdir(p) and (os.path.exists(os.path.join(p, 'record.jsonl'))
                                 or glob.glob(os.path.join(p, 'mission_v4_n*_report.json'))):
            out.append(p)
    return sorted(out, key=os.path.basename, reverse=True)


def _report(path):
    reps = sorted(glob.glob(os.path.join(path, 'mission_v4_n*_report.json')))
    return (_read_json(reps[0]), os.path.basename(reps[0])) if reps else (None, None)


def _recorder_config(start_line):
    if not start_line:
        return {}
    raw = (start_line.get('data') or {}).get('config')
    if isinstance(raw, dict):
        return raw
    try:
        v = json.loads(raw) if raw else {}
        return v if isinstance(v, dict) else {}
    except (TypeError, ValueError):
        return {}


def _scan(path):
    """One pass over record.jsonl for the list: times, topics present, markers, last mission status."""
    rec = os.path.join(path, 'record.jsonl')
    info = {'hasRecord': os.path.exists(rec), 'lines': 0, 'badLines': 0, 'tFirst': None, 'tLast': None,
            'topics': {}, 'markers': {}, 'start': None, 'stopped': False, 'lastMission': None, 'runIds': set()}
    if not info['hasRecord']:
        return info
    lines, bad = _lines(rec)
    info['lines'], info['badLines'] = len(lines), bad
    for x in lines:
        tp, d, t = x.get('topic'), x.get('data') or {}, x.get('t')
        if isinstance(t, (int, float)):
            info['tFirst'] = t if info['tFirst'] is None else min(info['tFirst'], t)
            info['tLast'] = t if info['tLast'] is None else max(info['tLast'], t)
        key = re.sub(r'/swarm/D\d+/', '/swarm/<D>/', tp)
        info['topics'][key] = info['topics'].get(key, 0) + 1
        m = re.match(r'/swarm/(D\d+)/', tp)
        if m:
            info['runIds'].add(m.group(1))
        if tp == '/recorder/start':
            info['start'] = x
        elif tp == '/recorder/stop':
            info['stopped'] = True
        elif tp == '/swarm/mission_status' and isinstance(d, dict):
            info['lastMission'] = d
        elif tp == '/swarm/perception/detections' and isinstance(d, dict):
            for q in d.get('detections') or []:
                if q.get('drone_id') and q.get('marker_id') is not None:
                    info['markers'][q['drone_id']] = int(q['marker_id'])
    return info


def _today_physical():
    """marker -> physical name in TODAY's hardware.yaml (only a hint for old runs; labelled uncertain)."""
    try:
        from .hw_setup import _load_hw
        cfg = _load_hw('', '', False)
        return {int(e['marker_id']): name for name, e in cfg['drones'].items()}
    except Exception:  # noqa: BLE001
        return {}


def mapping(run_ids, manifest, markers):
    """Per run id: marker, physical, and where each came from."""
    today = None
    out = []
    man = {m.get('runId'): m for m in (manifest or {}).get('drones') or [] if isinstance(m, dict)}
    for d in sorted(run_ids, key=lambda s: (len(s), s)):
        if d in man:
            e = man[d]
            out.append({'runId': d, 'markerId': e.get('markerId'), 'physical': e.get('physical'),
                        'markerSource': 'manifest', 'physicalSource': 'manifest', 'certain': True})
            continue
        mk = markers.get(d)
        if today is None:
            today = _today_physical()
        phys = today.get(mk) if mk is not None else None
        out.append({'runId': d, 'markerId': mk, 'physical': phys,
                    'markerSource': 'detections' if mk is not None else None,
                    'physicalSource': "today's hardware.yaml (uncertain)" if phys else None,
                    'certain': False})
    return out


def summarize(path):
    """List entry of one run folder (cached on the files' size and mtime)."""
    files = [os.path.join(path, n) for n in ('record.jsonl', 'manifest.json')] + \
        glob.glob(os.path.join(path, 'mission_v4_n*_report.json'))
    sig = tuple((f, os.path.getsize(f), os.path.getmtime(f)) for f in files if os.path.exists(f))
    with _cache_lock:
        hit = _cache.get(path)
        if hit and hit[0] == sig:
            return hit[1]
    name = os.path.basename(path)
    rep, rep_name = _report(path)
    manifest = _read_json(os.path.join(path, 'manifest.json'))
    sc = _scan(path)
    cfg = _recorder_config(sc['start'])
    if manifest is None and isinstance(cfg.get('manifest'), dict):
        manifest = cfg['manifest']
    m = _NAME_RE.match(name)
    date = None
    if m:
        d, t = m.group('date'), m.group('time')
        date = f'{d[:4]}-{d[4:6]}-{d[6:]} {t[:2]}:{t[2:4]}:{t[4:]}'
    elif sc['start']:
        date = (sc['start'].get('data') or {}).get('wall_time')
    kind = m.group('kind') if m else None
    dry = cfg.get('dry_run') if isinstance(cfg.get('dry_run'), bool) else ((manifest or {}).get('effective') or {}).get('dryRun')
    if dry is None and kind in ('dry', 'live'):
        dry = kind == 'dry'
    tasks = ((rep or {}).get('config') or {}).get('tasks') or cfg.get('tasks') or \
        ([((manifest or {}).get('effective') or {}).get('task')] if manifest else None) or \
        ([sc['lastMission'].get('task')] if sc['lastMission'] and sc['lastMission'].get('task') else None)
    run_ids = set(sc['runIds']) | set(((sc['start'] or {}).get('data') or {}).get('drones') or [])
    if not run_ids and rep:
        run_ids = {f'D{i + 1}' for i in range(int((rep.get('config') or {}).get('n') or 0))}
    duration = None
    if rep and rep.get('mission_seconds') is not None:
        duration, dsrc = float(rep['mission_seconds']), 'report (mission time)'
    elif sc['tFirst'] is not None:
        duration, dsrc = float(sc['tLast'] - sc['tFirst']), 'record (first to last line)'
    else:
        dsrc = None
    if rep:
        outcome, osrc = rep.get('outcome'), 'report'
    elif sc['lastMission'] and sc['lastMission'].get('outcome'):
        outcome, osrc = sc['lastMission']['outcome'], 'last mission status (no report)'
    else:
        outcome, osrc = None, None
    complete = bool(rep) and (sc['stopped'] or not sc['hasRecord'])
    entry = {
        'id': name, 'date': date, 'kind': kind, 'dryRun': dry,
        'mission': ','.join(t for t in (tasks or []) if t) or None,
        'waveSeconds': ((rep or {}).get('config') or {}).get('wave_s'),
        'droneCount': len(run_ids) or None, 'runIds': sorted(run_ids, key=lambda s: (len(s), s)),
        'durationS': None if duration is None else round(duration, 1), 'durationSource': dsrc,
        'outcome': outcome, 'outcomeSource': osrc, 'stopReason': (rep or {}).get('stop_reason'),
        'complete': complete,
        'incomplete': [why for ok, why in ((rep is not None, 'no mission report (aborted, or stopped before the end)'),
                                           (sc['hasRecord'], 'no record.jsonl'),
                                           (sc['stopped'] or not sc['hasRecord'], 'record not closed (crash or kill)'),
                                           (not sc['badLines'], f'{sc["badLines"]} damaged line(s) skipped'))
                       if not ok],
        'files': {'record': sc['hasRecord'], 'report': rep_name, 'manifest': manifest is not None},
        'has': {'estimate': sc['topics'].get('/swarm/<D>/estimated_state', 0) > 0,
                'command': sc['topics'].get('/swarm/desired_trajectory', 0) > 0,
                'telemetry': sc['topics'].get('/swarm/<D>/telemetry', 0) > 0,
                'health': sc['topics'].get('/swarm/<D>/estimator_health', 0) > 0,
                'detections': sc['topics'].get('/swarm/perception/detections', 0) > 0,
                'video': False},
        'mappingRecorded': bool(manifest and manifest.get('drones')) or bool(sc['markers']),
        'lines': sc['lines'],
    }
    with _cache_lock:
        _cache[path] = (sig, (entry, {'manifest': manifest, 'report': rep, 'recorderConfig': cfg,
                                      'markers': sc['markers'], 'runIds': entry['runIds']}))
    return _cache[path][1]


def list_flights(log_dir):
    out, errors = [], []
    for p in run_dirs(log_dir):
        try:
            out.append(summarize(p)[0])
        except Exception as exc:  # noqa: BLE001  one bad folder must not hide the others
            errors.append(f'{os.path.basename(p)}: {exc}')
    return {'logDir': log_dir, 'exists': os.path.isdir(log_dir), 'flights': out, 'errors': errors}


def resolve(log_dir, run_id):
    if not run_id or not _SAFE_RE.match(run_id) or run_id in ('.', '..'):
        raise FlightError('invalid run id')
    path = os.path.join(log_dir, run_id)
    if os.path.dirname(os.path.abspath(path)) != os.path.abspath(log_dir) or not os.path.isdir(path):
        raise FlightError(f'no run folder {run_id!r} in {log_dir}')
    return path


def load_flight(log_dir, run_id):
    """Everything to replay one run: samples (HwIngest batch), events, status timeline, settings and mapping."""
    path = resolve(log_dir, run_id)
    entry, extra = summarize(path)
    rec = os.path.join(path, 'record.jsonl')
    clock = {'t': None}
    ing = HwIngest(source='replay', wall=lambda: clock['t'] if clock['t'] is not None else 0.0)
    status_timeline = []          # (t, key, value) for the replayed status panels
    lines, _bad = _lines(rec) if os.path.exists(rec) else ([], 0)
    lines.sort(key=lambda x: x.get('t') or 0)
    last_status = None
    for x in lines:
        tp, data, t = x.get('topic', ''), x.get('data'), x.get('t')
        if not isinstance(data, dict) or not isinstance(t, (int, float)):
            continue
        clock['t'] = float(t)
        kind = 'odom' if tp.endswith('/estimated_state') else 'traj' if tp == '/swarm/desired_trajectory' else 'json'
        try:
            feed(ing, tp, kind, data)
        except (KeyError, TypeError, ValueError, IndexError):
            continue
        if tp in ('/swarm/plant_status', '/swarm/mission_status', '/swarm/perception/status',
                  '/swarm/time_sync/status', '/camera/rgbd/status'):
            if last_status is None or t - last_status >= 0.5:
                snap = ing.snapshot()
                status_timeline.append([round(float(t), 3), {k: snap['status'].get(k) for k in snap['status']}])
                last_status = t
    # the report holds every executive event (mission_status only carries the last 12)
    rep = extra['report']
    if rep and rep.get('events') and ing._mission_t0 is not None:
        ing.on_mission_status(json.dumps({'stamp': clock['t'], 'events': rep['events'],
                                          'phase': (ing.status.get('mission') or {}).get('phase'),
                                          'outcome': rep.get('outcome'), 'stop_reason': rep.get('stop_reason')}))
    batch = ing.full_batch()
    snap = ing.snapshot()
    markers = dict(extra['markers'])
    markers.update(snap['markers'])
    run_ids = sorted(set(entry['runIds']) | {d for s in ('est', 'cmd', 'tel', 'health') for d, v in batch[s].items() if v},
                     key=lambda s: (len(s), s))
    summary = None
    try:                                            # the repo's own per-flight summary (tools/flight_log_index.py)
        import flight_log_index as fli
        s = fli.summarize(path)
        summary = {'battery': {d: [round(v[0], 2), round(min(v), 2)] for d, v in s['batt'].items() if v and d},
                   'zMax': {d: round(v, 2) for d, v in s['zmax'].items() if d},
                   'tiltMaxDeg': {d: round(float(v), 1) for d, v in s['tilt'].items() if d}}
    except Exception:  # noqa: BLE001
        summary = None
    man = extra['manifest']
    return {
        'type': 'flight', 'entry': entry, 'batch': batch, 'statusTimeline': status_timeline,
        'liftoff': snap['liftoff'], 'atAltitude': snap['atAltitude'], 'runIds': run_ids,
        'mapping': mapping(run_ids, man, markers),
        'settings': {'manifest': man, 'recorderConfig': extra['recorderConfig'],
                     'report': None if not rep else {k: rep.get(k) for k in ('config', 'outcome', 'stop_reason',
                                                                             'mission_seconds', 'phase_seconds')}},
        'summary': summary, 'loadedAt': time.time(),
    }
