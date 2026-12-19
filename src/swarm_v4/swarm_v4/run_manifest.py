"""Per-run manifest (2026-12-05, tag dashboard3_111346): what a hardware run was started with, so a log can be read
later without guessing from today's YAML.

hardware_mission.launch.py builds it from the values it has already loaded and validated (no extra loading, no new
decisions) and hands it to hw_recorder_node inside the existing `config_json` parameter; the recorder writes it as
<run_dir>/manifest.json next to record.jsonl. Pure Python; nothing here changes what the run does.

Drone identity is written three ways on purpose: runId (the D1.. of this run's topics), markerId (ArUco id) and
physical (the drone's key in the hardware.yaml file BEFORE drones:= renumbering).
"""
from __future__ import annotations

import os
import subprocess
import time

SCHEMA = 'pluto-run-manifest/1'


def code_revision(dirs) -> dict:
    """git revision of the first directory that is inside a git checkout, plus whether tracked files differ."""
    for d in dirs:
        if not d or not os.path.isdir(d):
            continue
        try:
            rev = subprocess.run(['git', '-C', d, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=2)
            if rev.returncode != 0:
                continue
            dirty = subprocess.run(['git', '-C', d, 'status', '--porcelain', '--untracked-files=no'],
                                   capture_output=True, text=True, timeout=2)
            return {'revision': rev.stdout.strip(), 'dirty': bool(dirty.stdout.strip()) if dirty.returncode == 0
                    else None, 'from': d}
        except (OSError, subprocess.SubprocessError):
            continue
    return {'revision': None, 'dirty': None, 'from': None, 'note': 'no git checkout found'}


def physical_names(config_path: str) -> dict:
    """marker id -> drone key in the hardware.yaml file itself (before any drones:= selection)."""
    try:
        import yaml
        with open(config_path, 'r', encoding='utf-8') as fh:
            data = yaml.safe_load(fh) or {}
    except (OSError, ValueError, ImportError):
        return {}
    out = {}
    for k, e in (data.get('drones') or {}).items():
        m = (e or {}).get('marker_id')
        if m is None and str(k)[:1] == 'D' and str(k)[1:].isdigit():
            m = int(str(k)[1:]) - 1                           # same default as hardware/config.build_config
        if m is not None:
            out[int(m)] = str(k)
    return out


def build(cfg: dict, params: dict, *, tasks, wave_s, max_s, camera, estimator, dry_run, selection, stagger_s,
          overrides: dict, launch_args: dict, repo_dirs=()) -> dict:
    """The manifest dict. `cfg` = the loaded hardware config (selection applied), `params` = the mission params."""
    phys = physical_names(cfg.get('_path', ''))
    fl, wave, ar = params.get('flight') or {}, params.get('wave') or {}, params.get('arena') or {}
    drones = []
    for run_id, e in cfg['drones'].items():
        mk = int(e['marker_id'])
        drones.append({'runId': run_id, 'markerId': mk, 'physical': phys.get(mk), 'ip': e.get('ip'),
                       'profile': {k: e.get(k) for k in ('marker_yaw_offset_deg', 'roll_trim', 'pitch_trim',
                                                         'hover_throttle', 'hover_ref_v_per_cell',
                                                         'hover_counts_per_volt', 'floor_assist_rc',
                                                         'floor_assist_until_m', 'low_pack_below_v', 'low_pack_counts')}})
    num = lambda v: None if v is None else float(v)
    return {
        'schema': SCHEMA,
        'created': time.time(),
        'createdLocal': time.strftime('%Y-%m-%d %H:%M:%S'),
        'code': code_revision(list(repo_dirs)),
        'files': {'hardware': cfg.get('_path'), 'mission': params.get('_path')},
        'launchArgs': launch_args,
        'overrides': overrides,
        'effective': {
            'task': ','.join(tasks), 'waveSeconds': num(wave_s), 'maxSeconds': num(max_s),
            'wavePeriodS': num(wave.get('period_s')), 'waveAmplitudeM': num(wave.get('amplitude_m')),
            'hoverHeightM': num(fl.get('hover_height_m')), 'staggerS': num(stagger_s), 'dryRun': bool(dry_run),
            'estimator': estimator,
            'arena': {'sizeX': num(ar.get('size_x_m')), 'sizeY': num(ar.get('size_y_m'))},
        },
        'camera': camera,
        'selection': selection or '',
        'drones': drones,
    }
