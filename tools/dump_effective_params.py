#!/usr/bin/env python3
"""Print the effective parameters of a drone params YAML as sorted JSON (to compare before/after a cleanup).

  python3 tools/dump_effective_params.py [params.yaml] line|circle [--control-lead S] [--out FILE]

Output keys:
  planner     every PlannerConfig field, built like swarm_v4/nodes/v4_executive_node.py:
              PlannerConfig(**mission_planner_kwargs(params, control_lead_s=...)) followed by check_mission(), which
              validates the wave for the task and may lengthen wave_ramp_s (its notes go to stderr).
  controller  params.controller_overrides()
  supervisor  params.supervisor_overrides()
  mission_timing / controller_timing / preflight   params.mission_timing() / controller_timing() / preflight_values()

Not included: camera_wave_bounds_xy, which the node sets afterwards from the hardware/camera parameters.
No ROS needed; reads files only.
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'swarm_v4'))

from swarm_v4 import params as P  # noqa: E402
from swarm_v4.planner.models import PlannerConfig  # noqa: E402


def plain(v):
    """Numpy arrays/scalars and tuples -> lists and Python numbers, recursively."""
    if isinstance(v, np.ndarray):
        return plain(v.tolist())
    if isinstance(v, np.generic):
        return v.item()
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    return v


def effective(path, task, control_lead_s):
    p = P.load_params(path)
    pc = PlannerConfig(**P.mission_planner_kwargs(p, control_lead_s=control_lead_s))
    for note in P.check_mission(pc, [task], p):
        print(f'note: {note}', file=sys.stderr)
    return {'planner': plain({f.name: getattr(pc, f.name) for f in dataclasses.fields(pc)}),
            'controller': plain(P.controller_overrides(p)),
            'supervisor': plain(P.supervisor_overrides(p)),
            # 2026-12-04 (tag mvyaml): values moved from code into mission.yaml
            'mission_timing': plain(P.mission_timing(p)),
            'controller_timing': plain(P.controller_timing(p)),
            'preflight': plain(P.preflight_values(p))}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('params_file', nargs='?', default=str(P.config_file(P.FILE_NAME)), help='default: config/mission.yaml')
    ap.add_argument('task', choices=('line', 'circle'))
    ap.add_argument('--control-lead', type=float, default=0.06,
                    help="the executive node's command_delay_s (default 0.06)")
    ap.add_argument('--out', help='write to this file instead of stdout')
    a = ap.parse_args()
    text = json.dumps(effective(a.params_file, a.task, a.control_lead), indent=2, sort_keys=True) + '\n'
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(text)
    else:
        sys.stdout.write(text)


if __name__ == '__main__':
    main()
