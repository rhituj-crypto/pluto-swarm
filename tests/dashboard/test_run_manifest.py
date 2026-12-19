"""Per-run manifest builder (Step 4) with the real config files; the launch hands it to the recorder."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'src', 'swarm_v4'))

from swarm_v4 import params as P  # noqa: E402
from swarm_v4 import run_manifest as RM  # noqa: E402
from pluto_dashboard_adapter.hw_setup import _load_hw  # noqa: E402


def test_manifest_keeps_run_id_marker_and_physical_apart():
    full = _load_hw('', '', False)
    last = list(full['drones'].items())[-1]
    cfg = _load_hw('', f"m{last[1]['marker_id']}", False)          # fly only the last drone, renumbered D1
    params = P.load_params(os.path.join(ROOT, 'src', 'swarm_v4', 'config', 'mission.yaml'))
    m = RM.build(cfg, params, tasks=['line'], wave_s=18.0, max_s=120.0, camera={'mode': 'd455_local', 'label': 'x'},
                 estimator='legacy', dry_run=True, selection=f"m{last[1]['marker_id']}", stagger_s=2.0,
                 overrides={}, launch_args={'drones': f"m{last[1]['marker_id']}"}, repo_dirs=[ROOT])
    assert m['schema'] == 'pluto-run-manifest/1'
    assert m['drones'][0]['runId'] == 'D1' and m['drones'][0]['markerId'] == last[1]['marker_id']
    assert m['drones'][0]['physical'] == last[0]
    assert m['effective']['dryRun'] is True and m['effective']['wavePeriodS'] > 0
    assert m['code']['revision'] is None or len(m['code']['revision']) == 40


def test_launch_passes_the_manifest_to_the_recorder():
    src = open(os.path.join(ROOT, 'src', 'swarm_v4', 'launch', 'hardware_mission.launch.py'), encoding='utf-8').read()
    assert "'manifest': manifest" in src and 'build_manifest(' in src
    rec = open(os.path.join(ROOT, 'src', 'swarm_v4', 'swarm_v4', 'nodes', 'hw_recorder_node.py'), encoding='utf-8').read()
    assert "manifest.json" in rec and "open(path, 'x'" in rec                 # never overwrites
