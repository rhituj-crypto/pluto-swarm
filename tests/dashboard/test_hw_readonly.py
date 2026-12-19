"""The hardware side is read-only by construction: static checks of the source plus the HTTP methods."""
import os
import re

import pytest

PKG = os.path.join(os.path.dirname(__file__), '..', '..', 'dashboard', 'adapter', 'pluto_dashboard_adapter')
HW_MODULES = ['hw_ros_bridge.py', 'hw_ingest.py', 'hw_server.py', 'hw_setup.py', 'flights.py', 'fleet.py']
FORBIDDEN = [r'create_publisher', r'create_client', r'ActionClient', r'set_parameters', r'SetParameters',
             r'subprocess', r'os\.remove', r'os\.unlink', r'shutil\.rmtree', r'Popen', r'/swarm/arm_cmd',
             r'/control', r'open\([^)]*[\'"][wax]\+?[\'"]', r'\.process import']


@pytest.mark.parametrize('name', HW_MODULES)
def test_no_publishers_parameters_processes_or_writes(name):
    src = open(os.path.join(PKG, name), encoding='utf-8').read()
    code = '\n'.join(ln for ln in src.splitlines() if not ln.lstrip().startswith('#'))
    code = re.sub(r'"""[\s\S]*?"""', '', code)                                  # docstrings may mention them
    hits = [p for p in FORBIDDEN if re.search(p, code)]
    assert not hits, f'{name}: {hits}'


def test_bridge_subscribes_with_best_effort_and_no_parameter_services():
    src = open(os.path.join(PKG, 'hw_ros_bridge.py'), encoding='utf-8').read()
    assert 'BEST_EFFORT' in src and 'start_parameter_services=False' in src
