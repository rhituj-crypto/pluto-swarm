"""Repository paths, and the import path for the repo's own pure-Python helpers (params, scenarios, ROS helpers)."""
from __future__ import annotations

import os
import sys

ADAPTER_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))      # dashboard/adapter
REPO_ROOT = os.path.dirname(os.path.dirname(ADAPTER_DIR))                       # repo root
PKG_SRC = os.path.join(REPO_ROOT, 'src', 'swarm_v4')                            # python package swarm_v4 lives here
TOOLS_DIR = os.path.join(REPO_ROOT, 'tools')
SCENARIO_DIR = os.path.join(REPO_ROOT, 'scenarios')
SIM_LOG_DIR = os.path.join(REPO_ROOT, 'sim_logs')

for _p in (PKG_SRC, TOOLS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)
