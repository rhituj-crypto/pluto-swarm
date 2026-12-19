#!/usr/bin/env python3
"""Start the dashboard adapter. From the repo root, in a ROS 2 shell:

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 dashboard/adapter/run_adapter.py            # simulation on ROS_DOMAIN_ID 88, http://127.0.0.1:8765

    python3 dashboard/adapter/run_adapter.py --test-feed   # no ROS: synthetic feed for UI checks only
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_dashboard_adapter.server import main  # noqa: E402

if __name__ == '__main__':
    main()
