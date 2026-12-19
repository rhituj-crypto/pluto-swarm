#!/usr/bin/env python3
"""Start the READ-ONLY hardware viewer of the dashboard (Mission Setup, Live Demo hardware data, Previous Flights).
It only subscribes to the hardware stack's topics and reads files; it never launches, commands or writes anything.
From the repo root, in the same ROS 2 shell setup as the hardware run:

    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    export ROS_DOMAIN_ID=42
    python3 dashboard/adapter/run_hw_adapter.py --launch-args "dry_run:=true task:=line"     # http://127.0.0.1:8766

    python3 dashboard/adapter/run_hw_adapter.py --fixture     # no ROS: TEST DATA (labelled), for UI checks only
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pluto_dashboard_adapter.hw_server import main  # noqa: E402

if __name__ == '__main__':
    main()
