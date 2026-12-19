"""Pluto Swarm dashboard adapters.

Step 2: run_adapter.py starts the existing v4 simulator launch (launch/v4_mission.launch.py) in its own ROS domain and
process group, subscribes to the simulator topics and streams them to the browser over a WebSocket.
Steps 3-4: run_hw_adapter.py is a separate, READ-ONLY process: Mission Setup from the config files, the hardware
stack's topics (subscriptions only) and the recorded flight logs. It never launches, commands or writes anything.
Standard library only (plus the repo's own pure-Python loaders); rclpy is needed only for the live ROS bridges.
"""
__version__ = '0.4.0'
