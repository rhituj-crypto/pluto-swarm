"""ROS 2 launch description for the swarm controller node on its own (bench / debugging).

WHAT THIS FILE DOES:
  Starts `controller_node` from the `swarm_v4` package with config/controller.yaml (loop rates, input-age limits) and
  the mission parameters (PID gains, speed / accel / tilt limits) from config/mission.yaml.

    ros2 launch swarm_v4 controller.launch.py                    # D1..D4, config/mission.yaml
    ros2 launch swarm_v4 controller.launch.py drones:=2 params_file:=/path/x.yaml

  The full missions start the controller themselves: hardware_mission.launch.py (real drones) and
  v4_mission.launch.py (simulation). 2026-12-04 (tag cleanup34): drones / params_file arguments added; before, the
  drone list came from controller.yaml only and the params file from the default lookup.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _start(context):
    from swarm_v4.swarm_size import check_drone_count
    n = check_drone_count(int(LaunchConfiguration('drones').perform(context)), 'controller.launch.py drones')
    params_file = LaunchConfiguration('params_file').perform(context).strip()
    return [Node(
        package='swarm_v4', executable='controller_node', name='swarm_cascaded_controller', output='screen',
        parameters=[os.path.join(get_package_share_directory('swarm_v4'), 'config', 'controller.yaml'),
                    {'drone_ids': [f'D{k}' for k in range(1, n + 1)], 'params_file': params_file}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='4', description='number of drones D1..Dn (1..10)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description="mission parameters; '' = config/mission.yaml (default lookup)"),
        OpaqueFunction(function=_start)])
