from setuptools import setup, find_packages
from glob import glob
import os
package_name = 'swarm_v4'
setup(
    name=package_name, version='4.0.0',
    packages=find_packages(exclude=['tests']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models'), glob('models/*.*')),
        (os.path.join('share', package_name, 'models', 'pluto_1_2'), glob('models/pluto_1_2/*.*')),
        (os.path.join('share', package_name, 'models', 'pluto_1_2', 'meshes'), glob('models/pluto_1_2/meshes/*')),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'pyyaml'], zip_safe=True,
    maintainer='Pluto Swarm Team', maintainer_email='swarm@example.invalid',
    description='Pluto swarm: v4 pipeline (RGB-D perception, GCS fusion, mission executive, supervisor, cascaded PID, 6-DoF plant). SIMULATION ONLY.',
    license='MIT',
    entry_points={'console_scripts': [
        'v4_plant_node = swarm_v4.nodes.v4_plant_node:main',
        'v4_rgbd_camera_node = swarm_v4.nodes.v4_rgbd_camera_node:main',
        'v4_perception_node = swarm_v4.nodes.v4_perception_node:main',
        'v4_executive_node = swarm_v4.nodes.v4_executive_node:main',
        'v4_supervisor_node = swarm_v4.nodes.v4_supervisor_node:main',
        'estimator_node = swarm_v4.nodes.estimator_node:main',
        'rgb_estimator_node = swarm_v4.nodes.rgb_estimator_node:main',
        'v4_rgb_perception_node = swarm_v4.nodes.v4_rgb_perception_node:main',
        'clock_sync_node = swarm_v4.nodes.clock_sync_node:main',
        'controller_node = swarm_v4.controller.ros_node:main',
        'metrics_node = swarm_v4.nodes.metrics_node:main',
        'logger_node = swarm_v4.nodes.logger_node:main',
        'v4_path_viz_node = swarm_v4.nodes.v4_path_viz_node:main',
        'v4_standalone = swarm_v4.nodes.v4_standalone:main',
        'pluto_bridge_node = swarm_v4.nodes.pluto_bridge_node:main',
        'hw_vision_node = swarm_v4.nodes.hw_vision_node:main',
        'd455_bridge_node = swarm_v4.nodes.d455_bridge_node:main',
        'mock_pluto = swarm_v4.hardware.mock_pluto:main',
        'hw_preflight = swarm_v4.hardware.preflight:main',
        'hw_recorder_node = swarm_v4.nodes.hw_recorder_node:main',
        'hw_bench = swarm_v4.hardware.bench:main',
    ]})
