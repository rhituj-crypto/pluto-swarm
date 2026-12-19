"""rclpy side of the HARDWARE adapter (Step 3): SUBSCRIPTIONS ONLY, on the hardware stack's ROS domain.

Read-only by construction: this module creates no publisher, no service client, no action client and never sets or
reads node parameters (tests/dashboard/test_hw_readonly.py checks the source). It runs in its own process
(run_hw_adapter.py), separate from the Step 2 simulation adapter and its ROS domain. QoS is BEST_EFFORT: matches the
stack's reliable publishers without acknowledgements, so a slow dashboard can never hold a publisher back.
"""
from __future__ import annotations

import threading

from .hw_ingest import RUN_IDS

STRING_TOPICS = {
    '/swarm/plant_status': 'on_plant_status',
    '/swarm/mission_status': 'on_mission_status',
    '/swarm/supervisor_status': 'on_supervisor_status',
    '/swarm/perception/status': 'on_perception_status',
    '/swarm/perception/detections': 'on_detections',
    '/camera/rgbd/status': 'on_camera_status',
    '/swarm/time_sync/status': 'on_time_sync',
}


def ros_available() -> tuple[bool, str]:
    try:
        import rclpy  # noqa: F401
        from nav_msgs.msg import Odometry  # noqa: F401
        from trajectory_msgs.msg import MultiDOFJointTrajectory  # noqa: F401
        return True, ''
    except ImportError as e:
        return False, f'ROS 2 Python packages not importable ({e}). Run: source /opt/ros/jazzy/setup.bash'


class HwRosBridge:
    kind = 'ros'

    def __init__(self, domain_id: int, ingest):
        self.domain_id = domain_id
        self.ingest = ingest
        self.error = None
        self._stop = threading.Event()
        self.ready = threading.Event()
        self._thread = None

    def start(self):
        self._thread = threading.Thread(target=self._spin, name='hw-ros-bridge', daemon=True)
        self._thread.start()
        self.ready.wait(10.0)
        return self.error

    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and self.error is None

    def close(self):
        self._stop.set()

    def _spin(self):
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
            from nav_msgs.msg import Odometry
            from std_msgs.msg import String
            from trajectory_msgs.msg import MultiDOFJointTrajectory
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=self.domain_id)
            node = rclpy.create_node('pluto_dashboard_hw_viewer', context=ctx,
                                     start_parameter_services=False)
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
        except Exception as e:  # noqa: BLE001
            self.error = f'ROS bridge could not start: {e}'
            self.ready.set()
            return
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        ing = self.ingest
        subs = []
        sub = lambda typ, topic, cb: subs.append(node.create_subscription(typ, topic, cb, qos))
        for topic, method in STRING_TOPICS.items():
            fn = getattr(ing, method)
            sub(String, topic, lambda m, fn=fn: fn(m.data))
        sub(MultiDOFJointTrajectory, '/swarm/desired_trajectory', ing.on_reference)
        for d in RUN_IDS:
            sub(Odometry, f'/swarm/{d}/estimated_state', lambda m, d=d: ing.on_estimate(d, m))
            sub(String, f'/swarm/{d}/estimator_health', lambda m, d=d: ing.on_health(d, m.data))
            sub(String, f'/swarm/{d}/telemetry', lambda m, d=d: ing.on_telemetry(d, m.data))
        self.ready.set()
        try:
            while not self._stop.is_set() and rclpy.ok(context=ctx):
                ex.spin_once(timeout_sec=0.05)
        except Exception as e:  # noqa: BLE001
            self.error = f'ROS bridge stopped: {e}'
        finally:
            try:
                ex.shutdown()
                node.destroy_node()
                rclpy.shutdown(context=ctx)
            except Exception:  # noqa: BLE001
                pass
