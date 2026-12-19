"""rclpy side of the adapter: one node on the simulation's ROS domain that feeds a RunIngest.
The only module that imports ROS; everything it calls is in ingest.py (tested without ROS)."""
from __future__ import annotations

import os
import queue
import threading


def ros_available() -> tuple[bool, str]:
    try:
        import rclpy  # noqa: F401
        from nav_msgs.msg import Odometry  # noqa: F401
        from rosgraph_msgs.msg import Clock  # noqa: F401
        from trajectory_msgs.msg import MultiDOFJointTrajectory  # noqa: F401
        return True, ''
    except ImportError as e:
        return False, f'ROS 2 Python packages not importable ({e}). Run: source /opt/ros/jazzy/setup.bash'


class RosBridge:
    """Subscriptions are (re)created inside the spin thread, so there is no cross-thread node mutation."""

    kind = 'ros'

    def __init__(self, domain_id: int, localhost_only: bool = True):
        self.domain_id = domain_id
        self.localhost_only = localhost_only
        self.ingest = None
        self.error = None
        self._ops = queue.Queue()
        self._subs = []
        self._thread = None
        self._stop = threading.Event()
        self.ready = threading.Event()

    def start(self):
        self._thread = threading.Thread(target=self._spin, name='ros-bridge', daemon=True)
        self._thread.start()
        self.ready.wait(10.0)
        return self.error

    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and self.error is None

    def attach(self, ingest):
        self._ops.put(('attach', ingest))

    def detach(self):
        self._ops.put(('detach', None))

    def close(self):
        self._stop.set()

    # ------------------------------------------------------------------ spin thread
    def _spin(self):
        try:
            if self.localhost_only:
                os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'   # must match the launched simulation
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from nav_msgs.msg import Odometry
            from rosgraph_msgs.msg import Clock
            from std_msgs.msg import String
            from trajectory_msgs.msg import MultiDOFJointTrajectory
            ctx = rclpy.Context()
            rclpy.init(context=ctx, domain_id=self.domain_id)
            node = rclpy.create_node('pluto_dashboard_adapter', context=ctx)
            ex = SingleThreadedExecutor(context=ctx)
            ex.add_node(node)
        except Exception as e:  # noqa: BLE001
            self.error = f'ROS bridge could not start: {e}'
            self.ready.set()
            return
        self.ready.set()
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        types = {'Odometry': Odometry, 'Clock': Clock, 'String': String, 'Traj': MultiDOFJointTrajectory}

        def guard(fn, run_ingest):
            def cb(msg):
                if self.ingest is run_ingest:        # drop late messages of a previous run's subscriptions
                    fn(msg)
            return cb

        def subscribe(ing):
            for s in self._subs:
                node.destroy_subscription(s)
            self._subs = []
            if ing is None:
                return
            sub = lambda t, topic, fn: self._subs.append(node.create_subscription(types[t], topic, guard(fn, ing), qos))
            sub('Clock', '/clock', ing.on_clock)
            sub('Traj', '/swarm/desired_trajectory', ing.on_reference)
            sub('String', '/swarm/mission_status', lambda m: ing.on_mission_status(m.data))
            sub('String', '/swarm/supervisor_status', lambda m: ing.on_supervisor_status(m.data))
            sub('String', '/swarm/plant_status', lambda m: ing.on_plant_status(m.data))
            sub('String', '/swarm/metrics', lambda m: ing.on_metrics(m.data))
            for d in ing.ids:
                sub('Odometry', f'/swarm/{d}/ground_truth', lambda m, d=d: ing.on_ground_truth(d, m))
                sub('Odometry', f'/swarm/{d}/estimated_state', lambda m, d=d: ing.on_estimate(d, m))
                sub('String', f'/swarm/{d}/estimator_health', lambda m, d=d: ing.on_health(d, m.data))
                sub('String', f'/swarm/{d}/telemetry', lambda m, d=d: ing.on_telemetry(d, m.data))

        try:
            while not self._stop.is_set() and rclpy.ok(context=ctx):
                try:
                    while True:
                        op, arg = self._ops.get_nowait()
                        self.ingest = arg if op == 'attach' else None
                        subscribe(self.ingest)
                except queue.Empty:
                    pass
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
