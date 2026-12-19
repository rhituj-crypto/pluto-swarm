#!/usr/bin/env python3
"""Run recorder for hardware flights: appends what happened to <run_dir>/record.jsonl (one JSON object per line).

A hardware run may be unattended, so everything needed to understand it afterwards is written to disk as it
happens (flushed every second, so a crash loses at most one second):

  every message of the low-rate status topics (mission, supervisor requests, arm commands, plant / camera /
  perception / clock-sync status), and the high-rate ones (telemetry, control status, supervisor status, estimated
  state, detections, RC candidates) thinned to `high_rate_hz` per topic.

Line format: {"t": <ROS time s>, "topic": "...", "data": <decoded JSON or a compact dict>}
"""
import json
import os
import time


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init(args=args)

    class HwRecorderNode(Node):
        def __init__(self):
            super().__init__('swarm_hw_recorder')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('run_dir', ''), ('high_rate_hz', 5.0),
                         ('config_json', '')]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            run_dir = str(g('run_dir')) or os.path.expanduser('~/swarm_hw_logs/run')
            os.makedirs(run_dir, exist_ok=True)
            self.path = os.path.join(run_dir, 'record.jsonl')
            self.file = open(self.path, 'a', buffering=1024 * 64)
            self.min_gap = 1.0 / max(0.1, float(g('high_rate_hz')))
            self.last = {}
            self.lines = 0
            self.write('/recorder/start', {'wall_time': time.strftime('%Y-%m-%d %H:%M:%S'), 'drones': self.ids,
                                           'config': str(g('config_json'))})
            self.write_manifest(run_dir, str(g('config_json')))
            slow = ['/swarm/mission_status', '/swarm/supervisor_request', '/swarm/arm_cmd', '/swarm/plant_status',
                    '/camera/rgbd/status', '/swarm/perception/status', '/swarm/time_sync/status']
            fast = ['/swarm/control_status', '/swarm/supervisor_status', '/swarm/formation_status',
                    '/swarm/perception/detections', '/swarm/rc_candidates']
            fast += [f'/swarm/{d}/telemetry' for d in self.ids] + [f'/swarm/{d}/estimator_health' for d in self.ids]
            for topic in slow:
                # mission_status is published at 50 Hz but only its changes matter: record on change
                self.create_subscription(String, topic, lambda m, t=topic: self.on_json(t, m, changes_only=True), 20)
            for topic in fast:
                self.create_subscription(String, topic, lambda m, t=topic: self.on_json(t, m), 20)
            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, t=f'/swarm/{d}/estimated_state': self.on_odom(t, m), 10)
            # 2026-12-03 (tag wave20): the controller's reference (p/v/a per drone), so wave tracking can be measured
            try:
                from trajectory_msgs.msg import MultiDOFJointTrajectory
                self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory',
                                         lambda m: self.on_traj('/swarm/desired_trajectory', m), 10)
            except ImportError:
                self.get_logger().warning('trajectory_msgs missing: /swarm/desired_trajectory not recorded')
            self.prev = {}
            self.create_timer(1.0, self.flush)
            self.get_logger().info(f'recording to {self.path}')

        def write_manifest(self, run_dir, config_json):
            """2026-12-05 (tag dashboard3_111346): <run_dir>/manifest.json from the launch's config_json 'manifest'
            (code revision, effective settings, camera mode, drone mapping). Never replaces an existing file."""
            try:
                manifest = (json.loads(config_json) if config_json else {}).get('manifest')
            except (ValueError, AttributeError):
                manifest = None
            path = os.path.join(run_dir, 'manifest.json')
            if not isinstance(manifest, dict) or os.path.exists(path):
                return
            try:
                with open(path, 'x', encoding='utf-8') as fh:
                    json.dump(manifest, fh, indent=2, default=str)
                self.get_logger().info(f'run manifest written to {path}')
            except OSError as exc:
                self.get_logger().warning(f'run manifest not written: {exc}')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def write(self, topic, data):
            try:
                self.file.write(json.dumps({'t': round(self.now(), 4), 'topic': topic, 'data': data}, default=str) + '\n')
                self.lines += 1
            except (OSError, ValueError) as exc:
                self.get_logger().error(f'recorder write failed: {exc}', throttle_duration_sec=10.0)

        def due(self, topic):
            mono = time.monotonic()
            if mono - self.last.get(topic, -1e9) < self.min_gap:
                return False
            self.last[topic] = mono
            return True

        def on_json(self, topic, m, changes_only=False):
            if changes_only:
                # drop fields that change every tick so that "no change" really means nothing happened
                try:
                    obj = json.loads(m.data)
                except ValueError:
                    return
                key = json.dumps({k: v for k, v in obj.items() if k not in ('stamp', 't', 'time', 'elapsed_s')},
                                 sort_keys=True, default=str) if isinstance(obj, dict) else m.data
                mono = time.monotonic()
                since = mono - self.last.get(topic, -1e9)
                # unchanged: one keep-alive line every 5 s; changed: at most `high_rate_hz`
                if since < (5.0 if self.prev.get(topic) == key else self.min_gap):
                    return
                self.prev[topic] = key
                self.last[topic] = mono
                self.write(topic, obj)
                return
            if not self.due(topic):
                return
            try:
                self.write(topic, json.loads(m.data))
            except ValueError:
                self.write(topic, {'raw': m.data[:500]})

        def on_odom(self, topic, m):
            if not self.due(topic):
                return
            p, v, c = m.pose.pose.position, m.twist.twist.linear, m.pose.covariance
            self.write(topic, {'stamp': m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                               'p': [round(p.x, 4), round(p.y, 4), round(p.z, 4)],
                               'v': [round(v.x, 4), round(v.y, 4), round(v.z, 4)],
                               'var': [c[0], c[7], c[14]]})

        def on_traj(self, topic, m):
            if not self.due(topic) or not m.points:
                return
            pt = m.points[0]
            r4 = lambda v: [round(v.x, 4), round(v.y, 4), round(v.z, 4)]
            refs = {}
            for i, d in enumerate(m.joint_names):
                try:
                    refs[d] = {'p': r4(pt.transforms[i].translation), 'v': r4(pt.velocities[i].linear),
                               'a': r4(pt.accelerations[i].linear)}
                except IndexError:
                    break
            self.write(topic, {'stamp': m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
                               + pt.time_from_start.sec + 1e-9 * pt.time_from_start.nanosec, 'refs': refs})

        def flush(self):
            try:
                self.file.flush()
            except OSError:
                pass

        def close(self):
            try:
                self.write('/recorder/stop', {'lines': self.lines})
                self.file.close()
            except (OSError, ValueError):
                pass

    node = HwRecorderNode()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):      # Ctrl+C or SIGTERM (docker stop)
        pass
    except Exception:
        if rclpy.ok():          # a callback failing only because the context is shutting down is not an error
            raise
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
