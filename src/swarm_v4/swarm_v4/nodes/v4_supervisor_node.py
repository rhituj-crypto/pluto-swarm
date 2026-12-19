#!/usr/bin/env python3
"""v4 independent graded fault supervisor as a ROS 2 reference gate (v5 supervisor: per-drone isolation).

Wraps swarm_v4.controller.supervisor.FaultSupervisor:
  CONTINUE -> HOLD -> LAND (latched) per swarm, NOMINAL/HOLD/LAND/DISARMED per drone; DISARM only after touchdown,
  for ONE tumbling / flyaway drone, or for a drone confirmed crashed on the ground.
  v5: per drone AUTHORITY (CLOSED_LOOP / FALLBACK / FALLBACK_CTRL / NO_LINK / OFF). Only CLOSED_LOOP drones are sent
  to the controller, so one bad drone can no longer block the commands of all the others.

  executive --/swarm/mission_trajectory--> [supervisor] --/swarm/desired_trajectory--> controller   (ctrl_ids only)
  executive --/swarm/mission_status (phase)-->           --/swarm/formation_status {status, rc_owner, state_remap}-->
  executive --/swarm/supervisor_request (hold/land/release)-->
                                                          --/swarm/rc_candidates (supervisor fallback RC)--> plant
                                                          --/swarm/arm_cmd (disarm)--> plant
                                                          --/swarm/supervisor_status--> executive, logs

Inputs are estimates, detection times + positions (frozen-frame check), controller status and RC, the drones' own
barometers, attitude / link / battery / RTT telemetry -- never truth. The controller-block escalation (formerly
"exactly 25 ticks -> HOLD, exactly 100 -> LAND") is now a time-window accumulator inside the supervisor.
/swarm/formation_status doubles as the supervisor heartbeat: the controller node lands every drone if it goes silent.
"""
import json
import math
import time

import numpy as np

from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput
from swarm_v4.params import load_params, supervisor_overrides, summary as params_summary, timing_summary as params_timing_summary
from .v4_common import EstimateCache, make_traj_msg, read_traj_msg, json_msg

GATED_PHASES = ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')


def _z_age(health):
    """Freshest height source age from estimator_health JSON (age_s: cam1/cam2/baro), or None."""
    ages = health.get('age_s') if isinstance(health, dict) else None
    if not isinstance(ages, dict):
        return None
    zs = [float(ages[k]) for k in ('cam1', 'cam2', 'baro') if isinstance(ages.get(k), (int, float))
          and math.isfinite(ages[k])]
    return min(zs) if zs else None


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from geometry_msgs.msg import Vector3Stamped
    from trajectory_msgs.msg import MultiDOFJointTrajectory

    rclpy.init(args=args)

    class V4SupervisorNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_supervisor')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('rate_hz', 50.0), ('command_delay_s', 0.03),
                         ('max_mission_ref_age_s', 0.08), ('hover_rc', 1500.0), ('rc_per_mps2', 75.0),
                         ('rc_per_rad', 350.0),
                         # False: ignore the drone's own barometer (touchdown veto, baro/camera mismatch, fallback
                         # vertical loop then use the camera-based estimate). For a depth camera + a Pluto whose
                         # firmware altitude drifts metres while armed on the ground (2026-11-19 logs).
                         ('use_baro', True),
                         ('params_file', '')]:   # '' = config/mission.yaml (landing, perception-loss timings)
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.lead = float(g('command_delay_s'))
            self.max_ref_age = float(g('max_mission_ref_age_s'))
            self.use_baro = bool(g('use_baro'))
            params = load_params(g('params_file'))
            cfg = SupervisorConfig(**{**supervisor_overrides(params), 'hover_rc': float(g('hover_rc')),
                                      'rc_per_mps2': float(g('rc_per_mps2')), 'rc_per_rad': float(g('rc_per_rad'))})
            self.sup = FaultSupervisor(self.ids, cfg)
            self.get_logger().info(params_summary(params))
            for line in params_timing_summary(params):          # 2026-12-04 (tag mvyaml): effective values, once
                self.get_logger().info('effective ' + line)
            self.get_logger().info('effective supervisor: ' + ' '.join(
                f'{k}={v}' for k, v in sorted(supervisor_overrides(params).items())))
            self.est = EstimateCache(self.ids)
            self.last_det = {d: None for d in self.ids}
            self.det_pos = {}
            self.baro = {}
            self.att, self.link, self.armed, self.batt, self.rtt = {}, {}, {}, {}, {}
            self.yaw, self.yaw_fused = {}, set()   # heading for the fallback's accel -> attitude rotation
            self.phase = 'IDLE'
            self.telemetry_seen = False
            self.mission_refs = None     # (recv_t, stamp, {id: (p,v,a)})
            self.ctl_diag = None
            self.ctl_ok = None
            self.ctl_reason = ''
            self.ctl_excluded = {}       # F1: drones the controller left out of its last step -> supervisor fallback
            self.ctl_rc = {}
            self.ctl_acc = {}
            self.flown_refs = {}
            self.disarm_sent = set()
            self.tick_ms = []
            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, d=d: self.est.on_odom(d, m, self.now()), 10)
                self.create_subscription(String, f'/swarm/{d}/estimator_health', lambda m, d=d: self.est.on_health(d, m), 10)
                self.create_subscription(String, f'/swarm/{d}/telemetry', lambda m, d=d: self.on_tel(d, m), 10)
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/baro_sample', lambda m, d=d: self.on_baro(d, m), 10)
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/heading', lambda m, d=d: self.on_heading(d, m), 10)
            self.create_subscription(String, '/swarm/perception/detections', self.on_det, 20)
            self.create_subscription(String, '/swarm/control_status', self.on_ctl, 10)
            self.create_subscription(String, '/swarm/rc_candidates', self.on_rc, 10)
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.create_subscription(String, '/swarm/supervisor_request', self.on_request, 10)
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/mission_trajectory', self.on_mission_traj, 10)
            self.ref_pub = self.create_publisher(MultiDOFJointTrajectory, '/swarm/desired_trajectory', 10)
            self.form_pub = self.create_publisher(String, '/swarm/formation_status', 10)
            self.status_pub = self.create_publisher(String, '/swarm/supervisor_status', 10)
            self.arm_pub = self.create_publisher(String, '/swarm/arm_cmd', 10)
            self.rc_pub = self.create_publisher(String, '/swarm/rc_candidates', 10)
            self.create_timer(1.0 / float(g('rate_hz')), self.tick)
            self.get_logger().info('FaultSupervisor v5 gate active (per-drone authority; CONTINUE -> HOLD -> LAND; '
                                   'DISARM only after touchdown, tumbling / flyaway, or crashed on the ground)')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ------------------------------------------------------------------ inputs
        def on_det(self, m):
            t = self.now()
            try:
                x = json.loads(m.data)
                tc = float(x.get('t_capture', t))
                for dd in x.get('detections', []):
                    d = dd.get('drone_id')
                    if d in self.last_det:
                        self.last_det[d] = t
                        if isinstance(dd.get('position'), list) and len(dd['position']) == 3:
                            self.det_pos[d] = (tc, [float(v) for v in dd['position']])
            except (ValueError, AttributeError, TypeError):
                pass

        def on_baro(self, d, m):
            if not self.use_baro:
                return
            z = float(m.vector.z)
            if math.isfinite(z):
                self.baro[d] = (self.now(), z)   # receive time: the header is stamped on the DRONE's clock

        def on_heading(self, d, m):
            # the same (fused) heading the controller flies with
            if math.isfinite(m.vector.z):
                self.yaw[d] = float(m.vector.z)
                self.yaw_fused.add(d)

        def on_tel(self, d, m):
            try:
                x = json.loads(m.data)
                self.att[d] = (float(x['roll']), float(x['pitch']))
            except (ValueError, KeyError, TypeError):
                return
            try:
                if d not in self.yaw_fused and math.isfinite(float(x['yaw'])):
                    self.yaw[d] = float(x['yaw'])          # firmware heading until the fused one arrives
            except (KeyError, TypeError, ValueError):
                pass
            self.link[d] = bool(x.get('link_ok', True))
            self.armed[d] = bool(x.get('armed', False))
            if isinstance(x.get('battery_v_per_cell'), (int, float)):
                self.batt[d] = float(x['battery_v_per_cell'])
            if isinstance(x.get('link_rtt_s'), (int, float)):
                self.rtt[d] = float(x['link_rtt_s'])

        def on_ctl(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            st = x.get('status')
            if st == 'SAFE_CANDIDATE':
                self.ctl_diag = x.get('diagnostics') or None
                self.ctl_ok = True
            else:
                self.ctl_diag = None
                # "nobody to control" or "mission not active" is not a controller failure
                self.ctl_ok = (None if x.get('reason') in ('NO_DRONE_UNDER_CLOSED_LOOP_CONTROL', 'MISSION_NOT_ACTIVE')
                               or x.get('mission') not in GATED_PHASES else False)
            self.ctl_reason = str(x.get('reason', ''))
            ex = x.get('excluded')
            self.ctl_excluded = {str(k): str(v) for k, v in ex.items()} if isinstance(ex, dict) else {}

        def on_rc(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            if x.get('source') == 'supervisor' or x.get('fallback'):
                return  # our own fallback / the controller's blocked-hover: not a closed-loop command
            rc = x.get('rc_preview') or {}
            self.ctl_rc = {d: v for d, v in rc.items() if isinstance(v, list) and len(v) == 4}
            acc = x.get('accel_world_mps2') or {}
            self.ctl_acc = {d: v for d, v in acc.items() if isinstance(v, list) and len(v) == 3}

        def on_mission(self, m):
            """The executive states which phase its references belong to (e.g. SETTLE-hover while planning)."""
            try:
                x = json.loads(m.data)
                self.phase = str(x.get('controller_phase') or x.get('phase', 'IDLE'))
            except ValueError:
                pass

        def on_mission_traj(self, m):
            r = read_traj_msg(m)
            if r is not None and set(r[1]) == set(self.ids):
                self.mission_refs = (self.now(), r[0], r[1])

        def on_request(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            fused = self.est.all()
            if fused is None:
                self.get_logger().error(f'supervisor request {x} ignored: no estimates yet')
                return
            t = self.now()
            cmd = x.get('cmd')
            if cmd == 'hold':
                self.sup.request_hold(t, fused, x.get('reason', ''))
            elif cmd == 'land':
                self.sup.request_land(t, fused, x.get('reason', ''), drones=x.get('drones'))
            elif cmd == 'release':
                self.sup.release_hold()
            self.get_logger().info(f'executive request: {cmd} ({x.get("reason", "")}) -> swarm_mode={self.sup.swarm_mode}')

        # ------------------------------------------------------------------ main tick
        def tick(self):
            w0 = time.perf_counter()
            now = self.now()
            fused = self.est.all()
            # Do not start judging the swarm before every drone has reported its armed state at least once. The
            # supervisor core treats "armed unknown" as armed (the safe reading in flight); at start-up that would
            # make it latch a LAND on the first, still converging estimates if they arrive before the first
            # telemetry (seen on the hardware bridge, where the nodes do not start on a common simulated clock).
            if fused is not None and not self.telemetry_seen:
                self.telemetry_seen = all(d in self.armed for d in self.ids)
            if fused is None or not self.telemetry_seen:
                self.form_pub.publish(json_msg({'status': 'WAITING_FOR_GCS', 'stamp': now, 'source': 'v4_supervisor',
                                                'rc_owner': {d: 'none' for d in self.ids}}))
                self.status_pub.publish(json_msg({'stamp': now, 'swarm_mode': self.sup.swarm_mode,
                                                  'drone_mode': dict(self.sup.mode), 'waiting_for_estimates': True,
                                                  'resume_ok': False, 'disarmed': sorted(self.sup.disarmed),
                                                  'faults': [], 'stats': self.sup.stats}))
                return
            est_age = {d: now - f.receive_t for d, f in fused.items()}
            z_age = {d: _z_age(self.est.health.get(d, {})) for d in self.ids}
            z_age = {d: a for d, a in z_age.items() if a is not None}
            dec = self.sup.update(SupervisorInput(
                now, self.phase, fused, self.last_det, self.ctl_diag, self.att or None, self.link or None,
                self.armed or None, controller_ok=self.ctl_ok, controller_reason=self.ctl_reason,
                controller_excluded=self.ctl_excluded or None,
                commands=self.ctl_acc or None, rc=self.ctl_rc or None, refs=self.flown_refs or None,
                baro=dict(self.baro) or None, detections=dict(self.det_pos) or None, estimate_age_s=est_age,
                z_age_s=z_age or None, battery_v=self.batt or None, link_rtt_s=self.rtt or None,
                yaw=dict(self.yaw) or None))
            for r in dec.new_faults:
                txt = f'{r.severity} {r.kind} {r.drone or "swarm"}: {r.detail}'
                if r.severity in ('INFO', 'WARN'):      # rclpy: one call site must keep one severity
                    self.get_logger().info(txt)
                else:
                    self.get_logger().warning(txt)
            new_disarm = {d for d in dec.disarm if d not in self.disarm_sent}
            if new_disarm:
                self.disarm_sent |= new_disarm
                self.arm_pub.publish(json_msg({'drones': {d: False for d in new_disarm}, 'source': 'supervisor',
                                               'reason': ','.join(f'{d}:{dec.drone_mode[d]}' for d in new_disarm)}))
            t_exec = now + self.lead
            refs = None
            ctl_phase = self.phase
            mr = self.mission_refs
            fresh = mr is not None and now - mr[0] <= self.max_ref_age
            # ctrl_ids = drones the controller must compute. Those also in fallback_rc (FALLBACK_CTRL: the controller has
            # been blocked too long) are computed in SHADOW: the supervisor's RC flies them until the controller
            # produces commands again, which is how the supervisor sees it recover.
            ctrl = list(dec.ctrl_ids)
            if dec.swarm_mode != 'CONTINUE':
                refs = {}
                for d in ctrl:
                    if d in dec.overrides:
                        refs[d] = dec.overrides[d]
                    else:
                        src = dec.state_remap.get(d, d)
                        refs[d] = (fused[src].position.copy(), np.zeros(3), np.zeros(3))
                ctl_phase = dec.controller_phase
                stamp = t_exec
            elif fresh and self.phase in GATED_PHASES:
                refs = {d: v for d, v in mr[2].items() if d in ctrl}
                stamp = mr[1]
                for d, o in dec.overrides.items():
                    if d in ctrl:
                        refs[d] = o
            owner = {d: ('shadow' if d in ctrl and d in dec.fallback_rc else
                         'supervisor' if d in dec.fallback_rc else
                         'controller' if d in ctrl else 'none') for d in self.ids}
            self.flown_refs = {d: np.asarray(v[0], float) for d, v in refs.items()} if refs else {}
            if refs:
                self.ref_pub.publish(make_traj_msg(sorted(refs), refs, stamp))
            if dec.fallback_rc:
                self.rc_pub.publish(json_msg({'t_exec': t_exec, 'stamp': now, 'source': 'supervisor',
                                              'drone_ids': sorted(dec.fallback_rc),
                                              'rc_preview': {d: list(v) for d, v in dec.fallback_rc.items()},
                                              'actions': {d: dec.actions.get(d) for d in dec.fallback_rc},
                                              'requires_validated_hardware_bridge': True, 'preview_only': True}))
            status = ctl_phase if refs is not None else ('IDLE' if self.phase in GATED_PHASES else self.phase)
            if refs is not None and not refs and dec.fallback_rc:
                status = ctl_phase  # nobody left for the controller: keep the phase, the fallback RC flies them
            self.form_pub.publish(json_msg({'status': status, 'mission_phase': self.phase, 'stamp': now,
                                            'swarm_mode': dec.swarm_mode, 'source': 'v4_supervisor',
                                            'rc_owner': owner, 'state_remap': dec.state_remap,
                                            'heartbeat': dec.heartbeat}))
            self.tick_ms.append((time.perf_counter() - w0) * 1e3)
            del self.tick_ms[:-200]
            self.status_pub.publish(json_msg({
                'stamp': now, 'swarm_mode': dec.swarm_mode, 'drone_mode': dec.drone_mode,
                'authority': dec.authority, 'actions': dec.actions, 'ctrl_ids': ctrl,
                'keepout': dec.keepout, 'state_remap': dec.state_remap, 'heartbeat': dec.heartbeat,
                'controller_phase': ctl_phase, 'resume_ok': bool(dec.resume_ok), 'disarmed': sorted(dec.disarm),
                'landed': sorted(self.sup.landed),
                'faults': [[round(f.t, 3), f.drone, f.kind, f.severity, f.detail] for f in self.sup.faults],
                'stats': self.sup.stats, 'supervisor': self.sup.status(), 'mission_refs_fresh': bool(fresh),
                'tick_ms_mean': round(float(np.mean(self.tick_ms)), 2)}))

    node = V4SupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
