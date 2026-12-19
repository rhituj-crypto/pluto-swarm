"""ROS 2 adapter node for Swarm Cascaded PID Controller and Coupled Safety QP.

WHAT THIS FILE DOES:
  Wraps the standalone cascaded flight controller (`core.SwarmController`) into a real-time ROS 2 node.
  It ingests state estimates, trajectory references, heading data, and health telemetry, then runs
  the 50 Hz inner loop to publish RC candidate previews and control health diagnostics.

HOW IT WORKS:
  1. Subscriptions:
     - Odometry (`/swarm/<id>/estimated_state`): Fused 3D position, velocity, and covariance from GCS fusion.
     - Estimator Health (`/swarm/<id>/estimator_health`): Sensor staleness and flight-readiness flags.
     - Heading (`/swarm/<id>/heading`): Yaw attitude from onboard IMU / magnetometer.
     - Formation Status (`/swarm/formation_status`): Mission phase transitions from the planner/executive.
     - Desired Trajectory (`/swarm/desired_trajectory`): Multi-drone position, velocity, acceleration setpoints.
  2. Execution Cycle (`tick`):
     - Validates mission phase, timing deadlines, and physical sensor capture freshness.
     - Feeds inputs to `SwarmController.step`, executing the cascaded PID and safety QP projection.
     - Generates 4-channel RC pulse candidates (roll, pitch, yaw, throttle).
  3. Publications:
     - RC Previews (`/swarm/rc_candidates` JSON and per-drone `/swarm/<id>/rc_candidate` Int16MultiArray).
     - Diagnostics (`/swarm/control_status`): Real-time loop jitter, solver status, and safety margins.

SAFETY NOTE:
  Publishes RC candidate previews only. Does NOT directly arm motors or bridge to hardware.

V5 SUPERVISOR CONTRACT (swarm_v4/controller/supervisor.py, nodes/v4_supervisor_node.py):
  - /swarm/desired_trajectory may name only a SUBSET of the drones: the ones the supervisor still trusts the closed
    loop with. The controller steps only those, so one blind / crashed / link-lost drone never blocks the others.
  - /swarm/formation_status carries `rc_owner` {id: controller|supervisor|none}: this node publishes RC only for
    drones it owns (the supervisor publishes its own fallback RC for the rest), and `state_remap` {id: estimate id}
    after a confirmed marker-identity swap.
  - Supervisor heartbeat: once the v4 supervisor has been heard, silence longer than `supervisor_timeout_s` in a
    flight phase makes this node publish a level, gently descending RC for EVERY drone (dead-man land).
"""

from __future__ import annotations
import json, math, time
import numpy as np
from .core import Config, State, Reference, Heading, SwarmController
from swarm_v4.params import load_params, controller_overrides, summary as params_summary
from .timing import TimingMonitor, effective_sensor_ages
from swarm_v4.swarm_size import check_drone_count

# COMPLETE = planner stop(): hold the final formation (do not go silent).
# HOLD = simulation safety supervisor in planner_node: position-hold references while the planner is
# BLOCKED / REPLAN_REQUIRED / replanning, so the swarm does not drift away with the wind.
# TAKEOFF / SETTLE / LAND come from the v4 mission executive + FaultSupervisor (ground start, staggered
# takeoff, graded landing); core.SwarmController v4 applies phase-specific floor limits and HOLD/LAND sigma caps.
ACTIVE_PHASES = ('ACQUIRE', 'WAVE', 'COMPLETE', 'RECOVERY', 'HOLD', 'TAKEOFF', 'SETTLE', 'LAND')
FLIGHT_PHASES = ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, Int16MultiArray
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Vector3Stamped
    from trajectory_msgs.msg import MultiDOFJointTrajectory

    # Converts a ROS Time message into float seconds.
    def stamped(t):
        return float(t.sec) + 1e-9 * float(t.nanosec)

    class ControllerNode(Node):
        def __init__(self):
            super().__init__('swarm_cascaded_controller')
            self.declare_parameter('drone_ids', ['D1', 'D2', 'D3', 'D4'])
            self.declare_parameter('publish_hz', 50.0)  # INNER loop / safety / RC preview
            # 0 = take the position-loop rate from mission.yaml (pid.outer_hz); > 0 overrides it
            self.declare_parameter('outer_hz', 0.0)
            # PID gains / speed, accel, tilt limits: config/mission.yaml ('' = default file, see swarm_v4/params.py)
            self.declare_parameter('params_file', '')
            self.declare_parameter('max_inner_gap_s', 0.05)
            self.declare_parameter('max_outer_gap_s', 0.16)
            self.declare_parameter('max_xy_observation_age_s', 0.15)
            self.declare_parameter('max_z_observation_age_s', 0.20)
            self.declare_parameter('sensor_age_guard_s', 0.015)
            self.declare_parameter('require_source_ages', True)
            self.declare_parameter('command_delay_s', 0.03)
            self.declare_parameter('require_flight_ready', True)
            self.declare_parameter('enable_preview', True)
            self.declare_parameter('max_reference_age_s', 0.12)
            self.declare_parameter('max_estimator_age_s', 0.15)
            self.declare_parameter('max_heading_age_s', 0.15)
            # hardware: a single webcam localises less sharply than the simulated RGB-D camera. 0 = keep core.Config
            # default (0.03 m). The safety layer still widens every clearance by uncertainty_k * sigma.
            self.declare_parameter('max_sigma_m', 0.0)
            # which position / velocity sigma axes feed the safety layer's separation margins: 'xyz' (default, unchanged) or
            # 'xy' (RGB-only camera: height is baro-anchored and noisier than x/y; pair separation is horizontal)
            self.declare_parameter('sigma_axes', 'xyz')
            self.declare_parameter('hover_rc_preflight_placeholder', 1500.0)
            self.declare_parameter('rc_per_rad', 350.0)  # PROVISIONAL RC mapping (core.Config / QuadParameters)
            self.declare_parameter('rc_per_mps2_thrust', 75.0)
            # v4 executive behaviour: while the controller is BLOCKED in a flight phase, send level/hover RC
            # (NOT a tuned recovery; the supervisor escalates HOLD/LAND on persistent blocks). Off by default.
            self.declare_parameter('fallback_hover_on_block', False)
            self.declare_parameter('compute_deadline_s', 0.0)  # 0 = one inner-loop period (legacy behaviour)
            self.declare_parameter('tick_on_estimate', False)
            self.declare_parameter('floor_assist_per_drone_json', '')   # tag d3assist: {id: {rc, until_m}}
            # v5 dead-man: v4 supervisor silent this long in a flight phase -> level + gentle descent for every drone
            self.declare_parameter('supervisor_timeout_s', 0.5)
            self.declare_parameter('supervisor_silent_descent_rc', 25.0)  # RC counts below hover
            ids = list(self.get_parameter('drone_ids').value)
            check_drone_count(len(ids), 'controller_node')
            if len(ids) != len(set(ids)):
                raise ValueError('Must configure unique drone IDs')
            self.ids = sorted(ids)
            params = load_params(self.get_parameter('params_file').value)
            cfg = Config(**controller_overrides(params))
            fa = str(self.get_parameter('floor_assist_per_drone_json').value or '').strip()   # tag d3assist
            if fa:
                for did, v in json.loads(fa).items():
                    if v.get('rc') is not None:
                        cfg.floor_assist_rc_overrides[did] = float(v['rc'])
                    if v.get('until_m') is not None:
                        cfg.floor_assist_until_overrides[did] = float(v['until_m'])
                self.get_logger().info(f'per-drone floor assist: rc {cfg.floor_assist_rc_overrides} '
                                       f'until_m {cfg.floor_assist_until_overrides}')
            self.get_logger().info(
                f'{params_summary(params)} | pos_kp {cfg.pos_kp.tolist()} vel_kp {cfg.vel_kp.tolist()} '
                f'vel_ki {cfg.vel_ki.tolist()} vel_kd {cfg.vel_kd.tolist()} max_vel {cfg.max_vel:g}')
            cfg.inner_hz = float(self.get_parameter('publish_hz').value)
            if float(self.get_parameter('outer_hz').value) > 0:
                cfg.outer_hz = float(self.get_parameter('outer_hz').value)
            cfg.max_inner_gap_s = float(self.get_parameter('max_inner_gap_s').value)
            cfg.max_outer_gap_s = float(self.get_parameter('max_outer_gap_s').value)
            cfg.intended_command_delay_s = float(self.get_parameter('command_delay_s').value)
            cfg.require_flight_ready = bool(self.get_parameter('require_flight_ready').value)
            cfg.max_reference_age_s = float(self.get_parameter('max_reference_age_s').value)
            cfg.max_packet_age_s = float(self.get_parameter('max_estimator_age_s').value)
            cfg.max_heading_age_s = float(self.get_parameter('max_heading_age_s').value)
            self.sigma_axes = str(self.get_parameter('sigma_axes').value)
            if self.sigma_axes not in ('xyz', 'xy'):
                raise ValueError("sigma_axes must be 'xyz' or 'xy'")
            if float(self.get_parameter('max_sigma_m').value) > 0:
                cfg.max_sigma_m = float(self.get_parameter('max_sigma_m').value)
            cfg.hover_rc = float(self.get_parameter('hover_rc_preflight_placeholder').value)
            cfg.rc_per_rad_roll = cfg.rc_per_rad_pitch = float(self.get_parameter('rc_per_rad').value)
            cfg.rc_per_mps2_thrust = float(self.get_parameter('rc_per_mps2_thrust').value)
            self.fallback_hover = bool(self.get_parameter('fallback_hover_on_block').value)
            cfg.__post_init__()  # validate the ROS parameter overrides, including integer rate ratio
            self.core = SwarmController(cfg)
            self.timing = TimingMonitor()
            self.last_timing_snapshot = {}
            self.last_timing_snapshot_s = None
            self.max_xy_observation_age_s = float(self.get_parameter('max_xy_observation_age_s').value)
            self.max_z_observation_age_s = float(self.get_parameter('max_z_observation_age_s').value)
            self.sensor_age_guard_s = float(self.get_parameter('sensor_age_guard_s').value)
            self.require_source_ages = bool(self.get_parameter('require_source_ages').value)
            if min(self.max_xy_observation_age_s, self.max_z_observation_age_s) <= 0 or self.sensor_age_guard_s < 0:
                raise ValueError('Invalid source observation age threshold')
            self.states = {}
            self.heading = {}
            self.refs = {}
            self.health = {}
            self.health_receive = {}
            self.mission = 'IDLE'
            self.last_reason = ''
            self.rc_owner = None  # None = every drone is ours (no v5 supervisor heard yet)
            self.state_remap = {}
            self.last_supervisor_t = None
            self.sup_timeout_s = float(self.get_parameter('supervisor_timeout_s').value)
            self.sup_silent_rc = float(self.get_parameter('supervisor_silent_descent_rc').value)
            self.preview = bool(self.get_parameter('enable_preview').value)
            self.out_status = self.create_publisher(String, '/swarm/control_status', 10)
            self.out_group = self.create_publisher(String, '/swarm/rc_candidates', 10)
            self.out_rc = {d: self.create_publisher(Int16MultiArray, f'/swarm/{d}/rc_candidate', 10) for d in self.ids}
            self.out_details = {
                d: self.create_publisher(String, f'/swarm/{d}/control_candidate_details', 10) for d in self.ids
            }
            self.subs = []
            for d in self.ids:
                self.subs.append(
                    self.create_subscription(
                        Odometry, f'/swarm/{d}/estimated_state', lambda msg, id=d: self.on_state(id, msg), 10
                    )
                )
                self.subs.append(
                    self.create_subscription(
                        String, f'/swarm/{d}/estimator_health', lambda msg, id=d: self.on_health(id, msg), 10
                    )
                )
                self.subs.append(
                    self.create_subscription(
                        Vector3Stamped, f'/swarm/{d}/heading', lambda msg, id=d: self.on_heading(id, msg), 10
                    )
                )
            self.subs.append(
                self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_reference, 10)
            )
            self.subs.append(self.create_subscription(String, '/swarm/formation_status', self.on_formation, 10))
            hz = float(self.get_parameter('publish_hz').value)
            if hz <= 0 or hz > 100:
                raise ValueError('Inner-loop rate must be 1-100 Hz')
            self.tick_period_s = 1 / hz
            dl = float(self.get_parameter('compute_deadline_s').value)
            self.deadline_ms = 1000 * (dl if dl > 0 else self.tick_period_s)
            # tick_on_estimate: run the control step as soon as the estimator's batch for this cycle has arrived
            # (like the v4 executive: estimate -> command in the same tick); the timer remains as a watchdog.
            self.tick_on_estimate = bool(self.get_parameter('tick_on_estimate').value)
            self.last_tick_t = None
            self.batch_pending = set()
            self.create_timer(self.tick_period_s, self.timer_tick)
            self.get_logger().warning('TEST-ONLY PREVIEW: NO ROS /drone_command or actual arming')

        # Returns current node clock time in floating-point seconds.
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # Periodic timer callback triggering controller loop if not ticking on estimate arrivals.
        def timer_tick(self):
            if (
                not self.tick_on_estimate
                or self.last_tick_t is None
                or self.now() - self.last_tick_t >= 1.5 * self.tick_period_s
            ):
                self.tick()

        # Ingests JSON estimator health telemetry and tracks sensor staleness for drone d.
        def on_health(self, d, msg):
            try:
                dat = json.loads(msg.data)
                if isinstance(dat, dict) and dat.get('drone_id', d) == d:
                    self.health[d] = dat
                    self.health_receive[d] = self.now()
                    self.timing.observe(f'health/{d}', self.health_receive[d])
            except (ValueError, TypeError):
                return
            # estimator publishes state then health per drone: once every drone's health for this cycle is in,
            # the batch is complete (order-independent; self.ids is string-sorted, so D10 < D2)
            self.batch_pending.add(d)
            if (
                self.tick_on_estimate
                and self.batch_pending.issuperset(self.ids)
                and (self.last_tick_t is None or self.now() - self.last_tick_t >= 0.6 * self.tick_period_s)
            ):
                self.tick()

        # Ingests estimated Odometry messages and updates the controller's internal state estimate for drone d.
        def on_state(self, d, m):
            if m.header.frame_id != 'map' or m.child_frame_id != 'map':
                return
            p = m.pose.pose.position
            v = m.twist.twist.linear
            diag = [m.pose.covariance[i] for i in (0, 7, 14)]
            if not all(math.isfinite(t) and t >= 0 for t in diag):
                return
            vdiag = [m.twist.covariance[i] for i in (0, 7, 14)]
            if not all(math.isfinite(t) and t >= 0 for t in vdiag):
                return
            if self.sigma_axes == 'xy':
                diag, vdiag = diag[:2], vdiag[:2]
            h = self.health.get(d, {})
            try:
                self.states[d] = State(
                    d,
                    np.array([p.x, p.y, p.z]),
                    np.array([v.x, v.y, v.z]),
                    stamped(m.header.stamp),
                    self.now(),
                    math.sqrt(max(diag)),
                    bool(h.get('flight_ready', False)),
                    str(h.get('status', 'UNKNOWN')),
                    math.sqrt(max(vdiag)),
                )
                self.timing.observe(f'estimator/{d}', self.states[d].receive_stamp, self.states[d].stamp)
            except ValueError:
                pass

        # Ingests IMU/magnetometer yaw heading vector measurements for drone d.
        def on_heading(self, d, m):
            if m.header.frame_id != 'map':
                return
            if not math.isfinite(m.vector.z):
                return
            self.heading[d] = Heading(float(m.vector.z), stamped(m.header.stamp), self.now())
            self.timing.observe(f'heading/{d}', self.heading[d].receive_stamp, self.heading[d].stamp)

        # Ingests formation status updates to synchronize active controller operational phases.
        def on_formation(self, m):
            try:
                dat = json.loads(m.data)
                self.mission = str(dat.get('status', 'INVALID'))
                if dat.get('source') == 'v4_supervisor':
                    self.last_supervisor_t = self.now()
                    own = dat.get('rc_owner')
                    self.rc_owner = {str(k): str(v) for k, v in own.items()} if isinstance(own, dict) else None
                    rm = dat.get('state_remap')
                    self.state_remap = ({str(k): str(v) for k, v in rm.items() if v in self.ids}
                                        if isinstance(rm, dict) else {})
                if self.mission not in ACTIVE_PHASES:
                    self.refs = {}
                    self.core.reset()
            except (ValueError, TypeError, AttributeError):
                self.mission = 'INVALID'

        # Ingests multi-drone reference trajectory setpoints published by the swarm planner.
        def on_reference(self, m):
            if m.header.frame_id != 'map' or not m.points:
                return
            # v5: a non-empty SUBSET of the configured drones is valid (the supervisor removed the others)
            names = list(m.joint_names)
            if not names or len(set(names)) != len(names) or not set(names) <= set(self.ids):
                return
            point = m.points[0]
            if (
                len(point.transforms) != len(names)
                or len(point.velocities) != len(names)
                or len(point.accelerations) != len(names)
            ):
                return
            t = stamped(m.header.stamp) + point.time_from_start.sec + 1e-9 * point.time_from_start.nanosec
            recv = self.now()
            refs = {}
            for i, d in enumerate(m.joint_names):
                tr = point.transforms[i].translation
                vel = point.velocities[i].linear
                acc = point.accelerations[i].linear
                try:
                    refs[d] = Reference(d, [tr.x, tr.y, tr.z], [vel.x, vel.y, vel.z], [acc.x, acc.y, acc.z], t, recv)
                except ValueError:
                    return
            self.refs = refs
            self.timing.observe('planner_group', recv, t)

        # Executes the 50 Hz control step: validates deadlines, steps cascaded PID and safety QP, and publishes RC previews.
        def tick(self):
            tick_start = time.perf_counter()
            now = self.now()
            self.last_tick_t = now
            self.batch_pending = set()
            # ---- v5 dead-man: the supervisor went silent in flight -> every drone levels and descends gently ----
            if (self.mission in FLIGHT_PHASES and self.last_supervisor_t is not None
                    and now - self.last_supervisor_t > self.sup_timeout_s):
                self.core.reset(keep_trim=True)
                thr = int(round(self.core.cfg.hover_rc - self.sup_silent_rc))
                group = String()
                group.data = json.dumps({'t_exec': now + self.core.cfg.intended_command_delay_s, 'stamp': now,
                                         'drone_ids': self.ids,
                                         'rc_preview': {d: [1500, 1500, 1500, thr] for d in self.ids},
                                         'fallback': 'SUPERVISOR_SILENT_DESCENT', 'preview_only': True,
                                         'requires_validated_hardware_bridge': True})
                self.out_group.publish(group)
                st = String()
                st.data = json.dumps({'stamp': now, 'status': 'BLOCKED', 'reason': 'SUPERVISOR_SILENT',
                                      'mission': self.mission, 'n': len(self.ids), 'preview_only': True,
                                      'diagnostics': {}})
                self.out_status.publish(st)
                if self.last_reason != 'SUPERVISOR_SILENT':
                    self.get_logger().error('SUPERVISOR_SILENT: no /swarm/formation_status from the v4 supervisor for '
                                            f'{now - self.last_supervisor_t:.2f}s -> level + descent RC to every drone')
                self.last_reason = 'SUPERVISOR_SILENT'
                return
            # ---- v5: only the drones the supervisor gave us (subset refs + rc_owner) --------------------------
            # 'shadow' = computed (so the supervisor can see the controller recover) but its RC is NOT published
            active = [d for d in sorted(self.refs)
                      if self.rc_owner is None or self.rc_owner.get(d) in ('controller', 'shadow')]
            publish = [d for d in active if self.rc_owner is None or self.rc_owner.get(d) == 'controller']
            src = {d: self.state_remap.get(d, d) for d in active}
            if self.mission not in ACTIVE_PHASES:
                status = 'BLOCKED'
                reason = 'MISSION_NOT_ACTIVE'
                result = None
            elif not active:
                status = 'BLOCKED'
                reason = 'NO_DRONE_UNDER_CLOSED_LOOP_CONTROL'
                result = None
                self.core.reset(keep_trim=True)
            else:
                # F1 (2026-11-29): health / observation-age problems exclude THAT drone only (they used to block every
                # drone: ESTIMATOR_HEALTH_STALE, <d>:XY_OBSERVATION_STALE ...). The core excludes it and keeps it in
                # the safety QP as an obstacle; the supervisor takes it over (FALLBACK_CTRL) within ~0.1 s.
                pre_excluded = {}
                observed_ages = {}
                for d in active:
                    if (src[d] not in self.health
                            or not (-0.05 <= now - self.health_receive.get(src[d], 0) <= self.core.cfg.max_packet_age_s)):
                        pre_excluded[d] = 'ESTIMATOR_HEALTH_STALE'
                        continue
                    # Check physical sensor *capture ages* reported by the real estimator,
                    # not merely the 50 Hz rate of its predicted Odometry messages.
                    age = effective_sensor_ages(self.health[src[d]], now - self.health_receive[src[d]],
                                                self.sensor_age_guard_s)
                    if age is None:
                        if self.require_source_ages:
                            pre_excluded[d] = 'OBSERVATION_AGE_UNKNOWN'
                        continue
                    observed_ages[d] = {'xy_s': age[0], 'z_s': age[1]}
                    if age[0] > self.max_xy_observation_age_s:
                        pre_excluded[d] = 'XY_OBSERVATION_STALE'
                    elif age[1] > self.max_z_observation_age_s:
                        pre_excluded[d] = 'Z_OBSERVATION_STALE'
                # Health may arrive AFTER state. Join latest health at execution. (v5: the estimate of the
                # re-mapped marker label, under the radio drone's own id, after a confirmed identity swap)
                states = {}
                for d in active:
                    x = self.states.get(src[d])
                    if x is None:
                        continue
                    h = self.health.get(src[d], {})
                    try:
                        states[d] = State(
                            d,
                            x.p,
                            x.v,
                            x.stamp,
                            x.receive_stamp,
                            x.sigma,
                            bool(h.get('flight_ready', False)),
                            str(h.get('status', 'UNKNOWN')),
                            x.vel_sigma,
                        )
                    except ValueError:
                        pre_excluded.setdefault(d, 'INVALID_STATE')
                refs_active = {d: self.refs[d] for d in active}
                result = self.core.step(now, states, refs_active, self.heading, self.mission, exclude=pre_excluded)
                status = result.status
                reason = result.reason
            # Recompute percentile statistics once each second, rather than doing
            # many NumPy sorts on every 20 ms control callback.
            if (
                self.last_timing_snapshot_s is None
                or now - self.last_timing_snapshot_s >= 1.0
                or now < self.last_timing_snapshot_s
            ):
                self.last_timing_snapshot = self.timing.snapshot()
                self.last_timing_snapshot_s = now
            compute_ms = (time.perf_counter() - tick_start) * 1000
            if compute_ms > self.deadline_ms:
                status = 'BLOCKED'
                reason = 'CONTROL_DEADLINE_MISSED'
                result = None
                self.core.reset(keep_trim=True)
            event = {
                'stamp': now,
                'status': status,
                'reason': reason,
                'mission': self.mission,
                'n': len(self.ids),
                'active_ids': active,
                'preview_only': True,
                'compute_ms': compute_ms,
                'diagnostics': result.diagnostics if result else {},
                # F1/F2: drones the controller could NOT fly this tick (the supervisor moves them to its fallback)
                'excluded': dict(result.excluded) if result is not None else {},
                'observation_ages_s': locals().get('observed_ages', {}),
                'input_timing': self.last_timing_snapshot,
                'configured_loop_hz': {
                    'position': self.core.cfg.outer_hz,
                    'velocity_safety_rc': self.core.cfg.inner_hz,
                },
                'command_delay_assumed_s': self.core.cfg.intended_command_delay_s,
            }
            # v4 core diagnostics carry numpy arrays/scalars (tier-gate margins etc.)
            msg = String()
            msg.data = json.dumps(event, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
            self.out_status.publish(msg)
            if reason != self.last_reason and reason:
                self.get_logger().warning(reason)
            self.last_reason = reason
            flown = set(result.commands) if (result is not None and status == 'SAFE_CANDIDATE') else set()
            unflown = [d for d in publish if d not in flown]
            if self.fallback_hover and self.preview and self.mission in FLIGHT_PHASES and unflown:
                # F2 (2026-11-29): was bare level hover RC [1500,1500,1500,hover] for every drone while blocked: a drone
                # still climbing at 0.7 m/s kept climbing (live_20261129_191743 D3 -> 2.06 m). Now learned trim +
                # velocity damping per drone, and only for the drones NOT flown this tick; the supervisor's
                # altitude-hold fallback takes them over (per drone within ~0.1 s, all drones after open_loop_max_s).
                rc = {d: list(self.core.damped_hold_rc(d, self.states.get(src.get(d, d)), self.heading.get(d), now,
                                                       self.mission)) for d in unflown}
                group = String()
                group.data = json.dumps(
                    {
                        't_exec': now + self.core.cfg.intended_command_delay_s,
                        'stamp': now,
                        'drone_ids': unflown,
                        'rc_preview': rc,
                        'fallback': 'DAMPED_HOLD_WHILE_BLOCKED' if not flown else 'DAMPED_HOLD_EXCLUDED',
                        'blocked_reason': reason,
                        'excluded': dict(result.excluded) if result is not None else {},
                        'requires_validated_hardware_bridge': True,
                        'preview_only': True,
                    }
                )
                self.out_group.publish(group)
            if not self.preview or result is None or status != 'SAFE_CANDIDATE':
                return
            group = String()
            group.data = json.dumps(
                {
                    't_exec': result.diagnostics['t_exec'],
                    'stamp': now,
                    'drone_ids': [d for d in publish if d in flown],
                    'rc_preview': {d: list(result.commands[d].rc) for d in publish if d in flown},
                    'accel_world_mps2': {d: result.commands[d].accel.tolist() for d in publish if d in flown},
                    'safety_modified': result.diagnostics.get('modified_by_safety'),
                    'requires_validated_hardware_bridge': True,
                    'preview_only': True,
                }
            )
            self.out_group.publish(group)
            for d in [d for d in publish if d in flown]:
                cmd = Int16MultiArray()
                cmd.data = list(result.commands[d].rc)
                self.out_rc[d].publish(cmd)
                c = result.commands[d]
                detail = String()
                detail.data = json.dumps(
                    {
                        'stamp': now,
                        't_exec': result.diagnostics['t_exec'],
                        'drone_id': d,
                        'accel_world_mps2': c.accel.tolist(),
                        'quantized_model_accel_world_mps2': c.predicted_quantized_accel.tolist(),
                        'roll_rad': c.tilt_roll,
                        'pitch_rad': c.tilt_pitch,
                        'yaw_rate_radps': c.yaw_rate,
                        'thrust_over_mass_mps2': c.thrust_over_mass,
                        'rc_preview': [int(z) for z in c.rc],
                        'not_for_flight': True,
                    }
                )
                self.out_details[d].publish(detail)

    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
