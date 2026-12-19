#!/usr/bin/env python3
"""Pluto hardware bridge: the real-drone replacement for v4_plant_node.

It speaks MSP over TCP to every drone listed in hardware.yaml (one swarm_v4.hardware.pluto_link.PlutoLink each) and
offers the rest of the pipeline exactly the topics the simulated plant offered:

  in   /swarm/rc_candidates      controller + supervisor RC (JSON); arbitrated per drone with formation_status.rc_owner
       /swarm/arm_cmd            {"drones": {"D1": true|false}} : executive arms, supervisor disarms
       /swarm/formation_status   rc_owner
       /swarm/time_sync/probe    clock-sync probe
       /swarm/perception/detections   marker yaw (map frame) -> heading offset
  out  /swarm/<id>/baro_sample   Vector3Stamped z = firmware altitude [m], x = NaN, y = 1-sigma; stamp = sample time
       /swarm/<id>/imu_heading   Vector3Stamped z = yaw in the map frame [rad]
       /swarm/<id>/telemetry     JSON: roll, pitch, yaw, armed, link_ok, link_rtt_s, battery_v_per_cell, state, latch
       /swarm/<id>/time_sync/reply   answered only after a REAL exchange with that drone (measures the radio link)
       /swarm/plant_status       JSON summary of every link

Safety behaviour lives in PlutoLink (arming sequence, dead-man hold/land, fault latches) and is identical for every
drone.

Accelerometer calibration (hardware.yaml `acc_calibration`, on by default): on a LIVE start every drone is re-levelled
(MSP_ACC_CALIBRATION) as soon as it is connected, disarmed and still. plant_status.acc_calibration reports it per drone
and the executive does not start the mission until every drone is DONE. Dry runs skip it (it rewrites the drone's
stored settings). `dry_run` (default TRUE in the launch file) never arms a drone: arm requests are only pretended, so the whole
pipeline can be exercised with real drones sitting on the floor.

The drones have no clock of their own on this link: every stamp is taken on the GCS clock as arrival time minus the
configured sensor lag, so the clock-sync offset is zero by construction and only the link delay is measured.
"""
import json
import math
import time

from swarm_v4.hardware.bridge_core import HeadingFusion, LiftoffBoost, LineVoltage, LowPackOffset, RcArbiter
from swarm_v4.hardware.config import HardwareConfigError, load_hardware_config
from swarm_v4.hardware.link_schedule import SlotClock
from swarm_v4.hardware.pluto_link import PlutoLink
from swarm_v4.hardware.rc_map import RcMapError, hover_throttle, map_candidate, throttle_max
from .clock_sync_node import PROBE_TOPIC, PROBE_EXPIRY_S, reply_topic
from .ros_helpers import to_stamp
from .v4_common import json_msg


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Vector3Stamped
    from std_msgs.msg import String

    rclpy.init(args=args)

    class PlutoBridgeNode(Node):
        def __init__(self):
            super().__init__('swarm_pluto_bridge')
            for k, v in [('hardware_config', ''), ('dry_run', True), ('require_complete', True),
                         ('drone_ids', ['']), ('telemetry_hz', 20.0), ('status_hz', 2.0), ('pump_hz', 100.0),
                         ('link_schedule', '')]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('pluto_bridge_node talks to real drones: run it with use_sim_time:=false')
            self.cfg = load_hardware_config(str(g('hardware_config')), require_complete=bool(g('require_complete')))
            self.ids = list(self.cfg['drones'])
            given = sorted(d for d in g('drone_ids') if d)
            if given and given != sorted(self.ids):
                raise HardwareConfigError(f'drone_ids {given} do not match the hardware config {sorted(self.ids)}')
            self.dry_run = bool(g('dry_run'))
            tel = self.cfg['telemetry']
            self.baro_lag, self.baro_sigma = float(tel['baro_lag_s']), float(tel['baro_sigma_m'])
            self.att_lag, self.cells = float(tel['attitude_lag_s']), int(tel['cells'])
            self.v_cell = {}                  # drone -> smoothed battery volts per cell (direct-mode hover compensation)
            self.line_v = LineVoltage(self.cfg['telemetry'], 1.0 / float(g('telemetry_hz')))   # F1 2026-12-01
            self.boost = LiftoffBoost(self.cfg['drones'])   # per-drone lift-off boost (hardware drones.Dn.liftoff_boost_*)
            self.low_pack = LowPackOffset(self.cfg['drones'])   # 2026-12-02 per-drone low-pack offset (drones.Dn.low_pack_*)
            self.armed_now = {}                             # drone -> armed, as last seen by telemetry_cb
            self.shutdown_action = self.cfg['shutdown']['action']
            self.arbiter = RcArbiter(self.ids)
            self.fusion = {d: HeadingFusion(self.cfg, self.cfg['drones'][d]['marker_yaw_offset_deg']) for d in self.ids}
            self.yaw = {}                       # latest published map yaw per drone
            self.pretend_armed = {d: False for d in self.ids}
            self.rc_would_send = {}
            self.counts = {'rc_messages': 0, 'rc_mapped': 0, 'rc_map_errors': 0, 'rc_not_armed': 0,
                           'arm_refused_latched': 0, 'bad_json': 0}
            self.pending_probes = {}            # seq -> (wall time, {drone: reply count at the probe})
            self.last_summary = 0.0

            self.links = {}
            over = str(g('link_schedule') or '').strip()      # launch link_schedule:= overrides the hardware config
            if over:
                if over not in ('free', 'williams'):
                    raise HardwareConfigError(f"link_schedule must be free or williams, got {over!r}")
                self.cfg['link']['schedule'] = over
            self.schedule = self.cfg['link']['schedule']
            slots = (SlotClock(self.ids, 1.0 / float(self.cfg['link']['rc_hz']), time.monotonic())
                     if self.schedule == 'williams' else None)
            self.get_logger().info(f'link schedule: {self.schedule}' + (
                f' ({len(slots.rows)}-round Williams cycle, {slots.slot * 1e3:.1f} ms slots)' if slots else ''))
            for d in self.ids:
                entry = self.cfg['drones'][d]
                self.links[d] = PlutoLink(d, entry['ip'] or '127.0.0.1', entry['port'], self.cfg, log=self._link_log,
                                          slot_clock=slots)
            self.baro_pub, self.head_pub, self.tel_pub, self.time_pub = {}, {}, {}, {}
            for d in self.ids:
                self.baro_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/baro_sample', 10)
                self.head_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/imu_heading', 10)
                self.tel_pub[d] = self.create_publisher(String, f'/swarm/{d}/telemetry', 10)
                self.time_pub[d] = self.create_publisher(String, reply_topic(d), 20)
            self.status_pub = self.create_publisher(String, '/swarm/plant_status', 10)
            self.create_subscription(String, '/swarm/rc_candidates', self.on_rc, 20)
            self.create_subscription(String, '/swarm/arm_cmd', self.on_arm, 10)
            self.create_subscription(String, '/swarm/formation_status', self.on_formation, 10)
            self.create_subscription(String, PROBE_TOPIC, self.on_probe, 20)
            self.create_subscription(String, '/swarm/perception/detections', self.on_detections, 20)
            self.create_timer(1.0 / float(g('pump_hz')), self.pump)
            self.create_timer(1.0 / float(g('telemetry_hz')), self.telemetry_cb)
            self.create_timer(1.0 / float(g('status_hz')), self.status_cb)
            for link in self.links.values():
                link.start()
            acc = self.cfg['acc_calibration']
            self.acc_skipped = None
            if not acc['enabled']:
                self.acc_skipped = 'disabled in the hardware config (acc_calibration.enabled: false)'
            elif self.dry_run:
                self.acc_skipped = 'dry run: the drones are not touched'
            else:
                for d, link in self.links.items():
                    link.request_acc_calibration('bridge start')
                self.get_logger().info('accelerometer calibration requested for ' + ', '.join(self.links) +
                                       ': keep every drone still on the level floor until it reports DONE')
            if self.acc_skipped:
                self.get_logger().info(f'accelerometer calibration skipped: {self.acc_skipped}')
            where = ', '.join(f'{d}={self.cfg["drones"][d]["ip"]}:{self.cfg["drones"][d]["port"]}' for d in self.ids)
            self.get_logger().info(f'Pluto bridge: {len(self.ids)} drones ({where}), config {self.cfg["_path"]}')
            if self.dry_run:
                self.get_logger().warning('DRY RUN: drones are never armed and no stick commands are sent '
                                          '(start with dry_run:=false to fly)')
            else:
                self.get_logger().warning('LIVE: arm commands and RC WILL be sent to the drones. RC maps, signs and '
                                          'gains in hardware.yaml are uncalibrated until verified on one drone.')

        # ------------------------------------------------------------------ helpers
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _link_log(self, level, text):
            log = self.get_logger()
            (log.warning if level == 'warn' else log.info)(text)

        def _json(self, m):
            try:
                obj = json.loads(m.data)
            except (ValueError, TypeError):
                self.counts['bad_json'] += 1
                return None
            return obj if isinstance(obj, dict) else None

        # ------------------------------------------------------------------ inputs
        def on_formation(self, m):
            obj = self._json(m)
            if obj is not None:
                self.arbiter.on_formation_status(obj, time.monotonic())

        def on_rc(self, m):
            obj = self._json(m)
            if obj is None:
                return
            self.counts['rc_messages'] += 1
            for d, candidate in self.arbiter.accept(obj, time.monotonic()).items():
                try:
                    roll, pitch, throttle, yaw = map_candidate(candidate, self.cfg['rc'], self.cfg['drones'][d],
                                                               self.v_cell.get(d))
                except RcMapError:
                    self.counts['rc_map_errors'] += 1
                    continue
                self.counts['rc_mapped'] += 1
                if self.cfg['rc']['throttle']['mode'] == 'direct':
                    extra = self.boost.counts(d, throttle, self.armed_now.get(d, False), time.monotonic())
                    if self.armed_now.get(d, False):
                        extra += self.low_pack.counts(d)
                    if extra:
                        throttle = int(min(throttle + extra, throttle_max(self.cfg['rc'], self.cfg['drones'][d])))
                if self.dry_run:
                    self.rc_would_send[d] = [roll, pitch, throttle, yaw]
                elif not self.links[d].set_rc(roll, pitch, throttle, yaw):
                    self.counts['rc_not_armed'] += 1

        def on_arm(self, m):
            obj = self._json(m)
            if obj is None or not isinstance(obj.get('drones'), dict):
                return
            source, reason = str(obj.get('source', '?')), str(obj.get('reason', ''))
            for d, arm in obj['drones'].items():
                link = self.links.get(d)
                if link is None:
                    continue
                if arm:
                    if self.dry_run:
                        if not self.pretend_armed[d]:
                            self.get_logger().info(f'{d}: DRY RUN arm request from {source} (not sent)')
                        self.pretend_armed[d] = True
                    elif not link.arm(source):
                        self.counts['arm_refused_latched'] += 1
                        snap = link.snapshot()
                        why = (f'latched: {snap.latch_reason}' if snap.latch_reason else
                               f'accelerometer calibration {(snap.acc_cal or {}).get("state")}')
                        self.get_logger().warning(f'{d}: arm request refused, {why}', throttle_duration_sec=2.0)
                else:
                    if self.dry_run and self.pretend_armed[d]:
                        self.get_logger().info(f'{d}: DRY RUN disarm from {source}: {reason}')
                    self.pretend_armed[d] = False
                    link.disarm(f'{source}: {reason}')

        def on_probe(self, m):
            obj = self._json(m)
            try:
                seq = int(obj['seq'])
            except (TypeError, KeyError, ValueError):
                return
            self.pending_probes[seq] = (time.monotonic(), {d: self.links[d].reply_count() for d in self.ids})

        def on_detections(self, m):
            obj = self._json(m)
            if obj is None:
                return
            try:
                t_cap = float(obj['t_capture'])
            except (KeyError, TypeError, ValueError):
                return
            now = self.now()
            for det in obj.get('detections') or []:
                d = det.get('drone_id') if isinstance(det, dict) else None
                yaw = det.get('yaw') if isinstance(det, dict) else None
                if d in self.fusion and isinstance(yaw, (int, float)):
                    out = self.fusion[d].update_marker(float(yaw), t_cap, now)
                    if out is not None:
                        self.publish_heading(d, out[0], out[1])

        # ------------------------------------------------------------------ outputs
        def publish_heading(self, d, yaw, stamp):
            msg = Vector3Stamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = to_stamp(stamp)
            msg.vector.z = float(yaw)
            self.head_pub[d].publish(msg)
            self.yaw[d] = float(yaw)

        def pump(self):
            """Forward the samples the link threads collected, and answer clock-sync probes."""
            for d, link in self.links.items():
                for sample in link.pop_samples():
                    if sample[0] == 'baro':
                        _, wall, z, _vz = sample
                        if not math.isfinite(z):
                            continue
                        msg = Vector3Stamped()
                        msg.header.frame_id = 'map'
                        msg.header.stamp = to_stamp(wall - self.baro_lag)
                        msg.vector.x = float('nan')        # no vario channel is fused (v4 estimator contract)
                        msg.vector.y = self.baro_sigma
                        msg.vector.z = float(z)
                        self.baro_pub[d].publish(msg)
                    elif sample[0] == 'att':
                        _, wall, _roll, _pitch, heading_deg = sample
                        yaw = self.fusion[d].update_imu(heading_deg, wall - self.att_lag)
                        if yaw is not None:
                            self.publish_heading(d, yaw, wall - self.att_lag)
            if self.pending_probes:
                mono = time.monotonic()
                for seq in list(self.pending_probes):
                    sent, marks = self.pending_probes[seq]
                    for d in list(marks):
                        if self.links[d].reply_count() > marks[d]:     # the drone answered AFTER the probe
                            self.time_pub[d].publish(json_msg({'seq': seq, 'drone_id': d, 'drone_time_s': None}))
                            del marks[d]
                    if not marks or mono - sent > PROBE_EXPIRY_S:
                        del self.pending_probes[seq]

        def telemetry_cb(self):
            now = self.now()
            for d, link in self.links.items():
                s = link.snapshot()
                armed = self.pretend_armed[d] if self.dry_run else s.armed
                self.armed_now[d] = bool(armed)
                sent = list(s.sent)
                if s.voltage_v is not None and s.voltage_v > 0:            # smoothed per-cell voltage (tau ~3 s)
                    self.v_cell[d] = self.line_v.update(d, s.voltage_v / self.cells, bool(armed), now)   # F1
                low_pack = self.low_pack.update(
                    d, None if not s.voltage_v or s.voltage_v <= 0 else s.voltage_v / self.cells, bool(armed))
                hover_eff = None
                if self.cfg['rc']['throttle']['mode'] == 'direct':
                    try:
                        hover_eff = round(hover_throttle(self.cfg['drones'][d], self.v_cell.get(d)) + low_pack, 1)
                    except RcMapError:
                        hover_eff = None
                self.tel_pub[d].publish(json_msg({
                    'drone_id': d, 'stamp': now,
                    'roll': 0.0 if s.roll_rad is None else s.roll_rad,
                    'pitch': 0.0 if s.pitch_rad is None else s.pitch_rad,
                    'yaw': self.yaw.get(d, 0.0),
                    'attitude_valid': s.roll_rad is not None and (s.attitude_age_s or 0.0) < 0.5,
                    'armed': bool(armed), 'link_ok': bool(s.link_ok), 'connected': s.connected,
                    'link_rtt_s': s.rtt_s,
                    'battery_v_per_cell': None if s.voltage_v is None else s.voltage_v / self.cells,
                    'battery_percent': s.soc_percent,
                    # candidate order (roll, pitch, yaw, throttle) like the simulated plant, then the raw channels
                    'rc': [sent[0], sent[1], sent[3], sent[2]] if len(sent) >= 4 else None,
                    'rc_sent': sent or None,
                    'state': s.state, 'latch': s.latch_reason, 'fw_armed': s.fw_armed,
                    'baro_altitude_m': s.altitude_m, 'dry_run': self.dry_run,
                    'battery_v_per_cell_smoothed': self.v_cell.get(d), 'hover_throttle_eff': hover_eff,
                    'low_pack_counts': low_pack}))

        def status_cb(self):
            snaps = {d: link.snapshot() for d, link in self.links.items()}
            self.status_pub.publish(json_msg({
                'model': 'PLUTO_HARDWARE_BRIDGE (MSP over TCP)', 'dry_run': self.dry_run,
                'armed': {d: (self.pretend_armed[d] if self.dry_run else s.armed) for d, s in snaps.items()},
                'links_ok': {d: s.link_ok for d, s in snaps.items()},
                'all_links_ok': all(s.link_ok for s in snaps.values()),
                'rc_packets_sent': sum(s.packets_sent for s in snaps.values()),
                'rc_packets_lost': sum(s.send_errors for s in snaps.values()),
                'link_schedule': self.schedule,
                'hard_landings': [], 'touchdown_impact_speeds_m_s': {}, 'faults_injected': [],
                'counts': self.counts, 'rc_dropped': self.arbiter.dropped,
                'rc_would_send': self.rc_would_send if self.dry_run else None,
                'heading': {d: f.status() for d, f in self.fusion.items()},
                'acc_calibration': {d: (s.acc_cal or {'state': 'SKIPPED', 'ready': True,
                                                      'reason': self.acc_skipped or 'not requested'})
                                    for d, s in snaps.items()},
                'links': {d: {'state': s.state, 'connected': s.connected, 'link_ok': s.link_ok,
                              'latch': s.latch_reason, 'fw_armed': s.fw_armed, 'rtt_ms': None if s.rtt_s is None
                              else round(s.rtt_s * 1e3, 1), 'voltage_v': s.voltage_v, 'altitude_m': s.altitude_m,
                              'rc_age_s': None if s.rc_age_s is None else round(s.rc_age_s, 3),
                              'packets_sent': s.packets_sent, 'replies': s.replies, 'reconnects': s.reconnects,
                              'parse_errors': s.parse_errors, 'rc_rejected': s.rc_rejected,
                              'slot_late': s.slot_late, 'backlog_skips': s.backlog_skips,
                              'send_gap_p50_ms': s.send_gap_p50_ms,
                              'send_gap_max_ms': s.send_gap_max_ms,
                              'last_error': s.last_error, 'events': s.events[-5:]} for d, s in snaps.items()}}))
            mono = time.monotonic()
            if mono - self.last_summary > 5.0:
                self.last_summary = mono
                down = [d for d, s in snaps.items() if not s.link_ok]
                if down:
                    self.get_logger().warning('no link: ' + ', '.join(
                        f'{d} ({snaps[d].last_error or "no reply"})' for d in down))

        def shutdown(self):
            # every drone at once: one that is slow to stop must not delay the landing order of the others
            import threading
            threads = [threading.Thread(target=link.stop, kwargs={'action': self.shutdown_action}, daemon=True)
                       for link in self.links.values()]
            for t in threads:
                t.start()
            for t in threads:
                t.join(timeout=3.0)

    try:
        node = PlutoBridgeNode()
    except HardwareConfigError as exc:
        print(f'[pluto_bridge_node] {exc}', flush=True)
        rclpy.try_shutdown()
        raise SystemExit(2)
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):      # Ctrl+C or SIGTERM (docker stop)
        pass
    except Exception:
        if rclpy.ok():          # a callback failing only because the context is shutting down is not an error
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
