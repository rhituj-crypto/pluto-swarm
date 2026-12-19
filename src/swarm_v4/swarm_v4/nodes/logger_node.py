#!/usr/bin/env python3
"""Per-run simulation recorder: one folder per run with human-readable text logs.

  <run_dir>/simulation_log.txt  header (config, SDF + propulsion numbers), timestamped EVENTS,
                                1 Hz SNAPSHOT lines, per-drone tables every 5 s, final SUMMARY
  <run_dir>/summary.txt         the SUMMARY block, rewritten every 5 s (survives crashes)
  <run_dir>/timeseries.csv      10 Hz: truth, reference, estimate, attitude per drone
  <run_dir>/console.log         full launch console (written by run_simulation.sh)
  <parent>/index.txt            one line per run, appended at shutdown

Truth (ground_truth) is used ONLY for logging/metrics, never for control.
"""
import csv
import json
import math
import os
import platform
import socket
import time
from collections import Counter, defaultdict
from dataclasses import asdict
from datetime import datetime

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String
from trajectory_msgs.msg import MultiDOFJointTrajectory

from .pluto_dynamics import FcParams, MotorParams, load_sdf_params

ARENA_HALF = 2.78          # controller min/max_xyz bound used as the "left the arena" test
FRESH_REF_S = 0.25


def main(args=None):
    rclpy.init(args=args)

    class LoggerNode(Node):
        def __init__(self):
            super().__init__('swarm_sim_logger')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('run_dir', ''),
                         ('config_json', '{}'), ('csv_hz', 10.0), ('snapshot_s', 1.0),
                         ('table_s', 5.0)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.n = len(self.ids)
            self.config = json.loads(g('config_json') or '{}')
            run_dir = g('run_dir')
            if not run_dir:
                stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
                run_dir = os.path.expanduser(f'~/swarm_sim_logs/run_{stamp}_{self.n}drones')
            self.run_dir = os.path.abspath(os.path.expanduser(run_dir))
            os.makedirs(self.run_dir, exist_ok=True)
            self.t0 = self.now()
            self.wall0 = datetime.now()

            self.log = open(os.path.join(self.run_dir, 'simulation_log.txt'), 'w', buffering=1)
            self.csv_f = open(os.path.join(self.run_dir, 'timeseries.csv'), 'w', newline='', buffering=1)
            self.csv = csv.writer(self.csv_f)
            head = ['t_s', 'phase', 'ctrl_status', 'min_sep_m', 'max_track_err_m']
            for d in self.ids:
                head += [f'{d}_{c}' for c in ('x', 'y', 'z', 'vx', 'vy', 'vz', 'roll_deg', 'pitch_deg',
                                              'yaw_deg', 'refx', 'refy', 'refz', 'err_m', 'est_err_m')]
            self.csv.writerow(head)

            # latest values
            self.gt, self.vel, self.rpy, self.est = {}, {}, {}, {}
            self.ref, self.ref_t = {}, -math.inf
            self.phase, self.phase_reason, self.phase_t0 = 'NO_STATUS', '', self.now()
            self.ctrl = ('NONE', '')
            self.metrics, self.plant, self.wind = {}, {}, np.zeros(3)
            self.health = {}
            # accumulators
            self.phase_stats = defaultdict(lambda: dict(n=0, err_sum=0.0, err_max=0.0, tilt_max=0.0,
                                                        sep_min=math.inf, t=0.0, first=None, last=None))
            self.phase_seq = []                    # (t, phase)
            self.ctrl_counts = Counter()
            self.ctrl_events = 0
            self.drone_err_max = {d: 0.0 for d in self.ids}
            self.drone_est_err_max = {d: 0.0 for d in self.ids}
            self.excursion_max = 0.0
            self.left_arena_t = None
            self.sep_min = math.inf
            self.sep_min_t = None
            self.err_max = 0.0
            self.tilt_max = 0.0
            self.tilt_event_t = -1e9
            self.hold_count = 0
            self.replan_msgs = 0
            self.start_pos = None
            self.last_sample_t = self.now()
            self.warned = set()
            self.final = False

            self._header()

            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/ground_truth',
                                         lambda m, d=d: self.on_gt(d, m), 10)
                self.create_subscription(Vector3Stamped, f'/swarm/{d}/ground_truth_rpy',
                                         lambda m, d=d: self.rpy.__setitem__(d, np.degrees([m.vector.x, m.vector.y, m.vector.z])), 10)
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, d=d: self.est.__setitem__(d, np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])), 10)
                self.create_subscription(String, f'/swarm/{d}/estimator_health',
                                         lambda m, d=d: self.on_health(d, m), 10)
            self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory', self.on_ref, 10)
            self.create_subscription(String, '/swarm/formation_status', self.on_phase, 10)
            # the v4 executive's own outcome (COMPLETED / FAULT_LANDING_COMPLETED / TIMEOUT ...): the v4 pipeline goes
            # WAVE -> LAND and never publishes a COMPLETE formation status (2026-12-06, tag reviewfix)
            self.mission_outcome = None
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.create_subscription(String, '/swarm/control_status', self.on_ctrl, 10)
            self.create_subscription(String, '/swarm/metrics', lambda m: self._j(m, 'metrics'), 10)
            self.create_subscription(String, '/swarm/plant_status', self.on_plant, 10)
            self.create_subscription(Vector3Stamped, '/swarm/wind',
                                     lambda m: setattr(self, 'wind', np.array([m.vector.x, m.vector.y, m.vector.z])), 10)

            self.create_timer(1.0 / float(g('csv_hz')), self.sample)
            self.create_timer(float(g('snapshot_s')), self.snapshot)
            self.create_timer(float(g('table_s')), self.table)
            self.create_timer(5.0, self.write_summary)
            self.get_logger().info(f'Run log directory: {self.run_dir}')

        # ------------------------------------------------------------ utils
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def t(self):
            n = self.now()
            if self.t0 <= 0.0 < n:      # use_sim_time: node started before the first /clock message (now()==0)
                self.t0 = n
                self.phase_t0 = n
            return n - self.t0

        def w(self, line=''):
            self.log.write(line + '\n')

        def event(self, kind, text):
            self.w(f'[t={self.t():8.2f}s {datetime.now().strftime("%H:%M:%S")}] {kind:<10} {text}')

        def _j(self, m, attr):
            try:
                setattr(self, attr, json.loads(m.data))
            except ValueError:
                pass

        def _header(self):
            sdf = load_sdf_params()
            mp, fp = MotorParams(), FcParams()
            w = self.w
            w('=' * 100)
            w('SWARM SIMULATION RUN LOG')
            w('=' * 100)
            w(f'run directory : {self.run_dir}')
            w(f'started       : {self.wall0.isoformat(timespec="seconds")}')
            w(f'host          : {socket.gethostname()}  python {platform.python_version()}  {platform.platform()}')
            w(f'drones        : {self.n}  {self.ids}')
            w('')
            w('-- launch configuration --')
            for k, v in sorted(self.config.items()):
                w(f'  {k:<24} = {v}')
            w('')
            w('-- Pluto 1.2 (Primus V5) model from SDF --')
            w(f'  source                 : {sdf.get("source")}')
            w(f'  mass                   : {sdf["mass"]*1000:.2f} g')
            J = np.asarray(sdf['J'])
            w(f'  inertia diag (kg m^2)  : Ixx {J[0,0]:.4e}  Iyy {J[1,1]:.4e}  Izz {J[2,2]:.4e}')
            w(f'  COM offset (mm)        : {np.round(1000*np.asarray(sdf.get("com_offset", np.zeros(3))), 3).tolist()}')
            w(f'  rotor hubs (m, vs COM) : {np.round(np.asarray(sdf["rotor_pos"]), 4).tolist()}')
            w(f'  ground clearance       : {sdf["ground_clearance_m"]*1000:.1f} mm   marker height {sdf["marker_height_m"]*1000:.1f} mm')
            w('-- ASSUMED propulsion / flight-controller defaults (not in SDF; launch overrides listed above) --')
            for k, v in asdict(mp).items():
                w(f'  motor.{k:<16} = {v}')
            for k, v in asdict(fp).items():
                w(f'  fc.{k:<19} = {v}')
            w('')
            w('-- column guide --')
            w('  SNAPSHOT: phase | ctrl status | max tracking err (truth vs planner ref) | min pairwise separation |')
            w('            max tilt | wind | motor saturation | physics tick ms | GCS(estimate) error')
            w('  EVENT kinds: PHASE (planner state change), CTRL (controller status change), HOLD, TILT, SAT, SEP, ARENA, HEALTH, NOTE')
            w('=' * 100)
            w('')

        # --------------------------------------------------------- callbacks
        def on_gt(self, d, m):
            p = m.pose.pose.position
            v = m.twist.twist.linear
            self.gt[d] = np.array([p.x, p.y, p.z])
            self.vel[d] = np.array([v.x, v.y, v.z])

        def on_health(self, d, m):
            try:
                h = json.loads(m.data)
            except ValueError:
                return
            old = self.health.get(d, {}).get('status')
            self.health[d] = h
            if h.get('status') != old and old is not None:
                self.event('HEALTH', f'{d} estimator {old} -> {h.get("status")}  flight_ready={h.get("flight_ready")}')

        def on_ref(self, m):
            if not m.points:
                return
            self.ref = {n: np.array([t.translation.x, t.translation.y, t.translation.z])
                        for n, t in zip(m.joint_names, m.points[0].transforms)}
            self.ref_t = self.now()

        def on_mission(self, m):
            try:
                out = json.loads(m.data).get('outcome')
            except (ValueError, AttributeError):
                return
            if out and out != 'RUNNING':
                self.mission_outcome = str(out)

        def on_phase(self, m):
            try:
                j = json.loads(m.data)
            except ValueError:
                return
            ph = str(j.get('status', 'INVALID'))
            info = j.get('info', {}) if isinstance(j.get('info'), dict) else {}
            reason = str(j.get('reason') or info.get('reason') or '')
            if ph != self.phase:
                dur = self.now() - self.phase_t0
                self.event('PHASE', f'{self.phase} -> {ph}  (after {dur:.2f}s)  {reason[:150]}')
                if ph == 'HOLD':
                    self.hold_count += 1
                    self.event('HOLD', f'safety hold #{self.hold_count}: {reason[:150]}')
                if ph == 'REPLAN_REQUIRED':
                    self.replan_msgs += 1
                self.phase, self.phase_t0 = ph, self.now()
                self.phase_seq.append((round(self.t(), 2), ph))
            self.phase_reason = reason
            if ph in ('RECOVERY', 'BLOCKED', 'REPLAN_REQUIRED') and info.get('warning_pairs') and \
                    ('wp', tuple(info['warning_pairs'])) not in self.warned:
                self.warned.add(('wp', tuple(info['warning_pairs'])))
                self.event('NOTE', f'planner warning pairs {info["warning_pairs"]} yield={info.get("yield_ids")} '
                                   f'max_nominal_tracking_error={info.get("max_nominal_tracking_error_m")}')

        def on_ctrl(self, m):
            try:
                j = json.loads(m.data)
            except ValueError:
                return
            key = (str(j.get('status')), str(j.get('reason') or ''))
            self.ctrl_counts[key] += 1
            if key != self.ctrl:
                self.ctrl_events += 1
                if self.ctrl_events <= 400:
                    self.event('CTRL', f'{self.ctrl[0]}/{self.ctrl[1] or "-"} -> {key[0]}/{key[1] or "-"}')
                elif self.ctrl_events == 401:
                    self.event('NOTE', 'further CTRL changes counted in summary only (event cap 400)')
                self.ctrl = key

        def on_plant(self, m):
            try:
                self.plant = json.loads(m.data)
            except ValueError:
                return
            sat = float(self.plant.get('motor_saturation_max', 0) or 0)
            if sat > 0.05 and self.t() - getattr(self, '_sat_t', -1e9) > 2.0:
                self._sat_t = self.t()
                self.event('SAT', f'motor saturation {sat:.2f} (mixer limiting authority)')
            if self.plant.get('on_ground'):
                if 'ground' not in self.warned:
                    self.warned.add('ground')
                    self.event('NOTE', f'{self.plant["on_ground"]} drone(s) on the ground')

        # ----------------------------------------------------------- sampling
        def metrics_now(self):
            have = [d for d in self.ids if d in self.gt]
            if len(have) < self.n:
                return None
            P = np.array([self.gt[d] for d in self.ids])
            sep = math.inf
            for i in range(self.n):
                for j in range(i + 1, self.n):
                    sep = min(sep, float(np.linalg.norm(P[i] - P[j])))
            if sep == math.inf:
                sep = float('nan')            # a single drone has no neighbour
            fresh = (self.now() - self.ref_t) < FRESH_REF_S and all(d in self.ref for d in self.ids)
            errs = {d: float(np.linalg.norm(self.gt[d] - self.ref[d])) if fresh else float('nan') for d in self.ids}
            est_errs = {d: float(np.linalg.norm(self.gt[d] - self.est[d])) if d in self.est else float('nan') for d in self.ids}
            tilt = {d: float(np.hypot(*self.rpy[d][:2])) if d in self.rpy else float('nan') for d in self.ids}
            return P, sep, errs, est_errs, tilt, fresh

        def sample(self):
            r = self.metrics_now()
            if r is None:
                return
            P, sep, errs, est_errs, tilt, fresh = r
            now = self.now()
            dt = min(0.5, now - self.last_sample_t)
            self.last_sample_t = now
            if self.start_pos is None:
                self.start_pos = P.copy()
            e_valid = [v for v in errs.values() if math.isfinite(v)]
            e_max = max(e_valid) if e_valid else float('nan')
            t_valid = [v for v in tilt.values() if math.isfinite(v)]
            t_max = max(t_valid) if t_valid else 0.0
            st = self.phase_stats[self.phase]
            st['n'] += 1
            st['t'] += dt
            st['first'] = st['first'] if st['first'] is not None else round(self.t(), 2)
            st['last'] = round(self.t(), 2)
            st['sep_min'] = min(st['sep_min'], sep)
            st['tilt_max'] = max(st['tilt_max'], t_max)
            if e_valid:
                st['err_sum'] += e_max
                st['err_max'] = max(st['err_max'], e_max)
                self.err_max = max(self.err_max, e_max)
            for d in self.ids:
                if math.isfinite(errs[d]):
                    self.drone_err_max[d] = max(self.drone_err_max[d], errs[d])
                if math.isfinite(est_errs[d]):
                    self.drone_est_err_max[d] = max(self.drone_est_err_max[d], est_errs[d])
            if sep < self.sep_min:
                self.sep_min, self.sep_min_t = sep, round(self.t(), 2)
                if sep < 0.45 and self.t() - getattr(self, '_sep_ev', -1e9) > 1.0:
                    self._sep_ev = self.t()
                    self.event('SEP', f'closest approach {sep:.3f} m in phase {self.phase}')
            self.tilt_max = max(self.tilt_max, t_max)
            if t_max > 10.0 and self.t() - self.tilt_event_t > 2.0:
                self.tilt_event_t = self.t()
                self.event('TILT', f'max tilt {t_max:.1f} deg')
            exc = float(np.abs(P[:, :2]).max())
            self.excursion_max = max(self.excursion_max, exc)
            if exc > ARENA_HALF and self.left_arena_t is None:
                self.left_arena_t = round(self.t(), 2)
                bad = [d for i, d in enumerate(self.ids) if np.abs(P[i, :2]).max() > ARENA_HALF]
                self.event('ARENA', f'{bad} left the +/-{ARENA_HALF} m arena (phase {self.phase})')

            row = [f'{self.t():.3f}', self.phase, f'{self.ctrl[0]}/{self.ctrl[1]}', f'{sep:.4f}',
                   f'{e_max:.4f}' if e_valid else '']
            for i, d in enumerate(self.ids):
                v = self.vel.get(d, np.zeros(3))
                a = self.rpy.get(d, np.full(3, np.nan))
                rf = self.ref.get(d, np.full(3, np.nan)) if fresh else np.full(3, np.nan)
                row += [f'{P[i,0]:.4f}', f'{P[i,1]:.4f}', f'{P[i,2]:.4f}', f'{v[0]:.4f}', f'{v[1]:.4f}', f'{v[2]:.4f}',
                        f'{a[0]:.3f}', f'{a[1]:.3f}', f'{a[2]:.3f}', f'{rf[0]:.4f}', f'{rf[1]:.4f}', f'{rf[2]:.4f}',
                        f'{errs[d]:.4f}', f'{est_errs[d]:.4f}']
            self.csv.writerow(row)

        def snapshot(self):
            r = self.metrics_now()
            if r is None:
                self.w(f'[t={self.t():8.2f}s] SNAPSHOT waiting for ground truth from all {self.n} drones')
                return
            P, sep, errs, est_errs, tilt, fresh = r
            e = [v for v in errs.values() if math.isfinite(v)]
            tl = [v for v in tilt.values() if math.isfinite(v)]
            est = [v for v in est_errs.values() if math.isfinite(v)]
            pl = self.plant
            self.w(f'[t={self.t():8.2f}s {datetime.now().strftime("%H:%M:%S")}] SNAPSHOT '
                   f'phase={self.phase:<15} ctrl={self.ctrl[0]}/{self.ctrl[1] or "-":<24.24} '
                   f'err_max={max(e) if e else float("nan"):.3f}m  min_sep={sep:.3f}m  tilt_max={max(tl) if tl else 0:.1f}deg  '
                   f'wind=({self.wind[0]:+.2f},{self.wind[1]:+.2f})  sat={pl.get("motor_saturation_max", 0)}  '
                   f'phys_ms_p99={pl.get("physics_tick_ms_p99", "-")}  gcs_err_max={max(est) if est else float("nan"):.3f}m')

        def table(self):
            r = self.metrics_now()
            if r is None:
                return
            P, sep, errs, est_errs, tilt, fresh = r
            self.w(f'    per-drone @ t={self.t():.1f}s (phase {self.phase}, ref {"fresh" if fresh else "none/stale"})')
            self.w('    id   pos(x,y,z) m              vel(m/s)                 rpy(deg)               ref err(m)  gcs err(m)')
            for i, d in enumerate(self.ids):
                v = self.vel.get(d, np.zeros(3))
                a = self.rpy.get(d, np.full(3, np.nan))
                self.w(f'    {d:<4} ({P[i,0]:+7.3f},{P[i,1]:+7.3f},{P[i,2]:+6.3f})  '
                       f'({v[0]:+6.3f},{v[1]:+6.3f},{v[2]:+6.3f})  ({a[0]:+5.1f},{a[1]:+5.1f},{a[2]:+6.1f})  '
                       f'{errs[d]:8.3f}    {est_errs[d]:8.3f}')

        # ------------------------------------------------------------ summary
        def verdict(self):
            seen = {p for _, p in self.phase_seq}
            flags = []
            if self.left_arena_t is not None:
                flags.append('LEFT_ARENA')
            if self.sep_min < 0.30:
                flags.append('NEAR_COLLISION(<0.30m)')
            if self.hold_count:
                flags.append(f'HOLD_USED({self.hold_count})')
            if self.phase_stats.get('REPLAN_REQUIRED', {}).get('n') or self.replan_msgs:
                flags.append('REPLAN_REQUIRED_SEEN')
            if self.mission_outcome and self.mission_outcome != 'COMPLETED':
                flags.append(f'OUTCOME_{self.mission_outcome}')
            if ('COMPLETE' in seen or self.mission_outcome == 'COMPLETED') and self.left_arena_t is None:
                base = 'MISSION_COMPLETED'
            elif 'WAVE' in seen:
                base = 'REACHED_WAVE_NOT_COMPLETED'
            elif 'ACQUIRE' in seen:
                base = 'NEVER_REACHED_WAVE'
            else:
                base = 'NEVER_STARTED'
            return base, flags

        def summary_text(self, final=False):
            base, flags = self.verdict()
            L = []
            L.append('=' * 100)
            L.append('SUMMARY' + (' (FINAL)' if final else ' (running snapshot)'))
            L.append('=' * 100)
            L.append(f'duration            : {self.t():.1f} s     drones: {self.n}     task/config: '
                     f'{self.config.get("task")} / wind={self.config.get("enable_wind")} gust={self.config.get("wind_gust_amp")}')
            L.append(f'VERDICT             : {base}   flags: {", ".join(flags) if flags else "none"}')
            L.append(f'final phase         : {self.phase}   last controller state: {self.ctrl[0]}/{self.ctrl[1] or "-"}')
            L.append(f'max tracking error  : {self.err_max:.3f} m      closest approach: {self.sep_min:.3f} m'
                     f'{" at t=%.1fs" % self.sep_min_t if self.sep_min_t is not None else ""}')
            L.append(f'max tilt            : {self.tilt_max:.1f} deg   max |xy| excursion: {self.excursion_max:.2f} m '
                     f'(arena +/-{ARENA_HALF} m){"  LEFT at t=%ss" % self.left_arena_t if self.left_arena_t else ""}')
            L.append(f'safety HOLD entries : {self.hold_count}      REPLAN_REQUIRED seen: {self.replan_msgs}')
            L.append(f'plant               : {json.dumps(self.plant)}')
            L.append(f'last metrics        : {json.dumps({k: self.metrics.get(k) for k in ("phase", "tracking_rmse_m", "max_position_error_m", "gcs_rmse_m", "minimum_true_separation_m")})}')
            L.append('')
            L.append('phase timeline (t seconds):')
            L.append('  ' + ' -> '.join(f'{p}@{t}' for t, p in self.phase_seq) if self.phase_seq else '  (none)')
            L.append('')
            L.append(f'{"phase":<16}{"samples":>8}{"time_s":>9}{"err_mean":>10}{"err_max":>9}{"tilt_max":>10}{"min_sep":>9}')
            for ph, s in self.phase_stats.items():
                mean = s['err_sum'] / s['n'] if s['n'] else float('nan')
                L.append(f'{ph:<16}{s["n"]:>8}{s["t"]:>9.1f}{mean:>10.3f}{s["err_max"]:>9.3f}{s["tilt_max"]:>10.1f}{s["sep_min"]:>9.3f}')
            L.append('')
            L.append('per-drone maxima:  ' + '   '.join(
                f'{d}: track {self.drone_err_max[d]:.3f} m, gcs {self.drone_est_err_max[d]:.3f} m' for d in self.ids))
            L.append('')
            L.append('controller status counts (messages, ~50 Hz):')
            for (s, r), c in self.ctrl_counts.most_common(15):
                L.append(f'  {c:>7}  {s}/{r or "-"}')
            L.append('=' * 100)
            return '\n'.join(L)

        def write_summary(self, final=False):
            txt = self.summary_text(final)
            with open(os.path.join(self.run_dir, 'summary.txt'), 'w') as f:
                f.write(txt + '\n')
            return txt

        def finish(self):
            if self.final:
                return
            self.final = True
            try:
                txt = self.write_summary(final=True)
                self.w('')
                self.w(txt)
                base, flags = self.verdict()
                idx = os.path.join(os.path.dirname(self.run_dir), 'index.txt')
                with open(idx, 'a') as f:
                    f.write(f'{self.wall0.strftime("%Y-%m-%d %H:%M:%S")} | {os.path.basename(self.run_dir)} | '
                            f'{self.n} drones {self.config.get("task")} wind={self.config.get("enable_wind")} '
                            f'gust={self.config.get("wind_gust_amp")} sim={self.config.get("simulator")} | '
                            f'{self.t():.0f}s | {base} {",".join(flags)} | err_max {self.err_max:.3f} m | '
                            f'min_sep {self.sep_min:.3f} m | holds {self.hold_count}\n')
            finally:
                self.log.close()
                self.csv_f.close()

    node = LoggerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.finish()
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
