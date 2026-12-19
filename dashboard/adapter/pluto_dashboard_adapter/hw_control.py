"""Hardware RUN control of the dashboard (2026-12-05, tag hwrun, on request). Loaded ONLY when the hardware adapter is
started with --control (./dashboard.sh does); without it the hardware adapter stays read-only (tests/dashboard/
test_hw_readonly.py still checks the six read-only modules, this module is deliberately separate).

What the operator can do from the Live Demo tab:
  launch  ros2 launch swarm_v4 hardware_mission.launch.py drones:=m.. task:=.. wave_seconds:=.. dry_run:=..
          (dry_run:=false only with confirm == 'FLY'; refused while another hardware launch or a simulation runs, without
          the camera tracker, or for a real flight with a tracker older than TRACKER_MAX_AGE_S)
  land    the same message as ./operator.sh land (supervisor lands every drone), published on the hardware domain
  kill    ./kill.sh (direct TCP disarm of every drone + ROS kill; motors stop, the drones FALL)
  stop    SIGINT to THIS launch (like Ctrl-C). Refused while a drone is armed in a real flight unless force=True:
          stopping the launch mid-air cuts the drones' RC link.

The operator presses the buttons; this module never decides to fly by itself.
"""
from __future__ import annotations

import json
import os
import subprocess
import threading
import time

from . import repo
from .process import ACTIVE, RUNNING, STARTING, SimProcess

TASKS = ('line', 'circle', 'hover', 'line,circle', 'circle,line')
TRACKER_MAX_AGE_S = 20 * 60          # the tracker stops publishing after ~23-30 min -> restart before > 20
WAVE_RANGE_S = (5.0, 120.0)
FLY_WORD = 'FLY'
LAND_TOPIC = '/swarm/supervisor_request'


def _procs():
    """[(pid, cmdline)] of this machine's processes (from /proc; no shell)."""
    out = []
    for p in os.listdir('/proc'):
        if not p.isdigit():
            continue
        try:
            with open(f'/proc/{p}/cmdline', 'rb') as fh:
                cmd = fh.read().replace(b'\0', b' ').decode('utf-8', 'replace').strip()
        except OSError:
            continue
        if cmd:
            out.append((int(p), cmd))
    return out


def _uptime_s(pid: int):
    try:
        with open(f'/proc/{pid}/stat', encoding='utf-8') as fh:
            start_ticks = int(fh.read().rsplit(')', 1)[1].split()[19])
        with open('/proc/uptime', encoding='utf-8') as fh:
            up = float(fh.read().split()[0])
        return max(0.0, up - start_ticks / os.sysconf('SC_CLK_TCK'))
    except (OSError, ValueError, IndexError):
        return None


class LandPublisher:
    """One persistent publisher on the hardware domain (discovered long before it is needed)."""

    def __init__(self, domain_id: int):
        self.error = None
        self._pub = None
        try:
            import rclpy
            from std_msgs.msg import String
            self._String = String
            self._ctx = rclpy.Context()
            rclpy.init(context=self._ctx, domain_id=domain_id)
            self._node = rclpy.create_node('pluto_dashboard_operator', context=self._ctx,
                                           start_parameter_services=False)
            self._pub = self._node.create_publisher(String, LAND_TOPIC, 10)
        except Exception as e:  # noqa: BLE001
            self.error = f'land publisher unavailable: {e}'

    def land(self, reason: str) -> bool:
        if self._pub is None:
            return False
        msg = self._String()
        msg.data = json.dumps({'cmd': 'land', 'reason': reason})
        for _ in range(3):                                  # cheap insurance against a dropped first sample
            self._pub.publish(msg)
            time.sleep(0.05)
        return True

    def close(self):
        try:
            if self._pub is not None:
                import rclpy
                self._node.destroy_node()
                rclpy.shutdown(context=self._ctx)
        except Exception:  # noqa: BLE001
            pass


class HwControl:
    def __init__(self, domain_id: int, ingest, on_change=None, console_dir: str | None = None):
        self.domain_id = domain_id
        self.ingest = ingest
        self.console_dir = console_dir or os.path.join(repo.REPO_ROOT, 'logs', 'dashboard_hw')
        self.process = SimProcess(on_change=on_change or (lambda s: None), int_grace_s=20.0)
        self.land_pub = LandPublisher(domain_id)
        self.last_request = None
        self.actions = []                                   # [(wall, text)] operator actions, newest last
        self._lock = threading.Lock()
        self._msgs_at_start = 0
        threading.Thread(target=self._watch, name='hw-control-watch', daemon=True).start()

    # ------------------------------------------------------------------ checks
    def checks(self) -> dict:
        me = os.getpid()
        own = self.process.proc.pid if self.process.proc else None
        trackers, others, sims = [], [], []
        for pid, cmd in _procs():
            if pid == me:
                continue
            if 'd455f_aruco_tracker' in cmd and 'tracker_node' in cmd and '/opt/ros/' not in cmd.split(' ')[0] \
                    and 'ros2 run' not in cmd:
                trackers.append(pid)
            elif 'hardware_mission.launch.py' in cmd and 'ros2 launch' in cmd and pid != own:
                others.append(pid)
            elif 'v4_mission.launch.py' in cmd and 'ros2 launch' in cmd:
                sims.append(pid)
        ages = [a for a in (_uptime_s(p) for p in trackers) if a is not None]
        ros_ok, why = True, ''
        from shutil import which
        if which('ros2') is None:
            ros_ok, why = False, "'ros2' not on PATH: start the dashboard with ./dashboard.sh (it sources ROS)"
        return {'trackerRunning': bool(trackers), 'trackerAgeS': round(min(ages), 0) if ages else None,
                'trackerMaxAgeS': TRACKER_MAX_AGE_S, 'otherLaunchPids': others, 'simulationPids': sims,
                'launchAvailable': ros_ok, 'launchReason': why, 'landAvailable': self.land_pub.error is None,
                'landReason': self.land_pub.error}

    def flight_state(self):
        """(phase, armed drones, dry_run) from the live hardware data."""
        st = self.ingest.control_view()
        return st['phase'], st['armed'], st['dryRun']

    # ------------------------------------------------------------------ state for the page
    def state(self) -> dict:
        phase, armed, dry = self.flight_state()
        return {'process': self.process.snapshot(), 'request': self.last_request, 'checks': self.checks(),
                'flight': {'phase': phase, 'armed': armed, 'dryRun': dry},
                'actions': [{'wall': w, 'text': t} for w, t in self.actions[-8:]],
                'tasks': list(TASKS), 'waveRange': list(WAVE_RANGE_S), 'flyWord': FLY_WORD}

    def _act(self, text):
        with self._lock:
            self.actions.append((time.time(), text))
            del self.actions[:-50]

    # ------------------------------------------------------------------ launch
    def build(self, req: dict, known_markers: list) -> tuple[list, list, dict]:
        """(argv, errors, normalized request)."""
        errs = []
        markers = req.get('markers')
        if not isinstance(markers, list) or not markers:
            errs.append('pick at least one drone')
            markers = []
        try:
            markers = [int(m) for m in markers]
        except (TypeError, ValueError):
            errs.append('drones must be marker numbers')
            markers = []
        if len(set(markers)) != len(markers):
            errs.append('a drone is picked twice')
        if len(markers) > 4:
            errs.append('at most 4 drones')
        bad = [m for m in markers if m not in known_markers]
        if bad:
            errs.append(f'marker(s) {bad} not in hardware.yaml (known: {known_markers})')
        task = str(req.get('task') or '')
        if task not in TASKS:
            errs.append(f'task must be one of {", ".join(TASKS)}')
        elif task == 'hover' and len(markers) != 1:
            errs.append('hover is for ONE drone (line / circle need 2+)')
        elif task != 'hover' and len(markers) == 1:
            errs.append('one drone: use task hover (line / circle plan formations)')
        try:
            wave = float(req.get('waveSeconds', 18))
            if not WAVE_RANGE_S[0] <= wave <= WAVE_RANGE_S[1]:
                errs.append(f'wave seconds must be {WAVE_RANGE_S[0]:g}..{WAVE_RANGE_S[1]:g}')
        except (TypeError, ValueError):
            wave = 18.0
            errs.append('wave seconds must be a number')
        dry = req.get('dryRun', True) is not False             # anything but an explicit false = dry run
        if not dry and str(req.get('confirm', '')).strip().upper() != FLY_WORD:
            errs.append(f'real flight: type {FLY_WORD} to confirm')
        norm = {'markers': markers, 'task': task, 'waveSeconds': wave, 'dryRun': dry}
        argv = ['ros2', 'launch', 'swarm_v4', 'hardware_mission.launch.py',
                'drones:=' + ','.join(f'm{m}' for m in markers), f'task:={task}', f'wave_seconds:={wave:g}',
                f'dry_run:={"true" if dry else "false"}']            # dry_run LAST
        return argv, errs, norm

    def launch(self, req: dict, known_markers: list):
        argv, errs, norm = self.build(req if isinstance(req, dict) else {}, known_markers)
        if self.process.active():
            snap = self.process.snapshot()
            return 409, {'ok': False, 'errors': [f'a launch is already {snap["state"]}: press Stop (or Land) first']}
        c = self.checks()
        if not c['launchAvailable']:
            errs.append(c['launchReason'])
        if c['otherLaunchPids']:
            errs.append(f'another hardware launch is running (pid {c["otherLaunchPids"]}): stop it in its terminal first')
        if not c['trackerRunning']:
            errs.append('camera tracker is not running: start ./run_d455_tracker.sh and wait for TAPE ORIGIN SET')
        if not norm['dryRun']:
            if c['simulationPids']:
                errs.append(f'a simulation is running (pid {c["simulationPids"]}): stop it before a real flight')
            if c['trackerAgeS'] is not None and c['trackerAgeS'] > TRACKER_MAX_AGE_S:
                errs.append(f'camera tracker is {c["trackerAgeS"] / 60:.0f} min old (> {TRACKER_MAX_AGE_S // 60}): '
                            f'restart it before a real flight (it stops publishing after ~23-30 min)')
        if errs:
            return 400, {'ok': False, 'errors': errs}
        stamp = time.strftime('%Y%m%d_%H%M%S')
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain_id), PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
        self.last_request = {**norm, 'command': ' '.join(argv), 'stamp': stamp}
        self._msgs_at_start = self.ingest.messages
        self.process.start(f'hw_{stamp}', argv, env, repo.REPO_ROOT, os.path.join(self.console_dir, f'{stamp}.log'))
        if self.process.state in ACTIVE:
            self.process._set(self.process.state, 'launch started: connecting to the drones, preflight, '
                              'ACC calibration (do not touch the drones until ACC_CAL DONE)')
        self._act(('DRY RUN' if norm['dryRun'] else 'REAL FLIGHT') + ' started: ' + ' '.join(argv[4:]))
        return 200, {'ok': True, 'state': self.state()}

    # ------------------------------------------------------------------ operator actions
    def land(self):
        if self.land_pub.land('OPERATOR_LAND_DASHBOARD'):
            self._act('LAND requested (all drones)')
            return 200, {'ok': True}
        return 503, {'ok': False, 'errors': [self.land_pub.error or 'land not available',
                                             'use ./operator.sh land or ./kill.sh in a terminal']}

    def kill(self):
        script = os.path.join(repo.REPO_ROOT, 'kill.sh')
        os.makedirs(self.console_dir, exist_ok=True)
        log = open(os.path.join(self.console_dir, f'kill_{time.strftime("%Y%m%d_%H%M%S")}.log'), 'a', encoding='utf-8')
        try:
            subprocess.Popen(['bash', script], cwd=repo.REPO_ROOT, stdout=log, stderr=subprocess.STDOUT,
                             stdin=subprocess.DEVNULL, start_new_session=True,
                             env=dict(os.environ, ROS_DOMAIN_ID=str(self.domain_id)))
        except OSError as e:
            return 500, {'ok': False, 'errors': [f'could not run kill.sh: {e}', 'run ./kill.sh in a terminal NOW']}
        finally:
            log.close()
        self._act('KILL (kill.sh: disarm every drone)')
        return 200, {'ok': True}

    def stop(self, req: dict):
        if not self.process.active():
            return 409, {'ok': False, 'errors': ['no launch started from the dashboard is running']}
        phase, armed, dry = self.flight_state()
        force = isinstance(req, dict) and req.get('force') is True
        if armed and dry is False and not force:
            return 409, {'ok': False, 'needsForce': True,
                         'errors': [f'{", ".join(armed)} still armed (phase {phase}): press LAND and wait for the '
                                    f'touchdown disarm. Stopping now cuts the RC link of drones in the air.']}
        self.process.stop()
        self._act('STOP launch' + (' (forced while armed)' if armed and dry is False else ''))
        return 200, {'ok': True}

    # ------------------------------------------------------------------ process <- live data
    def _watch(self):
        while True:
            time.sleep(0.5)
            p = self.process
            if p.state not in ACTIVE:
                continue
            if p.state == STARTING and self.ingest.messages > self._msgs_at_start:
                with p._lock:
                    if p.state == STARTING:
                        p._set(RUNNING, 'hardware stack is publishing (watch preflight / ACC calibration below)')
            mv = self.ingest.control_view()
            fresh = (mv.get('missionRxWall') or 0) > (p.started_wall or 0)    # this launch's status, not an old run's
            if fresh and mv.get('phase') == 'DONE' and p.mission_end is None:
                p.note_mission_end(mv.get('outcome') or 'ENDED', mv.get('stopReason') or '')
                if p.state in ACTIVE:
                    p._set(p.state, f'mission ended: {mv.get("outcome")}. The launch keeps running: press Stop when '
                                    f'every drone is disarmed')

    def close(self):
        self.process.stop(wait=True)
        self.land_pub.close()

