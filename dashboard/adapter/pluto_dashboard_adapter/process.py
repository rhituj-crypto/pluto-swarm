"""The one simulation process this adapter starts: launch, track, stop. Never touches any other process.

States: idle -> starting -> running -> completed | stopped | failed
  starting   process spawned, no simulator data yet (first start may calibrate the camera for ~2 min)
  running    the simulator publishes (/clock or mission status seen)
  completed  the launch ended after MISSION_END (detail carries the mission outcome)
  stopped    the user pressed Stop
  failed     the launch could not start, exited before MISSION_END, or the mission refused to start

Stop: SIGINT to the launch process only (ros2 launch shuts its nodes down cleanly), then SIGTERM and SIGKILL to the
launch's OWN process group (it is started in a new session, so the group holds only this run's nodes and workers).
Unlike run_v4_mission.sh this never pkills by node name, so other simulations or a live flight are never affected.
"""
from __future__ import annotations

import collections
import os
import re
import signal
import subprocess
import sys
import threading
import time

IDLE, STARTING, RUNNING, COMPLETED, STOPPED, FAILED = 'idle', 'starting', 'running', 'completed', 'stopped', 'failed'
ACTIVE = (STARTING, RUNNING)
OK_OUTCOMES = ('COMPLETED', 'FAULT_LANDING_COMPLETED', 'TIMEOUT', 'ENDED')
_ERR = re.compile(r'(\[ERROR\]|Traceback|Error:|Exception|error:|exited with code [1-9]|process has died)', re.I)
POSIX = os.name == 'posix'


class SimProcess:
    def __init__(self, on_change=None, tail_lines: int = 200, int_grace_s: float = 15.0, term_grace_s: float = 5.0):
        self._lock = threading.RLock()
        self._on_change = on_change or (lambda snap: None)
        self._tail = collections.deque(maxlen=tail_lines)
        self._int_grace, self._term_grace = int_grace_s, term_grace_s
        self._reset()

    def _reset(self):
        self.state = IDLE
        self.detail = ''
        self.run_id = None
        self.proc = None
        self.pgid = None
        self.started_wall = None
        self.ended_wall = None
        self.exit_code = None
        self.stop_requested = False
        self.mission_end = None            # (outcome, reason) once MISSION_END / phase DONE is seen
        self.argv = []
        self._tail.clear()

    # ------------------------------------------------------------------ queries
    def active(self) -> bool:
        with self._lock:
            return self.state in ACTIVE

    def snapshot(self) -> dict:
        with self._lock:
            return {'state': self.state, 'detail': self.detail, 'runId': self.run_id,
                    'pid': self.proc.pid if self.proc else None, 'startedWall': self.started_wall,
                    'endedWall': self.ended_wall, 'exitCode': self.exit_code,
                    'missionOutcome': self.mission_end[0] if self.mission_end else None,
                    'command': ' '.join(self.argv), 'consoleTail': list(self._tail)[-25:]}

    def _set(self, state, detail):
        self.state, self.detail = state, detail
        snap = self.snapshot()
        self._on_change(snap)

    # ------------------------------------------------------------------ control
    def start(self, run_id: str, argv: list, env: dict, cwd: str, console_path: str | None = None):
        with self._lock:
            if self.state in ACTIVE:
                raise RuntimeError(f'a simulation is already {self.state} (run {self.run_id}); stop it first')
            self._reset()
            self.run_id, self.argv, self.started_wall = run_id, list(argv), time.time()
            kw = {'start_new_session': True} if POSIX else {'creationflags': subprocess.CREATE_NEW_PROCESS_GROUP}
            try:
                if console_path:
                    os.makedirs(os.path.dirname(console_path), exist_ok=True)
                self.proc = subprocess.Popen(argv, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                             stdin=subprocess.DEVNULL, text=True, bufsize=1, errors='replace', **kw)
            except OSError as e:
                self.ended_wall = time.time()
                self._set(FAILED, f'could not start {argv[0]}: {e}')
                return
            self.pgid = self.proc.pid if POSIX else None
            self._set(STARTING, 'launch started; waiting for the simulator (first start calibrates the camera, ~2 min)')
        threading.Thread(target=self._read, args=(self.proc, console_path), daemon=True).start()
        threading.Thread(target=self._wait, args=(self.proc,), daemon=True).start()

    def note_ros_activity(self):
        with self._lock:
            if self.state == STARTING:
                self._set(RUNNING, 'simulator is publishing')

    def note_mission_end(self, outcome: str, reason: str | None):
        with self._lock:
            if self.state in ACTIVE and self.mission_end is None:
                self.mission_end = (outcome or 'ENDED', reason or '')
                self._set(RUNNING, f'mission ended: {self.mission_end[0]} {self.mission_end[1]}'.strip()
                          + '; the launch shuts down by itself')

    def stop(self, wait: bool = False) -> bool:
        """Stop this adapter's simulation. Returns False when nothing was running.
        wait=True runs the whole SIGINT -> SIGTERM -> SIGKILL sequence before returning (adapter shutdown)."""
        with self._lock:
            proc = self.proc
            if proc is None or self.state not in ACTIVE:
                return False
            self.stop_requested = True
            self._set(self.state, 'stopping...')
        if wait:
            self._terminate(proc)
        else:
            threading.Thread(target=self._terminate, args=(proc,), daemon=True).start()
        return True

    def _terminate(self, proc):
        if POSIX:
            try:
                os.kill(proc.pid, signal.SIGINT)                 # the launch process only
            except ProcessLookupError:
                pass
            if self._wait_exit(proc, self._int_grace):
                self._kill_group(signal.SIGKILL)                   # leftovers of this run only
                return
            self._kill_group(signal.SIGTERM)
            if not self._wait_exit(proc, self._term_grace):
                self._kill_group(signal.SIGKILL)
        else:  # Windows (tests only: ros2 launch runs on Linux): kill this process tree, nothing else
            try:
                proc.send_signal(signal.CTRL_BREAK_EVENT)
            except (OSError, ValueError):
                pass
            if not self._wait_exit(proc, 3.0):
                subprocess.run(['taskkill', '/T', '/F', '/PID', str(proc.pid)], capture_output=True)

    def _kill_group(self, sig):
        if self.pgid is None:
            return
        try:
            os.killpg(self.pgid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    @staticmethod
    def _wait_exit(proc, timeout):
        try:
            proc.wait(timeout=timeout)
            return True
        except subprocess.TimeoutExpired:
            return False

    # ------------------------------------------------------------------ threads
    def _read(self, proc, console_path):
        fh = open(console_path, 'a', encoding='utf-8') if console_path else None
        try:
            for line in proc.stdout:
                line = line.rstrip('\n')
                with self._lock:
                    self._tail.append(line)
                if fh:
                    fh.write(line + '\n')
                    fh.flush()
        finally:
            if fh:
                fh.close()

    def _wait(self, proc):
        code = proc.wait()
        if POSIX:
            time.sleep(0.3)
            self._kill_group(signal.SIGKILL)       # no orphaned render workers of THIS run
        with self._lock:
            if proc is not self.proc:
                return
            self.exit_code, self.ended_wall = code, time.time()
            took = f'{self.ended_wall - self.started_wall:.0f} s'
            if self.stop_requested:
                self._set(STOPPED, f'stopped by user after {took} (exit code {code})')
            elif self.mission_end is not None:
                outcome, reason = self.mission_end
                if outcome in OK_OUTCOMES:
                    self._set(COMPLETED, f'mission outcome {outcome}{" (" + reason + ")" if reason else ""}; {took}')
                else:
                    self._set(FAILED, f'mission outcome {outcome}: {reason or "see console"}')
            else:
                errs = [ln for ln in self._tail if _ERR.search(ln)][-6:]
                hint = ' | '.join(errs) if errs else (list(self._tail)[-1] if self._tail else 'no output')
                self._set(FAILED, f'launch exited with code {code} before the mission ended after {took}: {hint}')


def child_env(domain_id: int, localhost_only: bool) -> dict:
    """Environment of the launched simulation: its own ROS domain, unbuffered output, and (default) discovery kept on
    this machine so the simulator can never reach a drone network."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain_id)
    env['PYTHONUNBUFFERED'] = '1'
    env['RCUTILS_COLORIZED_OUTPUT'] = '0'
    if localhost_only:
        env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    return env


def python_exe() -> str:
    return sys.executable
