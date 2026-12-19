"""The adapter's process handling: states, failure details, and Stop touching only its own process."""
import subprocess
import sys
import threading
import time

from pluto_dashboard_adapter.process import COMPLETED, FAILED, RUNNING, STARTING, STOPPED, SimProcess, child_env

PY = sys.executable


def wait_for(cond, timeout=20.0):
    t = time.time()
    while time.time() - t < timeout:
        if cond():
            return True
        time.sleep(0.05)
    return False


def make():
    seen = []
    ev = threading.Event()
    p = SimProcess(on_change=lambda s: (seen.append(s['state']), ev.set()), int_grace_s=3, term_grace_s=2)
    return p, seen


def test_completed_after_mission_end():
    p, seen = make()
    p.start('r', [PY, '-c', 'import time; print("hi", flush=True); time.sleep(1)'], child_env(88, True), '.')
    assert p.state == STARTING
    p.note_ros_activity()
    assert p.state == RUNNING
    p.note_mission_end('COMPLETED', None)
    assert wait_for(lambda: p.state == COMPLETED)
    assert 'COMPLETED' in p.detail and p.exit_code == 0
    assert seen[0] == STARTING and seen[-1] == COMPLETED


def test_exit_before_mission_end_is_failed_with_the_error_line():
    p, _ = make()
    p.start('r', [PY, '-c', 'import sys; print("[ERROR] [v4_plant_node]: boom", flush=True); sys.exit(3)'],
            child_env(88, True), '.')
    assert wait_for(lambda: p.state == FAILED)
    assert 'code 3' in p.detail and 'boom' in p.detail


def test_preflight_rejection_is_failed():
    p, _ = make()
    p.start('r', [PY, '-c', 'pass'], child_env(88, True), '.')
    p.note_mission_end('PREFLIGHT_REJECTED', 'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_60S')
    assert wait_for(lambda: p.state == FAILED)
    assert 'PREFLIGHT_REJECTED' in p.detail


def test_missing_executable_is_failed_not_raised():
    p, _ = make()
    p.start('r', ['definitely-not-ros2-xyz'], child_env(88, True), '.')
    assert p.state == FAILED and 'could not start' in p.detail


def test_stop_kills_only_its_own_run_and_second_start_is_refused():
    other = subprocess.Popen([PY, '-c', 'import time; time.sleep(60)'])       # an unrelated process
    try:
        p, _ = make()
        child = 'import subprocess,sys,time; subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); time.sleep(60)'
        p.start('r', [PY, '-c', child], child_env(88, True), '.')
        try:
            p.start('r2', [PY, '-c', 'pass'], child_env(88, True), '.')
            raise AssertionError('second start should be refused')
        except RuntimeError as e:
            assert 'already' in str(e)
        assert p.stop()
        assert wait_for(lambda: p.state == STOPPED, 30)
        assert 'stopped by user' in p.detail
        assert other.poll() is None                                          # untouched
        assert not p.stop()                                                  # nothing left to stop
    finally:
        other.kill()


def test_stop_wait_returns_only_after_the_run_has_exited():
    """Adapter shutdown uses stop(wait=True): the escalation must not depend on a thread that dies with the adapter."""
    p, _ = make()
    p.start('r', [PY, '-c', 'import time; time.sleep(60)'], child_env(88, True), '.')
    assert wait_for(lambda: p.proc is not None)
    proc = p.proc
    assert p.stop(wait=True)
    assert proc.poll() is not None
    assert wait_for(lambda: p.state == STOPPED, 10)


def test_child_env_isolates_the_domain():
    env = child_env(88, True)
    assert env['ROS_DOMAIN_ID'] == '88' and env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
