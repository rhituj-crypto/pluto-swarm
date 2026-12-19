"""One TCP/MSP link to one Pluto: RC stream, telemetry polling, arming, dead-man, automatic reconnect.

Each PlutoLink owns ONE thread and ONE socket (nothing else touches the socket). The thread
  * sends MSP_SET_RAW_RC at `rc_hz` plus the telemetry requests that are due,
  * reads and decodes the replies between two sends (select, never a blocking read),
  * reconnects by itself after any socket error.

What is sent each tick is decided by a small state machine (see `_channels`):

  DISARMED       sticks neutral, throttle low, ARM switch off
  ARMING         sticks neutral, throttle low, ARM switch on, for `arm_hold_s` (the firmware arms only with the
                 throttle low; after that its motors stay at idle until the throttle first rises above 1500)
  ARMED_IDLE     armed, no RC candidate received yet: same sticks as ARMING (disarms after `idle_disarm_s`)
  FLYING         the latest RC candidate, as long as it is younger than `deadman.hold_after_s`
  DEADMAN_HOLD   candidates stopped: level sticks, throttle `hold_throttle` (recoverable)
  DEADMAN_LAND   still no candidates after `deadman.land_after_s`: firmware LAND command + level sticks; latched
                 until the drone is disarmed and armed again

A disarm that we did not command (crash detection, firmware failsafe, pilot) or an ARM the firmware refuses is
latched too: `arm()` is ignored until `disarm()` has been called. The bridge never re-arms a drone on its own.

Accelerometer calibration (`request_acc_calibration`, done by the bridge before every live run), on the ground only:

  WAIT_STILL  connected, firmware reports DISARMED, roll/pitch steady for `still_s` and below `max_tilt_deg`
  RUNNING     MSP_ACC_CALIBRATION sent; the firmware averages ~3.5 s of samples and saves the new zero (`run_s`)
  SETTLING    roll/pitch must settle within `max_residual_deg` of 0 (proof that it took and nothing moved)
  DONE / FAILED   (a failed check is retried up to `max_attempts` in total)

`arm()` is refused while a calibration is in progress (the firmware itself refuses to arm then).

Time: sample stamps use `clock()` (wall clock, the same clock as the ROS system clock); every timeout uses
time.monotonic().
"""
from __future__ import annotations

import fcntl
import select
import socket
import struct
import termios
import threading
import time
from collections import deque
from dataclasses import dataclass, field

from . import pluto_msp as msp

DISCONNECTED = 'DISCONNECTED'
DISARMED = 'DISARMED'
ARMING = 'ARMING'
ARMED_IDLE = 'ARMED_IDLE'
FLYING = 'FLYING'
DEADMAN_HOLD = 'DEADMAN_HOLD'
DEADMAN_LAND = 'DEADMAN_LAND'

ACC_WAIT_STILL = 'WAIT_STILL'
ACC_RUNNING = 'RUNNING'
ACC_SETTLING = 'SETTLING'
ACC_DONE = 'DONE'
ACC_FAILED = 'FAILED'
ACC_BUSY = (ACC_WAIT_STILL, ACC_RUNNING, ACC_SETTLING)
ACC_DEFAULTS = {'max_tilt_deg': 6.0, 'still_s': 1.0, 'max_wobble_deg': 0.6, 'run_s': 4.0, 'settle_max_s': 8.0,
                'max_residual_deg': 1.0, 'max_attempts': 2}


@dataclass
class LinkSnapshot:
    """Thread-safe copy of the link state (what the bridge publishes)."""
    drone_id: str
    connected: bool = False
    link_ok: bool = False
    state: str = DISARMED
    want_armed: bool = False
    fw_armed: bool | None = None       # firmware's own ARMED flag (None = never reported)
    armed: bool = False                # what telemetry reports as armed
    latch_reason: str | None = None
    roll_rad: float | None = None
    pitch_rad: float | None = None
    heading_deg: float | None = None
    attitude_age_s: float | None = None
    altitude_m: float | None = None
    voltage_v: float | None = None
    soc_percent: int | None = None
    rtt_s: float | None = None
    rc_age_s: float | None = None
    sent: tuple = ()                   # last channels sent: roll, pitch, throttle, yaw, aux1..aux4
    packets_sent: int = 0
    replies: int = 0
    reconnects: int = 0
    parse_errors: int = 0
    send_errors: int = 0
    rc_rejected: int = 0
    schedule: str = 'free'             # link.schedule of this link ('free' or 'williams')
    slot_late: int = 0                 # williams: sends more than SLOT_LATE_S after their slot
    backlog_skips: int = 0             # frames not sent because the socket still held max_backlog_bytes (tag backlog)
    send_gap_p50_ms: float | None = None   # gaps between this link's last ~250 sends
    send_gap_max_ms: float | None = None
    last_error: str | None = None
    events: list = field(default_factory=list)
    box_flags: int | None = None       # MSP_STATUS active boxes (bit 0 = ARM; others = flight modes)
    flight_flags: int | None = None
    acc_cal: dict | None = None        # accelerometer calibration status (None = never requested)


class PlutoLink:
    SLOT_LATE_S = 0.002

    def __init__(self, drone_id: str, host: str, port: int, cfg: dict, clock=time.time, log=None, slot_clock=None):
        self.drone_id = drone_id
        self.host, self.port = str(host), int(port)
        self.cfg = cfg
        self.clock = clock
        self.log = log or (lambda level, text: None)
        link, rc, arming, dead = cfg['link'], cfg['rc'], cfg['arming'], cfg['deadman']
        self.period = 1.0 / float(link['rc_hz'])
        # 2026-12-01: optional shared send-slot timetable (link_schedule.SlotClock, link.schedule: williams).
        # None = free running (the default). It only moves the send times; a late send is never held back.
        self.slot_clock = slot_clock
        self._send_ts = deque(maxlen=251)     # monotonic times of the latest sends (send-gap statistics)
        self.poll = [[msp.MSP_ATTITUDE, 1.0 / float(link['attitude_hz']), 0.0],
                     [msp.MSP_ALTITUDE, 1.0 / float(link['altitude_hz']), 0.0],
                     [msp.MSP_STATUS, 1.0 / float(link['status_hz']), 0.0],
                     [msp.MSP_ANALOG, 1.0 / float(link['analog_hz']), 0.0]]
        self.connect_timeout = float(link['connect_timeout_s'])
        self.reconnect_s = float(link['reconnect_s'])
        self.send_timeout = float(link['send_timeout_s'])
        self.link_ok_timeout = float(link['link_ok_timeout_s'])
        # 2026-12-04 (tag backlog, on request): during a Wi-Fi stall TCP queues every 20 ms frame and delivers them late in
        # a burst. With max_backlog_bytes > 0 a tick is SKIPPED while the socket still holds more than that many unsent /
        # unacknowledged bytes, so after the stall the drone gets the newest sticks at once (0 = off, old behaviour).
        self.max_backlog = int(link.get('max_backlog_bytes', 0) or 0)
        self.aux = (int(rc['aux1']), int(rc['aux2']), int(rc['aux3']))
        self.arm_value, self.disarm_value = int(rc['arm_value']), int(rc['disarm_value'])
        self.idle_throttle = int(rc['idle_throttle'])
        self.arm_hold = float(arming['arm_hold_s'])
        self.confirm_timeout = float(arming['confirm_timeout_s'])
        self.external_disarm = float(arming['external_disarm_s'])
        self.idle_disarm = float(arming['idle_disarm_s'])
        self.use_status = arming['armed_source'] == 'status'
        self.hold_after = float(dead['hold_after_s'])
        self.land_after = float(dead['land_after_s'])
        self.hold_throttle = int(dead['hold_throttle'])
        self.land_timeout = float(dead['land_timeout_s'])
        self.use_land_command = bool(dead['use_land_command'])
        self.roll_sign = float(cfg['telemetry']['roll_sign'])
        self.pitch_sign = float(cfg['telemetry']['pitch_sign'])

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._sock = None
        self._parser = msp.FrameParser()
        self._samples = deque(maxlen=400)     # ('att'|'baro', wall time, ...) for the bridge to publish
        self._events = deque(maxlen=50)
        self._pending_cmds = deque()          # one-shot MSP frames to send (LAND...)
        self._outstanding = {}                # command -> monotonic send time of the oldest unanswered request
        self._rtt = deque(maxlen=20)
        # state shared with the bridge (guarded by _lock)
        self._want_armed = False
        self._latch = None
        self._arm_t0 = 0.0
        self._rc = None                       # (roll, pitch, throttle, yaw)
        self._rc_t = None                     # monotonic time of the latest candidate
        self._rc_since_arm = False
        self._landing_t0 = None
        self._fw_armed = None
        self._fw_armed_seen = False           # firmware confirmed ARMED since the last arm()
        self._fw_disarmed_since = None
        self._state = DISARMED
        self._connected = False
        self._last_reply = None
        self._att = None                      # (monotonic, roll_rad, pitch_rad, heading_deg)
        self._alt = None
        self._analog = None
        self._sent = ()
        self._n = dict(packets_sent=0, replies=0, reconnects=0, send_errors=0, rc_rejected=0, slot_late=0,
                       backlog_skips=0)
        self._last_error = None
        self._acc = None                      # accelerometer calibration progress (see request_acc_calibration)
        self._acc_win = deque(maxlen=200)     # (monotonic, roll_deg, pitch_deg) firmware attitude while calibrating

    # ------------------------------------------------------------------ public API (any thread)
    def start(self):
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name=f'pluto-link-{self.drone_id}', daemon=True)
            self._thread.start()

    def stop(self, action: str = 'land', timeout_s: float = 1.0):
        """Stop the thread. An armed drone is first told to land (or disarmed, action='disarm')."""
        with self._lock:
            armed = self._want_armed
            if armed and action == 'land' and self._landing_t0 is None:
                self._begin_landing_locked(time.monotonic(), 'BRIDGE_SHUTDOWN')
            elif armed:
                self._want_armed = False
        if armed and self._thread is not None and self._thread.is_alive():
            time.sleep(min(0.3, 6 * self.period))      # let a few packets carrying the new state go out
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)

    def arm(self, source: str = '?') -> bool:
        """Request arming. Returns False (and does nothing) while a fault latch is set or the accelerometer is
        being calibrated."""
        now = time.monotonic()
        with self._lock:
            if self._latch is not None:
                return False
            if self._acc is not None and self._acc['state'] in ACC_BUSY:
                self._event_locked(f'ARM refused ({source}): accelerometer calibration {self._acc["state"]}')
                return False
            if self._want_armed:
                return True
            self._want_armed = True
            self._arm_t0 = now
            self._rc = None
            self._rc_t = None
            self._rc_since_arm = False
            self._landing_t0 = None
            self._fw_armed_seen = False
            self._fw_disarmed_since = None
            self._event_locked(f'ARM requested ({source})')
        return True

    def disarm(self, reason: str = ''):
        """Disarm now and clear any fault latch (a later arm() is accepted again)."""
        with self._lock:
            if self._want_armed or self._latch is not None:
                self._event_locked(f'DISARM ({reason})')
            self._want_armed = False
            self._latch = None
            self._landing_t0 = None
            self._rc = None
            self._rc_t = None

    def request_acc_calibration(self, source: str = '?') -> bool:
        """Re-level the accelerometer (MSP_ACC_CALIBRATION) as soon as the drone is connected, disarmed and still.

        Ground only: refused (False) while arming/armed or while a calibration is already in progress. Progress is in
        snapshot().acc_cal. The drone must stand on the flat floor it takes off from: whatever it stands on becomes
        'level' for the firmware."""
        with self._lock:
            if self._want_armed or self._fw_armed:
                return False
            if self._acc is not None and self._acc['state'] in ACC_BUSY:
                return False
            c = dict(ACC_DEFAULTS)
            c.update({k: v for k, v in (self.cfg.get('acc_calibration') or {}).items() if k in ACC_DEFAULTS})
            self._acc = dict(state=ACC_WAIT_STILL, attempt=1, cfg=c, reason='waiting for attitude from the drone',
                             t_state=time.monotonic(), before=None, after=None, acked=None, source=source)
            self._acc_win.clear()
            self._event_locked(f'ACC_CAL requested ({source})')
        return True

    def acc_calibration_status(self) -> dict | None:
        with self._lock:
            return self._acc_public_locked()

    def set_rc(self, roll: int, pitch: int, throttle: int, yaw: int) -> bool:
        """Latest stick command (already mapped to Pluto channels). Ignored unless the drone is armed."""
        values = (roll, pitch, throttle, yaw)
        if any(isinstance(v, bool) or not isinstance(v, int) or not msp.RC_MIN <= v <= msp.RC_MAX for v in values):
            with self._lock:
                self._n['rc_rejected'] += 1
            return False
        with self._lock:
            if not self._want_armed or self._landing_t0 is not None:
                return False
            self._rc = values
            self._rc_t = time.monotonic()
            self._rc_since_arm = True
        return True

    def land(self, reason: str = 'REQUESTED'):
        """Hand the drone to the firmware's own LAND (latched like the dead-man landing)."""
        with self._lock:
            if self._want_armed and self._landing_t0 is None:
                self._begin_landing_locked(time.monotonic(), reason)

    def reply_count(self) -> int:
        with self._lock:
            return self._n['replies']

    def pop_samples(self) -> list:
        out = []
        while True:
            try:
                out.append(self._samples.popleft())
            except IndexError:
                return out

    def snapshot(self) -> LinkSnapshot:
        now = time.monotonic()
        with self._lock:
            link_ok = bool(self._connected and self._last_reply is not None
                           and now - self._last_reply < self.link_ok_timeout)
            fw = self._fw_armed
            if self.use_status and fw is not None:
                armed = bool(fw) and self._want_armed
            else:
                armed = self._want_armed and self._state not in (DISARMED, DISCONNECTED)
            if not self._connected and self._want_armed:
                armed = True          # link lost in flight: still treated as armed (the supervisor handles NO_LINK)
            s = LinkSnapshot(
                drone_id=self.drone_id, connected=self._connected, link_ok=link_ok,
                state=self._state if self._connected else DISCONNECTED, want_armed=self._want_armed,
                fw_armed=fw, armed=armed, latch_reason=self._latch,
                rtt_s=(sorted(self._rtt)[len(self._rtt) // 2] if self._rtt else None),
                rc_age_s=None if self._rc_t is None else now - self._rc_t,
                sent=self._sent, packets_sent=self._n['packets_sent'], replies=self._n['replies'],
                reconnects=self._n['reconnects'], parse_errors=self._parser.errors,
                send_errors=self._n['send_errors'], rc_rejected=self._n['rc_rejected'],
                schedule='free' if self.slot_clock is None else 'williams', slot_late=self._n['slot_late'],
                backlog_skips=self._n['backlog_skips'],
                last_error=self._last_error, events=list(self._events))
            if len(self._send_ts) > 2:
                ts = list(self._send_ts)
                gaps = sorted(b - a for a, b in zip(ts, ts[1:]))
                s.send_gap_p50_ms = round(gaps[len(gaps) // 2] * 1e3, 2)
                s.send_gap_max_ms = round(gaps[-1] * 1e3, 2)
            if self._att is not None:
                s.roll_rad, s.pitch_rad, s.heading_deg = self._att[1], self._att[2], self._att[3]
                s.attitude_age_s = now - self._att[0]
            if self._alt is not None:
                s.altitude_m = self._alt[1]
            if self._analog is not None:
                s.voltage_v, s.soc_percent = self._analog.voltage_v, self._analog.soc_percent
            s.box_flags, s.flight_flags = getattr(self, '_boxes', (None, None))
            s.acc_cal = self._acc_public_locked()
        return s

    # ------------------------------------------------------------------ state machine (lock held)
    def _event_locked(self, text):
        self._events.append((round(self.clock(), 3), text))
        self.log('info', f'{self.drone_id}: {text}')

    def _latch_locked(self, reason):
        self._want_armed = False
        self._latch = reason
        self._landing_t0 = None
        self._events.append((round(self.clock(), 3), f'LATCHED {reason}'))
        self.log('warn', f'{self.drone_id}: disarmed and latched: {reason}')

    def _begin_landing_locked(self, now, reason):
        self._landing_t0 = now
        self._rc = None
        if self.use_land_command:
            self._pending_cmds.append(msp.set_command(msp.CMD_LAND))
        self._events.append((round(self.clock(), 3), f'LAND {reason}'))
        self.log('warn', f'{self.drone_id}: landing: {reason}')

    # ------------------------------------------------------------------ accelerometer calibration (lock held)
    def _acc_public_locked(self):
        a = self._acc
        if a is None:
            return None
        return {'state': a['state'], 'ready': a['state'] == ACC_DONE, 'attempt': a['attempt'], 'reason': a['reason'],
                'before_deg': a['before'], 'after_deg': a['after'], 'acked': a['acked']}

    def _acc_window_locked(self, now, seconds):
        """(mean roll, mean pitch, wobble) of the attitude in the last `seconds`, or None if it does not span them."""
        w = [x for x in self._acc_win if now - x[0] <= seconds]
        if len(w) < 3 or w[-1][0] - w[0][0] < 0.8 * seconds:
            return None
        r, p = [x[1] for x in w], [x[2] for x in w]
        return sum(r) / len(r), sum(p) / len(p), max(max(r) - min(r), max(p) - min(p))

    def _acc_set_locked(self, now, state, reason):
        a = self._acc
        a['state'], a['reason'], a['t_state'] = state, reason, now
        self._acc_win.clear()
        text = f'ACC_CAL {state} (attempt {a["attempt"]}): {reason}'
        if state == ACC_FAILED:
            self._events.append((round(self.clock(), 3), text))
            self.log('warn', f'{self.drone_id}: {text}')
        else:
            self._event_locked(text)

    def _acc_step_locked(self, now):
        """Advance the calibration; returns the MSP frame to send this tick (or None)."""
        a = self._acc
        if a is None or a['state'] not in ACC_BUSY:
            return None
        c = a['cfg']
        if self._want_armed or self._fw_armed:
            self._acc_set_locked(now, ACC_FAILED, 'drone armed during the calibration')
            return None
        if a['state'] == ACC_WAIT_STILL:
            if not self._connected or self._fw_armed is None:
                a['reason'] = 'waiting for the drone to report its status'
                return None
            win = self._acc_window_locked(now, c['still_s'])
            if win is None:
                a['reason'] = 'waiting for attitude from the drone'
                return None
            roll, pitch, wobble = win
            if wobble > c['max_wobble_deg']:
                a['reason'] = f'drone is moving (roll/pitch range {wobble:.1f} deg): keep it still'
                return None
            if max(abs(roll), abs(pitch)) > c['max_tilt_deg']:
                a['reason'] = (f'drone reads roll {roll:+.1f} pitch {pitch:+.1f} deg: not standing flat '
                               f'(limit {c["max_tilt_deg"]:.1f}); put it on the level floor')
                return None
            a['before'] = [round(roll, 2), round(pitch, 2)]
            a['acked'] = None
            self._acc_set_locked(now, ACC_RUNNING, f'sent; before roll {roll:+.2f} pitch {pitch:+.2f} deg')
            return msp.acc_calibration()
        if a['state'] == ACC_RUNNING:
            if a['acked'] == '!':
                self._acc_set_locked(now, ACC_FAILED, 'firmware rejected MSP_ACC_CALIBRATION')
            elif now - a['t_state'] >= c['run_s']:
                self._acc_set_locked(now, ACC_SETTLING, 'waiting for roll/pitch to settle at 0')
            return None
        # SETTLING
        win = self._acc_window_locked(now, 0.5)
        if win is not None and win[2] <= c['max_wobble_deg'] and max(abs(win[0]), abs(win[1])) <= c['max_residual_deg']:
            a['after'] = [round(win[0], 2), round(win[1], 2)]
            self._acc_set_locked(now, ACC_DONE, f'roll {win[0]:+.2f} pitch {win[1]:+.2f} deg after '
                                                f'(before {a["before"][0]:+.2f} / {a["before"][1]:+.2f})')
            return None
        if now - a['t_state'] >= c['settle_max_s']:
            got = 'no attitude' if win is None else f'roll {win[0]:+.1f} pitch {win[1]:+.1f} deg (range {win[2]:.1f})'
            if a['attempt'] < c['max_attempts']:
                a['attempt'] += 1
                self._acc_set_locked(now, ACC_WAIT_STILL, f'retry: after the calibration it read {got}')
            else:
                a['after'] = None if win is None else [round(win[0], 2), round(win[1], 2)]
                self._acc_set_locked(now, ACC_FAILED, f'after the calibration it reads {got}: moved during it, '
                                                      f'or the firmware ignored it')
        return None

    def _channels(self, now):
        """Decide this tick's sticks. Returns (roll, pitch, throttle, yaw, aux4, state)."""
        neutral_low = (1500, 1500, self.idle_throttle, 1500)
        neutral_hold = (1500, 1500, self.hold_throttle, 1500)
        with self._lock:
            if self._want_armed and self.use_status and self._fw_armed is not None:
                since_arm = now - self._arm_t0
                if self._fw_armed:
                    self._fw_armed_seen = True
                    self._fw_disarmed_since = None
                elif self._fw_armed_seen:
                    if self._fw_disarmed_since is None:
                        self._fw_disarmed_since = now
                    elif now - self._fw_disarmed_since > self.external_disarm:
                        self._latch_locked('LANDED_AND_DISARMED' if self._landing_t0 is not None
                                           else 'EXTERNAL_DISARM')
                elif since_arm > self.confirm_timeout:
                    self._latch_locked('ARM_REJECTED_BY_FIRMWARE')
            if not self._want_armed:
                self._state = DISARMED
                return (*neutral_low, self.disarm_value, DISARMED)
            if self._landing_t0 is not None:
                if now - self._landing_t0 > self.land_timeout:
                    self._latch_locked('LAND_TIMEOUT')
                    self._state = DISARMED
                    return (*neutral_low, self.disarm_value, DISARMED)
                self._state = DEADMAN_LAND
                return (*neutral_hold, self.arm_value, DEADMAN_LAND)
            if now - self._arm_t0 < self.arm_hold:
                self._state = ARMING
                return (*neutral_low, self.arm_value, ARMING)
            if not self._rc_since_arm or self._rc is None or self._rc_t is None or self._rc_t < self._arm_t0:
                if now - self._arm_t0 > self.idle_disarm:
                    self._latch_locked('ARM_IDLE_TIMEOUT')
                    self._state = DISARMED
                    return (*neutral_low, self.disarm_value, DISARMED)
                self._state = ARMED_IDLE
                return (*neutral_low, self.arm_value, ARMED_IDLE)
            age = now - self._rc_t
            if age <= self.hold_after:
                self._state = FLYING
                return (*self._rc, self.arm_value, FLYING)
            if age <= self.land_after:
                if self._state != DEADMAN_HOLD:
                    self._events.append((round(self.clock(), 3), f'DEADMAN_HOLD rc age {age:.2f} s'))
                    self.log('warn', f'{self.drone_id}: no RC candidate for {age:.2f} s: holding level')
                self._state = DEADMAN_HOLD
                return (*neutral_hold, self.arm_value, DEADMAN_HOLD)
            self._begin_landing_locked(now, f'DEADMAN no RC candidate for {age:.2f} s')
            self._state = DEADMAN_LAND
            return (*neutral_hold, self.arm_value, DEADMAN_LAND)

    # ------------------------------------------------------------------ link thread
    def _run(self):
        next_tick = time.monotonic()
        while not self._stop.is_set():
            if self._sock is None:
                if not self._connect():
                    self._stop.wait(self.reconnect_s)
                    continue
                next_tick = time.monotonic()
            now = time.monotonic()
            if now >= next_tick:
                if not self._send_tick(now):
                    continue
                if self.slot_clock is None:
                    next_tick += self.period
                    if next_tick < now - 2 * self.period:      # fell behind (host stall): do not burst
                        next_tick = now + self.period
                else:
                    # williams: the next own slot strictly after this send (never two sends for one slot, no burst
                    # after a stall; a late send went out anyway)
                    if now - next_tick > self.SLOT_LATE_S:
                        with self._lock:
                            self._n['slot_late'] += 1
                    next_tick = self.slot_clock.next_slot(self.drone_id, now)
            self._read(max(0.0, min(next_tick - time.monotonic(), 0.02)))
        self._final_packets()
        self._close('stopped')

    def _connect(self) -> bool:
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            sock.settimeout(self.send_timeout)
        except OSError as exc:
            with self._lock:
                self._last_error = f'connect: {exc}'
            return False
        self._sock = sock
        self._parser = msp.FrameParser()
        with self._lock:
            self._connected = True
            self._outstanding.clear()
            self._last_reply = None
            self._fw_armed = None
            self._fw_disarmed_since = None
            if self._want_armed and not self._fw_armed_seen:
                # arm() was called while the link was down: the arming sequence (and the firmware's time to
                # confirm it) starts now, not when it was requested
                self._arm_t0 = time.monotonic()
            self._n['reconnects'] += 1
            self._events.append((round(self.clock(), 3), 'CONNECTED'))
        for p in self.poll:
            p[2] = 0.0
        self.log('info', f'{self.drone_id}: connected to {self.host}:{self.port}')
        return True

    def _close(self, why):
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        with self._lock:
            was = self._connected
            self._connected = False
            self._fw_armed = None
            if was:
                self._last_error = why
                self._events.append((round(self.clock(), 3), f'DISCONNECTED {why}'))
        if was and why != 'stopped':
            self.log('warn', f'{self.drone_id}: link down: {why}')

    def _backlog_bytes(self) -> int:
        """Bytes the kernel still holds for this socket (unsent + unacknowledged; Linux TIOCOUTQ). 0 if unknown."""
        sock = self._sock
        if sock is None:
            return 0
        try:
            return struct.unpack('i', fcntl.ioctl(sock.fileno(), termios.TIOCOUTQ, struct.pack('i', 0)))[0]
        except (OSError, ValueError, AttributeError):
            return 0

    def _send_tick(self, now) -> bool:
        roll, pitch, throttle, yaw, aux4, _state = self._channels(now)   # state machine runs every tick
        if self.max_backlog > 0 and self._backlog_bytes() > self.max_backlog:
            with self._lock:
                self._n['backlog_skips'] += 1        # older frames still queued: do not add this one (tag backlog)
            return True                              # one-shot commands stay queued for the next real send
        channels = (roll, pitch, throttle, yaw, *self.aux, aux4)
        data = bytearray(msp.set_raw_rc(*channels))
        with self._lock:
            acc = self._acc_step_locked(now)
            if acc is not None:
                data += acc
            while self._pending_cmds:
                data += self._pending_cmds.popleft()
            for p in self.poll:
                if now >= p[2]:
                    p[2] = now + p[1] - 1e-4
                    data += msp.request(p[0])
                    sent_at = self._outstanding.get(p[0])
                    if sent_at is None or now - sent_at > 1.0:
                        self._outstanding[p[0]] = now
        try:
            self._sock.sendall(bytes(data))
        except OSError as exc:
            with self._lock:
                self._n['send_errors'] += 1
            self._close(f'send: {exc}')
            return False
        with self._lock:
            self._sent = channels
            self._n['packets_sent'] += 1
            self._send_ts.append(now)
        return True

    def _read(self, timeout):
        sock = self._sock
        if sock is None:
            return
        try:
            ready, _, _ = select.select([sock], [], [], timeout)
            if not ready:
                return
            data = sock.recv(4096)
        except (OSError, ValueError) as exc:
            self._close(f'recv: {exc}')
            return
        if not data:
            self._close('closed by the drone')
            return
        now, wall = time.monotonic(), self.clock()
        for direction, cmd, payload in self._parser.feed(data):
            if cmd == msp.MSP_ACC_CALIBRATION and direction in '>!':
                with self._lock:
                    if self._acc is not None and self._acc['state'] == ACC_RUNNING:
                        self._acc['acked'] = direction
            if direction != '>':
                continue                      # '!' = rejected command; '<' never comes from a drone
            try:
                self._on_reply(cmd, payload, now, wall)
            except msp.MSPError:
                self._parser.errors += 1

    def _on_reply(self, cmd, payload, now, wall):
        if cmd == msp.MSP_ATTITUDE:
            a = msp.decode_attitude(payload)
            roll = self.roll_sign * a.roll_deg * 0.017453292519943295
            pitch = self.pitch_sign * a.pitch_deg * 0.017453292519943295
            with self._lock:
                self._att = (now, roll, pitch, a.heading_deg)
                if self._acc is not None and self._acc['state'] in (ACC_WAIT_STILL, ACC_SETTLING):
                    self._acc_win.append((now, a.roll_deg, a.pitch_deg))
            self._samples.append(('att', wall, roll, pitch, a.heading_deg))
        elif cmd == msp.MSP_ALTITUDE:
            a = msp.decode_altitude(payload)
            with self._lock:
                self._alt = (now, a.z_m, a.vz_mps)
            self._samples.append(('baro', wall, a.z_m, a.vz_mps))
        elif cmd == msp.MSP_STATUS:
            s = msp.decode_status(payload)
            with self._lock:
                self._fw_armed = s.armed
                self._boxes = (s.box_flags, s.flight_flags)   # active flight modes (tools/pluto_throttle_cal.py)
        elif cmd == msp.MSP_ANALOG:
            a = msp.decode_analog(payload)
            with self._lock:
                self._analog = a
        else:
            return                            # acknowledgements of SET commands and anything unknown
        with self._lock:
            self._n['replies'] += 1
            self._last_reply = now
            sent_at = self._outstanding.pop(cmd, None)
            if sent_at is not None and 0.0 <= now - sent_at < 1.0:
                self._rtt.append(now - sent_at)

    def _final_packets(self):
        """On shutdown send the current state a few more times so the last thing the drone hears is deliberate."""
        if self._sock is None:
            return
        for _ in range(3):
            if not self._send_tick(time.monotonic()):
                return
            time.sleep(self.period)
