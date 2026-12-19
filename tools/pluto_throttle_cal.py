#!/usr/bin/env python3
"""Pluto calibration for rc.throttle.mode: direct (altitude hold OFF) -- interactive, one drone.

Two steps (run in Ubuntu; the drone's Wi-Fi must be connected, the swarm launch must NOT be running):

  1. SCAN (props off, never arms):  which AUX3 value switches altitude hold off?
        python3 tools/pluto_throttle_cal.py scan
     Sends each AUX3 value for a few seconds while DISARMED and prints the firmware's active-mode flags
     (MSP_STATUS boxes). Altitude hold on/off shows up as a flag bit that changes between 1500 and the others.

  2. HOVER (props ON, TETHERED):  which throttle makes the drone just hang in the air?
        python3 tools/pluto_throttle_cal.py hover --aux3 <value from step 1>
     Keys:  a = arm        w / s = throttle +10 / -10     W / S = +50 / -50
            SPACE or k = KILL (disarm now)    0 = throttle to idle    q = quit (disarms)
     Raise the throttle slowly. Note the value where the drone gets light, and where it lifts and hangs on the
     tether without climbing away. The hover throttle is the hanging value. Roll/pitch/yaw stay centred (+ trims).

Safety: throttle is capped (--max-throttle, default 1700); any key you do not press means "keep the throttle";
quitting, Ctrl+C, a crash of this script or a lost link all disarm (the link's own dead-man lands / stops it).
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'swarm_v4'))
os.environ.setdefault('SWARM_SKIP_CAMERA_CALIBRATION', '1')     # the camera plays no part here

from swarm_v4.hardware.config import load_hardware_config      # noqa: E402
from swarm_v4.hardware.pluto_link import PlutoLink             # noqa: E402


def bits(v):
    return '-' if v is None else f'0x{v:08x} bits {[i for i in range(32) if v >> i & 1]}'


def open_link(args):
    cfg = load_hardware_config(args.config, require_complete=False)
    entry = cfg['drones'][args.drone]
    if args.aux3 is not None:
        cfg['rc']['aux3'] = int(args.aux3)
    # direct mode: if our RC stream stops, hold a LOW throttle (sinks), never the althold mid-stick 1500
    cfg['deadman']['hold_throttle'] = int(args.deadman_throttle)
    link = PlutoLink(args.drone, entry['ip'], entry['port'], cfg)
    link.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5.0:
        s = link.snapshot()
        if s.link_ok:
            return link, cfg, entry
        time.sleep(0.1)
    link.stop(action='disarm')
    sys.exit(f'no reply from {args.drone} at {entry["ip"]}:{entry["port"]} (drone on? Wi-Fi connected? '
             'swarm launch stopped?)')


def scan(args):
    link, cfg, _ = open_link(args)
    values = [int(v) for v in args.values.split(',')]
    print(f'{args.drone}: DISARMED scan of AUX3 {values} ({args.seconds:.0f} s each). Props off; nothing will spin.\n')
    results = {}
    try:
        for v in values:
            link.aux = (link.aux[0], link.aux[1], v)
            time.sleep(args.seconds)
            s = link.snapshot()
            results[v] = s.box_flags
            print(f'  AUX3 {v:4d}: boxes {bits(s.box_flags)} | flight flags {bits(s.flight_flags)} | armed={s.fw_armed}')
    finally:
        link.stop(action='disarm')
    base = results.get(1500)
    diff = {v: b for v, b in results.items() if b is not None and base is not None and b != base}
    print()
    if base is None:
        print('No status replies: cannot tell. Check the link and run again.')
    elif not diff:
        print('The flags did not change with AUX3: this firmware does not report altitude hold in MSP_STATUS boxes,\n'
              'or AUX3 does not switch it. Check the firmware; do NOT fly direct mode on a guess.')
    else:
        for v, b in diff.items():
            print(f'AUX3 {v}: flags differ from 1500 by bits {[i for i in range(32) if (b ^ base) >> i & 1]} '
                  '-> candidate for altitude hold OFF')


def hover(args):
    if args.aux3 is None:
        sys.exit('give --aux3 (the altitude-hold-OFF value found by the scan)')
    link, cfg, entry = open_link(args)
    rt, pt = int(entry.get('roll_trim') or 0), int(entry.get('pitch_trim') or 0)
    thr = 1000
    log_dir = os.path.expanduser('~/swarm_hw_logs')
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, time.strftime('throttle_cal_%Y%m%d_%H%M%S.csv'))
    log = open(log_path, 'w', encoding='utf-8')
    log.write('t_s,state,fw_armed,throttle_cmd,throttle_sent,roll_deg,pitch_deg,heading_deg,baro_m,battery_v,boxes,key\n')
    t_start = time.monotonic()
    key = ''
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    print(__doc__.split('Keys:')[1].split('Safety')[0])
    print(f'AUX3={args.aux3}  cap {args.max_throttle}  props ON + TETHER.  a = arm, SPACE = KILL, q = quit\n')
    try:
        tty.setcbreak(fd)
        last_print = 0.0
        while True:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                c = sys.stdin.read(1)
                key = {' ': 'KILL'}.get(c, c)
                if c in (' ', 'k'):
                    link.disarm('KILL key')
                    thr = 1000
                    print('\n*** KILL: disarmed ***')
                elif c == 'q':
                    break
                elif c == 'a':
                    thr = 1000
                    print('\narming (throttle idle)...' if link.arm('throttle_cal') else
                          '\narm refused (latched): press k then a')
                elif c == '0':
                    thr = 1000
                elif c in 'wsWS':
                    thr += {'w': 10, 's': -10, 'W': 50, 'S': -50}[c]
                thr = max(1000, min(int(args.max_throttle), thr))
            link.set_rc(1500 + rt, 1500 + pt, thr, 1500)        # ignored unless armed
            now = time.monotonic()
            s = link.snapshot()
            deg = lambda r: '' if r is None else f'{r * 57.29578:.1f}'
            log.write(f'{now - t_start:.2f},{s.state},{s.fw_armed},{thr},{s.sent[2] if s.sent else ""},'
                      f'{deg(s.roll_rad)},{deg(s.pitch_rad)},{"" if s.heading_deg is None else s.heading_deg},'
                      f'{"" if s.altitude_m is None else s.altitude_m},{"" if s.voltage_v is None else s.voltage_v},'
                      f'{"" if s.box_flags is None else s.box_flags},{key}\n')
            key = ''
            if now - last_print > 0.25:
                last_print = now
                s = link.snapshot()
                alt = '-' if s.altitude_m is None else f'{s.altitude_m:+.2f}'
                v = '-' if s.voltage_v is None else f'{s.voltage_v:.2f}V'
                sent = s.sent[2] if s.sent else '-'
                sys.stdout.write(f'\r{s.state:12s} fw_armed={str(s.fw_armed):5s} throttle cmd {thr} sent {sent} '
                                 f'| baro {alt} | batt {v} | boxes {"-" if s.box_flags is None else hex(s.box_flags)}   ')
                sys.stdout.flush()
                if not s.link_ok and s.want_armed:
                    print('\n*** link lost: the link dead-man is in charge ***')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        link.disarm('throttle_cal exit')
        time.sleep(0.3)
        link.stop(action='disarm')
        log.close()
        print(f'\ndisarmed. Last throttle command: {thr}\nlog: {log_path}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step', choices=['scan', 'hover'])
    ap.add_argument('--config', default=os.path.join(ROOT, 'src', 'swarm_v4', 'config', 'hardware.yaml'))
    ap.add_argument('--drone', default='D1')
    ap.add_argument('--aux3', type=int)
    ap.add_argument('--values', default='1500,1000,1200,1800,2000', help='scan: AUX3 values to try')
    ap.add_argument('--seconds', type=float, default=2.5, help='scan: time per value')
    ap.add_argument('--max-throttle', type=int, default=1700)
    ap.add_argument('--deadman-throttle', type=int, default=1300,
                    help='throttle the link holds if this script stops sending (direct mode: below hover)')
    args = ap.parse_args()
    scan(args) if args.step == 'scan' else hover(args)


if __name__ == '__main__':
    main()
