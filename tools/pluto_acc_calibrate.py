#!/usr/bin/env python3
"""Re-level a Pluto's accelerometer (MSP_ACC_CALIBRATION, 205) so 'level' really is level.

Why: when the firmware reports roll/pitch ~0 while the drone keeps sliding the same way in its OWN frame
(2026-11-29: always forward-right, whatever way it faced), its accelerometer zero is off. Self-level then holds the
drone tilted, and no position gain can fully hide that.

    1. Props on or off, battery in, drone DISARMED, on a FLAT, LEVEL surface (check with a spirit level / phone).
    2. Stop the flight launch first (only one program should talk to the drone).
    3. python3 tools/pluto_acc_calibrate.py --ip 10.224.31.181
    4. Do not touch the drone for ~3 s. Then set roll_trim / pitch_trim in hardware.yaml back to 0 and test-hover.

Never sends RC or arm commands. Refuses if the drone reports ARMED.
"""
import argparse
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'swarm_v4'))
from swarm_v4.hardware import pluto_msp as msp  # noqa: E402

MSP_ACC_CALIBRATION = 205


def poll(sock, parser, cmds, seconds):
    """Request `cmds` every 50 ms for `seconds`; return the last decoded status/attitude and any replies to 205."""
    out = {'armed': None, 'att': [], 'acc_reply': None}
    end = time.time() + seconds
    while time.time() < end:
        for c in cmds:
            sock.sendall(msp.request(c))
        t = time.time() + .05
        while time.time() < t:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            for direction, cmd, payload in parser.feed(data):
                if cmd == msp.MSP_STATUS and direction == '>':
                    out['armed'] = msp.decode_status(payload).armed
                elif cmd == msp.MSP_ATTITUDE and direction == '>':
                    a = msp.decode_attitude(payload)
                    out['att'].append((a.roll_deg, a.pitch_deg))
                elif cmd == MSP_ACC_CALIBRATION:
                    out['acc_reply'] = direction
    return out


def mean_att(att):
    if not att:
        return None
    n = len(att)
    return sum(a[0] for a in att) / n, sum(a[1] for a in att) / n


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--ip', default='10.224.31.181')
    ap.add_argument('--port', type=int, default=23)
    a = ap.parse_args()
    sock = socket.create_connection((a.ip, a.port), timeout=3)
    sock.settimeout(.01)
    parser = msp.FrameParser()
    before = poll(sock, parser, (msp.MSP_STATUS, msp.MSP_ATTITUDE), 1.5)
    if before['armed'] is None:
        print('no MSP_STATUS reply: is the drone on and is the flight launch stopped?'); return 2
    if before['armed']:
        print('drone reports ARMED: refusing. Disarm it first (./kill.sh).'); return 2
    b = mean_att(before['att'])
    print(f'before: roll {b[0]:+.1f} deg  pitch {b[1]:+.1f} deg  (should read ~0 on a level surface)')
    print('sending ACC calibration: keep the drone still and level ...', flush=True)
    sock.sendall(msp.frame(MSP_ACC_CALIBRATION))
    poll(sock, parser, (), 0.3)
    mid = poll(sock, parser, (msp.MSP_STATUS,), 3.0)
    after = poll(sock, parser, (msp.MSP_ATTITUDE,), 1.5)
    reply = mid['acc_reply'] or after['acc_reply']
    if reply == '!':
        print('firmware REJECTED MSP_ACC_CALIBRATION: use the Pluto app\'s accelerometer calibration instead'); return 1
    c = mean_att(after['att'])
    print(f'after:  roll {c[0]:+.1f} deg  pitch {c[1]:+.1f} deg' if c else 'after: no attitude reply')
    print('acknowledged by firmware' if reply == '>' else '(no explicit reply; check that "after" reads ~0.0 / ~0.0)')
    print('Now set D1 roll_trim and pitch_trim to 0 in hardware.yaml and test-hover.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
