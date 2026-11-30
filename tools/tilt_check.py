#!/usr/bin/env python3
"""Live roll / pitch / compass heading of one Pluto (READ-ONLY: never sends RC or arm). Props off, mission stopped.

    python3 tools/tilt_check.py --ip 10.224.31.124

Which end does the flight board call FORWARD?  Tip the drone NOSE-DOWN (the end you call the nose):
    pitch goes POSITIVE  -> the board's forward is that end        (normal)
    pitch goes NEGATIVE  -> the board's forward is the OTHER end   (board reversed 180 deg)
Tip it RIGHT side down: roll should go POSITIVE (negative = reversed).
(Signs taken from the good drone's flights: a forward/right command made firmware pitch/roll positive and it
moved forward/right.)
"""
import argparse
import os
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'swarm_v4'))
from swarm_v4.hardware import pluto_msp as msp  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description='Live attitude of one Pluto (read-only).')
    ap.add_argument('--ip', required=True)
    ap.add_argument('--port', type=int, default=23)
    ap.add_argument('--seconds', type=float, default=120.0)
    a = ap.parse_args()
    sock = None
    for _ in range(4):
        try:
            sock = socket.create_connection((a.ip, a.port), timeout=5)
            break
        except OSError as e:
            err = e
    if sock is None:
        print(f'{a.ip}: not reachable ({err})'); return 2
    sock.settimeout(0.05)
    parser = msp.FrameParser()
    print('Tip the drone NOSE-DOWN, then RIGHT-side-down. Ctrl+C to stop.\n')
    t0, last, att, armed = time.time(), 0.0, None, None
    try:
        while time.time() - t0 < a.seconds:
            sock.sendall(msp.request(msp.MSP_ATTITUDE))
            sock.sendall(msp.request(msp.MSP_STATUS))
            try:
                for direction, cmd, payload in parser.feed(sock.recv(4096)):
                    if direction != '>':
                        continue
                    if cmd == msp.MSP_ATTITUDE:
                        att = msp.decode_attitude(payload)
                    elif cmd == msp.MSP_STATUS:
                        armed = msp.decode_status(payload).armed
            except socket.timeout:
                pass
            if att is not None and time.time() - last >= 0.25:
                last = time.time()
                hint = []
                if att.pitch_deg > 8:
                    hint.append('pitch + : this end is the board FORWARD')
                elif att.pitch_deg < -8:
                    hint.append('pitch - : this end is the board BACK')
                if att.roll_deg > 8:
                    hint.append('roll + : right side down')
                elif att.roll_deg < -8:
                    hint.append('roll - : left side down')
                print(f'\rroll {att.roll_deg:+6.1f}  pitch {att.pitch_deg:+6.1f}  heading {att.heading_deg:5.0f}  '
                      f'armed={armed}   {"; ".join(hint):60s}', end='', flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
