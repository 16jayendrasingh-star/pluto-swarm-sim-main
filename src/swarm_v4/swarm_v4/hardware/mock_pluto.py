"""Fake Pluto: a TCP server that speaks the MSP subset the bridge uses, with a minimal flight model.

Purpose: test and bench the hardware bridge without a drone. It is NOT a flight simulator (use v4_plant_node for
that); it only imitates the firmware behaviours the bridge depends on (MagisV2 source, see pluto_msp.py):

  * arms only when the ARM switch (AUX4 1300..1700) is on while the throttle is low (< 1100), and only if
    `ok_to_arm`; disarms when the switch goes off
  * after arming the motors stay at idle until the throttle first rises above 1500
  * altitude hold: |throttle-1500| <= 40 holds height, otherwise climb rate = (throttle-1500)/4 cm/s (-100..+120)
  * roll / pitch sticks tilt the drone and move it; MSP_SET_COMMAND LAND descends and disarms on the ground
  * RC silence: after `failsafe_s` the drone lands itself
  * MSP_ACC_CALIBRATION (ignored while armed): for `acc_cal_s` arming is refused, then the accelerometer error
    `acc_error_deg` (added to the reported roll/pitch) becomes 0

Fault hooks for tests: `mute` (stop answering), `drop()` (close the connection), `ok_to_arm`, `reply_delay_s`,
`force_disarm()`, `acc_error_deg`, `acc_cal_accept` (False: reply '!' to MSP_ACC_CALIBRATION), `acc_cal_effective`
(False: ack it but change nothing).

Run a bench swarm:  python3 -m swarm_v4.hardware.mock_pluto --count 4 --base-port 2301
"""
from __future__ import annotations

import argparse
import math
import socket
import threading
import time

from . import pluto_msp as msp


class MockPluto:
    def __init__(self, host: str = '127.0.0.1', port: int = 0, heading_deg: float = 0.0, voltage_v: float = 4.0,
                 failsafe_s: float = 1.7):
        self.host = host
        self.heading_deg = float(heading_deg)
        self.voltage_v = float(voltage_v)
        self.failsafe_s = float(failsafe_s)
        self.ok_to_arm = True
        self.mute = False
        self.reply_delay_s = 0.0
        # flight state
        self.armed = False
        self.took_off = False
        self.landing = False
        self.x = self.y = self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.roll_deg = self.pitch_deg = 0.0
        self.yaw_map_rad = 0.0           # true yaw in the map frame (bench only; a real drone does not know it)
        self.compass_bias_deg = float(heading_deg)
        self.rc = [1500, 1500, 1000, 1500, 1500, 1000, 1500, 1000]
        self.rc_log = []                 # every MSP_SET_RAW_RC received: (monotonic, channels)
        self.commands = []               # MSP_SET_COMMAND values received
        self.frames_in = 0
        self.connections = 0
        self.acc_error_deg = [0.0, 0.0]  # accelerometer zero error: reported roll/pitch = true + this
        self.acc_cal_s = 0.3
        self.acc_cal_accept = True
        self.acc_cal_effective = True
        self.acc_calibrations = 0        # MSP_ACC_CALIBRATION requests acted on
        self._acc_cal_until = None
        self._last_rc = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._conn = None
        self._server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._server.bind((host, int(port)))
        self._server.listen(2)
        self._server.settimeout(0.1)
        self.port = self._server.getsockname()[1]
        self._threads = [threading.Thread(target=self._accept_loop, daemon=True),
                         threading.Thread(target=self._physics_loop, daemon=True)]

    # ------------------------------------------------------------------ control
    def start(self):
        for t in self._threads:
            t.start()
        return self

    def stop(self):
        self._stop.set()
        self.drop()
        try:
            self._server.close()
        except OSError:
            pass
        for t in self._threads:
            if t.is_alive():
                t.join(timeout=1.0)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    def drop(self):
        """Close the current connection (the bridge must reconnect)."""
        with self._lock:
            conn, self._conn = self._conn, None
        if conn is not None:
            try:
                conn.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.close()
            except OSError:
                pass

    def force_disarm(self):
        """Firmware-side disarm that the bridge did not command (crash detection, pilot...)."""
        with self._lock:
            self._disarm_locked()

    def last_rc(self):
        with self._lock:
            return list(self.rc)

    # ------------------------------------------------------------------ firmware behaviour
    def _disarm_locked(self):
        self.armed = False
        self.took_off = False
        self.landing = False

    def _on_rc(self, channels):
        now = time.monotonic()
        with self._lock:
            self.rc = list(channels) + self.rc[len(channels):]
            self.rc_log.append((now, tuple(self.rc)))
            del self.rc_log[:-5000]
            self._last_rc = now
            throttle, aux4 = self.rc[2], self.rc[7]
            arm_switch = 1300 <= aux4 <= 1700
            calibrating = self._acc_cal_until is not None and now < self._acc_cal_until
            if (arm_switch and not self.armed and throttle < 1100 and self.ok_to_arm and not self.landing
                    and not calibrating):
                self.armed = True
                self.took_off = False
            elif not arm_switch and self.armed:
                self._disarm_locked()
            if self.armed and throttle > 1500:
                self.took_off = True

    def _physics_loop(self):
        dt = 0.01
        while not self._stop.wait(dt):
            with self._lock:
                if self._acc_cal_until is not None and time.monotonic() >= self._acc_cal_until:
                    self._acc_cal_until = None
                    if self.acc_cal_effective:
                        self.acc_error_deg = [0.0, 0.0]
                if not self.armed:
                    self.vz = min(self.vz, 0.0) - 9.81 * dt if self.z > 0 else 0.0
                elif self.landing or (self._last_rc is not None
                                      and time.monotonic() - self._last_rc > self.failsafe_s):
                    self.landing = True
                    self.vz += (-0.35 - self.vz) * min(1.0, dt / 0.15)
                    self.roll_deg = self.pitch_deg = 0.0
                elif self.took_off:
                    stick = self.rc[2] - 1500
                    rate = 0.0 if abs(stick) <= 40 else max(-1.0, min(1.2, stick / 400.0))
                    self.vz += (rate - self.vz) * min(1.0, dt / 0.15)
                    # same convention as the simulator / controller (body x forward, y left, z up; 350 counts per
                    # rad): pitch > 0 accelerates forward, roll > 0 accelerates to the right, yaw stick = yaw rate
                    phi = max(-0.35, min(0.35, (self.rc[0] - 1500) / 350.0))
                    theta = max(-0.35, min(0.35, (self.rc[1] - 1500) / 350.0))
                    self.roll_deg, self.pitch_deg = math.degrees(phi), math.degrees(theta)
                    self.yaw_map_rad += (self.rc[3] - 1500) / 100.0 * dt
                    bx, by = 9.81 * math.tan(theta), -9.81 * math.sin(phi)
                    c, sn = math.cos(self.yaw_map_rad), math.sin(self.yaw_map_rad)
                    self.vx += (c * bx - sn * by - 0.35 * self.vx) * dt
                    self.vy += (sn * bx + c * by - 0.35 * self.vy) * dt
                else:
                    self.vz = 0.0
                self.x += self.vx * dt
                self.y += self.vy * dt
                self.z += self.vz * dt
                if self.z <= 0.0:
                    self.z, self.vz, self.vx, self.vy = 0.0, 0.0, 0.0, 0.0
                    if self.landing:
                        self._disarm_locked()

    # ------------------------------------------------------------------ network
    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, _ = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(0.1)
            with self._lock:
                old, self._conn = self._conn, conn
                self.connections += 1
            if old is not None:
                try:
                    old.close()
                except OSError:
                    pass
            threading.Thread(target=self._serve, args=(conn,), daemon=True).start()

    def _serve(self, conn):
        parser = msp.FrameParser()
        while not self._stop.is_set():
            try:
                data = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            out = bytearray()
            for direction, cmd, payload in parser.feed(data):
                if direction != '<':
                    continue
                self.frames_in += 1
                reply = self._handle(cmd, payload)
                if reply is not None and not self.mute:
                    out += reply
            if out:
                if self.reply_delay_s > 0:
                    time.sleep(self.reply_delay_s)
                try:
                    conn.sendall(bytes(out))
                except OSError:
                    break
        try:
            conn.close()
        except OSError:
            pass

    def _handle(self, cmd, payload):
        if cmd == msp.MSP_SET_RAW_RC:
            if len(payload) % 2 or len(payload) > 16:
                return msp.frame(cmd, b'', b'!')
            n = len(payload) // 2
            self._on_rc([int.from_bytes(payload[2 * i:2 * i + 2], 'little') for i in range(n)])
            return msp.frame(cmd, b'', b'>')
        if cmd == msp.MSP_SET_COMMAND:
            value = int.from_bytes(payload[:2].ljust(2, b'\0'), 'little')
            with self._lock:
                self.commands.append(value)
                if value == msp.CMD_LAND and self.armed:
                    self.landing = True
            return msp.frame(cmd, b'', b'>')
        if cmd == msp.MSP_ACC_CALIBRATION:
            with self._lock:
                if not self.acc_cal_accept:
                    return msp.frame(cmd, b'', b'!')
                if not self.armed:
                    self.acc_calibrations += 1
                    self._acc_cal_until = time.monotonic() + self.acc_cal_s
            return msp.frame(cmd, b'', b'>')
        with self._lock:
            if cmd == msp.MSP_ATTITUDE:
                # compass heading: clockwise positive, with an arbitrary offset to the map frame
                heading = (self.compass_bias_deg - math.degrees(self.yaw_map_rad)) % 360.0
                body = msp.encode_attitude(self.roll_deg + self.acc_error_deg[0], self.pitch_deg + self.acc_error_deg[1],
                                           heading)
            elif cmd == msp.MSP_ALTITUDE:
                body = msp.encode_altitude(self.z, self.vz)
            elif cmd == msp.MSP_STATUS:
                body = msp.encode_status(self.armed)
            elif cmd == msp.MSP_ANALOG:
                body = msp.encode_analog(self.voltage_v)
            else:
                return msp.frame(cmd, b'', b'!')
        return msp.frame(cmd, body, b'>')


def main(argv=None):
    ap = argparse.ArgumentParser(description='Fake Pluto drones (MSP over TCP) for bench-testing the bridge')
    ap.add_argument('--count', type=int, default=4)
    ap.add_argument('--base-port', type=int, default=2301, help='drone k listens on base-port + k')
    ap.add_argument('--host', default='127.0.0.1')
    args = ap.parse_args(argv)
    drones = [MockPluto(args.host, args.base_port + k, heading_deg=30.0 * k).start() for k in range(args.count)]
    print('mock Pluto drones: ' + ', '.join(f'D{k + 1} -> {args.host}:{d.port}' for k, d in enumerate(drones)), flush=True)
    try:
        while True:
            time.sleep(1.0)
            print(' | '.join(f'D{k + 1} {"ARMED" if d.armed else "off  "} z={d.z:5.2f} thr={d.rc[2]}'
                             for k, d in enumerate(drones)), flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for d in drones:
            d.stop()


if __name__ == '__main__':
    main()
