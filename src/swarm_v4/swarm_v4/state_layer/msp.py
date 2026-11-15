"""Read-only MSP v1 TCP support for Pluto telemetry; no arm/throttle commands.

Reference: MagisV2 src/main/io/serial_msp.cpp. MSP_ALTITUDE payload is
signed 32-bit altitude in centimeters + signed 16-bit variometer in cm/s.
This is a *firmware estimate*, not necessarily raw barometric pressure.

WHAT THIS FILE DOES:
  Talks MSP (MultiWii Serial Protocol) to the Pluto drone over TCP - read-only. Builds requests, decodes
  replies (altitude, attitude, raw IMU) and converts them into estimator Packets.

HOW IT WORKS:
  - request()/decode_frame(): frame format "$M<" + len + cmd + payload + XOR checksum; decode checks header,
    length and checksum.
  - MSPClient: opens the socket, sends a request, scans the incoming byte stream for the matching reply.
  - altitude_packets(): MSP_ALTITUDE -> 'baro' (+ 'vz') packets, stamped at arrival minus the measured lag.
  - imu_to_world_accel()/accel_packet(): rotate body accelerometer counts into the earth frame using roll,
    pitch and heading (same maths as the firmware), apply a yaw offset, and output an 'accel' packet.
  It never sends arm or throttle commands.
"""

from dataclasses import dataclass
import socket
import struct
import time
from .filter_core import Packet
import math

MSP_RAW_IMU = 102
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109


class MSPError(RuntimeError):
    pass


@dataclass
class Altitude:
    z_m: float
    vz_mps: float


# Build an MSP v1 request frame for command `cmd`.
def request(cmd: int) -> bytes:
    if not 0 <= cmd <= 255:
        raise ValueError('MSP command out of byte range')
    return b'$M<' + bytes([0, cmd, cmd])


# Validate an MSP reply (header, size, checksum) and return (command, payload).
def decode_frame(raw: bytes):
    if len(raw) < 6 or raw[:3] != b'$M>':
        raise MSPError('Bad response header')
    n = raw[3]
    if len(raw) != n + 6:
        raise MSPError('Bad response size')
    checksum = 0
    for v in raw[3:-1]:
        checksum ^= v
    if checksum != raw[-1]:
        raise MSPError('Bad response checksum')
    return raw[4], raw[5:-1]


# Payload -> Altitude(z in m, vertical speed in m/s).
def decode_altitude(payload: bytes) -> Altitude:
    if len(payload) != 6:
        raise MSPError('Altitude payload must be 6 bytes')
    alt_cm, vario_cms = struct.unpack('<ih', payload)
    return Altitude(alt_cm / 100.0, vario_cms / 100.0)


# Payload -> (roll deg, pitch deg, heading deg).
def decode_attitude(payload: bytes):
    if len(payload) != 6:
        raise MSPError('Attitude payload must be 6 bytes')
    roll_tenths, pitch_tenths, yaw_degrees = struct.unpack('<hhh', payload)
    return roll_tenths / 10, pitch_tenths / 10, float(yaw_degrees)


# Payload -> 9 raw int16 IMU counts (not SI units).
def decode_raw_imu(payload: bytes):
    if len(payload) != 18:
        raise MSPError('IMU payload must be 18 bytes')
    return struct.unpack('<9h', payload)  # RAW counts: do not treat as SI values


class MSPClient:
    def __init__(self, host, port=23, timeout_s=0.25):
        self.host = host
        self.port = port
        self.timeout = timeout_s
        self.sock = None
        self.buffer = bytearray()

    def connect(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)

    def close(self):
        if self.sock:
            self.sock.close()
        self.sock = None

    def _drain(self):
        """Drop unread bytes (e.g. a reply that arrived after a previous timeout)."""
        self.buffer.clear()
        self.sock.setblocking(False)
        try:
            while True:
                b = self.sock.recv(4096)
                if not b:
                    raise MSPError('Socket closed')
        except (BlockingIOError, InterruptedError, socket.timeout):
            pass
        finally:
            self.sock.settimeout(self.timeout)

    # Send one request and return (payload, round-trip seconds) of the matching reply, or raise on timeout.
    def query(self, cmd):
        if self.sock is None:
            raise MSPError('Not connected')
        self._drain()
        started = time.monotonic()
        self.sock.sendall(request(cmd))
        deadline = started + self.timeout
        while time.monotonic() < deadline:
            # Scan frames; discard unrelated ones and invalid bytes.
            while len(self.buffer) >= 6:
                start = self.buffer.find(b'$M>')
                if start < 0:
                    self.buffer = self.buffer[-2:]
                    break
                if start > 0:
                    del self.buffer[:start]
                if len(self.buffer) < 6:
                    break
                end = 6 + self.buffer[3]
                if len(self.buffer) < end:
                    break
                raw = bytes(self.buffer[:end])
                del self.buffer[:end]
                try:
                    got, payload = decode_frame(raw)
                except MSPError:
                    continue
                if got == cmd:
                    return payload, time.monotonic() - started
            self.sock.settimeout(max(0.001, deadline - time.monotonic()))
            try:
                b = self.sock.recv(4096)
            except socket.timeout:
                break
            if not b:
                raise MSPError('Socket closed')
            self.buffer.extend(b)
        raise MSPError(f'MSP {cmd} timeout')


# Convert an altitude reply into baro (and optionally vario) estimator packets.
def altitude_packets(
    alt: Altitude,
    t_recv: float,
    lag_s: float,
    seq: int,
    sigma_z_m: float = 0.05,
    sigma_vz_mps: float = 0.10,
    use_vario: bool = True,
):
    """MSP_ALTITUDE reply -> estimator Packets ('baro' and, optionally, 'vz').

    t_recv : GCS time (same clock as camera stamps, e.g. time.monotonic()) when the reply arrived.
    lag_s  : effective lag between capture and arrival -- MEASURE it with calibration.estimate_lag();
             do not assume.  t_sample = t_recv - lag_s.
    The firmware's vario is VelocityZ passed through applyDeadband(.,5 cm/s): zero inside +-5 cm/s and
    otherwise shrunk toward zero by 5 cm/s.  Undo the shrink; keep a wider sigma for the zero bin.
    """
    ts = t_recv - lag_s
    out = [Packet('baro', ts, t_recv, (math.nan, math.nan, alt.z_m), (0.05, 0.05, sigma_z_m), seq=seq)]
    if use_vario:
        v = alt.vz_mps
        if v == 0.0:
            vz, sg = 0.0, max(sigma_vz_mps, 0.06)
        else:
            vz, sg = v + math.copysign(0.05, v), sigma_vz_mps
        out.append(Packet('vz', ts, t_recv, (math.nan, math.nan, vz), (0.05, 0.05, sg), seq=seq))
    return out


# ----------------------------------------------------------------------------------------------
# Raw MSP -> estimator inputs.  Conventions below are taken from MagisV2 source
# (flight/imu.cpp imuCalculateAcceleration, common/maths.cpp buildRotationMatrix/rotateV,
#  serial_msp.cpp MSP_RAW_IMU / MSP_ATTITUDE) and are self-consistency tested, NOT hardware validated.
import numpy as np

G_MPS2 = 9.80665
ACC_COUNTS_PER_G = 512.0  # MSP_RAW_IMU sends accSmooth/8 when acc_1G>1024 (ICM20948: 4096/8)


# Build a firmware-style reply frame (used by tests and simulators).
def encode_response(cmd: int, payload: bytes) -> bytes:
    """Build a firmware-style '$M>' reply (used by tests / simulators)."""
    core = bytes([len(payload), cmd]) + payload
    c = 0
    for v in core:
        c ^= v
    return b'$M>' + core + bytes([c])


# Rotation matrix identical to the firmware (roll, pitch, yaw).
def _build_rotation(roll, pitch, yaw):
    cx, sx, cy, sy, cz, sz = (
        math.cos(roll),
        math.sin(roll),
        math.cos(pitch),
        math.sin(pitch),
        math.cos(yaw),
        math.sin(yaw),
    )
    czcx, szcx, czsx, szsx = cz * cx, sz * cx, sx * cz, sx * sz
    return np.array(
        [
            [cz * cy, -cy * sz, sy],
            [szcx + czsx * sy, czcx - szsx * sy, -sx * cy],
            [szsx - czcx * sy, czsx + szcx * sy, cy * cx],
        ]
    )


# Rotate accelerometer counts into the heading-referenced earth frame, minus gravity (m/s^2).
def imu_to_world_accel(acc_counts, roll_deg, pitch_deg, heading_deg, counts_per_g=ACC_COUNTS_PER_G):
    """Firmware-equivalent rotation of body accelerometer counts into the heading-referenced earth frame.

    Returns (ax, ay, az_minus_g) in m/s^2.  Horizontal axes are referenced to the firmware heading
    (minus headFreeModeHold); a fixed offset to the camera map frame is applied by the caller
    (calibration.fit_yaw_offset).
    """
    a = np.asarray(acc_counts[:3], float) / counts_per_g * G_MPS2
    M = _build_rotation(-math.radians(roll_deg), -math.radians(pitch_deg), math.radians(heading_deg))
    w = M.T @ a  # rotateV: v_out[j]=sum_i v_i*M[i][j]
    return float(w[0]), float(w[1]), float(w[2] - G_MPS2)


# Build the horizontal accelerometer Packet in the camera/map frame.
def accel_packet(
    acc_counts, roll_deg, pitch_deg, heading_deg, t_recv, lag_s, seq, yaw_offset_rad=0.0, mirrored=False, sigma_mps2=0.3
):
    """MSP_RAW_IMU + attitude -> 'accel' Packet in the camera/map frame (horizontal only)."""
    ax, ay, _ = imu_to_world_accel(acc_counts, roll_deg, pitch_deg, heading_deg)
    if mirrored:
        ay = -ay
    c, s = math.cos(yaw_offset_rad), math.sin(yaw_offset_rad)
    ts = t_recv - lag_s
    return Packet('accel', ts, t_recv, (c * ax - s * ay, s * ax + c * ay, 0.0), (sigma_mps2,) * 3, seq=seq)
