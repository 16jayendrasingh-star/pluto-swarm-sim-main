"""MSP v1 for Pluto (MagisV2): command frames, a resynchronising stream parser, and reply decoders.

Frame:  '$M' + direction + size + command + payload + checksum, checksum = XOR of size, command and payload.
        direction '<' = to the drone, '>' = reply, '!' = the drone rejected the command.

Facts used here (MagisV2 src/main/io/serial_msp.cpp, src/main/rx/msp.cpp):
  MSP_SET_RAW_RC (200)  payload = up to 8 uint16 LE in the fixed order roll, pitch, THROTTLE, YAW, aux1..aux4
                        (the controller's candidate order is roll, pitch, yaw, throttle -> see rc_map.py)
  MSP_SET_COMMAND (217) firmware does read16(): payload = uint16 LE; 1 = take-off, 2 = land
  MSP_STATUS (101)      11 bytes: u16 flight flags, u16 i2c errors, u16 sensors, u32 active boxes, u8 profile;
                        box bit 0 is ARM (activeBoxIds[0] = BOXARM)
  MSP_ATTITUDE (108)    i16 roll [0.1 deg], i16 pitch [0.1 deg], i16 heading [deg]
  MSP_ALTITUDE (109)    i32 estimated altitude [cm], i16 vario [cm/s]
  MSP_ANALOG (110)      10 bytes: u16 vBatComp [mV], u16 mA, u16 mAh drawn, u16 mAh remaining, u8 SoC %, u8 warning
  MSP_ACC_CALIBRATION (205)  no payload; ignored while ARMED. Starts CALIBRATING_ACC_CYCLES = 1000 accelerometer
                        samples (looptime 3.5 ms -> ~3.5 s), then stores the new zero in EEPROM (saveConfigAndNotify)
                        and resets the firmware's roll/pitch angle trims. Arming is refused until it has finished.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_RC = 105
MSP_ATTITUDE = 108
MSP_ALTITUDE = 109
MSP_ANALOG = 110
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205
MSP_SET_COMMAND = 217

CMD_NONE = 0
CMD_TAKE_OFF = 1
CMD_LAND = 2

RC_MIN, RC_MAX = 1000, 2000
MAX_PAYLOAD = 255
_HEADER = b'$M'
_DIRECTIONS = b'<>!'


class MSPError(ValueError):
    pass


def frame(cmd: int, payload: bytes = b'', direction: bytes = b'<') -> bytes:
    """Build one MSP v1 frame."""
    if not 0 <= int(cmd) <= 255:
        raise MSPError('MSP command out of byte range')
    if len(payload) > MAX_PAYLOAD:
        raise MSPError('MSP payload too long')
    if direction not in (b'<', b'>', b'!'):
        raise MSPError('bad MSP direction')
    core = bytes([len(payload), int(cmd)]) + bytes(payload)
    checksum = 0
    for b in core:
        checksum ^= b
    return _HEADER + direction + core + bytes([checksum])


def request(cmd: int) -> bytes:
    return frame(cmd)


def set_raw_rc(roll: int, pitch: int, throttle: int, yaw: int, aux1: int, aux2: int, aux3: int, aux4: int) -> bytes:
    """MSP_SET_RAW_RC frame. Every channel must already be an integer inside 1000..2000."""
    channels = (roll, pitch, throttle, yaw, aux1, aux2, aux3, aux4)
    for c in channels:
        if isinstance(c, bool) or not isinstance(c, int) or not RC_MIN <= c <= RC_MAX:
            raise MSPError(f'RC channel value {c!r} is not an integer in {RC_MIN}..{RC_MAX}')
    return frame(MSP_SET_RAW_RC, struct.pack('<8H', *channels))


def acc_calibration() -> bytes:
    """MSP_ACC_CALIBRATION frame (plutocontrol Pluto.calibrate_acceleration sends the same bytes)."""
    return frame(MSP_ACC_CALIBRATION)


def set_command(command: int) -> bytes:
    if command not in (CMD_NONE, CMD_TAKE_OFF, CMD_LAND):
        raise MSPError('unknown MSP_SET_COMMAND value')
    return frame(MSP_SET_COMMAND, struct.pack('<H', command))


class FrameParser:
    """Incremental MSP v1 parser for a TCP byte stream.

    feed(bytes) returns the complete frames found as (direction, command, payload). Garbage and frames with a
    bad checksum are skipped one byte at a time (counted in `errors`), so the parser always resynchronises.
    """

    def __init__(self, max_buffer: int = 8192):
        self.buffer = bytearray()
        self.max_buffer = int(max_buffer)
        self.errors = 0
        self.frames = 0

    def feed(self, data: bytes) -> list[tuple[str, int, bytes]]:
        out = []
        if data:
            self.buffer.extend(data)
        buf = self.buffer
        while True:
            start = buf.find(_HEADER)
            if start < 0:
                # keep a possible leading '$' of a header split across two reads
                keep = 1 if buf.endswith(b'$') else 0
                if len(buf) - keep > 0:
                    self.errors += 1
                    del buf[:len(buf) - keep]
                break
            if start > 0:
                self.errors += 1
                del buf[:start]
            if len(buf) < 5:
                break
            if buf[2] not in _DIRECTIONS:
                self.errors += 1
                del buf[:2]
                continue
            size = buf[3]
            end = 6 + size
            if len(buf) < end:
                break
            checksum = 0
            for b in buf[3:end - 1]:
                checksum ^= b
            if checksum != buf[end - 1]:
                self.errors += 1
                del buf[:2]            # not a real frame: resume the search after this '$M'
                continue
            out.append((chr(buf[2]), buf[4], bytes(buf[5:end - 1])))
            self.frames += 1
            del buf[:end]
        if len(buf) > self.max_buffer:
            self.errors += 1
            del buf[:len(buf) - 64]
        return out


@dataclass(frozen=True)
class Attitude:
    roll_deg: float
    pitch_deg: float
    heading_deg: float


@dataclass(frozen=True)
class Altitude:
    z_m: float
    vz_mps: float


@dataclass(frozen=True)
class Status:
    armed: bool
    box_flags: int
    flight_flags: int
    sensors: int


@dataclass(frozen=True)
class Analog:
    voltage_v: float
    current_a: float
    mah_drawn: int
    mah_remaining: int
    soc_percent: int
    warning: int


def decode_attitude(payload: bytes) -> Attitude:
    if len(payload) != 6:
        raise MSPError('MSP_ATTITUDE payload must be 6 bytes')
    roll, pitch, heading = struct.unpack('<hhh', payload)
    return Attitude(roll / 10.0, pitch / 10.0, float(heading))


def decode_altitude(payload: bytes) -> Altitude:
    if len(payload) != 6:
        raise MSPError('MSP_ALTITUDE payload must be 6 bytes')
    alt_cm, vario = struct.unpack('<ih', payload)
    return Altitude(alt_cm / 100.0, vario / 100.0)


def decode_status(payload: bytes) -> Status:
    if len(payload) < 10:
        raise MSPError('MSP_STATUS payload must be at least 10 bytes')
    flight, _i2c, sensors, boxes = struct.unpack('<HHHI', payload[:10])
    return Status(bool(boxes & 1), boxes, flight, sensors)


def decode_analog(payload: bytes) -> Analog:
    if len(payload) < 10:
        raise MSPError('MSP_ANALOG payload must be at least 10 bytes')
    mv, ma, drawn, remain, soc, warn = struct.unpack('<HHHHBB', payload[:10])
    return Analog(mv / 1000.0, ma / 1000.0, drawn, remain, soc, warn)


def encode_attitude(roll_deg: float, pitch_deg: float, heading_deg: float) -> bytes:
    return struct.pack('<hhh', int(round(roll_deg * 10)), int(round(pitch_deg * 10)), int(round(heading_deg)))


def encode_altitude(z_m: float, vz_mps: float) -> bytes:
    return struct.pack('<ih', int(round(z_m * 100)), max(-32768, min(32767, int(round(vz_mps * 100)))))


def encode_status(armed: bool) -> bytes:
    return struct.pack('<HHHIB', 0, 0, 0b111, 1 if armed else 0, 0)


def encode_analog(voltage_v: float, soc_percent: int = 100) -> bytes:
    return struct.pack('<HHHHBB', int(round(voltage_v * 1000)), 0, 0, 0, int(soc_percent), 0)
