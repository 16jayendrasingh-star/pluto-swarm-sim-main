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

Time: sample stamps use `clock()` (wall clock, the same clock as the ROS system clock); every timeout uses
time.monotonic().
"""
from __future__ import annotations

import select
import socket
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
    last_error: str | None = None
    events: list = field(default_factory=list)


class PlutoLink:
    def __init__(self, drone_id: str, host: str, port: int, cfg: dict, clock=time.time, log=None):
        self.drone_id = drone_id
        self.host, self.port = str(host), int(port)
        self.cfg = cfg
        self.clock = clock
        self.log = log or (lambda level, text: None)
        link, rc, arming, dead = cfg['link'], cfg['rc'], cfg['arming'], cfg['deadman']
        self.period = 1.0 / float(link['rc_hz'])
        self.poll = [[msp.MSP_ATTITUDE, 1.0 / float(link['attitude_hz']), 0.0],
                     [msp.MSP_ALTITUDE, 1.0 / float(link['altitude_hz']), 0.0],
                     [msp.MSP_STATUS, 1.0 / float(link['status_hz']), 0.0],
                     [msp.MSP_ANALOG, 1.0 / float(link['analog_hz']), 0.0]]
        self.connect_timeout = float(link['connect_timeout_s'])
        self.reconnect_s = float(link['reconnect_s'])
        self.send_timeout = float(link['send_timeout_s'])
        self.link_ok_timeout = float(link['link_ok_timeout_s'])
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
        self._n = dict(packets_sent=0, replies=0, reconnects=0, send_errors=0, rc_rejected=0)
        self._last_error = None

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
        """Request arming. Returns False (and does nothing) while a fault latch is set."""
        now = time.monotonic()
        with self._lock:
            if self._latch is not None:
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
                last_error=self._last_error, events=list(self._events))
            if self._att is not None:
                s.roll_rad, s.pitch_rad, s.heading_deg = self._att[1], self._att[2], self._att[3]
                s.attitude_age_s = now - self._att[0]
            if self._alt is not None:
                s.altitude_m = self._alt[1]
            if self._analog is not None:
                s.voltage_v, s.soc_percent = self._analog.voltage_v, self._analog.soc_percent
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
                next_tick += self.period
                if next_tick < now - 2 * self.period:      # fell behind (host stall): do not burst
                    next_tick = now + self.period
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

    def _send_tick(self, now) -> bool:
        roll, pitch, throttle, yaw, aux4, _state = self._channels(now)
        channels = (roll, pitch, throttle, yaw, *self.aux, aux4)
        data = bytearray(msp.set_raw_rc(*channels))
        with self._lock:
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
