"""PlutoLink against the mock Pluto over real localhost TCP: arming, RC, dead-man, reconnect, latches."""
import copy
import time

import pytest

from swarm_v4.hardware import pluto_link as L
from swarm_v4.hardware import pluto_msp as msp
from swarm_v4.hardware.config import build_config
from swarm_v4.hardware.mock_pluto import MockPluto


def make_cfg(**over):
    cfg = build_config({'drones': {'D1': {'ip': '127.0.0.1'}}})
    cfg = copy.deepcopy(cfg)
    # fast timings so the whole file runs in a few seconds
    cfg['arming'].update(arm_hold_s=0.15, confirm_timeout_s=0.6, external_disarm_s=0.15, idle_disarm_s=1.0)
    cfg['deadman'].update(hold_after_s=0.15, land_after_s=0.4, land_timeout_s=2.0)
    cfg['link'].update(reconnect_s=0.05, connect_timeout_s=0.3)
    for section, values in over.items():
        cfg[section].update(values)
    return cfg


def wait(cond, timeout=3.0, step=0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())


@pytest.fixture
def rig():
    made = []

    def build(**over):
        drone = MockPluto().start()
        link = L.PlutoLink('D1', '127.0.0.1', drone.port, make_cfg(**over))
        link.start()
        made.append((drone, link))
        return drone, link

    yield build
    for drone, link in made:
        link.stop(action='disarm')
        drone.stop()


def fly(link, seconds, rc=(1500, 1500, 1600, 1500)):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.set_rc(*rc)
        time.sleep(0.02)


def test_connects_and_streams_disarmed_packets_with_telemetry(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    s = link.snapshot()
    assert s.state == L.DISARMED and s.armed is False and s.fw_armed is False
    assert wait(lambda: link.snapshot().voltage_v is not None and link.snapshot().altitude_m is not None)
    s = link.snapshot()
    assert s.voltage_v == pytest.approx(4.0) and s.heading_deg == 0.0
    assert s.rtt_s is not None and 0 <= s.rtt_s < 0.2
    rc = drone.last_rc()
    assert rc[2] == 1000 and rc[7] == 1200 and rc[:2] == [1500, 1500] and rc[4:7] == [1500, 1000, 1500]
    kinds = {k[0] for k in link.pop_samples()}
    assert kinds == {'att', 'baro'}


def test_rc_is_ignored_while_disarmed(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    assert link.set_rc(1600, 1600, 1800, 1500) is False
    time.sleep(0.15)
    assert drone.last_rc()[:4] == [1500, 1500, 1000, 1500] and drone.armed is False


def test_arm_sequence_then_rc_passes_through_in_pluto_order(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    assert link.arm('test')
    assert wait(lambda: drone.armed)
    assert drone.last_rc()[2] == 1000 and drone.last_rc()[7] == 1500      # arming: throttle low, switch on
    assert wait(lambda: link.snapshot().state == L.ARMED_IDLE)
    fly(link, 0.4, rc=(1510, 1490, 1650, 1505))
    assert link.snapshot().state == L.FLYING and link.snapshot().armed is True
    assert drone.last_rc()[:4] == [1510, 1490, 1650, 1505]
    assert drone.took_off and drone.z > 0.0


def test_invalid_rc_is_rejected_and_counted(rig):
    _drone, link = rig()
    link.arm()
    assert link.set_rc(1500, 1500, 2500, 1500) is False
    assert link.set_rc(1500.0, 1500, 1500, 1500) is False
    assert link.snapshot().rc_rejected == 2


def test_deadman_holds_then_lands_and_latches(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: link.snapshot().state == L.ARMED_IDLE)
    fly(link, 0.5, rc=(1560, 1500, 1700, 1500))
    assert drone.z > 0.02
    # candidates stop: first level + hold height ...
    assert wait(lambda: link.snapshot().state == L.DEADMAN_HOLD, 1.0)
    assert drone.last_rc()[:4] == [1500, 1500, 1500, 1500] and drone.last_rc()[7] == 1500
    # ... then the firmware LAND command, exactly once
    assert wait(lambda: link.snapshot().state == L.DEADMAN_LAND, 1.0)
    assert wait(lambda: msp.CMD_LAND in drone.commands)
    assert link.set_rc(1500, 1500, 1700, 1500) is False          # late candidates cannot cancel the landing
    assert wait(lambda: not drone.armed, 6.0)
    assert wait(lambda: link.snapshot().latch_reason == 'LANDED_AND_DISARMED', 2.0)
    assert drone.commands.count(msp.CMD_LAND) == 1
    assert link.arm() is False                                    # latched: no re-arm without an explicit disarm
    link.disarm('ack')
    assert link.arm() is True


def test_short_rc_gap_recovers_without_landing(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: link.snapshot().state == L.ARMED_IDLE)
    fly(link, 0.3)
    assert wait(lambda: link.snapshot().state == L.DEADMAN_HOLD, 1.0)
    fly(link, 0.3)
    assert link.snapshot().state == L.FLYING and drone.commands == [] and drone.armed


def test_firmware_refusing_to_arm_is_latched(rig):
    drone, link = rig()
    drone.ok_to_arm = False
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: link.snapshot().latch_reason == 'ARM_REJECTED_BY_FIRMWARE', 2.0)
    s = link.snapshot()
    assert s.want_armed is False and s.armed is False
    assert wait(lambda: drone.last_rc()[7] == 1200)


def test_external_disarm_is_latched_and_never_rearmed_silently(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: link.snapshot().state == L.ARMED_IDLE)
    fly(link, 0.3)
    drone.ok_to_arm = False          # e.g. crashed: firmware disarms and will not arm again
    drone.force_disarm()
    end = time.monotonic() + 1.5
    while time.monotonic() < end and link.snapshot().latch_reason is None:
        link.set_rc(1500, 1500, 1600, 1500)
        time.sleep(0.02)
    assert link.snapshot().latch_reason == 'EXTERNAL_DISARM'
    assert wait(lambda: drone.last_rc()[7] == 1200)
    assert link.arm() is False


def test_armed_but_never_commanded_disarms_after_idle_timeout(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: drone.armed)
    assert wait(lambda: link.snapshot().latch_reason == 'ARM_IDLE_TIMEOUT', 2.5)
    assert wait(lambda: not drone.armed)
    assert drone.commands == []


def test_reconnects_after_the_drone_drops_the_connection(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    drone.drop()
    assert wait(lambda: link.snapshot().reconnects >= 2 and link.snapshot().link_ok, 3.0)
    assert drone.connections >= 2


def test_muted_drone_loses_link_ok_but_stays_connected(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    drone.mute = True
    assert wait(lambda: not link.snapshot().link_ok, 1.5)
    assert link.snapshot().connected is True
    drone.mute = False
    assert wait(lambda: link.snapshot().link_ok, 1.5)


def test_no_drone_at_all_keeps_retrying_without_crashing():
    link = L.PlutoLink('D1', '127.0.0.1', 1, make_cfg())      # nothing listens on port 1
    link.start()
    try:
        time.sleep(0.4)
        s = link.snapshot()
        assert s.connected is False and s.link_ok is False and s.state == L.DISCONNECTED
        assert s.last_error and 'connect' in s.last_error
        assert link.arm() is True and link.snapshot().armed is True     # commanded state is kept while offline
    finally:
        link.stop(action='disarm')


def test_drone_appearing_later_is_picked_up():
    probe = MockPluto()
    port = probe.port
    probe.stop()
    link = L.PlutoLink('D1', '127.0.0.1', port, make_cfg())
    link.start()
    drone = None
    try:
        time.sleep(0.3)
        assert link.snapshot().connected is False
        drone = MockPluto(port=port).start()
        assert wait(lambda: link.snapshot().link_ok, 3.0)
    finally:
        link.stop(action='disarm')
        if drone:
            drone.stop()


def test_stop_lands_an_armed_drone(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: link.snapshot().state == L.ARMED_IDLE)
    fly(link, 0.4, rc=(1500, 1500, 1700, 1500))
    link.stop(action='land')
    assert wait(lambda: msp.CMD_LAND in drone.commands, 1.0)
    assert drone.last_rc()[:4] == [1500, 1500, 1500, 1500]


def test_stop_with_disarm_action_cuts_the_motors(rig):
    drone, link = rig()
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    assert wait(lambda: drone.armed)
    link.stop(action='disarm')
    assert wait(lambda: not drone.armed, 1.0)
    assert drone.commands == []


def test_assumed_armed_source_does_not_need_status(rig):
    drone, link = rig(arming={'armed_source': 'assumed', 'idle_disarm_s': 30.0})
    drone.ok_to_arm = False
    assert wait(lambda: link.snapshot().link_ok)
    link.arm()
    time.sleep(1.0)
    s = link.snapshot()
    assert s.latch_reason is None and s.armed is True         # never ARM_REJECTED: status is not consulted


def test_arm_requested_while_the_link_is_down_is_not_rejected_on_connect():
    probe = MockPluto()
    port = probe.port
    probe.stop()
    link = L.PlutoLink('D1', '127.0.0.1', port, make_cfg())
    link.start()
    drone = None
    try:
        assert link.arm('early') is True
        time.sleep(1.0)                                   # longer than confirm_timeout_s (0.6 s)
        drone = MockPluto(port=port).start()
        assert wait(lambda: drone.armed, 3.0)
        assert link.snapshot().latch_reason is None and link.snapshot().armed is True
    finally:
        link.stop(action='disarm')
        if drone:
            drone.stop()
