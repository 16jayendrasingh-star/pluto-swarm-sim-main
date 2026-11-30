"""MSP frames, stream parser, RC mapping and the hardware config loader (no sockets, no ROS)."""
import copy
import struct

import pytest

from swarm_v4.hardware import pluto_msp as msp
from swarm_v4.hardware.config import DEFAULTS, HardwareConfigError, build_config, marker_table, arena_bounds
from swarm_v4.hardware.rc_map import RcMapError, map_candidate, map_throttle


def drones(n=2, ip=True):
    return {f'D{k + 1}': ({'ip': f'192.168.1.{10 + k}'} if ip else {}) for k in range(n)}


# ---------------------------------------------------------------------------------------------- frames
def test_set_raw_rc_frame_matches_plutocontrol_layout():
    f = msp.set_raw_rc(1500, 1510, 1000, 1490, 1500, 1000, 1500, 1200)
    assert f[:3] == b'$M<' and f[3] == 16 and f[4] == 200
    assert struct.unpack('<8H', f[5:21]) == (1500, 1510, 1000, 1490, 1500, 1000, 1500, 1200)
    checksum = 0
    for b in f[3:-1]:
        checksum ^= b
    assert f[-1] == checksum


@pytest.mark.parametrize('bad', [999, 2001, 1500.0, True, None])
def test_set_raw_rc_rejects_bad_channel(bad):
    with pytest.raises(msp.MSPError):
        msp.set_raw_rc(1500, 1500, bad, 1500, 1500, 1000, 1500, 1200)


def test_set_command_is_uint16_as_the_firmware_reads_it():
    f = msp.set_command(msp.CMD_LAND)
    assert f[3] == 2 and f[4] == 217 and f[5:7] == b'\x02\x00'
    with pytest.raises(msp.MSPError):
        msp.set_command(7)


def test_decoders_round_trip():
    assert msp.decode_attitude(msp.encode_attitude(-3.5, 12.0, 271)) == msp.Attitude(-3.5, 12.0, 271.0)
    alt = msp.decode_altitude(msp.encode_altitude(-0.37, 0.25))
    assert alt.z_m == pytest.approx(-0.37) and alt.vz_mps == pytest.approx(0.25)
    assert msp.decode_status(msp.encode_status(True)).armed is True
    assert msp.decode_status(msp.encode_status(False)).armed is False
    assert msp.decode_analog(msp.encode_analog(3.87, 64)).voltage_v == pytest.approx(3.87)
    with pytest.raises(msp.MSPError):
        msp.decode_attitude(b'\0' * 5)
    with pytest.raises(msp.MSPError):
        msp.decode_status(b'\0' * 4)


# ---------------------------------------------------------------------------------------------- parser
def test_parser_handles_split_frames_and_garbage():
    a = msp.frame(msp.MSP_ATTITUDE, msp.encode_attitude(1, 2, 3), b'>')
    b = msp.frame(msp.MSP_ALTITUDE, msp.encode_altitude(1.0, 0.0), b'>')
    # '$M>xx' is a false header announcing 120 payload bytes: the parser can only discard it once that many bytes
    # have arrived, and must then still deliver every real frame that was hiding behind it, in order
    tail = msp.frame(msp.MSP_STATUS, msp.encode_status(True), b'>') * 12
    stream = b'\x00garbage$' + a + b'$M>' + b'xx' + b + tail
    p = msp.FrameParser()
    got = []
    for i in range(len(stream)):                  # one byte at a time: worst case fragmentation
        got += p.feed(stream[i:i + 1])
    assert [(d, c) for d, c, _ in got] == ([('>', msp.MSP_ATTITUDE), ('>', msp.MSP_ALTITUDE)]
                                           + [('>', msp.MSP_STATUS)] * 12)
    assert got[0][2] == msp.encode_attitude(1, 2, 3)
    assert p.errors > 0


def test_parser_skips_bad_checksum_and_recovers():
    good = msp.frame(msp.MSP_STATUS, msp.encode_status(True), b'>')
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    p = msp.FrameParser()
    assert [c for _, c, _ in p.feed(bytes(bad) + good + good)] == [msp.MSP_STATUS, msp.MSP_STATUS]
    assert p.errors >= 1


def test_parser_buffer_is_bounded():
    p = msp.FrameParser(max_buffer=256)
    for _ in range(100):
        p.feed(b'$M>' + b'\xff' * 60)            # claims 255 payload bytes that never complete
    assert len(p.buffer) <= 256 + 64
    assert p.feed(msp.frame(msp.MSP_STATUS, msp.encode_status(False), b'>') * 2)[-1][1] == msp.MSP_STATUS


def test_payload_containing_header_bytes_is_not_misparsed():
    payload = b'$M>' + b'\x01\x02\x03'
    f = msp.frame(msp.MSP_ATTITUDE, payload, b'>')
    assert msp.FrameParser().feed(f) == [('>', msp.MSP_ATTITUDE, payload)]


# ---------------------------------------------------------------------------------------------- RC map
RC = copy.deepcopy(DEFAULTS['rc'])


def test_candidate_order_is_swapped_to_pluto_order():
    # candidate = roll, pitch, YAW, THROTTLE -> pluto = roll, pitch, THROTTLE, YAW
    roll, pitch, throttle, yaw = map_candidate([1520, 1480, 1510, 1500], RC, {})
    assert (roll, pitch, yaw) == (1520, 1480, 1510)
    assert throttle == 1500


def test_althold_throttle_jumps_the_firmware_dead_band():
    assert map_throttle(1500, RC, {}) == 1500
    assert map_throttle(1501, RC, {}) == 1500            # below deadband_eps: hold
    assert map_throttle(1510, RC, {}) == 1550            # 40 dead band + 10
    assert map_throttle(1490, RC, {}) == 1450
    assert map_throttle(2100, RC, {}) == 1900            # clamped
    assert map_throttle(900, RC, {}) == 1100


def test_direct_throttle_uses_the_drones_hover_value():
    rc = copy.deepcopy(RC)
    rc['throttle']['mode'] = 'direct'
    assert map_throttle(1520, rc, {'hover_throttle': 1420}) == 1440
    with pytest.raises(RcMapError):
        map_throttle(1520, rc, {})


def test_signs_gains_trims_and_stick_limit():
    rc = copy.deepcopy(RC)
    rc.update(roll_sign=-1.0, pitch_gain=2.0, max_stick_counts=100)
    roll, pitch, _thr, yaw = map_candidate([1530, 1530, 1900, 1500], rc, {'roll_trim': 5, 'pitch_trim': -5})
    assert roll == 1475 and pitch == 1555 and yaw == 1600      # yaw clamped to +-100
    assert map_candidate([1900, 1500, 1500, 1500], rc, {})[0] == 1400


@pytest.mark.parametrize('bad', [[1500, 1500, 1500], [1500, float('nan'), 1500, 1500], [1500, 1500, 1500, 5000],
                                 'abcd', None, [1500, 1500, 1500, 'x']])
def test_bad_candidates_are_rejected_not_repaired(bad):
    with pytest.raises(RcMapError):
        map_candidate(bad, RC, {})


# ---------------------------------------------------------------------------------------------- config
def test_defaults_build_and_fill_marker_ids():
    cfg = build_config({'drones': drones(4)}, require_complete=False)
    assert list(cfg['drones']) == ['D1', 'D2', 'D3', 'D4']
    assert marker_table(cfg) == {0: 'D1', 1: 'D2', 2: 'D3', 3: 'D4'}
    x0, x1, y0, y1 = arena_bounds(cfg)
    assert x1 - x0 == pytest.approx(2.7432) and y1 - y0 == pytest.approx(2.1336)


def test_missing_site_values_only_fail_a_hardware_run():
    build_config({'drones': drones(2, ip=False)}, require_complete=False)
    with pytest.raises(HardwareConfigError) as e:
        build_config({'drones': drones(2, ip=False)}, require_complete=True)
    text = str(e.value)
    assert 'drones.D1.ip' in text and 'drones.D2.ip' in text and 'calibration_file' in text


def test_every_problem_is_reported_at_once():
    with pytest.raises(HardwareConfigError) as e:
        build_config({'drones': {'D1': {'ip': '10.0.0.1', 'prot': 23}}, 'link': {'rc_hz': 5000},
                      'rc': {'roll_sign': 2}, 'typo_section': {}})
    text = str(e.value)
    for needle in ('drones.D1.prot', 'typo_section', ):
        assert needle in text
    with pytest.raises(HardwareConfigError) as e:
        build_config({'drones': drones(1), 'link': {'rc_hz': 5000}, 'rc': {'roll_sign': 2}})
    assert 'link.rc_hz' in str(e.value) and 'rc.roll_sign' in str(e.value)


@pytest.mark.parametrize('data, needle', [
    ({'drones': {'D1': {'ip': '1.1.1.1'}, 'D3': {'ip': '1.1.1.2'}}}, 'consecutive'),
    ({'drones': {'X1': {'ip': '1.1.1.1'}}}, 'D1, D2'),
    ({'drones': {'D1': {'ip': '1.1.1.1'}, 'D2': {'ip': '1.1.1.1'}}}, 'same ip:port'),
    ({'drones': {'D1': {'ip': '1.1.1.1', 'marker_id': 3}, 'D2': {'ip': '1.1.1.2', 'marker_id': 3}}}, 'unique'),
    ({'drones': {'D1': {'ip': 'not an ip!'}}}, 'not an IP'),
    ({'drones': drones(1), 'deadman': {'hold_after_s': 1.0, 'land_after_s': 0.5}}, 'land_after_s'),
    ({'drones': drones(1), 'rc': {'arm_value': 1200}}, 'must differ'),
    ({'drones': drones(1), 'camera': {'mount_height_m': 9.0}}, 'above arena'),
    ({'drones': drones(1), 'camera': {'floor_tags_enabled': True}}, 'floor_tags is empty'),
    ({}, 'at least one drone'),
])
def test_invalid_configs_are_rejected(data, needle):
    with pytest.raises(HardwareConfigError) as e:
        build_config(data)
    assert needle in str(e.value)


def test_same_ip_different_ports_is_allowed_for_the_mock():
    cfg = build_config({'drones': {'D1': {'ip': '127.0.0.1', 'port': 2301}, 'D2': {'ip': '127.0.0.1', 'port': 2302}}})
    assert cfg['drones']['D2']['port'] == 2302


def test_acc_calibration_frame_matches_plutocontrol_calibrate_acceleration():
    # plutocontrol: create_packet_msp(MSP_ACC_CALIBRATION=205, []) == '244d3c00cdcd'
    from swarm_v4.hardware import pluto_msp
    assert pluto_msp.acc_calibration() == bytes.fromhex('244d3c00cdcd')


def test_acc_calibration_config_defaults_and_validation():
    import pytest
    from swarm_v4.hardware.config import HardwareConfigError, build_config
    cfg = build_config({'drones': {'D1': {'ip': '127.0.0.1'}}})
    assert cfg['acc_calibration']['enabled'] is True and cfg['acc_calibration']['max_attempts'] == 2
    off = build_config({'drones': {'D1': {'ip': '127.0.0.1'}}, 'acc_calibration': {'enabled': False}})
    assert off['acc_calibration']['enabled'] is False and off['acc_calibration']['run_s'] == 4.0
    for bad in ({'enabled': 'yes'}, {'max_tilt_deg': 0}, {'max_attempts': 9}, {'run_seconds': 4}):
        with pytest.raises(HardwareConfigError):
            build_config({'drones': {'D1': {'ip': '127.0.0.1'}}, 'acc_calibration': bad})
