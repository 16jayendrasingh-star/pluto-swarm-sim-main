"""The executive's preflight gate on the bridge's accelerometer calibration (plant_status.acc_calibration)."""
from swarm_v4.nodes.v4_executive_node import acc_calibration_check


def test_simulated_plant_without_the_field_is_ready():
    assert acc_calibration_check({}, ['D1']) == (True, None, '')
    assert acc_calibration_check({'heading': {}}, ['D1', 'D2'])[0] is True


def test_waits_until_every_drone_is_done_or_skipped():
    st = {'acc_calibration': {'D1': {'state': 'DONE', 'ready': True},
                              'D2': {'state': 'RUNNING', 'ready': False, 'reason': 'sent'}}}
    ok, failed, waiting = acc_calibration_check(st, ['D1', 'D2'])
    assert not ok and failed is None and 'D2 RUNNING' in waiting and 'D1' not in waiting
    st['acc_calibration']['D2'] = {'state': 'SKIPPED', 'ready': True, 'reason': 'dry run'}
    assert acc_calibration_check(st, ['D1', 'D2'])[0] is True


def test_missing_drone_is_waited_for_and_failure_is_reported():
    st = {'acc_calibration': {'D1': {'state': 'FAILED', 'ready': False, 'reason': 'firmware rejected'}}}
    ok, failed, waiting = acc_calibration_check(st, ['D1', 'D2'])
    assert not ok and failed == 'D1: firmware rejected' and 'D2 NO_STATUS' in waiting
