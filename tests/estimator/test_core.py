import math
import numpy as np
from swarm_v4.state_layer import DroneEstimator, SwarmEstimator, Packet, Config
from swarm_v4.state_layer.simulate import run


def xyz_packet(channel, sample, receive, z=1, seq=1, x=0, y=0):
    return Packet(channel, sample, receive, (x, y, z), (0.02, 0.02, 0.03), seq=seq)


def test_dynamic_swarm_registration():
    f = SwarmEstimator()
    for i in range(10):
        f.register('D' + str(i + 1))
    assert len(f.drones) == 10
    f.unregister('D3')
    assert len(f.drones) == 9
    f.register('D3')
    assert len(f.drones) == 10


def test_full_pipeline_states():
    f = DroneEstimator('D1')
    assert f.add(xyz_packet('xy', 1, 1.02, seq=1, x=0.2, y=0.3), 1.02)
    assert f.add(xyz_packet('cam1', 1, 1.05, z=1.2, seq=2), 1.05)
    assert f.add(xyz_packet('baro', 0.8, 1.1, z=1.1, seq=3), 1.1)
    s = f.estimate(1.10, 0.03)
    assert len(s.x) == 6
    assert abs(s.x[0] - 0.2) < 0.08 and abs(s.x[1] - 0.3) < 0.08
    assert 0.9 < s.x[2] < 1.4
    assert abs(s.control_time - 1.13) < 1e-10
    assert s.P.shape == (6, 6)
    assert set(s.height_sources) == {'cam1', 'baro'}


def test_rewind_out_of_order_near_lagged_baro():
    f = DroneEstimator('D1')
    assert f.add(xyz_packet('xy', 1.0, 1.03, seq=1, x=0, y=0), 1.03)
    assert f.add(xyz_packet('cam1', 1.0, 1.05, z=1.0, seq=2), 1.05)
    before = f.estimate(1.05)
    assert f.add(xyz_packet('baro', 0.8, 1.1, z=1.02, seq=3), 1.1)
    after = f.estimate(1.1)
    assert after.status in ('TRACKING', 'PREDICTED', 'DEGRADED')
    assert 'baro' in after.height_sources
    assert f.anchor.t <= 0.8
    assert after.P[2, 2] > 0


def test_outlier_rejection_and_duplicate_handling():
    f = DroneEstimator('D1')
    f.add(xyz_packet('xy', 1, 1.02, seq=1), 1.02)
    f.add(xyz_packet('cam1', 1, 1.05, z=1, seq=2), 1.05)
    assert not f.add(xyz_packet('cam1', 1, 1.05, z=1, seq=2), 1.1)
    f.add(xyz_packet('baro', 1.1, 1.2, z=6.0, seq=3), 1.2)
    s = f.estimate(1.2)
    assert s.rejected['duplicate'] == 1
    assert s.rejected['outlier'] >= 1
    assert s.x[2] < 2.0


def test_long_dropout_lost():
    f = DroneEstimator('D1')
    f.add(xyz_packet('xy', 1, 1.02, seq=1), 1.02)
    f.add(xyz_packet('cam1', 1, 1.05, z=1, seq=2), 1.05)
    a = f.estimate(1.06)
    b = f.estimate(1.8)
    assert a.status == 'TRACKING'
    assert b.status == 'LOST'


def test_future_and_stale_rejected():
    f = DroneEstimator('D1')
    assert not f.add(xyz_packet('xy', 10, 10, seq=1), 9.0)
    assert not f.add(xyz_packet('baro', 1, 2, seq=2), 4.0)
    assert f.rejected['future'] >= 1
    assert f.rejected['old'] >= 1


def test_swarm_simulation_sane_accuracy():
    a = run(4, 4)
    assert a['accepted_state_samples'] > 500
    assert a['rmse_z_m'] < 0.15
    assert a['rmse_x_m'] < 0.10
