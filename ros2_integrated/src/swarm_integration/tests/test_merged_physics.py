import math
import numpy as np
from swarm_simulation.rigid_body import G, RigidBodyQuad, PlantMismatch
from swarm_simulation.pybullet_world import PyBulletWorld


def hover_body(position, mass_scale=1.0):
    body = RigidBodyQuad(np.asarray(position), mismatch=PlantMismatch(mass_scale=mass_scale))
    body.armed = True
    body.rc = (1500,1500,1500,1500)
    body.motors[:] = math.sqrt(body.q.mass_kg*G/(4*body.q.k_thrust))
    return body


def test_hover_has_correct_force_and_clock():
    body = hover_body([0,0,1])
    world = PyBulletWorld({'D1':body},.005)
    try:
        for _ in range(200):
            world.step(.005)
        assert abs(body.t-1) < 1e-10
        np.testing.assert_allclose(body.p,[0,0,1],atol=.001)
    finally:
        world.close()


def test_tilt_command_requires_physical_attitude_response():
    body = hover_body([0,0,1])
    body.rc = (1500,1570,1500,1500)
    world = PyBulletWorld({'D1':body},.001)
    try:
        world.step(.001)
        assert abs(body.v[0]) < 1e-8
        for _ in range(500):
            world.step(.001)
        assert body.angles[1] > .05 and body.v[0] > .05
    finally:
        world.close()


def test_unknown_extra_mass_reduces_hover_acceleration():
    ordinary = hover_body([0,0,1])
    heavy = hover_body([1,0,1],mass_scale=1.2)
    world = PyBulletWorld({'D1':ordinary,'D2':heavy},.001)
    try:
        world.step(.001)
        assert abs(ordinary.v[2]) < 1e-8
        assert heavy.v[2] < -.001
    finally:
        world.close()


def test_body_contacts_resolve_overlap():
    a = RigidBodyQuad(np.array([0.,0.,1.]))
    b = RigidBodyQuad(np.array([.12,0.,1.]))
    world = PyBulletWorld({'D1':a,'D2':b},.001)
    try:
        for _ in range(100):
            world.step(.001)
        assert np.linalg.norm(a.p-b.p) > .155
    finally:
        world.close()


def test_ground_frame_does_not_create_false_descent():
    from swarm_integration.baseline_fusion import BaselineFusion
    for mode in ('kalman','hybrid-warmup'):
        fusion = BaselineFusion(['D1'],mode)
        for step in range(300):
            now = 1000 + step*.02
            fusion.add_camera_detection('D1',t_capture=now-.06,t_receive=now,
                point_map_m=[0,0,-.005],sigma_m=(.01,.01,.01),marker_type='rgbd',now=now)
            fusion.add_baro('D1',now-.1,-.01)
            fusion.add_acceleration('D1',now,np.zeros(3))
            state = fusion.get_state('D1',now,.03)
        assert abs(state.velocity[2]) < .01
        assert np.linalg.eigvalsh(state.covariance).min() >= 0


def test_barometer_and_imu_cannot_initialize_camera_position():
    from swarm_integration.baseline_fusion import BaselineFusion
    import pytest
    fusion = BaselineFusion(['D1'],'kalman')
    fusion.add_baro('D1',1.,0.)
    fusion.add_acceleration('D1',1.,np.zeros(3))
    with pytest.raises(KeyError):
        fusion.get_state('D1',1.)


def test_baseline_candidates_still_pass_through_safety_gate():
    from swarm_cascaded_controller.core import State, Reference, Heading, SwarmController, Config
    cfg = Config(controller_profile='baseline_pid',dob_mode='inner-thrust')
    states = {};refs = {};headings = {}
    for i in range(4):
        drone = f'D{i+1}'
        position = np.array([.8*(i-1.5),0.,1.])
        states[drone] = State(drone,position,np.zeros(3),10.03,10.,.008)
        refs[drone] = Reference(drone,position,np.zeros(3),np.zeros(3),10.03,10.)
        headings[drone] = Heading(0.,10.,10.)
    controller = SwarmController(cfg)
    assert controller.step(10.,states,refs,headings).status == 'SAFE_CANDIDATE'
    stale = dict(states)
    old = stale['D1']
    stale['D1'] = State('D1',old.p,old.v,9.,9.,old.sigma)
    assert SwarmController(cfg).step(10.,stale,refs,headings).status == 'BLOCKED'


def test_visualization_uses_an_independent_physics_client(monkeypatch):
    from pathlib import Path
    from types import SimpleNamespace
    import pybullet as p
    from swarm_integration import pluto_dynamics
    from swarm_integration.pluto_viewer import PyBulletViewer
    model = Path(__file__).resolve().parents[1] / 'models/pluto_1_2/model.sdf'
    monkeypatch.setattr(pluto_dynamics,'find_model_sdf',lambda: str(model))
    body = RigidBodyQuad(np.array([0.,0.,1.]))
    world = PyBulletWorld({'D1':body},.01)
    viewer = None
    try:
        count = p.getNumBodies(physicsClientId=world.client)
        swarm = SimpleNamespace(sdf={},s=np.array([1.,-1.,1.,-1.]))
        viewer = PyBulletViewer(['D1'],swarm,direct=True)
        viewer.update(np.array([[4.,4.,4.]]),np.array([[1.,0.,0.,0.]]),np.zeros((1,4)),.03)
        assert p.getNumBodies(physicsClientId=world.client) == count
        position,_ = p.getBasePositionAndOrientation(world.uids['D1'],physicsClientId=world.client)
        np.testing.assert_allclose(position,[0,0,1])
    finally:
        if viewer is not None:
            viewer.close()
        world.close()


def test_delayed_measurement_uses_state_at_its_capture_time():
    from swarm_cascaded_controller.baseline.state_filter import KalmanFilterXY, KalmanFilterZ
    horizontal = KalmanFilterXY(dt=.02)
    horizontal.reset(np.zeros(2),np.array([1.,0.]))
    vertical = KalmanFilterZ(dt=.02,replay_altitude_updates=True)
    vertical.reset(1.,vz_init=.5)
    for step in range(1,11):
        now = step*.02
        horizontal.predict(np.zeros(2),sim_time=now)
        vertical.predict(0.,sim_time=now)
    before_xy = horizontal.x.copy()
    before_z = vertical.x.copy()
    capture_time = .14
    horizontal.update(np.array([capture_time,0.]),measurement_time=capture_time)
    vertical.update(1.+.5*capture_time,R_val=.01**2,measurement_time=capture_time)
    np.testing.assert_allclose(horizontal.x,before_xy,atol=1e-12)
    np.testing.assert_allclose(vertical.x,before_z,atol=1e-12)


def test_jittered_estimator_tick_does_not_advance_past_publication_time():
    from swarm_integration.baseline_fusion import BaselineFusion
    fusion = BaselineFusion(['D1'],'kalman')
    fusion.add_camera_detection('D1',t_capture=999.94,t_receive=1000.,
        point_map_m=[0,0,1],sigma_m=(.01,.01,.01),marker_type='rgbd',now=1000.)
    fusion.get_state('D1',1000.)
    fusion.add_acceleration('D1',1000.03,np.array([1.,0.,0.]))
    state = fusion.get_state('D1',1000.03)
    assert fusion.last_tick['D1'] <= 1000.03 + 1e-6
    np.testing.assert_allclose(state.position[0],.5*.03**2,atol=1e-10)
    np.testing.assert_allclose(state.velocity[0],.03,atol=1e-10)
