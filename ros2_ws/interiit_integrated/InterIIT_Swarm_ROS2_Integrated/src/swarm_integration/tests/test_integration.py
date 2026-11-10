import math
import numpy as np
from swarm_integration.plant import initial_positions,rc_to_world_accel,SimplePlant
from swarm_integration.offline_bench import simulate
from swarm_planner.models import PlannerConfig
from swarm_cascaded_controller.core import Config
from swarm_state_layer.fusion import SwarmFusion


def test_initial_staging_4_to_10_safe():
    for n in range(4,11):
        p=initial_positions(n)
        assert p.shape==(n,3)
        assert np.max(np.abs(p[:,:2]))<2.78
        assert min(np.linalg.norm(p[i]-p[j]) for i in range(n) for j in range(i+1,n))>.50


def test_nominal_rc_matches_hover_and_horizontal_signs():
    assert np.linalg.norm(rc_to_world_accel((1500,1500,1500,1500)))<1e-8
    assert rc_to_world_accel((1500,1520,1500,1500))[0]>0
    assert rc_to_world_accel((1520,1500,1500,1500))[1]<0


def test_first_order_plant_moves_and_has_no_teleportation():
    p=SimplePlant.create([0.,0.,.9]); p.step([0.5,0.,0.],.02)
    assert 0<p.p[0]<.001 and 0<p.v[0]<.02


def test_same_execution_lead():
    assert PlannerConfig().control_lead_s==Config().intended_command_delay_s==.03


def test_gcs_v3_real_estimator_valid_state():
    f=SwarmFusion(['D1'])
    for i in range(24):
        t=20.+i*.04
        f.add_camera_detection('D1',t_capture=t-.02,t_receive=t,point_map_m=[0,0,.90],
                               sigma_m=(.006,.006,.008),now=t)
    s=f.get_state('D1',21.0,command_delay_s=.03)
    assert s.status=='TRACKING'
    assert abs(s.raw.control_time-21.03)<1e-8
    assert max(s.pos_sigma)<.026
    assert np.linalg.norm(s.position-[0,0,.9])<.03


def test_closed_loop_real_three_cores_circle():
    out=simulate(4,'circle',7.,22)
    assert out['wave_started_s'] is not None
    assert out['control_status_counts'].get('SAFE_CANDIDATE',0)>100
    assert out['first_block_reason']==''
    assert out['minimum_actual_separation_m']>.50
    assert out['tracking_rmse_m']<.08


def test_closed_loop_real_three_cores_line():
    out=simulate(4,'line',5.,22)
    assert out['wave_started_s'] is not None
    assert out['control_status_counts'].get('SAFE_CANDIDATE',0)>100
    assert out['first_block_reason']==''
