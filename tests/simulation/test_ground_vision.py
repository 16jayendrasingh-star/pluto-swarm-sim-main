"""Image-level marker detection and arbitrary starting-ground-positions smoke tests."""
import numpy as np
import pytest
from swarm_v4.simulation.ground_vision_audit import audit,scattered_starts
from swarm_v4.simulation.marker_vision import ArucoImageCamera,CameraConfig


def test_scattered_not_prelined():
    starts=scattered_starts(10,seed=22)
    xy=np.array([p[:2] for p in starts.values()])
    assert np.std(xy[:,0])>0.2 and np.std(xy[:,1])>0.2
    assert all(p[2]==0. for p in starts.values())
    assert min(np.linalg.norm(xy[i]-xy[j]) for i in range(10) for j in range(i))>=0.75


@pytest.mark.parametrize('n',[4,7,10])
def test_actual_marker_pixel_detection(n):
    result=audit(n=n,task='circle',seed=22)
    assert result['detected']==n
    assert not result['missing_ids']
    assert result['acquisition_allowed']
    assert max(result['image_ground_xy_error_m'].values())<.025
    assert result['circle_entire_orbit_in_fov']


def test_fov_blocks_invisible_starts():
    result=audit(n=10,seed=22,camera=CameraConfig(
        camera_z_m=3.,horizontal_fov_deg=45.,width=1280,height=960))
    assert result['detected']<10
    assert not result['acquisition_allowed']


def test_can_detect_marker_without_truth_xy_input():
    camera=ArucoImageCamera()
    image,_=camera.render({5:np.array([0.7,-0.35,0.])})
    found,unknown=camera.detect(image,{5:0.},{5:'D6'})
    assert not unknown
    assert 'D6' in found
    assert np.linalg.norm(found['D6']['xy_m']-[.7,-.35])<.02


def test_planner_rejects_out_of_camera_orbit_without_changing_default():
    from swarm_v4.planner.models import PlannerConfig
    from swarm_v4.planner.geometry import choose_formation
    starts=np.array([[0,1,.9],[-1,0,.9],[0,-1,.9],[1,0,.9],[1,1,.9],[-1,-1,.9],[1,-1,.9],[-1,1,.9]],float)
    c=PlannerConfig(camera_wave_bounds_xy=(-.45,.45,-.45,.45))
    c.check()
    with pytest.raises(ValueError,match='No safe line/circle'):
        choose_formation(starts,'circle',c)
    # Default config still offers a circle in the normal arena.
    f,_=choose_formation(starts,'circle',PlannerConfig())
    assert f.radius>0.7
