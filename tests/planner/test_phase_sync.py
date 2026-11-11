import math
import numpy as np
import pytest
from swarm_v4.planner.phase_sync import LocalPhaseCoordinator,PhaseSyncConfig
from swarm_v4.planner.models import DroneState,Setpoint
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.simulate import initial_poses


def coordinator(n=4):
    return LocalPhaseCoordinator([f'D{i}' for i in range(n)])


def run_sync(p,errors,ticks=20,radius=None):
    result=None
    for _ in range(ticks):
        result=p.update(errors,.02,circle_radius=radius,
                        rotation_omega=(2*math.pi/18 if radius is not None else 0),
                        horizontal_clearance=.5)
    return result


def test_one_lagger_catches_up_while_others_yield_no_global_pause():
    p=coordinator()
    z=run_sync(p,{'D0':.2,'D1':0.,'D2':0.,'D3':0.})
    assert z.rates['D0']>1.025
    assert all(z.rates[k]<1.0 for k in ('D1','D2','D3'))
    assert all(.75<=rate<=1.25 for rate in z.rates.values())
    assert sum(z.rates.values())==pytest.approx(4.,abs=1e-6)


def test_leader_slows_and_neighbors_take_up_time():
    p=coordinator()
    z=run_sync(p,{'D0':-.2,'D1':0.,'D2':0.,'D3':0.})
    assert z.rates['D0']<.975
    assert all(z.rates[k]>1.0 for k in ('D1','D2','D3'))


def test_collective_lag_does_not_freeze_nominal_clock():
    p=coordinator()
    z=run_sync(p,dict.fromkeys(p.ids,.3))
    assert all(rate==pytest.approx(1.,abs=1e-7) for rate in z.rates.values())


@pytest.mark.parametrize('n',[4,6,8,10])
def test_competing_multiple_lags_have_one_feasible_central_solution(n):
    p=coordinator(n)
    lags={d:(.20 if i%3==0 else -.16 if i%3==1 else .06)
          for i,d in enumerate(p.ids)}
    # Range of circle radius selected for each swarm size.
    R=.56/(2*math.sin(math.pi/n))+.10
    for step in range(280):
        z=p.update(lags,.02,circle_radius=R,rotation_omega=2*math.pi/18,
                   horizontal_clearance=.5)
        rates=np.array(list(z.rates.values()))
        assert min(rates)>=.75999 and max(rates)<=1.24001
        assert rates.sum()==pytest.approx(n,abs=2e-6)
        assert np.isfinite(list(z.offset_seconds.values())).all()
        off=np.array(list(z.offset_seconds.values()))
        gaps=2*math.pi/n+(2*math.pi/18)*(np.roll(off,-1)-off)
        required=2*math.asin(.5/(2*R))
        assert np.min(gaps)>=required-1e-6
        assert np.max(np.abs(off))<=.1500001


def test_solver_returns_offsets_toward_zero_when_errors_clear():
    p=coordinator()
    run_sync(p,{'D0':.18,'D1':0.,'D2':0.,'D3':0.},ticks=50)
    old=np.max(np.abs(p.offset))
    run_sync(p,dict.fromkeys(p.ids,0.),ticks=200)
    assert np.max(np.abs(p.offset))<old-.025


def test_speed_rate_change_is_bounded():
    p=coordinator()
    old=np.zeros(4)
    for step in range(35):
        z=p.update({'D0':.25 if step%2 else -.25,'D1':0.,'D2':0.,'D3':0.},.02)
        current=np.array(list(z.rates.values()))-1
        assert max(abs(current-old))<=p.cfg.speed_slew_per_s*.02+1e-8
        old=current


def test_timestamp_and_velocity_observability_for_wave_turning_point():
    p=coordinator()
    state=DroneState('D0',[0,0,0.9],[0,0,0],stamp=2.0,sigma_m=.001)
    ref=Setpoint('D0',[0,0,.9],[0,0,0],[0,0,-.30],2.,0.,'WAVE')
    # At a vertical turning point, position may match while a lag manifests
    # through vertical velocity error.
    state2=DroneState('D0',[0,0,.9],[0,0,.10],2.,sigma_m=.001)
    lag=p.estimate_lag(ref,state2,2.0,sigma_m=.001)
    assert lag>0.07


def test_zero_observability_returns_zero_lag():
    p=coordinator()
    ref=Setpoint('D0',[0,0,.9],[0,0,0],[0,0,0],1.,0.,'WAVE')
    state=DroneState('D0',[0,0,.8],[0,0,0],1.)
    assert p.estimate_lag(ref,state,1.,state.sigma_m)==0


def test_smooth_rotation_starts_at_zero_speed():
    from swarm_v4.planner.mission import smooth_rotation
    angle,v,a=smooth_rotation(0.,5.,.35)
    assert angle==v==a==0
    angle,v,a=smooth_rotation(5.,5.,.35)
    assert v==pytest.approx(.35)
    assert a==0


def test_planner_has_no_previous_global_error_gating_method():
    p=SwarmPlanner()
    assert not hasattr(p,'_gate')
    assert not hasattr(p,'speed_scale')


@pytest.mark.parametrize('task',['line','circle'])
def test_end_to_end_planner_single_lagger_does_not_change_global_clock(task):
    from swarm_v4.planner.models import PlannerConfig
    p=SwarmPlanner(PlannerConfig())
    initial=initial_poses(4,p.cfg)
    for d,pos in initial.items():
        p.update(DroneState(d,pos,[0,0,0],stamp=0))
    p.request(task)
    assert p.step(0.).status=='ACQUIRE'
    p._begin_wave()
    p.wave_tau=8.0
    for k in range(1,31):
        t=.02*k
        for d in p.ids:
            nominal=p._wave_reference(d,p.wave_tau+.02+p.cfg.control_lead_s,
                                      t+p.cfg.control_lead_s)
            lag=.18 if d==p.ids[0] else 0.
            measured=nominal.position-nominal.velocity*lag
            p.update(DroneState(d,measured,nominal.velocity,stamp=t,sigma_m=.002))
        out=p.step(t)
        assert out.status=='WAVE'
        assert out.info['nominal_wave_speed_fraction']==1.0
    rates=out.info['local_phase_rates']
    assert rates[p.ids[0]]>1.005
    assert any(rates[d]<.999 for d in p.ids[1:])
    assert sum(rates.values())==pytest.approx(4.,abs=1e-5)
    assert p.wave_tau==pytest.approx(8.6,abs=1e-5)
