import math
import numpy as np
from swarm_v4.controller.core import State, Reference, Heading, SwarmController, Config

T = 10.0


def scene(n=4, spacing=0.8, sigma=0.008):
    states = {}
    refs = {}
    headings = {}
    for i in range(n):
        d = f'D{i+1}'
        p = np.array([(i - (n - 1) / 2) * spacing, 0.0, 0.95])
        # All within -2.78..2.78: for 10 use tighter .56 (radius config handled separately)
        states[d] = State(d, p, np.zeros(3), T + 0.03, T, sigma)
        refs[d] = Reference(d, p, np.zeros(3), np.zeros(3), T + 0.03, T)
        headings[d] = Heading(0.0, T, T)
    return states, refs, headings


def assert_only_excluded(x, d, reason=None):
    """F1: the faulty drone has no command and is reported; every other drone is still commanded."""
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert d not in x.commands and d in x.excluded, (x.commands.keys(), x.excluded)
    assert reason is None or x.excluded[d] == reason, x.excluded
    assert set(x.commands) | {d} == set(x.diagnostics['controlled']) | {d} and len(x.commands) >= 1


def test_hover_four():
    s, r, h = scene()
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert all(v.rc[:3] == (1500, 1500, 1500) for v in x.commands.values())


def test_height_error_drives_throttle():
    s, r, h = scene()
    d = 'D1'
    r[d] = Reference(d, r[d].p + [0, 0, 0.08], [0, 0, 0], [0, 0, 0], T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert x.commands[d].rc[3] > 1500


def test_world_to_body_yaw_rotation():
    s, r, h = scene()
    d = 'D1'
    r[d] = Reference(d, r[d].p + [0.05, 0, 0], [0, 0, 0], [0, 0, 0], T + 0.03, T)
    h[d] = Heading(math.pi / 2, T, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert x.commands[d].tilt_roll > 0  # +X world = body-right at yaw +90deg
    assert abs(x.commands[d].tilt_pitch) < 1e-8


def test_estimator_future_timestamp_not_double_predicted():
    s, r, h = scene()
    d = 'D1'
    old = s[d]
    s[d] = State(d, old.p, np.array([0.1, 0, 0]), T + 0.03, T, old.sigma)
    r[d] = Reference(d, old.p, np.array([0.1, 0, 0]), np.zeros(3), T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert abs(x.commands[d].accel[0]) < 1e-7


def test_reject_stale():
    s, r, h = scene()
    d = 'D2'
    z = s[d]
    s[d] = State(d, z.p, z.v, T - 1, T - 1, z.sigma)
    x = SwarmController().step(T, s, r, h)
    # F1 (2026-11-29): only the stale drone is left out, the others are still flown
    assert_only_excluded(x, d, 'STATE_OR_YAW_STALE')
    for k in list(s):
        s[k] = State(k, s[k].p, s[k].v, T - 1, T - 1, s[k].sigma)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'BLOCKED' and not x.commands


def test_reject_missing_yaw():
    s, r, h = scene()
    h.pop('D2')
    x = SwarmController().step(T, s, r, h)
    assert_only_excluded(x, 'D2', 'MISSING_STATE_OR_HEADING')
    h.clear()
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'BLOCKED' and not x.commands


def test_imminent_closing_collision_cannot_output_unsafe_rc():
    s, r, h = scene()
    d1 = 'D1'
    d2 = 'D2'
    x1 = s[d1].p.copy()
    x2 = s[d2].p.copy()
    # Gap 0.50 m closing at 0.6 m/s relative: cannot be braked inside the 0.42 m + 3 sigma
    # separation with the bounded (0.7 m/s^2) acceleration. (0.56 m @ 0.4 m/s is recoverable.)
    x1[0] = -0.25
    x2[0] = 0.25
    for d in ('D3', 'D4'):
        st = s[d]
        ss = st.p.copy()
        ss[1] = 1.2
        s[d] = State(d, ss, [0, 0, 0], T + 0.03, T, 0.008)
        r[d] = Reference(d, ss, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    s[d1] = State(d1, x1, [0.30, 0, 0], T + 0.03, T, 0.008)
    s[d2] = State(d2, x2, [-0.30, 0, 0], T + 0.03, T, 0.008)
    r[d1] = Reference(d1, x1, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    r[d2] = Reference(d2, x2, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    # v4 contract (audit finding B2): an unrecoverable state is NOT a mission-ending exception.
    # The gate returns its best-effort (max-min-margin) command AND flags EMERGENCY (tier 2) so the
    # independent supervisor must escalate. The flag may never be silently dropped.
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert x.diagnostics['emergency'] is True and x.diagnostics['tier'] == 2, x.diagnostics
    assert 'tier2_best_effort' in x.diagnostics['solver']
    assert x.commands['D1'].accel[0] < -0.3 and x.commands['D2'].accel[0] > 0.3, 'must brake/separate'


def test_one_drone_safety_adjustment_is_group_wide():
    s, r, h = scene()
    d1 = 'D1'
    d2 = 'D2'
    # close (but not violating 0.5 m + uncertainty) stationary pair
    for d in ('D3', 'D4'):
        st = s[d]
        ss = st.p.copy()
        ss[1] = 1.2
        s[d] = State(d, ss, [0, 0, 0], T + 0.03, T, 0.006)
        r[d] = Reference(d, ss, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    p1 = np.array([-0.285, -0.01, 0.95])
    p2 = np.array([0.285, 0.01, 0.95])
    s[d1] = State(d1, p1, [0.04, 0, 0], T + 0.03, T, 0.006)
    s[d2] = State(d2, p2, [-0.04, 0, 0], T + 0.03, T, 0.006)
    for d, p in [(d1, p1), (d2, p2)]:
        r[d] = Reference(d, p, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status in ('SAFE_CANDIDATE', 'BLOCKED'), x.reason
    if x.status == 'SAFE_CANDIDATE':
        assert len(x.commands) == 4
        assert x.diagnostics.get('constraints', 0) > 0


def test_ten_drones_circle_with_shared_time():
    s, r, h = scene(n=10)
    R = 1.25
    for i in range(10):
        d = f'D{i+1}'
        p = np.array([R * math.cos(i * 2 * math.pi / 10), R * math.sin(i * 2 * math.pi / 10), 0.9])
        s[d] = State(d, p, [0, 0, 0], T + 0.03, T, 0.006)
        r[d] = Reference(d, p, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert len(x.commands) == 10


def test_planner_reference_expiration():
    s, r, h = scene()
    d = 'D1'
    old = r[d]
    r[d] = Reference(d, old.p, old.v, old.a, old.stamp, T - 0.4)
    assert_only_excluded(SwarmController().step(T, s, r, h), d, 'REFERENCE_STALE')
    for k in list(r):
        r[k] = Reference(k, r[k].p, r[k].v, r[k].a, r[k].stamp, T - 0.4)
    assert SwarmController().step(T, s, r, h).status == 'BLOCKED'


def test_no_throttle_if_unready():
    s, r, h = scene()
    d = 'D1'
    v = s[d]
    s[d] = State(d, v.p, v.v, v.stamp, v.receive_stamp, v.sigma, False)
    x = SwarmController().step(T, s, r, h)
    assert_only_excluded(x, d, 'ESTIMATOR_NOT_FLIGHT_READY')
    for k in list(s):
        s[k] = State(k, s[k].p, s[k].v, s[k].stamp, s[k].receive_stamp, s[k].sigma, False)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'BLOCKED' and x.commands == {}


def test_safety_modifies_collision_course():
    s, r, h = scene()
    for d in ('D3', 'D4'):
        st = s[d]
        ss = st.p.copy()
        ss[1] = 1.2
        s[d] = State(d, ss, [0, 0, 0], T + 0.03, T, 0.006)
        r[d] = Reference(d, ss, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    p1 = np.array([-0.295, 0.0, 0.95])
    p2 = np.array([0.295, 0.0, 0.95])
    for d, p in [('D1', p1), ('D2', p2)]:
        s[d] = State(d, p, [0, 0, 0], T + 0.03, T, 0.006)
        # Intentional collision-course references: controller should change unsafe accelerations
        goal = p + np.array([0.8, 0, 0]) if d == 'D1' else p - np.array([0.8, 0, 0])
        r[d] = Reference(d, goal, [0, 0, 0], [0, 0, 0], T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert x.diagnostics['modified_by_safety']
    # Future approach is limited; safety must not accept the raw +/-0.7 accelerations.
    assert x.commands['D1'].accel[0] < 0.7
    assert x.commands['D2'].accel[0] > -0.7


def test_geofence_future_braking():
    s, r, h = scene()
    d = 'D4'
    p = s[d].p.copy()
    p[0] = 2.72
    s[d] = State(d, p, [0.45, 0, 0], T + 0.03, T, 0.006)
    r[d] = Reference(d, p, [0.45, 0, 0], [0, 0, 0], T + 0.03, T)
    x = SwarmController().step(T, s, r, h)
    # Collision-free but already too fast to remain within bounded geofence.
    # v4: best-effort braking + EMERGENCY flag (tier 2) instead of a hard block.
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert x.diagnostics['emergency'] is True, x.diagnostics
    assert x.commands['D4'].accel[0] < -0.3, 'must brake hard toward the interior'


def test_reject_state_predicted_beyond_actuation():
    s, r, h = scene()
    d = 'D2'
    st = s[d]
    s[d] = State(d, st.p, st.v, T + 0.09, T, st.sigma)
    x = SwarmController().step(T, s, r, h)
    assert_only_excluded(x, d)
    s = {k: State(k, v.p, v.v, T + 0.09, T, v.sigma) for k, v in s.items()}
    assert SwarmController().step(T, s, r, h).status == 'BLOCKED'


def test_yaw_hold_generates_rate_correction():
    s, r, h = scene()
    core = SwarmController()
    good = core.step(T, s, r, h)
    assert good.status == 'SAFE_CANDIDATE'
    t2 = T + 0.02
    for d in s:
        st = s[d]
        s[d] = State(d, st.p, st.v, t2 + 0.03, t2, st.sigma)
        ref = r[d]
        r[d] = Reference(d, ref.p, ref.v, ref.a, t2 + 0.03, t2)
        h[d] = Heading(0.15, t2, t2)
    x = core.step(t2, s, r, h)
    assert x.status == 'SAFE_CANDIDATE', x.reason
    assert all(x.commands[d].rc[2] < 1500 for d in s)


def test_uncertainty_growth_reasonably_conservative():
    s, r, h = scene()
    st = s['D1']
    assert st.uncertainty_at(st.stamp + 0.10) > st.sigma


def _tick_input(now, offset=0.0):
    states, refs, headings = scene()
    for d in states:
        st = states[d]
        states[d] = State(d, st.p, st.v, now + 0.03, now, st.sigma)
        ref = refs[d]
        refs[d] = Reference(d, ref.p + np.array([offset, 0, 0]), ref.v, ref.a, now + 0.03, now)
        headings[d] = Heading(0.0, now, now)
    return states, refs, headings


def test_true_multirate_10_position_and_50_velocity():
    core = SwarmController(Config(outer_hz=10.0))  # scheduler mechanics at an explicit 10 Hz outer rate
    flags = []
    for k in range(51):
        now = 10.0 + k * 0.02
        s, r, h = _tick_input(now, offset=0.02)
        out = core.step(now, s, r, h)
        assert out.status == 'SAFE_CANDIDATE', out.reason
        flags.append(out.diagnostics['position_outer_updated'])
    assert sum(flags) == 11  # t=0, 0.1, ..., 1.0
    assert core.outer_update_count == 11
    assert core.inner_update_count == 51
    assert flags[:7] == [True, False, False, False, False, True, False]


def test_default_multirate_25_position_and_50_velocity():
    core = SwarmController(Config())  # tuned default: outer 25 Hz, inner 50 Hz
    flags = []
    for k in range(51):
        now = 10.0 + k * 0.02
        s, r, h = _tick_input(now, offset=0.02)
        out = core.step(now, s, r, h)
        assert out.status == 'SAFE_CANDIDATE', out.reason
        flags.append(out.diagnostics['position_outer_updated'])
    assert sum(flags) == 26  # t=0, 0.04, ..., 1.0
    assert flags[:5] == [True, False, True, False, True]


def test_position_correction_held_but_planner_velocity_ff_is_live():
    cfg = Config(vel_ki=np.zeros(3), pos_ki=np.zeros(3), vel_kd=np.zeros(3), outer_hz=10.0)
    core = SwarmController(cfg)
    a = []
    for k in range(4):
        now = T + 0.02 * k
        s, r, h = _tick_input(now, offset=0.04 if k == 0 else 0.10)
        if k == 3:  # changing planner v_ff on an inner-only tick must take effect
            for d in r:
                ref = r[d]
                r[d] = Reference(d, ref.p, [0.02, 0, 0], ref.a, ref.stamp, now)
        out = core.step(now, s, r, h)
        assert out.status == 'SAFE_CANDIDATE', out.reason
        assert out.diagnostics['position_outer_updated'] == (k == 0)
        a.append(out.commands['D1'].accel[0])
    assert abs(a[0] - a[1]) < 1e-9  # changed position error does NOT trigger outer early
    assert a[3] > a[2]  # new v_ff IS processed at inner frequency


def test_outer_correction_updates_after_100ms_not_20ms():
    core = SwarmController(Config(outer_hz=10.0))
    seen = []
    for k in range(6):
        now = T + 0.02 * k
        s, r, h = _tick_input(now, offset=0.03 if k == 0 else 0.08)
        out = core.step(now, s, r, h)
        assert out.status == 'SAFE_CANDIDATE', out.reason
        seen.append(core.held_position_correction['D1'][0])
    assert seen[:5] == [seen[0]] * 5
    assert seen[5] > seen[0]


def test_integrator_uses_actual_dt_and_position_only_outer():
    cfg = Config(pos_ki=np.array([0.1, 0, 0]), vel_ki=np.array([0.01, 0, 0]), outer_hz=10.0)
    core = SwarmController(cfg)
    ts = [T, T + 0.02, T + 0.04, T + 0.06, T + 0.08, T + 0.10]
    for k, now in enumerate(ts):
        s, r, h = _tick_input(now, offset=0.01)
        out = core.step(now, s, r, h)
        assert out.status == 'SAFE_CANDIDATE', out.reason
        if k == 4:
            assert abs(core.int_p['D1'][0]) < 1e-12
    assert abs(core.int_p['D1'][0] - 0.001) < 1e-8
    assert core.int_v['D1'][0] > 0


def test_overdue_inner_tick_blocks_without_catching_up_unsafe_integral():
    core = SwarmController()
    s, r, h = _tick_input(T)
    assert core.step(T, s, r, h).status == 'SAFE_CANDIDATE'
    s, r, h = _tick_input(T + 0.075)
    out = core.step(T + 0.075, s, r, h)
    assert out.status == 'BLOCKED' and out.reason == 'CONTROL_LOOP_GAP'
    assert core.last_t is None and not core.held_position_correction
    s, r, h = _tick_input(T + 0.10)
    assert core.step(T + 0.10, s, r, h).status == 'SAFE_CANDIDATE'


def test_phase_change_does_not_reuse_position_hold():
    core = SwarmController()
    s, r, h = _tick_input(T, offset=0.04)
    assert core.step(T, s, r, h, 'ACQUIRE').status == 'SAFE_CANDIDATE'
    s, r, h = _tick_input(T + 0.02, offset=0.0)
    out = core.step(T + 0.02, s, r, h, 'WAVE')
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert out.diagnostics['position_outer_updated']
    assert abs(core.held_position_correction['D1'][0]) < 1e-10


def test_invalid_timing_ratio_is_rejected():
    import pytest

    with pytest.raises(ValueError):
        Config(outer_hz=13, inner_hz=50)


def test_timing_monitor_distinguishes_future_predicted_stamp():
    from swarm_v4.controller.timing import TimingMonitor

    m = TimingMonitor()
    for k in range(60):
        m.observe('estimated_state', 10 + k * 0.02, 10 + k * 0.02 + 0.03)
    stats = m.snapshot()['estimated_state']
    assert abs(stats['observed_arrival_hz'] - 50) < 1e-6
    assert stats['receive_minus_header_stamp_p99_ms'] < 0  # not a negative physical latency!


def test_source_capture_age_cannot_be_hidden_by_estimator_publish_rate():
    from swarm_v4.controller.timing import effective_sensor_ages

    health = {'age_s': {'xy': 0.21, 'cam1': 0.35, 'baro': 0.31}}
    xy, z = effective_sensor_ages(health, 0.03, 0.01)
    assert xy > 0.15 and z > 0.20
    assert effective_sensor_ages({'age_s': {'xy': float('inf'), 'baro': 0.1}}, 0.01) is None


def test_capture_timing_analysis(tmp_path):
    from examples.timing_analysis import analyze

    csvpath = tmp_path / 'captures.csv'
    csvpath.write_text(
        'stream,sample_stamp_s,arrival_stamp_s\n'
        + ''.join(f'camera_xy,{1+k/30:.7f},{1+k/30+.024:.7f}\n' for k in range(45))
    )
    r = analyze(str(csvpath))['camera_xy']
    assert 29.9 < r['median_capture_hz'] < 30.1
    assert 23.9 < r['capture_to_receive_p99_ms'] < 24.1
    assert 2.9 < r['fresh_samples_per_outer_period_approx'] < 3.1
    assert 1.6 < r['inner_ticks_per_sample_approx'] < 1.8
