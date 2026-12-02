"""RC ownership arbitration, heading fusion, and the browser-camera HTTP endpoint (real localhost HTTP)."""
import copy
import http.client
import json
import math
import time

import cv2
import numpy as np
import pytest

from swarm_v4.hardware.bridge_core import HeadingFusion, RcArbiter, wrap
from swarm_v4.hardware.config import build_config
from swarm_v4.hardware.web_camera import WebCameraServer

IDS = ['D1', 'D2', 'D3']
CTRL = {'rc_preview': {d: [1500, 1500, 1500, 1510] for d in IDS}}
SUP = {'source': 'supervisor', 'rc_preview': {'D2': [1500, 1500, 1500, 1480]}}


# ------------------------------------------------------------------------------------------------- RC arbiter
def test_before_any_supervisor_message_only_the_controller_is_heard():
    a = RcArbiter(IDS)
    assert set(a.accept(CTRL, 0.0)) == set(IDS)
    assert a.accept(SUP, 0.0) == {} and a.dropped['wrong_owner'] == 1


def test_owner_decides_per_drone():
    a = RcArbiter(IDS)
    a.on_formation_status({'rc_owner': {'D1': 'controller', 'D2': 'supervisor', 'D3': 'none'}}, 10.0)
    assert set(a.accept(CTRL, 10.1)) == {'D1'}
    assert set(a.accept(SUP, 10.1)) == {'D2'}
    a.on_formation_status({'rc_owner': {'D1': 'controller', 'D2': 'shadow', 'D3': 'controller'}}, 10.2)
    assert set(a.accept(CTRL, 10.3)) == {'D1', 'D3'}          # shadow: the controller computes but must not fly D2
    assert set(a.accept(SUP, 10.3)) == {'D2'}


def test_silent_supervisor_hands_everything_to_the_controllers_deadman():
    a = RcArbiter(IDS, owner_timeout_s=0.5)
    a.on_formation_status({'rc_owner': {d: 'supervisor' for d in IDS}}, 0.0)
    assert a.accept(CTRL, 0.4) == {}
    assert set(a.accept(CTRL, 0.6)) == set(IDS)


@pytest.mark.parametrize('msg', [None, [], 'x', {}, {'rc_preview': [1, 2]}, {'rc_preview': None}])
def test_malformed_messages_are_dropped(msg):
    a = RcArbiter(IDS)
    assert a.accept(msg, 0.0) == {} and a.dropped['malformed'] == 1


def test_unknown_drone_ids_are_ignored():
    a = RcArbiter(IDS)
    assert set(a.accept({'rc_preview': {'D9': [1500] * 4, 'D1': [1500] * 4}}, 0.0)) == {'D1'}
    assert a.dropped['unknown_drone'] == 1
    a.on_formation_status({'rc_owner': 'broken'}, 0.0)         # ignored, owner stays unknown
    assert a.owner is None


# ------------------------------------------------------------------------------------------------- heading
def cfg(**heading):
    c = copy.deepcopy(build_config({'drones': {'D1': {'ip': '10.0.0.1'}}}))
    c['heading'].update(heading)
    return c


def run_fusion(f, true_yaw, compass_bias_deg, seconds=3.0, camera_latency=0.12, t0=100.0):
    """Feed IMU at 50 Hz and marker yaw at 20 Hz (late by camera_latency). true_yaw(t) is the map-frame yaw."""
    out, t = [], t0
    n = int(seconds * 50)
    for k in range(n):
        t = t0 + k * 0.02
        heading_deg = (-math.degrees(true_yaw(t)) + compass_bias_deg) % 360.0      # compass: clockwise positive
        yaw = f.update_imu(heading_deg, t)
        if yaw is not None:
            out.append((t, yaw))
        if k % 3 == 0 and t - camera_latency >= t0:
            f.update_marker(true_yaw(t - camera_latency), t - camera_latency, t)
    return out


def test_fused_heading_learns_the_compass_offset_on_the_ground():
    f = HeadingFusion(cfg())
    out = run_fusion(f, lambda t: 0.7, compass_bias_deg=143.0)
    assert out, 'no heading published'
    assert out[0][0] > 100.2                                   # nothing before min_fixes marker fixes
    assert all(abs(wrap(y - 0.7)) < math.radians(1.0) for _, y in out)
    assert f.status()['ready'] is True


def test_fused_heading_follows_a_turn_at_imu_rate_despite_camera_latency():
    f = HeadingFusion(cfg())
    yaw = lambda t: 0.3 + 0.5 * max(0.0, t - 101.0)            # starts turning at 0.5 rad/s after 1 s
    out = run_fusion(f, yaw, compass_bias_deg=-60.0, seconds=4.0)
    late = [(t, y) for t, y in out if t > 102.0]
    assert late and max(abs(wrap(y - yaw(t))) for t, y in late) < math.radians(3.0)


def test_no_heading_without_marker_fixes_or_with_stale_ones():
    f = HeadingFusion(cfg())
    assert all(f.update_imu(10.0, 1.0 + 0.02 * k) is None for k in range(100))
    f.update_marker(0.5, 0.0, 5.0)                             # 5 s old: ignored
    assert f.fixes == 0 and f.status()['ready'] is False
    assert f.update_imu(float('nan'), 9.0) is None


def test_wrong_imu_sign_is_absorbed_by_the_offset_for_a_static_drone():
    f = HeadingFusion(cfg(imu_sign=1.0))
    out = run_fusion(f, lambda t: -2.0, compass_bias_deg=20.0)
    assert out and all(abs(wrap(y + 2.0)) < math.radians(1.0) for _, y in out)


def test_marker_mode_publishes_marker_yaw_with_its_capture_time():
    f = HeadingFusion(cfg(source='marker', min_fixes=2))
    assert f.update_marker(1.0, 10.0, 10.1) is None
    assert f.update_marker(1.1, 10.05, 10.15) == (pytest.approx(1.1), 10.05)
    assert f.update_imu(90.0, 10.2) is None                    # IMU heading is not used in this mode


# ------------------------------------------------------------------------------------------------- web camera
def jpeg(width=320, height=180, value=120):
    ok, data = cv2.imencode('.jpg', np.full((height, width), value, np.uint8))
    assert ok
    return data.tobytes()


@pytest.fixture
def server():
    made = []

    def build(**over):
        c = copy.deepcopy(build_config({'drones': {'D1': {'ip': '10.0.0.1'}}})['camera'])
        c.update(http_host='127.0.0.1', http_port=0)
        c.update(over)
        events = {'frames': 0, 'controls': []}
        s = WebCameraServer(c, on_frame=lambda: events.__setitem__('frames', events['frames'] + 1),
                            on_control=events['controls'].append).start()
        made.append(s)
        return s, events

    yield build
    for s in made:
        s.stop()


def call(s, method, path, body=None):
    conn = http.client.HTTPConnection('127.0.0.1', s.port, timeout=3)
    try:
        conn.request(method, path, body=body, headers={'Content-Type': 'image/jpeg'} if body else {})
        r = conn.getresponse()
        return r.status, r.read(), r.getheader('Content-Type')
    finally:
        conn.close()


def test_page_config_time_and_status(server):
    s, _ = server()
    status, body, ctype = call(s, 'GET', '/')
    assert status == 200 and b'getUserMedia' in body and ctype.startswith('text/html')
    status, body, _ = call(s, 'GET', '/config')
    assert json.loads(body) == {'width': 1920, 'height': 1080, 'fps': 30, 'jpeg_quality': 0.8, 'device_label': ''}
    status, body, _ = call(s, 'GET', '/time')
    assert abs(json.loads(body)['t'] - time.time()) < 1.0
    s.set_status({'perception': {'ready': True}})
    st = json.loads(call(s, 'GET', '/status')[1])
    assert st['perception'] == {'ready': True} and st['controls_enabled'] is False
    assert call(s, 'GET', '/overlay.jpg')[0] == 204
    s.set_overlay(jpeg())
    assert call(s, 'GET', '/overlay.jpg')[0] == 200
    assert call(s, 'GET', '/nope')[0] == 404


def test_frame_with_a_trustworthy_browser_stamp(server):
    s, ev = server()
    t = time.time() - 0.08
    assert call(s, 'POST', f'/frame?seq=7&t={t:.4f}&err=0.002&w=320&h=180', jpeg())[0] == 204
    f = s.take_frame()
    assert f is not None and f.seq == 7 and f.stamp_source == 'browser'
    assert f.t_capture == pytest.approx(t, abs=1e-3) and f.t_arrival >= f.t_capture
    assert ev['frames'] == 1 and s.take_frame() is None
    img = cv2.imdecode(np.frombuffer(f.jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert img.shape == (180, 320)


@pytest.mark.parametrize('query', ['', '&t=abc&err=0.001', '&t=nan&err=0.001', '&err=0.001',
                                   '&t={future}&err=0.001', '&t={now}&err=0.2'])
def test_untrustworthy_stamps_fall_back_to_the_assumed_latency(server, query):
    s, _ = server(assumed_latency_s=0.1)
    q = query.format(future=time.time() + 5.0, now=time.time())
    assert call(s, 'POST', '/frame?seq=1' + q, jpeg())[0] == 204
    f = s.take_frame()
    assert f.stamp_source == 'assumed' and f.t_arrival - f.t_capture == pytest.approx(0.1, abs=1e-6)
    assert f.t_capture < time.time()                           # never from the future


def test_stale_frames_are_dropped(server):
    s, ev = server(max_frame_age_s=0.3)
    assert call(s, 'POST', f'/frame?t={time.time() - 2.0:.4f}&err=0.001', jpeg())[0] == 204
    assert s.take_frame() is None and s.stats['dropped_stale'] == 1 and ev['frames'] == 0
    assert call(s, 'POST', f'/frame?t={time.time():.4f}&err=0.001', jpeg())[0] == 204
    time.sleep(0.4)                                            # went stale while waiting to be processed
    assert s.take_frame() is None and s.stats['dropped_stale'] == 2


def test_only_the_newest_frame_is_kept(server):
    s, _ = server()
    for k in range(4):
        call(s, 'POST', f'/frame?seq={k}', jpeg(value=40 * k + 20))
    f = s.take_frame()
    assert f.seq == 3 and s.stats['dropped_newer_arrived'] == 3 and s.stats['received'] == 4


@pytest.mark.parametrize('body', [b'', b'hello', b'\x89PNG' + b'0' * 200])
def test_non_jpeg_bodies_are_rejected(server, body):
    s, ev = server()
    assert call(s, 'POST', '/frame', body)[0] == 400
    assert s.take_frame() is None and ev['frames'] == 0 and s.stats['rejected'] == 1


def test_oversized_and_lengthless_posts_are_refused(server):
    s, _ = server()
    conn = http.client.HTTPConnection('127.0.0.1', s.port, timeout=3)
    conn.putrequest('POST', '/frame')
    conn.putheader('Content-Length', str(50 * 1024 * 1024))
    conn.endheaders()
    assert conn.getresponse().status == 413
    conn.close()
    assert call(s, 'GET', '/time')[0] == 200                   # the server is still alive


def test_token_protects_frames_and_controls(server):
    s, ev = server(token='secret')
    assert call(s, 'POST', '/frame', jpeg())[0] == 403
    assert call(s, 'POST', '/frame?token=wrong', jpeg())[0] == 403
    assert call(s, 'POST', '/frame?token=secret', jpeg())[0] == 204
    assert call(s, 'POST', '/control?cmd=kill')[0] == 403 and ev['controls'] == []
    assert call(s, 'POST', '/control?cmd=fly&token=secret')[0] == 400
    assert call(s, 'POST', '/control?cmd=land&token=secret')[0] == 204
    assert call(s, 'POST', '/control?cmd=kill&token=secret')[0] == 204
    assert ev['controls'] == ['land', 'kill']
    assert json.loads(call(s, 'GET', '/status')[1])['controls_enabled'] is True


def test_controls_are_disabled_without_a_token(server):
    s, ev = server()
    assert call(s, 'POST', '/control?cmd=kill')[0] == 403 and ev['controls'] == []


def test_many_frames_over_one_keep_alive_connection(server):
    s, ev = server()
    conn = http.client.HTTPConnection('127.0.0.1', s.port, timeout=3)
    body = jpeg(640, 360)
    for k in range(50):
        conn.request('POST', f'/frame?seq={k}&t={time.time():.4f}&err=0.001', body=body,
                     headers={'Content-Type': 'image/jpeg'})
        r = conn.getresponse()
        r.read()
        assert r.status == 204
    conn.close()
    assert s.stats['received'] == 50 and ev['frames'] == 50 and s.take_frame().seq == 49


def test_single_wrong_marker_yaw_does_not_move_the_heading_but_a_persistent_shift_does():
    f = HeadingFusion(cfg())
    run_fusion(f, lambda t: 0.5, compass_bias_deg=10.0, seconds=2.0)
    before = f.offset
    f.update_marker(0.5 + math.pi / 2, 102.0, 102.05)           # one marker read 90 degrees wrong
    assert f.offset == before and f.outliers == 1
    f.update_imu((-math.degrees(0.5) + 10.0) % 360.0, 102.1)
    f.update_marker(0.5, 102.08, 102.12)                        # a good fix clears the outlier run
    for k in range(20):                                         # the compass really jumped by 60 degrees
        t = 102.2 + 0.05 * k
        f.update_imu((-math.degrees(0.5) + 70.0) % 360.0, t)
        f.update_marker(0.5, t, t + 0.01)
    assert f.reinits == 1
    assert abs(wrap(f.update_imu((-math.degrees(0.5) + 70.0) % 360.0, 104.0) - 0.5)) < math.radians(2.0)
