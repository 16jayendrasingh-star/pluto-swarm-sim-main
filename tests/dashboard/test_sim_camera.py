"""Simulation tab camera (tag simcam): CameraFeed frame handling + JPEG encoding, and GET /api/camera.jpg (no ROS)."""
import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

np = pytest.importorskip('numpy')
cv2 = pytest.importorskip('cv2')

from pluto_dashboard_adapter.camera import MAX_SIDE_PX, WANT_S, CameraFeed, encode_jpeg  # noqa: E402
from pluto_dashboard_adapter.server import Adapter, make_handler  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


def frame(w=720, h=1232, colour=(0, 0, 255), pad=0):
    img = np.zeros((h, w * 3 + pad), np.uint8)
    img[:, :w * 3] = np.tile(np.array(colour, np.uint8), w)
    return img.tobytes(), w * 3 + pad


def test_encode_scales_portrait_frame_and_keeps_colour():
    data, step = frame(pad=12)                                   # padded rows (step > width*3)
    jpg, w, h = encode_jpeg(720, 1232, step, 'bgr8', data)
    assert max(w, h) == MAX_SIDE_PX and h > w                    # portrait kept, scaled to the limit
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[:2] == (h, w)
    b, g, r = img[h // 2, w // 2]
    assert r > 200 and b < 40 and g < 40                         # bgr8 red stays red


def test_encode_rgb8_is_converted_and_bad_input_rejected():
    data, step = frame(w=40, h=30, colour=(255, 0, 0))           # rgb8 red
    jpg, w, h = encode_jpeg(40, 30, step, 'rgb8', data)
    assert (w, h) == (40, 30)                                    # small frames are not scaled up
    b, g, r = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)[15, 20]
    assert r > 200 and b < 40
    with pytest.raises(ValueError):
        encode_jpeg(40, 30, step, '16UC1', data)
    with pytest.raises(ValueError):
        encode_jpeg(40, 30, step, 'bgr8', data[:100])


def test_feed_wait_cache_age_reset_and_want_window():
    clk = Clock()
    cam = CameraFeed(clock=clk)
    assert not cam.wanted()
    data, info = cam.jpeg()
    assert data is None and 'Waiting for camera frames' in info['reason']
    cam.want()
    assert cam.wanted()
    clk.t += WANT_S + 0.1
    assert not cam.wanted()                                      # nobody watching -> bridge unsubscribes
    raw, step = frame(w=64, h=48)
    cam.on_image(64, 48, step, 'bgr8', raw, 12.5)
    clk.t += 0.4
    a, info = cam.jpeg()
    b, _ = cam.jpeg()
    assert a is b                                                # encoded once per frame
    assert info['ageS'] == pytest.approx(0.4) and info['stamp'] == 12.5 and (info['width'], info['height']) == (64, 48)
    cam.on_image(64, 48, step, 'bgr8', raw, 13.0)
    assert cam.jpeg()[0] is not a                                # new frame -> new JPEG
    cam.reset()
    assert cam.jpeg()[0] is None and cam.frames == 0


def get(port, path):
    try:
        with urllib.request.urlopen(f'http://127.0.0.1:{port}{path}', timeout=10) as r:
            return r.status, r.headers, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers, e.read()


@pytest.fixture()
def server(tmp_path):
    ad = Adapter(88, True, True, str(tmp_path), ['http://127.0.0.1:5173'])   # test feed: no ROS
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(ad))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield ad, srv.server_address[1]
    ad.close()
    srv.shutdown()


def test_route_test_feed_says_no_camera(server):
    _, port = server
    code, _, body = get(port, '/api/camera.jpg')
    assert code == 404 and 'no camera frames' in json.loads(body)['reason']


def test_route_serves_jpeg_from_a_ros_like_bridge(server):
    ad, port = server

    class FakeBridge:                                            # what RosBridge exposes to the server
        kind = 'ros'

        def __init__(self):
            self.camera = CameraFeed()

        def alive(self):
            return True

    real = ad.bridge
    ad.bridge = FakeBridge()
    try:
        ad.ingest = None
        code, _, body = get(port, '/api/camera.jpg')
        assert code == 503 and 'No simulation running' in json.loads(body)['reason']
        ad.ingest = object()                                     # a run exists
        code, _, body = get(port, '/api/camera.jpg')
        assert code == 503 and 'Waiting for camera frames' in json.loads(body)['reason']
        assert ad.bridge.camera.wanted()                         # the request asked the bridge to subscribe
        raw, step = frame(w=720, h=1232)
        ad.bridge.camera.on_image(720, 1232, step, 'bgr8', raw, 5.0)
        code, headers, body = get(port, '/api/camera.jpg')
        assert code == 200 and headers['Content-Type'] == 'image/jpeg' and headers['Cache-Control'] == 'no-store'
        info = json.loads(headers['X-Camera-Info'])
        assert (info['width'], info['height']) == (421, 720) and info['sourceWidth'] == 720
        assert cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR).shape[:2] == (720, 421)
    finally:
        ad.ingest = None
        ad.bridge = real
