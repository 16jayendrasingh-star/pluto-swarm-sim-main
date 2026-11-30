"""HTTP endpoint for a browser-captured webcam (the container cannot open /dev/video0 itself).

  GET  /              the capture page (web_page.PAGE)
  GET  /config        camera request settings for the page (resolution, fps, JPEG quality)
  GET  /time          {"t": server time [s]}  -> the page measures its clock offset to the server
  POST /frame?seq=&t=&err=&w=&h=   body = one JPEG. t = capture time already converted to the SERVER clock,
                      err = the page's bound on that conversion [s]
  GET  /status        JSON the node provides (perception state, drones, mission phase)
  GET  /overlay.jpg   latest detection overlay (live view)
  POST /control?cmd=land|kill      operator request; only when a token is configured, and only with that token

Only the NEWEST frame is kept: if the consumer is slower than the camera, older frames are dropped (and counted)
instead of queued, because a late frame is worse than no frame for a control loop.

Frame timing. The page stamps frames with the capture time on the server's clock. That stamp is used when it is
plausible: its stated error is within `max_clock_error_s` and the frame is not from the future. Otherwise the frame
is stamped `arrival - assumed_latency_s` and counted as `stamp_assumed`. Frames older than `max_frame_age_s` are
dropped. The server never trusts a stamp that would make a frame look fresher than it can be.

Standard library only (http.server); one thread per connection, keep-alive, bounded request size.
"""
from __future__ import annotations

import hmac
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

from .web_page import PAGE

MAX_FRAME_BYTES = 8 * 1024 * 1024


class Frame:
    __slots__ = ('seq', 'jpeg', 't_capture', 't_arrival', 'stamp_source', 'client_size')

    def __init__(self, seq, jpeg, t_capture, t_arrival, stamp_source, client_size):
        self.seq, self.jpeg, self.t_capture, self.t_arrival = seq, jpeg, t_capture, t_arrival
        self.stamp_source, self.client_size = stamp_source, client_size


class WebCameraServer:
    def __init__(self, cam_cfg: dict, on_frame=None, on_control=None, clock=time.time, on_log=None):
        self.cfg = cam_cfg
        self.clock = clock
        self.on_frame = on_frame
        self.on_control = on_control
        self.on_log = on_log                     # page log lines (camera list, errors) -> the node's console
        self.token = str(cam_cfg.get('token') or '')
        self.assumed_latency = float(cam_cfg['assumed_latency_s'])
        self.max_age = float(cam_cfg['max_frame_age_s'])
        self.max_clock_error = float(cam_cfg['max_clock_error_s'])
        self._lock = threading.Lock()
        self._frame = None
        self._overlay = None
        self._status = {}
        self.stats = {'received': 0, 'taken': 0, 'dropped_newer_arrived': 0, 'dropped_stale': 0,
                      'stamp_browser': 0, 'stamp_assumed': 0, 'rejected': 0, 'bytes': 0, 'controls': 0}
        self.last_arrival = None
        outer = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'
            timeout = 15
            server_version = 'SwarmCamera/1'

            def log_message(self, *_):          # the node logs what matters; no per-request console noise
                pass

            def _send(self, code, body=b'', ctype='text/plain; charset=utf-8'):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                if body and self.command != 'HEAD':
                    self.wfile.write(body)

            def _json(self, obj, code=200):
                self._send(code, json.dumps(obj, default=str).encode(), 'application/json')

            def _authorised(self, query):
                if not outer.token:
                    return True
                given = (query.get('token') or [''])[0]
                return hmac.compare_digest(given.encode(), outer.token.encode())

            def do_GET(self):
                url = urlsplit(self.path)
                if url.path in ('/', '/index.html'):
                    self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
                elif url.path == '/time':
                    self._json({'t': outer.clock()})
                elif url.path == '/config':
                    c = outer.cfg
                    self._json({'width': c['request_width'], 'height': c['request_height'],
                                'fps': c['request_fps'], 'jpeg_quality': c['jpeg_quality'],
                                'device_label': c.get('device_label') or ''})
                elif url.path == '/status':
                    with outer._lock:
                        status = dict(outer._status)
                    status['controls_enabled'] = bool(outer.token) and outer.on_control is not None
                    status['camera_http'] = dict(outer.stats)
                    self._json(status)
                elif url.path == '/overlay.jpg':
                    with outer._lock:
                        jpg = outer._overlay
                    if jpg is None:
                        self._send(204)
                    else:
                        self._send(200, jpg, 'image/jpeg')
                else:
                    self._send(404, b'not found')

            def do_POST(self):
                url = urlsplit(self.path)
                query = parse_qs(url.query)
                try:
                    length = int(self.headers.get('Content-Length', ''))
                except ValueError:
                    self.close_connection = True
                    self._send(411, b'Content-Length required')
                    return
                if length < 0 or length > MAX_FRAME_BYTES:
                    self.close_connection = True
                    self._send(413, b'too large')
                    return
                body = self.rfile.read(length) if length else b''
                if len(body) != length:
                    self.close_connection = True
                    return
                if not self._authorised(query):
                    outer.stats['rejected'] += 1
                    self._send(403, b'bad token')
                    return
                if url.path == '/frame':
                    ok, why = outer._accept_frame(query, body)
                    self._send(204 if ok else 400, b'' if ok else why.encode())
                elif url.path == '/log':
                    if outer.on_log is not None and body:
                        outer.on_log(body[:2000].decode('utf-8', 'replace'))
                    self._send(204)
                elif url.path == '/control':
                    cmd = (query.get('cmd') or [''])[0]
                    if not outer.token or outer.on_control is None:
                        self._send(403, b'controls disabled')
                    elif cmd not in ('land', 'kill'):
                        self._send(400, b'unknown command')
                    else:
                        outer.stats['controls'] += 1
                        outer.on_control(cmd)
                        self._send(204)
                else:
                    self._send(404, b'not found')

        self._server = ThreadingHTTPServer((str(cam_cfg['http_host']), int(cam_cfg['http_port'])), Handler)
        self._server.daemon_threads = True
        self.port = self._server.server_address[1]
        self._thread = threading.Thread(target=self._server.serve_forever, kwargs={'poll_interval': 0.2},
                                        name='web-camera-http', daemon=True)

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._thread.start()
        return self

    def stop(self):
        self._server.shutdown()
        self._server.server_close()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)

    # ------------------------------------------------------------------ frames
    def _accept_frame(self, query, body):
        arrival = self.clock()
        if len(body) < 100 or body[:2] != b'\xff\xd8':
            self.stats['rejected'] += 1
            return False, 'not a JPEG'

        def number(name):
            try:
                v = float((query.get(name) or [''])[0])
            except ValueError:
                return None
            return v if math.isfinite(v) else None

        t, err = number('t'), number('err')
        seq = number('seq')
        size = (number('w'), number('h'))
        usable = (t is not None and err is not None and 0.0 <= err <= self.max_clock_error
                  and t <= arrival + err + 0.005)
        if usable:
            t_capture, source = min(t, arrival), 'browser'
        else:
            t_capture, source = arrival - self.assumed_latency, 'assumed'
        if arrival - t_capture > self.max_age:
            self.stats['dropped_stale'] += 1
            return True, ''                       # accepted by HTTP, useless for control
        frame = Frame(int(seq) if seq is not None else self.stats['received'], body, t_capture, arrival, source, size)
        with self._lock:
            if self._frame is not None:
                self.stats['dropped_newer_arrived'] += 1
            self._frame = frame
            self.stats['received'] += 1
            self.stats['bytes'] += len(body)
            self.stats['stamp_' + source] += 1
            self.last_arrival = arrival
        if self.on_frame is not None:
            self.on_frame()
        return True, ''

    def take_frame(self):
        """The newest unprocessed frame, or None. A frame that went stale while waiting is dropped."""
        with self._lock:
            frame, self._frame = self._frame, None
        if frame is None:
            return None
        if self.clock() - frame.t_capture > self.max_age:
            self.stats['dropped_stale'] += 1
            return None
        self.stats['taken'] += 1
        return frame

    # ------------------------------------------------------------------ live view
    def set_overlay(self, jpeg: bytes):
        with self._lock:
            self._overlay = jpeg

    def set_status(self, status: dict):
        with self._lock:
            self._status = status
