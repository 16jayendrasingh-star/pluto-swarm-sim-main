"""Latest simulated-camera frame for the Simulation tab (GET /api/camera.jpg). 2026-12-05, tag simcam.

No ROS import (tested without ROS): ros_bridge.py hands every received sensor_msgs/Image to `on_image`.
Frames are only kept, never processed, until a browser asks: `jpeg()` encodes the newest frame once (cached per
frame) and scales it down. The bridge subscribes only while a browser has asked within WANT_S seconds, because
the simulator's perception node draws its detection overlay only while someone subscribes to it.
"""
from __future__ import annotations

import threading
import time

OVERLAY_TOPIC = '/camera/rgbd/overlay'     # v4_perception_node / v4_rgb_perception_node: bgr8 detection overlay
WANT_S = 3.0                               # keep the subscription this long after the last browser request
MAX_SIDE_PX = 720                          # longest side of the JPEG sent to the browser
JPEG_QUALITY = 75
_CHANNELS = {'bgr8': 3, 'rgb8': 3, 'mono8': 1, '8UC1': 1, '8UC3': 3}


class CameraFeed:
    def __init__(self, topic: str = OVERLAY_TOPIC, clock=time.monotonic):
        self.topic = topic
        self._clock = clock
        self._lock = threading.Lock()
        self._raw = None                   # (width, height, step, encoding, bytes, stamp_s, received_at)
        self._seq = 0
        self._jpeg = None                  # (seq, bytes, out_w, out_h)
        self._wanted_at = None
        self.frames = 0

    # ---------------------------------------------------------------- subscription control (bridge thread)
    def want(self):
        self._wanted_at = self._clock()

    def wanted(self) -> bool:
        return self._wanted_at is not None and self._clock() - self._wanted_at < WANT_S

    def reset(self):
        """A new run: forget the previous run's frame."""
        with self._lock:
            self._raw, self._jpeg, self.frames = None, None, 0

    # ---------------------------------------------------------------- frames
    def on_image(self, width: int, height: int, step: int, encoding: str, data: bytes, stamp_s: float | None):
        with self._lock:
            self._raw = (int(width), int(height), int(step), str(encoding), bytes(data), stamp_s, self._clock())
            self._seq += 1
            self.frames += 1

    def jpeg(self):
        """(jpeg bytes or None, info dict). info['reason'] explains a None."""
        with self._lock:
            raw, seq, cached = self._raw, self._seq, self._jpeg
        info = {'topic': self.topic, 'frames': self.frames}
        if raw is None:
            info['reason'] = (f'Waiting for camera frames on {self.topic}. The first frame arrives after the '
                              f'simulated camera has calibrated (up to about 2 minutes on a first start).')
            return None, info
        w, h, step, enc, data, stamp, recv = raw
        info.update({'sourceWidth': w, 'sourceHeight': h, 'encoding': enc, 'stamp': stamp,
                     'ageS': round(self._clock() - recv, 2)})
        if cached is not None and cached[0] == seq:
            info.update({'width': cached[2], 'height': cached[3]})
            return cached[1], info
        try:
            out, ow, oh = encode_jpeg(w, h, step, enc, data)
        except Exception as e:  # noqa: BLE001
            info['reason'] = f'Could not encode the camera frame: {e}'
            return None, info
        with self._lock:
            if self._seq == seq:
                self._jpeg = (seq, out, ow, oh)
        info.update({'width': ow, 'height': oh})
        return out, info


def encode_jpeg(width: int, height: int, step: int, encoding: str, data: bytes):
    """Raw ROS image bytes -> (JPEG bytes, width, height), longest side <= MAX_SIDE_PX. Needs numpy + OpenCV."""
    import cv2
    import numpy as np
    ch = _CHANNELS.get(encoding)
    if ch is None:
        raise ValueError(f'unsupported image encoding {encoding!r}')
    if width <= 0 or height <= 0 or step < width * ch or len(data) < step * height:
        raise ValueError(f'inconsistent image {width}x{height} step {step} ({len(data)} bytes)')
    img = np.frombuffer(data, np.uint8, count=step * height).reshape(height, step)[:, :width * ch]
    img = img.reshape(height, width, ch) if ch == 3 else img.reshape(height, width)
    if encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    scale = min(1.0, MAX_SIDE_PX / max(width, height))
    if scale < 1.0:
        img = cv2.resize(img, (max(1, round(width * scale)), max(1, round(height * scale))),
                         interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode('.jpg', np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise ValueError('cv2.imencode failed')
    return buf.tobytes(), img.shape[1], img.shape[0]
