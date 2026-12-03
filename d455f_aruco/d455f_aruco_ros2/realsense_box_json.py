"""Track one user-selected box and publish its visible centre surface in JSON."""

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import pyrealsense2 as rs


def measure_surface(depth_m, bbox, intrinsics):
    """Median depth in a small central patch; never fill holes with old data."""
    x, y, w, h = bbox
    height, width = depth_m.shape
    u, v = int(round(x + w / 2)), int(round(y + h / 2))
    result = {"center_pixel": {"u": u, "v": v},
              "position_camera_m": None, "depth_m": None,
              "distance_m": None, "depth_valid_fraction": 0.0,
              "depth_spread_m": None}
    if x < 0 or y < 0 or x + w > width or y + h > height:
        return result, "box_out_of_frame"
    if not (0 <= u < width and 0 <= v < height):
        return result, "box_out_of_frame"
    radius = max(1, min(4, int(min(w, h) / 8)))
    patch = depth_m[max(0, v-radius):min(height, v+radius+1),
                    max(0, u-radius):min(width, u+radius+1)]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    fraction = valid.size / patch.size
    result["depth_valid_fraction"] = round(fraction, 3)
    if valid.size < 5 or fraction < 0.5:
        return result, "insufficient_depth"
    spread = float(np.percentile(valid, 90) - np.percentile(valid, 10))
    result["depth_spread_m"] = round(spread, 4)
    if spread > 0.08:
        return result, "mixed_depth_at_center"
    depth = float(np.median(valid))
    point = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], depth)
    if not all(math.isfinite(value) for value in point):
        return result, "invalid_3d_point"
    result.update(position_camera_m=dict(zip(("x", "y", "z"),
                                              [round(float(p), 4) for p in point])),
                  depth_m=round(depth, 4),
                  distance_m=round(math.sqrt(sum(p*p for p in point)), 4))
    return result, None


def make_record(status, target_id, frame=None):
    return {"schema_version": 1, "target_id": target_id,
            "status": status, "valid": False,
            "published_at_unix_s": time.time(),
            "received_at_unix_s": None if frame is None else frame["received"],
            "camera_timestamp_ms": None if frame is None else frame["timestamp"],
            "camera_timestamp_domain": None if frame is None else frame["domain"],
            "frame_number": None if frame is None else frame["number"],
            "frame_id": "realsense_depth_optical_frame",
            "measurement": "visible_surface_at_tracked_bbox_center",
            "bbox_px": None, "center_pixel": None,
            "position_camera_m": None, "depth_m": None, "distance_m": None,
            "depth_valid_fraction": None, "depth_spread_m": None,
            "reason": None}


class Publisher:
    def __init__(self, path, stdout=True):
        self.path = path
        self.stdout = stdout
        self.last_warning = 0.0

    def publish(self, record):
        file_written = False
        record["published_at_unix_s"] = time.time()
        line = json.dumps(record, allow_nan=False, separators=(",", ":"))
        # stdout is JSON Lines only; diagnostics go to stderr.
        if self.stdout:
            print(line, flush=True)
        if self.path is not None:
            temp = self.path.with_name(self.path.name + f".{os.getpid()}.tmp")
            try:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                temp.write_text(line + "\n", encoding="utf-8")
                os.replace(temp, self.path)
                file_written = True
            except OSError as exc:
                if time.monotonic() - self.last_warning > 5:
                    print(f"JSON file update failed: {exc}. Stdout continues; reject stale file timestamps.", file=sys.stderr)
                    self.last_warning = time.monotonic()
            finally:
                try:
                    temp.unlink(missing_ok=True)
                except OSError:
                    pass
        return file_written


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-file", type=Path,
                        default=Path(__file__).resolve().with_name("box_latest.json"))
    parser.add_argument("--hz", type=float, default=10, help="Maximum JSON updates per second (default 10)")
    parser.add_argument("--target-id", default="box_1")
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X", "Y", "WIDTH", "HEIGHT"))
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument("--frames", type=int, default=0, help="Exit after this many frames; 0 runs continuously")
    args = parser.parse_args()
    if not math.isfinite(args.hz) or args.hz <= 0 or args.hz > 30:
        parser.error("--hz must be greater than 0 and at most 30")
    if args.no_window and args.roi is None:
        parser.error("--no-window requires --roi X Y WIDTH HEIGHT")
    if args.frames < 0:
        parser.error("--frames cannot be negative")
    if args.roi is not None:
        x, y, w, h = args.roi
        if min(x, y) < 0 or min(w, h) < 16 or x+w > 640 or y+h > 480:
            parser.error("--roi must fit inside 640x480 and be at least 16x16")

    publisher = Publisher(args.json_file.resolve())
    publisher.publish(make_record("starting", args.target_id))
    pipeline = None
    started = False
    window_created = False
    tracker = None
    bbox = None
    status = "awaiting_selection"
    controls = {"start": None, "end": None, "pending": args.roi}
    window = "Box JSON | Drag around box | R reset | Q quit"
    last_publish = 0.0
    count = 0
    last_depth_number = None
    last_new_depth = time.monotonic()

    def mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and not (0 <= x < 640 and 0 <= y < 480):
            return
        x, y = max(0, min(639, x)), max(0, min(479, y))
        if event == cv2.EVENT_LBUTTONDOWN:
            controls["start"] = (x, y)
            controls["end"] = (x, y)
        elif event == cv2.EVENT_MOUSEMOVE and controls["start"] is not None:
            controls["end"] = (x, y)
        elif event == cv2.EVENT_LBUTTONUP and controls["start"] is not None:
            sx, sy = controls["start"]
            roi = (min(sx, x), min(sy, y), abs(x-sx), abs(y-sy))
            if min(roi[2:]) >= 16:
                controls["pending"] = roi
            controls["start"] = controls["end"] = None

    try:
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        profile = pipeline.start(config)
        started = True
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        align = rs.align(rs.stream.depth)
        print(f"JSON file: {args.json_file.resolve()}", file=sys.stderr)
        print("Hold the box still, then drag tightly around it. Measurements are camera-relative metres.", file=sys.stderr)
        if not args.no_window:
            cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
            cv2.setMouseCallback(window, mouse)
            window_created = True
        while True:
            frames = pipeline.wait_for_frames(5000)
            received = time.time()
            aligned = align.process(frames)
            depth, color = aligned.get_depth_frame(), aligned.get_color_frame()
            if not depth or not color:
                publisher.publish(make_record("missing_frame", args.target_id))
                continue
            # A frameset can reuse depth while supplying a newer colour frame.
            # Do not refresh host timestamps or tracking on repeated depth.
            number = depth.get_frame_number()
            if number == last_depth_number:
                now = time.monotonic()
                if now - last_new_depth > 0.5 and now - last_publish >= 1/args.hz:
                    publisher.publish(make_record("stale_depth", args.target_id))
                    last_publish = now
                if window_created:
                    key = cv2.waitKey(1) & 0xFF
                    if key in (27, ord("q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                        break
                continue
            last_depth_number = number
            last_new_depth = time.monotonic()
            info = {"received": received, "timestamp": depth.get_timestamp(),
                    "domain": str(depth.get_frame_timestamp_domain()),
                    "number": number}
            rgb = np.asanyarray(color.get_data())
            meters = np.asanyarray(depth.get_data()).astype(np.float32) * scale
            intrinsics = depth.profile.as_video_stream_profile().intrinsics
            previous_status = status
            pending = controls["pending"]
            if pending is not None:
                controls["pending"] = None
                tracker = cv2.TrackerCSRT_create()
                bbox = tuple(int(v) for v in pending)
                tracker.init(rgb, bbox)
                status = "tracking"
            elif tracker is not None:
                ok, box = tracker.update(rgb)
                if ok:
                    bbox = tuple(int(v) for v in box)
                    status = "tracking"
                else:
                    tracker, bbox = None, None
                    status = "tracking_lost"
            record = make_record(status, args.target_id, info)
            if bbox is not None:
                record["bbox_px"] = dict(zip(("x", "y", "width", "height"), bbox))
                measurement, reason = measure_surface(meters, bbox, intrinsics)
                record.update(measurement)
                record["reason"] = reason
                record["valid"] = reason is None
                if reason is not None:
                    record["status"] = "invalid_depth"
            now = time.monotonic()
            if now-last_publish >= 1/args.hz or previous_status != status or pending is not None:
                publisher.publish(record)
                last_publish = now
            count += 1
            if args.frames and count >= args.frames:
                break
            if not args.no_window:
                image = rgb.copy()
                if bbox is not None:
                    x, y, w, h = bbox
                    colour = (0, 220, 0) if record["valid"] else (0, 180, 255)
                    cv2.rectangle(image, (x, y), (x+w, y+h), colour, 2)
                    centre = record["center_pixel"]
                    cv2.drawMarker(image, (centre["u"], centre["v"]), colour, cv2.MARKER_CROSS, 20, 2)
                if controls["start"] is not None:
                    cv2.rectangle(image, controls["start"], controls["end"], (255, 200, 0), 2)
                footer = np.zeros((130, 640, 3), np.uint8)
                lines = ["Drag tightly around the box. R: reset | Q / Esc: quit",
                         f"Status: {record['status']}",
                         "No valid measurement", "JSON: box_latest.json + terminal (metres)"]
                if record["valid"]:
                    p = record["position_camera_m"]
                    lines[2] = f"X={p['x']:+.3f} Y={p['y']:+.3f} Z/depth={p['z']:.3f} m"
                    lines[3] = f"Direct distance={record['distance_m']:.3f} m | JSON streaming"
                elif record["reason"]:
                    lines[2] = record["reason"]
                for i, line in enumerate(lines):
                    cv2.putText(footer, line, (10, 23+29*i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA)
                cv2.imshow(window, np.vstack((image, footer)))
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
                if key == ord("r"):
                    tracker, bbox, status = None, None, "awaiting_selection"
                    publisher.publish(make_record(status, args.target_id))
        publisher.publish(make_record("stopped", args.target_id))
        return 0
    except KeyboardInterrupt:
        publisher.publish(make_record("stopped", args.target_id))
        return 0
    except (RuntimeError, cv2.error) as exc:
        record = make_record("camera_error", args.target_id)
        record["reason"] = str(exc)
        publisher.publish(record)
        print(f"Error: {exc}\nClose other camera programs, then retry.", file=sys.stderr)
        return 1
    finally:
        if started:
            pipeline.stop()
        if window_created:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
