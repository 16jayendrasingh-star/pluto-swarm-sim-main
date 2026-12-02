"""Stationary D455f tilt calibration and a clickable depth-point viewer.

Run: python3 realsense_gravity_alignment.py --seconds 8
Requires numpy, opencv-python and pyrealsense2. No controller commands are sent.
"""

import argparse
import json
import math
from pathlib import Path
import time

import numpy as np


def gravity_rotation(acceleration_depth):
    """Return R: native depth optical XYZ -> horizontal XY, downward Z.

    A stationary accelerometer measures specific force pointing UP. Negate it
    to obtain down. Horizontal X is the projection of camera-right onto the
    horizontal plane; Y completes a right-handed frame. Heading is arbitrary.
    """
    a = np.asarray(acceleration_depth, dtype=float)
    if a.shape != (3,) or not np.all(np.isfinite(a)) or np.linalg.norm(a) < 1:
        raise ValueError("Expected a finite stationary acceleration vector in m/s^2")
    down = -a / np.linalg.norm(a)
    if down[2] < 0.5:
        raise ValueError("Point the camera downward, within 60 degrees of vertical")
    right = np.array([1., 0., 0.])
    right -= np.dot(right, down) * down
    right /= np.linalg.norm(right)
    return np.vstack((right, np.cross(down, right), down))


def corrected_point(point_camera, rotation, height=None):
    """Input MUST use native depth optical coordinates, in metres.

    With height=None: camera origin, Z down. With measured height supplied:
    floor origin below camera, Y reversed and Z up (still right-handed).
    """
    point = np.asarray(rotation) @ np.asarray(point_camera, dtype=float)
    if height is not None:
        point = np.array([point[0], -point[1], height - point[2]])
    return point


def xy_pixels(points, span, width=640, height=480):
    """Equal metric scale on both axes; +X right, +Y up on the map."""
    points = np.asarray(points)
    return np.rint(np.column_stack((width / 2 + points[:, 0] * width / span,
                                   height / 2 - points[:, 1] * width / span))).astype(int)


def top_down_view(vertices, colors, rotation, floor_height, span, selected=None):
    """Render measured surfaces orthographically; unseen areas stay black."""
    import cv2

    canvas = np.zeros((480, 640, 3), dtype=np.uint8)
    valid = np.isfinite(vertices).all(axis=1) & (vertices[:, 2] > 0)
    points = vertices[valid] @ rotation.T
    colors = colors[valid]
    down = points[:, 2].copy()
    if floor_height is not None:
        points[:, 1] *= -1
        points[:, 2] = floor_height - points[:, 2]
    pixels = xy_pixels(points, span)
    inside = ((pixels[:, 0] >= 0) & (pixels[:, 0] < 640) &
              (pixels[:, 1] >= 0) & (pixels[:, 1] < 480))
    pixels, colors, down = pixels[inside], colors[inside], down[inside]
    # If surfaces overlap in XY, display the uppermost measured surface.
    order = np.argsort(down)
    pixels, colors = pixels[order], colors[order]
    _, first = np.unique(pixels[:, 1] * 640 + pixels[:, 0], return_index=True)
    canvas[pixels[first, 1], pixels[first, 0]] = colors[first]
    cv2.line(canvas, (320, 0), (320, 479), (90, 90, 90), 1)
    cv2.line(canvas, (0, 240), (639, 240), (90, 90, 90), 1)
    for label, location in (("+X", (605, 231)), ("+Y", (328, 45)), ("0", (325, 257))):
        cv2.putText(canvas, label, location, cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    if selected is not None:
        u, v = xy_pixels(np.asarray(selected)[None, :], span)[0]
        if 0 <= u < 640 and 0 <= v < 480:
            cv2.drawMarker(canvas, (int(u), int(v)), (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
    cv2.putText(canvas, f"Gravity-aligned XY | width {span:g} m", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
    return canvas


class StableWindow:
    """Conservative stationarity gate; restart on movement or missing samples.

    Thresholds are starting values, not a guarantee of absolute accuracy.
    Samples must be unique, timestamped in seconds on the device clock.
    """

    def __init__(self, seconds=8):
        if not math.isfinite(seconds) or not 5 <= seconds <= 10:
            raise ValueError("Calibration duration must be between 5 and 10 seconds")
        self.seconds = seconds
        self.samples = {"accel": [], "gyro": []}
        self.last = {}
        self.reason = "waiting for IMU"

    def reset(self, reason):
        self.samples = {"accel": [], "gyro": []}
        self.reason = reason

    def add(self, kind, timestamp, vector):
        v = np.asarray(vector, dtype=float)
        previous = self.last.get(kind)
        if previous is not None and timestamp == previous:
            return  # framesets can repeat the most recent IMU frame
        self.last[kind] = timestamp
        if previous is not None and not 0 < timestamp - previous <= 0.25:
            self.reset("IMU sample gap; restarting")
        if not math.isfinite(timestamp) or not np.all(np.isfinite(v)):
            self.reset("invalid IMU reading")
            return
        if kind == "gyro" and np.linalg.norm(v) > 0.035:
            self.reset("rotation detected; keep camera still")
            return
        if kind == "accel":
            if abs(np.linalg.norm(v) - 9.80665) > 0.6:
                self.reset("acceleration outside gravity range")
                return
            existing = self.samples[kind]
            if existing and np.linalg.norm(v - np.mean([x[1] for x in existing], axis=0)) > 0.20:
                self.reset("acceleration changed; keep camera still")
                return
        self.samples[kind].append((timestamp, v))
        self.reason = "collecting stable samples"

    def result(self):
        for samples in self.samples.values():
            if len(samples) < self.seconds * 10:
                return None
            if samples[-1][0] - samples[0][0] < self.seconds:
                return None
        accel, gyro = self.samples["accel"], self.samples["gyro"]
        if abs(accel[-1][0] - gyro[-1][0]) > 0.25:
            return None
        # Require overlapping coverage, not two separate stationary periods.
        if min(accel[-1][0], gyro[-1][0]) - max(accel[0][0], gyro[0][0]) < self.seconds:
            return None
        return np.mean([v for _, v in accel], axis=0)


def calibrate(pipeline, profile, rs, seconds, timeout, wait_frames=None):
    gate = StableWindow(seconds)
    depth_profile = profile.get_stream(rs.stream.depth)
    accel_profile = profile.get_stream(rs.stream.accel)
    # SDK extrinsics map the exposed accel stream to the depth optical stream.
    # Translation must NOT be applied to a direction/specific-force vector.
    extrinsics = accel_profile.get_extrinsics_to(depth_profile)
    accel_to_depth = np.array(extrinsics.rotation).reshape(3, 3, order="F")
    start = last_print = time.monotonic()
    print(f"Keep camera still for {seconds:g} continuous seconds...", flush=True)
    while time.monotonic() - start < timeout:
        frames = wait_frames() if wait_frames else pipeline.wait_for_frames(5000)
        for kind, stream in (("accel", rs.stream.accel), ("gyro", rs.stream.gyro)):
            frame = frames.first_or_default(stream)
            if frame:
                data = frame.as_motion_frame().get_motion_data()
                vector = np.array([data.x, data.y, data.z])
                if kind == "accel":
                    vector = accel_to_depth @ vector
                gate.add(kind, frame.get_timestamp() / 1000., vector)
        mean = gate.result()
        if mean is not None:
            return gravity_rotation(mean), mean
        if time.monotonic() - last_print >= 1:
            samples = gate.samples["accel"]
            elapsed = samples[-1][0] - samples[0][0] if samples else 0
            print(f"  {min(elapsed, seconds):.1f}/{seconds:g}s: {gate.reason}", flush=True)
            last_print = time.monotonic()
    raise RuntimeError("No stable calibration window before timeout; check mount and IMU readings")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=8, help="Stable calibration duration, 5–10 seconds")
    parser.add_argument("--timeout", type=float, default=60)
    parser.add_argument("--height", type=float, help="Measured vertical depth optical-centre height above floor in metres")
    parser.add_argument("--output", type=Path, default=Path("gravity_calibration.json"))
    parser.add_argument("--calibrate-only", action="store_true", help="Save calibration without opening a viewer")
    parser.add_argument("--map-span", type=float, default=6, help="Width of aligned XY view in metres (default: 6)")
    args = parser.parse_args()
    if not math.isfinite(args.map_span) or not 0.1 <= args.map_span <= 100:
        parser.error("--map-span must be between 0.1 and 100 metres")
    if not math.isfinite(args.seconds) or not 5 <= args.seconds <= 10:
        parser.error("--seconds must be between 5 and 10")
    if not math.isfinite(args.timeout) or args.timeout <= args.seconds:
        parser.error("--timeout must exceed --seconds")
    if args.height is not None and (not math.isfinite(args.height) or args.height <= 0):
        parser.error("--height must be positive and finite")
    try:
        import pyrealsense2 as rs
        import cv2
    except ImportError as exc:
        parser.exit(1, f"Missing dependency: {exc}. Install numpy opencv-python pyrealsense2.\n")

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    if not args.calibrate_only:
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    # Three arguments select (stream, format, framerate). Two arguments select
    # (stream, stream_index), silently interpreting the format enum as an index.
    # A zero frame rate lets the SDK choose a supported rate for this device.
    config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, 0)
    config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, 0)
    started = False
    window = "RGB | Depth | Gravity-aligned 2D | R recalibrate | Q quit"
    pixel = [320, 240]

    def mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= x < 1280 and 0 <= y < 480:
            pixel[:] = [x % 640, y]

    def run_calibration(profile):
        rotation, mean = calibrate(pipeline, profile, rs, args.seconds, args.timeout)
        tilt = math.degrees(math.acos(float(np.clip(rotation[2, 2], -1, 1))))
        record = {"schema_version": 1,
                  "serial": profile.get_device().get_info(rs.camera_info.serial_number),
                  "created_unix_s": time.time(), "input_frame": "realsense_depth_optical_frame",
                  "output_frame": "camera_origin_horizontal_xy_z_down",
                  "rotation_camera_to_level": rotation.tolist(),
                  "mean_acceleration_depth_m_s2": mean.tolist(), "tilt_degrees": tilt,
                  "height_m": args.height,
                  "heading": "camera right projected onto horizontal plane; not room heading"}
        args.output.write_text(json.dumps(record, indent=2) + "\n")
        print(f"Calibrated: tilt {tilt:.2f} degrees. Saved {args.output.resolve()}")
        return rotation

    try:
        profile = pipeline.start(config)
        started = True
        rotation = run_calibration(profile)
        if args.calibrate_only:
            return 0
        print("Click a surface. Fixed-pixel measurement, not object tracking. Recalibrate after moving the mount.")
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 1440, 405)
        cv2.setMouseCallback(window, mouse)
        colorizer = rs.colorizer()
        align = rs.align(rs.stream.depth)
        cloud = rs.pointcloud()
        while True:
            frames = pipeline.wait_for_frames(5000)
            depth = frames.get_depth_frame()
            if not depth or not frames.get_color_frame():
                continue
            frames = align.process(frames)
            depth = frames.get_depth_frame()
            rgb = np.asanyarray(frames.get_color_frame().get_data()).copy()
            image = np.asanyarray(colorizer.colorize(depth).get_data())
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            image[np.asanyarray(depth.get_data()) == 0] = 0
            u, v = pixel
            distance = depth.get_distance(u, v)
            text = "Invalid depth: click a solid surface"
            selected = None
            if distance > 0 and math.isfinite(distance):
                intrinsics = depth.profile.as_video_stream_profile().intrinsics
                point = rs.rs2_deproject_pixel_to_point(intrinsics, pixel, distance)
                x, y, z = corrected_point(point, rotation, args.height)
                selected = [x, y, z]
                label = "height" if args.height is not None else "Z down"
                text = f"X {x:+.3f}  Y {y:+.3f}  {label} {z:+.3f} m"
            cloud_points = cloud.calculate(depth)
            vertices = np.asanyarray(cloud_points.get_vertices()).view(np.float32).reshape(-1, 3)
            top_down = top_down_view(vertices, rgb.reshape(-1, 3), rotation,
                                     args.height, args.map_span, selected)
            for panel, title in ((rgb, "RGB in depth geometry"), (image, "Depth")):
                cv2.drawMarker(panel, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
                cv2.putText(panel, title, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
            footer = np.zeros((60, 1920, 3), dtype=np.uint8)
            cv2.putText(footer, text, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
            cv2.putText(footer, "Click RGB/depth | XY: +X right, +Y up | Black map areas: no measured surface | R: recalibrate | Q: quit", (8, 49), cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
            cv2.imshow(window, np.vstack((np.hstack((rgb, image, top_down)), footer)))
            key = cv2.waitKey(1) & 0xff
            if key in (27, ord("q")) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == ord("r"):
                rotation = run_calibration(profile)
        return 0
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"Calibration/capture failed: {exc}")
        if "Permission denied" in str(exc) and "scan_element" in str(exc):
            print("Linux denied IMU access. Install the official RealSense udev rules, "
                  "reload udev rules, then unplug and reconnect the camera.")
        return 1
    finally:
        if started:
            pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    raise SystemExit(main())
