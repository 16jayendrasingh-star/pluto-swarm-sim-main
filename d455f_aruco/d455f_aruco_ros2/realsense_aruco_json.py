"""Detect ArUco or project WhyCode markers and publish camera-relative positions."""
import argparse
from contextlib import redirect_stdout
from collections import Counter
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import pyrealsense2 as rs

from realsense_box_json import Publisher
from latency_metrics import LatencyProbe, frame_age_ms
from realsense_gravity_alignment import calibrate, corrected_point, xy_pixels


def align_record(record, rotation, floor_height=None):
    """Keep raw optical measurements and explicitly name the primary output frame."""
    if rotation is None:
        return record
    record['camera_frame_id'] = 'realsense_depth_optical_frame'
    record['frame_id'] = ('floor_origin_horizontal_xy_z_up' if floor_height is not None
                          else 'camera_origin_horizontal_xy_z_down')
    record['position_field'] = 'position_aligned_m'
    record['alignment'] = {'rotation_camera_to_level': rotation.tolist(),
                           'height_m': floor_height,
                           'heading': 'camera_right_projected_horizontal'}
    for marker in record['markers']:
        marker['position_aligned_m'] = None
        if marker['valid'] and marker.get('position_camera_m'):
            raw = marker['position_camera_m']
            aligned = corrected_point([raw[k] for k in ('x', 'y', 'z')], rotation, floor_height)
            marker['position_aligned_m'] = dict(zip(('x', 'y', 'z'),
                                                   [round(float(v), 4) for v in aligned]))
    return record


def marker_xy_view(markers, span, height):
    """Metric top-down plot of current valid detections; no stale trails."""
    panel = np.zeros((height, 640, 3), np.uint8)
    cv2.line(panel, (320, 0), (320, height-1), (80, 80, 80), 1)
    cv2.line(panel, (0, height//2), (639, height//2), (80, 80, 80), 1)
    cv2.putText(panel, f'Aligned XY | width {span:g}m | +X right, +Y up', (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX, .5, (240, 240, 240), 1)
    for marker in markers:
        p = marker.get('position_aligned_m')
        if not marker['valid'] or not p:
            continue
        u, v = xy_pixels(np.array([[p['x'], p['y']]]), span, height=height)[0]
        if 0 <= u < 640 and 30 <= v < height:
            cv2.drawMarker(panel, (int(u), int(v)), (0, 255, 255), cv2.MARKER_CROSS, 16, 2)
            heading = marker.get('heading', {})
            if heading.get('valid'):
                yaw = math.radians(heading['yaw_deg'])
                end = (int(u + 30*math.cos(yaw)), int(v - 30*math.sin(yaw)))
                cv2.arrowedLine(panel, (int(u), int(v)), end, (0, 220, 0), 2)
            cv2.putText(panel, f"ID {marker['id']} Z:{p['z']:.2f}m", (max(0, min(int(u)+8, 460)), max(42, int(v)-8)),
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return panel


def dictionary_for(name):
    if not name.startswith("DICT_") or not hasattr(cv2.aruco, name):
        raise ValueError(f"Unknown ArUco dictionary: {name}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def detector_for(name):
    parameters = cv2.aruco.DetectorParameters()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary_for(name), parameters)


def marker_center(corners):
    """Projective square centre: intersection of diagonals, not corner mean."""
    points = np.column_stack((np.asarray(corners).reshape(4, 2), np.ones(4)))
    centre = np.cross(np.cross(points[0], points[2]), np.cross(points[1], points[3]))
    if abs(centre[2]) < 1e-8:
        raise ValueError("Degenerate marker corners")
    return (centre[:2] / centre[2]).tolist()


def detect_markers(image, detector):
    if hasattr(detector, 'detect'):
        return detector.detect(image)
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return []
    counts = Counter(int(i) for i in ids.ravel())
    return [{"id": int(i), "corners": c.reshape(4, 2),
             "center": marker_center(c), "duplicate": counts[int(i)] > 1}
            for c, i in sorted(zip(corners, ids.ravel()), key=lambda item: int(item[1]))]


def empty_measurement():
    return {"valid": False, "reason": None, "center_depth_pixel": None,
            "position_camera_m": None, "depth_m": None, "distance_m": None,
            "depth_valid_fraction": 0.0, "depth_spread_m": None}


def measure_depth_point(meters, pixel, intrinsics, radius=2, depth_scale=1.0):
    result = empty_measurement()
    if not all(math.isfinite(p) for p in pixel):
        result["reason"] = "no_corresponding_depth_pixel"
        return result
    u, v = [int(round(p)) for p in pixel]
    height, width = meters.shape
    if not (radius <= u < width-radius and radius <= v < height-radius):
        result["reason"] = "no_corresponding_depth_pixel"
        return result
    result["center_depth_pixel"] = {"u": u, "v": v}
    # Convert only the small measurement patch, not the entire depth image.
    patch = meters[v-radius:v+radius+1, u-radius:u+radius+1].astype(np.float32) * depth_scale
    good = patch[np.isfinite(patch) & (patch > 0)]
    result["depth_valid_fraction"] = round(good.size / patch.size, 3)
    if good.size < 5 or good.size / patch.size < 0.5:
        result["reason"] = "insufficient_depth"
        return result
    spread = float(np.percentile(good, 90) - np.percentile(good, 10))
    result["depth_spread_m"] = round(spread, 4)
    if spread > 0.05:
        result["reason"] = "mixed_depth_at_marker"
        return result
    z = float(np.median(good))
    xyz = rs.rs2_deproject_pixel_to_point(intrinsics, [u, v], z)
    if not all(math.isfinite(p) for p in xyz):
        result["reason"] = "invalid_3d_point"
        return result
    result.update(valid=True, position_camera_m=dict(zip(("x", "y", "z"),
                  [round(float(p), 4) for p in xyz])), depth_m=round(z, 4),
                  distance_m=round(math.sqrt(sum(p*p for p in xyz)), 4))
    return result


def frame_record(status, dictionary, seen, markers=None, info=None):
    markers = markers or []
    visible = sorted(set(m["id"] for m in markers))
    return {"schema_version": 1, "status": status, "dictionary": dictionary,
            "frame_id": "realsense_depth_optical_frame", "units": "metres",
            "measurement": "visible_surface_at_mapped_marker_center",
            "published_at_unix_s": time.time(),
            "received_at_unix_s": info["received"] if info else None,
            "depth_frame_number": info["depth_number"] if info else None,
            "color_frame_number": info["color_number"] if info else None,
            "camera_timestamp_ms": info["depth_time"] if info else None,
            "color_timestamp_ms": info["color_time"] if info else None,
            "camera_timestamp_domain": info["domain"] if info else None,
            "visible_ids": visible, "missing_ids": sorted(set(seen)-set(visible)),
            "markers": markers}


def generate_markers(folder, name):
    folder.mkdir(parents=True, exist_ok=True)
    dictionary = dictionary_for(name)
    for marker_id in range(4):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, 600)
        image = cv2.copyMakeBorder(marker, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
        path = folder / f"{name}_id_{marker_id}.png"
        if not cv2.imwrite(str(path), image):
            raise RuntimeError(f"Could not write {path}")
    print(f"Markers 0-3 saved in {folder.resolve()}", file=sys.stderr)


def main(argv=None, on_positions=None, telemetry=True):
    """Run acquisition. on_positions(record) is synchronous and must not block.

    telemetry=False bypasses JSON serialization, terminal data, and file writes.
    The callback receives native Python objects, independently of --hz.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--marker-type', choices=('aruco','whycode','hybrid'), default='aruco')
    parser.add_argument('--colour-config', type=Path, help='Hybrid colour-to-drone/ArUco IDs and HSV ranges JSON')
    parser.add_argument('--aruco-every', type=int, default=3, help='Hybrid: decode ArUco in colour regions every N fresh RGB frames')
    parser.add_argument("--dictionary", default="DICT_4X4_50")
    parser.add_argument("--json-file", type=Path, default=Path(__file__).with_name("aruco_latest.json"))
    parser.add_argument("--hz", type=float, default=0, help="JSON rate cap; 0 publishes every fresh result (default)")
    parser.add_argument("--low-latency", action="store_true", help="90 FPS at 640x360, latest-frame queue and quiet terminal")
    parser.add_argument("--fps", type=int, choices=(30, 60, 90))
    parser.add_argument("--resolution", choices=("640x480", "640x360"))
    parser.add_argument("--quiet", action="store_true", help="Write JSON file without printing every reading")
    parser.add_argument("--no-json-file", action="store_true", help="Stream JSON to stdout only, without disk writes")
    parser.add_argument("--no-window", action="store_true")
    parser.add_argument('--gravity-align', action='store_true', help='Calibrate mounting tilt before tracking; show corrected XYZ and XY map')
    parser.add_argument('--calibration-seconds', type=float, default=8)
    parser.add_argument('--calibration-timeout', type=float, default=60)
    parser.add_argument('--height', type=float, help='Vertical camera height above floor in metres; requires --gravity-align')
    parser.add_argument('--map-span', type=float, default=6, help='Aligned XY plot width in metres')
    parser.add_argument("--frames", type=int, default=0)
    parser.add_argument("--latency-seconds", type=float, default=0, help="Run a timed latency benchmark, then exit")
    parser.add_argument("--warmup-seconds", type=float, default=3, help="Exclude startup from latency statistics")
    parser.add_argument("--latency-report", type=Path, default=Path(__file__).with_name("latency_report.json"))
    parser.add_argument("--generate-markers", type=Path, help="Save IDs 0-3 as PNGs and exit without using the camera")
    args = parser.parse_args(argv)
    if args.aruco_every < 1:
        parser.error('--aruco-every must be >= 1')
    if not math.isfinite(args.calibration_seconds) or not 5 <= args.calibration_seconds <= 10:
        parser.error('--calibration-seconds must be between 5 and 10')
    if not math.isfinite(args.calibration_timeout) or args.calibration_timeout <= args.calibration_seconds:
        parser.error('--calibration-timeout must exceed --calibration-seconds')
    if args.height is not None and (not args.gravity_align or not math.isfinite(args.height) or args.height <= 0):
        parser.error('--height requires --gravity-align and a positive finite value')
    if not math.isfinite(args.map_span) or not .1 <= args.map_span <= 100:
        parser.error('--map-span must be between 0.1 and 100')
    if args.marker_type == 'whycode':
        if args.generate_markers:
            parser.error('Use whycode_markers/generate.py for circular markers')
        args.dictionary = 'WHYCODE_7BIT_PAYLOAD4'
        if args.json_file == Path(__file__).with_name('aruco_latest.json'):
            args.json_file = Path(__file__).with_name('whycode_latest.json')
    if not math.isfinite(args.hz) or not 0 <= args.hz <= 90 or args.frames < 0:
        parser.error("Use 0 <= --hz <= 90 and --frames >= 0")
    fps = args.fps or (90 if args.low_latency else 30)
    resolution = args.resolution or ("640x360" if fps == 90 else "640x480")
    width, height = map(int, resolution.split('x'))
    output_period = 1/args.hz if args.hz else 0
    quiet = (args.quiet or args.low_latency) and not args.no_json_file
    if any(not math.isfinite(v) or v < 0 for v in (args.latency_seconds, args.warmup_seconds)):
        parser.error("Latency and warmup durations must be finite and nonnegative")
    try:
        if args.marker_type == 'whycode':
            from whycode_detector import WhyCodeDetector
            detector = WhyCodeDetector()
        else:
            detector = detector_for(args.dictionary)
            if args.marker_type == 'hybrid':
                from hybrid_colour_detector import ColourArucoDetector, load_colours, marker_heading
                colours = load_colours(args.colour_config)
                if any(c['aruco_id'] >= dictionary_for(args.dictionary).bytesList.shape[0] for c in colours):
                    raise ValueError('Configured aruco_id exceeds dictionary size')
                detector = ColourArucoDetector(detector, colours, args.aruco_every)
    except (ValueError, OSError, cv2.error) as exc:
        parser.error(str(exc))
    if args.generate_markers:
        generate_markers(args.generate_markers, args.dictionary)
        return 0
    if args.marker_type == 'hybrid' and args.json_file == Path(__file__).with_name('aruco_latest.json'):
        args.json_file = Path(__file__).with_name('hybrid_latest.json')
    publisher = Publisher(None if args.no_json_file else args.json_file.resolve(), stdout=not quiet)
    seen = set()
    rotation = None
    def emit_status(status):
        event = align_record(frame_record(status, args.dictionary, seen), rotation, args.height)
        if on_positions is not None:
            on_positions(event)
        if telemetry:
            publisher.publish(event)
    emit_status("starting")
    pipeline = None
    started = window_created = False
    last_depth = last_color = None
    last_fresh, last_publish = time.monotonic(), 0.0
    count = 0
    probe = LatencyProbe(args.latency_seconds, args.warmup_seconds, args.latency_report) if args.latency_seconds else None
    run_status = "stopped_early"
    window = f"Automatic {args.marker_type} positions | Q or Esc to quit"
    try:
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        if args.gravity_align:
            config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, 0)
            config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, 0)
        queue = None
        if args.low_latency:
            device = config.resolve(rs.pipeline_wrapper(pipeline)).get_device()
            for sensor in device.query_sensors():
                if sensor.supports(rs.option.frames_queue_size):
                    sensor.set_option(rs.option.frames_queue_size, 2)
            # One complete, matched frameset; old pending frames are dropped.
            queue = rs.frame_queue(1)
            profile = pipeline.start(config, queue)
        else:
            profile = pipeline.start(config)
        started = True
        if args.gravity_align:
            emit_status('calibrating')
            # Keep calibration progress off JSON stdout. The low-latency pipeline
            # must read its queue rather than calling pipeline.wait_for_frames.
            with redirect_stdout(sys.stderr):
                rotation, _ = calibrate(pipeline, profile, rs, args.calibration_seconds,
                                        args.calibration_timeout,
                                        (lambda: queue.wait_for_frame(5000).as_frameset()) if queue else None)
            tilt = math.degrees(math.acos(float(np.clip(rotation[2, 2], -1, 1))))
            print(f'Gravity alignment ready: {tilt:.2f} degrees tilt. Re-run after moving the camera.', file=sys.stderr)
            last_fresh = time.monotonic()
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        di, ci = depth_profile.intrinsics, color_profile.intrinsics
        c2d, d2c = color_profile.get_extrinsics_to(depth_profile), depth_profile.get_extrinsics_to(color_profile)
        output = ('stdout only' if args.no_json_file else str(args.json_file.resolve())) if telemetry else 'direct function callback'
        print(f"Dictionary: {args.dictionary}. Show matching markers; no selection required.\nCapture: {width}x{height} @ {fps} FPS\nOutput: {output}", file=sys.stderr)
        if not telemetry:
            print("Direct receiver mode: JSON output is disabled. Positions pass through a function call.", file=sys.stderr)
        if not args.no_window:
            cv2.namedWindow(window, cv2.WINDOW_AUTOSIZE)
            window_created = True
        if probe:
            probe.start()
            print(f"Latency test: {args.warmup_seconds:g}s warmup + {args.latency_seconds:g}s measurement. Keep markers visible.", file=sys.stderr)
        while True:
            if probe and probe.done():
                run_status = "completed"
                break
            frames = queue.wait_for_frame(5000).as_frameset() if queue else pipeline.wait_for_frames(5000)
            received_perf = time.perf_counter()
            received = time.time()
            depth, color = frames.get_depth_frame(), frames.get_color_frame()
            if not depth or not color:
                emit_status("missing_frame")
                continue
            dn, cn = depth.get_frame_number(), color.get_frame_number()
            if dn == last_depth or cn == last_color:
                now = time.monotonic()
                if now-last_fresh > 0.5 and now-last_publish > max(output_period, 0.1):
                    emit_status("stale_frames")
                    last_publish = now
                if window_created and (cv2.waitKey(1) & 0xff in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1):
                    break
                continue
            last_depth, last_color, last_fresh = dn, cn, time.monotonic()
            info = {"received": received, "depth_number": dn, "color_number": cn,
                    "depth_time": depth.get_timestamp(), "color_time": color.get_timestamp(),
                    "domain": str(depth.get_frame_timestamp_domain())}
            # Detect on untouched RGB: aligned colour can contain depth holes
            # that break the black/white marker pattern.
            image = np.asanyarray(color.get_data())
            detection_start = time.perf_counter()
            detections = detect_markers(image, detector)
            detection_ms = (time.perf_counter()-detection_start)*1000
            mapping_start = time.perf_counter()
            meters = np.asanyarray(depth.get_data())
            markers = []
            for detection in detections:
                mid, centre, corners = detection["id"], detection["center"], detection["corners"]
                seen.add(mid)
                measurement = empty_measurement()
                if detection["duplicate"]:
                    measurement["reason"] = "duplicate_marker_id"
                elif detection.get('identity_conflict'):
                    measurement['reason'] = 'colour_aruco_identity_conflict'
                elif min(np.linalg.norm(corners[(i+1) % 4]-corners[i]) for i in range(4)) < 16:
                    measurement["reason"] = "marker_too_small_for_depth"
                elif depth.get_frame_timestamp_domain() != color.get_frame_timestamp_domain() or abs(info["depth_time"]-info["color_time"]) > 1000/fps:
                    measurement["reason"] = "unsynchronized_frames"
                else:
                    pixel = rs.rs2_project_color_pixel_to_depth_pixel(depth.get_data(), scale, 0.1, 10.0,
                                                                      di, ci, c2d, d2c, centre)
                    measurement = measure_depth_point(meters, pixel, di, depth_scale=scale)
                    if measurement["valid"]:
                        # Check that the sampled 3D point projects near the
                        # marker centre, rather than onto unrelated background.
                        p = measurement["position_camera_m"]
                        projected = rs.rs2_project_point_to_pixel(ci, rs.rs2_transform_point_to_point(d2c, [p['x'], p['y'], p['z']]))
                        if np.linalg.norm(np.asarray(projected)-centre) > 4 or cv2.pointPolygonTest(corners, tuple(projected), False) < 0:
                            measurement = empty_measurement()
                            measurement["reason"] = "depth_color_mismatch"
                markers.append({"id": mid, "center_color_pixel": {"u": round(centre[0], 2), "v": round(centre[1], 2)},
                                "corners_color_pixel": np.round(corners, 2).tolist(), **measurement})
                if args.marker_type == 'hybrid':
                    heading = {'valid': False, 'yaw_deg': None,
                               'reason': detection['heading_reason'] or 'invalid_position'}
                    if measurement['valid'] and detection['aruco_corners'] is not None:
                        heading = marker_heading(detection['aruco_corners'], ci, c2d, rotation, args.height)
                    heading['color_frame_number'] = cn if heading['valid'] else None
                    heading['frame_id'] = ('floor_origin_horizontal_xy_z_up' if args.height is not None else
                                           'camera_origin_horizontal_xy_z_down' if rotation is not None else
                                           'realsense_depth_optical_frame')
                    markers[-1].update(color_name=detection['color_name'],
                                       identity_source='configured_colour',
                                       aruco_id=detection['aruco_id'],
                                       identity_confirmed_this_frame=detection['identity_confirmed'],
                                       center_method='colour_border_diagonal_intersection',
                                       heading=heading)
                if args.marker_type == 'whycode':
                    markers[-1].update(payload_bits=detection['payload_bits'],
                                       necklace_bits=detection['necklace_bits'],
                                       decode_error=detection['decode_error'],
                                       decode_margin=detection['decode_margin'],
                                       center_method='fitted_outer_ellipse',
                                       corners_kind='ellipse_bounding_rectangle')
            mapping_ms = (time.perf_counter()-mapping_start)*1000
            record = frame_record("markers_detected" if markers else "no_markers", args.dictionary, seen, markers, info)
            align_record(record, rotation, args.height)
            record['capture_config'] = {'width': width, 'height': height, 'fps': fps,
                                        'latest_frame_queue': args.low_latency,
                                        'output_rate_cap_hz': args.hz,
                                        'output_mode': 'json' if telemetry else 'direct_callback'}
            ready_time = time.time()
            record['latency_ms'] = {
                'processing_ms': round((time.perf_counter()-received_perf)*1000, 3),
                'aruco_detection_ms': round(detection_ms, 3),
                'depth_mapping_ms': round(mapping_ms, 3),
                'depth_age_at_json_ready_ms': frame_age_ms(info['depth_time'], info['domain'], ready_time),
                'color_age_at_json_ready_ms': frame_age_ms(info['color_time'], str(color.get_frame_timestamp_domain()), ready_time)}
            record['marker_type'] = args.marker_type
            if args.marker_type == 'hybrid':
                record['latency_ms'].update(detector.timings)
                record['latency_ms'].pop('aruco_detection_ms', None)
                record['capture_config']['aruco_every'] = args.aruco_every
            record['latency_ms']['marker_detection_ms'] = round(detection_ms, 3)
            if args.marker_type == 'whycode':
                record['latency_ms']['whycode_detection_ms'] = record['latency_ms'].pop('aruco_detection_ms')
            if on_positions is not None:
                callback_start = time.perf_counter()
                on_positions(record)
                record['latency_ms']['controller_callback_ms'] = round((time.perf_counter()-callback_start)*1000, 4)
            now = time.monotonic()
            publish_ms, file_written = None, False
            if telemetry and (not output_period or now-last_publish >= output_period):
                publish_start = time.perf_counter()
                file_written = publisher.publish(record)
                publish_ms = (time.perf_counter()-publish_start)*1000
                last_publish = now
            if probe:
                probe.add(record, received_perf, publish_ms, file_written)
            count += 1
            if args.frames and count >= args.frames:
                break
            if window_created:
                display = image.copy()
                for detection, marker in zip(detections, markers):
                    points = np.rint(detection["corners"]).astype(np.int32)
                    colour = (0, 220, 0) if marker["valid"] else (0, 180, 255)
                    if 'ellipse' in detection:
                        cv2.ellipse(display, detection['ellipse'], colour, 2)
                    else:
                        cv2.polylines(display, [points], True, colour, 2)
                    centre = tuple(int(round(v)) for v in detection["center"])
                    cv2.drawMarker(display, centre, colour, cv2.MARKER_CROSS, 14, 2)
                    label = f"ID {marker['id']}"
                    if 'payload_bits' in marker:
                        label += ' bits:' + marker['payload_bits']
                    if marker["valid"]:
                        p = marker[record.get('position_field', 'position_camera_m')]
                        label += f" X:{p['x']:.2f} Y:{p['y']:.2f} Z:{p['z']:.2f}m"
                        if 'heading' in marker:
                            heading = marker['heading']
                            label += f" Yaw:{heading['yaw_deg']:.1f}" if heading['valid'] else ' Yaw:--'
                            if heading['valid']:
                                ac = detection['aruco_corners']
                                tip = tuple(np.rint((ac[0]+ac[1])/2).astype(int))
                                cv2.arrowedLine(display, centre, tip, (0,255,255), 2)
                    else:
                        label += " " + str(marker["reason"])
                    cv2.putText(display, label, (max(0, points[0,0]), max(18, points[0,1]-10)), cv2.FONT_HERSHEY_SIMPLEX, 0.43, colour, 1, cv2.LINE_AA)
                lines = [f"{args.dictionary} | Visible: {len(markers)} | Q: quit",
                         "Depth = camera Z | Distance = straight-line range",
                         (f"JSON: {args.json_file.name}" if telemetry else "Direct receiver; JSON disabled") + " | Metres"]
                if rotation is not None:
                    lines[1] = 'Corrected XYZ: ' + ('floor origin, Z up' if args.height is not None else 'camera origin, Z down')
                if probe:
                    lines.append(f"Latency test | Processing: {record['latency_ms']['processing_ms']:.1f} ms")
                for marker in markers:
                    if marker["valid"]:
                        lines.append(f"ID {marker['id']} | Depth: {marker['depth_m']:.3f} m"
                                     f" | Distance: {marker['distance_m']:.3f} m")
                    else:
                        lines.append(f"ID {marker['id']} | Depth: unavailable ({marker['reason']})")
                if rotation is not None:
                    display = np.hstack((display, marker_xy_view(markers, args.map_span, height)))
                footer = np.zeros((max(85, 26*len(lines)+10), display.shape[1], 3), np.uint8)
                for i, text in enumerate(lines):
                    cv2.putText(footer, text, (10, 22+26*i), cv2.FONT_HERSHEY_SIMPLEX, .48, (240,240,240), 1, cv2.LINE_AA)
                cv2.imshow(window, np.vstack((display, footer)))
                if cv2.waitKey(1) & 0xff in (27, ord('q')) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                    break
        emit_status("stopped")
        return 0
    except KeyboardInterrupt:
        emit_status("stopped")
        return 0
    except (RuntimeError, ValueError, cv2.error) as exc:
        run_status = "camera_error"
        record = align_record(frame_record("camera_error", args.dictionary, seen), rotation, args.height)
        record["reason"] = str(exc)
        if on_positions is not None:
            on_positions(record)
        if telemetry:
            publisher.publish(record)
        print(f"{exc}\nClose other camera programs and retry.", file=sys.stderr)
        return 1
    finally:
        if on_positions is not None:
            try:
                on_positions(align_record(frame_record("stopped", args.dictionary, seen), rotation, args.height))
            except Exception as exc:
                print(f"Receiver shutdown notification failed: {exc}", file=sys.stderr)
        if probe:
            probe.finish()
        if started:
            pipeline.stop()
        if window_created:
            cv2.destroyAllWindows()
        if probe:
            try:
                report = probe.save(run_status)
                print(f"Latency report: {args.latency_report.resolve()}\nFrames with valid marker positions: {report['frames_with_valid_marker_position']}/{report['processed_frames']}", file=sys.stderr)
                print(f"Processing p95: {report['valid_marker_frames_ms']['processing_ms']['p95']} ms; file updates: {report['successful_file_updates_per_second']} Hz", file=sys.stderr)
            except OSError as exc:
                print(f"Could not save latency report: {exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
