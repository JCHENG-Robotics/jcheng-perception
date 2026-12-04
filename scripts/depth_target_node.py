#!/usr/bin/env python3
"""Publish the top-camera depth target as a CellTarget-compatible JSON.

A thin rclpy wrapper around ``jcheng_perception_core.depth_target``. The node
owns the Orbbec Gemini 335L (D2C_SW), measures a table object's top-face
rectangle in the cell frame at 1-5 Hz and publishes the same payload the
``scripts/depth_target.py`` CLI prints, as ``std_msgs/String`` JSON on
``/perception/cell_target`` (domain 42, best effort, depth 1).

The JSON-string transport is **temporary**: there is no ``CellTarget``
message in ``jcheng_perception_msgs`` yet, and adding one is a cross-repo
contract change for ``jcheng-interfaces``. The payload keeps the CLI's
``frame_id='depth_top_rectangle'`` shape so a future message can carry the
same fields.

The node is read-only: no vendor topic, no DDS vendor domain, no motion
command. It must not run while another process owns the camera
(``scripts/depth_capture.py`` or a second node); the SDK open fails closed.

Example (Orin, SDK venv, ROS Jazzy sourced):
    ROS_DOMAIN_ID=42 ~/venvs/orbbec/bin/python scripts/depth_target_node.py \
      --cell config/cell_piper_x.yaml \
      --depth-config config/cell_piper_x_depth.yaml --rate-hz 2 --max-frames 10
"""

import argparse
import dataclasses
import datetime
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CORE = os.path.join(ROOT, 'ros2_ws', 'src', 'jcheng_perception_core')
if CORE not in sys.path:
    sys.path.insert(0, CORE)

import yaml  # noqa: E402

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    shift_target,
    transform_between,
    view_bias_for,
)
from jcheng_perception_core.depth_target import (  # noqa: E402
    DepthCamera,
    DepthTargetError,
    detect_depth_target,
)

try:  # ROS-free hosts run the module for its tests.
    import rclpy  # noqa: F401
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from std_msgs.msg import String
except ImportError:  # pragma: no cover - exercised on a ROS-free host
    rclpy = None
    Node = object
    String = None
    QoSProfile = None
    HistoryPolicy = None
    ReliabilityPolicy = None
    DurabilityPolicy = None

DEFAULT_CONFIG = os.path.join(ROOT, 'config', 'cell_piper_x.yaml')
DEFAULT_DEPTH_CONFIG = os.path.join(
    ROOT, 'config', 'cell_piper_x_depth.yaml')
DEFAULT_FRAME = 'camera_color_optical_frame'
DEFAULT_TOPIC = '/perception/cell_target'
CAPABILITY_DOMAIN = 42


def _load_yaml(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


def _detector_options(depth_config):
    detector = depth_config.get('detector') or {}
    roi_config = depth_config.get('roi') or {}
    roi = None
    if roi_config:
        roi = (
            float(roi_config['x_range_m'][0]),
            float(roi_config['x_range_m'][1]),
            float(roi_config['y_range_m'][0]),
            float(roi_config['y_range_m'][1]),
        )
    return {
        'z_min_m': float(detector.get('z_min_m', 0.004)),
        'z_max_m': float(detector.get('z_max_m', 0.15)),
        'top_band_m': float(detector.get('top_band_m', 0.010)),
        'min_points': int(detector.get('min_points', 200)),
        'min_bottom_m': float(detector.get('min_bottom_m', 0.030)),
    }, roi


def build_payload(result, *, scale, scale_source, source, stamp,
                  processed_at=None, table_check=None):
    """Build the CLI-compatible payload with a capture-time stamp.

    ``stamp`` is the frame's capture time (ISO 8601 UTC), not the time the
    processing finished; ``source`` may carry the device timestamp and the
    processing duration for diagnostics.
    """
    payload = {
        'frame_id': 'depth_top_rectangle',
        'center_m': [float(value) for value in result.center_m],
        'transform': result.transform.tolist(),
        'yaw_deg': float(result.yaw_deg),
        'yaw_source': result.yaw_source,
        'wall_span_mm': float(result.wall_span_m * 1e3),
        'wall_rms_mm': float(result.wall_rms_m * 1e3),
        'edge_sides': int(result.edge_sides),
        'dimensions_m': [float(result.length_m), float(result.width_m)],
        'height_m': float(result.height_m),
        'height_spread_m': float(result.top_spread_m),
        'points': int(result.points),
        'top_points': int(result.top_points),
        'fill': float(result.fill),
        'boundary_rms_mm': float(result.boundary_rms_m * 1e3),
        'depth_scale': float(scale),
        'depth_scale_source': scale_source,
        'resolution': [int(result.resolution[0]), int(result.resolution[1])],
        'source': dict(source),
        'stamp': stamp,
        'processed_at': processed_at or datetime.datetime.now(
            datetime.timezone.utc).isoformat(),
    }
    if result.table is not None:
        payload['table'] = {
            'offset_mm': float(result.table.offset_mm),
            'slope_x_mm_per_m': float(result.table.slope_x_mm_per_m),
            'slope_y_mm_per_m': float(result.table.slope_y_mm_per_m),
            'tilt_deg': float(result.table.tilt_deg),
            'rms_mm': float(result.table.rms_m * 1e3),
            'points': int(result.table.points),
        }
    if result.top_plane is not None:
        payload['top_plane'] = {
            'offset_mm': float(result.top_plane.offset_mm),
            'slope_x_mm_per_m': float(result.top_plane.slope_x * 1e3),
            'slope_y_mm_per_m': float(result.top_plane.slope_y * 1e3),
            'tilt_deg': float(result.top_plane.tilt_deg),
            'rms_mm': float(result.top_plane.rms_mm),
            'inliers': int(result.top_plane.inliers),
            'points': int(result.top_plane.points),
        }
    if table_check is not None:
        estimate, fit = table_check
        payload['table_check'] = {
            'scale': float(estimate),
            'offset_mm': float(fit.offset_mm),
            'tilt_deg': float(fit.tilt_deg),
            'rms_mm': float(fit.rms_m * 1e3),
            'points': int(fit.points),
        }
    return payload


def _downsample_camera(camera, factor):
    """Scale the pinhole model for a ``[::factor, ::factor]`` frame.

    The distortion coefficients are dimensionless (normalised coordinates),
    so halving fx/fy/cx/cy keeps the same ray for each retained pixel.
    """
    factor = int(factor)
    if factor <= 1:
        return camera
    return dataclasses.replace(
        camera,
        fx=camera.fx / factor,
        fy=camera.fy / factor,
        cx=camera.cx / factor,
        cy=camera.cy / factor,
        width=max(1, camera.width // factor),
        height=max(1, camera.height // factor))


class DepthTargetSource:
    """ROS-free measurement from a raw uint16 aligned depth frame."""

    def __init__(self, camera, cell_from_camera, *, scale,
                 scale_source, roi, options, downsample=1, view_bias=None):
        self.downsample = max(1, int(downsample))
        self.native_camera = camera
        self.camera = _downsample_camera(camera, self.downsample)
        self.cell_from_camera = np.asarray(
            cell_from_camera, dtype=np.float64)
        self.scale = float(scale)
        self.scale_source = scale_source
        self.roi = roi
        self.options = dict(options)
        self.view_bias = view_bias

    def measure(self, depth_raw):
        depth_m = np.asarray(depth_raw, dtype=np.float64) / 1000.0
        if self.downsample > 1:
            depth_m = depth_m[::self.downsample, ::self.downsample]
        return detect_depth_target(
            depth_m, self.camera, self.cell_from_camera,
            roi=self.roi, scale=self.scale, **self.options)


def _camera_from_param(param):
    intrinsic = {
        name: float(getattr(param.rgb_intrinsic, name))
        for name in ('fx', 'fy', 'cx', 'cy', 'width', 'height')}
    distortion = {
        name: float(getattr(param.rgb_distortion, name))
        for name in ('k1', 'k2', 'k3', 'p1', 'p2')}
    return DepthCamera.from_mapping(intrinsic, distortion)


def _load_sdk():
    try:
        import pyorbbecsdk  # noqa: F401
    except ImportError as error:
        raise SystemExit(
            'pyorbbecsdk is not importable ({}). Run inside the Orin venv, '
            'e.g. ~/venvs/orbbec/bin/python'.format(error))
    return sys.modules['pyorbbecsdk']


def _open_camera(serial, width=640, height=480, fps=30):
    """Open the Gemini 335L, enable depth + colour, D2C_SW; return the pieces."""
    ob = _load_sdk()
    context = ob.Context()
    devices = context.query_devices()
    device = None
    for index in range(devices.get_count()):
        candidate = devices.get_device_by_index(index)
        if serial is None or \
                candidate.get_device_info().get_serial_number() == serial:
            device = candidate
            break
    if device is None:
        raise SystemExit(
            'Gemini 335L {} not found ({} present)'.format(
                serial, devices.get_count()))
    info = device.get_device_info()
    pipeline = ob.Pipeline(device)
    config = ob.Config()
    depth_profiles = pipeline.get_stream_profile_list(
        ob.OBSensorType.DEPTH_SENSOR)
    depth_profile = depth_profiles.get_video_stream_profile(
        width, height, ob.OBFormat.Y16, fps)
    colour_profiles = pipeline.get_stream_profile_list(
        ob.OBSensorType.COLOR_SENSOR)
    colour_profile = colour_profiles.get_video_stream_profile(
        width, height, ob.OBFormat.MJPG, fps)
    config.enable_stream(depth_profile)
    config.enable_stream(colour_profile)
    config.set_align_mode(ob.OBAlignMode.SW_MODE)
    pipeline.start(config)
    param = pipeline.get_camera_param()
    source = {
        'node': 'depth_target_node',
        'serial': info.get_serial_number(),
        'firmware': info.get_firmware_version(),
        'sdk': ob.get_version(),
        'align_mode': 'D2C_SW',
        'depth_profile': [
            int(depth_profile.get_width()), int(depth_profile.get_height()),
            int(depth_profile.get_fps()),
            str(depth_profile.get_format())],
        'colour_profile': [
            int(colour_profile.get_width()),
            int(colour_profile.get_height()),
            int(colour_profile.get_fps()),
            str(colour_profile.get_format())],
    }
    return pipeline, _camera_from_param(param), source


def _qos_profile():
    return QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


class DepthTargetNode(Node):
    """rclpy node: one depth measurement per timer tick."""

    def __init__(self, source, pipeline, *, topic, rate_hz, max_frames,
                 source_info):
        super().__init__('jcheng_depth_target')
        self.source = source
        self.pipeline = pipeline
        self.max_frames = int(max_frames)
        self.published = 0
        self._source_info = dict(source_info)
        self.publisher = self.create_publisher(String, topic, _qos_profile())
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            'publishing {} at {:.1f} Hz (domain {}, best effort depth 1)'
            .format(topic, rate_hz, os.environ.get('ROS_DOMAIN_ID')))
        if self.max_frames:
            self.get_logger().info(
                'stopping after {} published frames'.format(self.max_frames))

    def _tick(self):
        frame_set = self.pipeline.wait_for_frames(100)
        if frame_set is None:
            return
        depth_frame = frame_set.get_depth_frame()
        if depth_frame is None:
            return
        # Capture time: the frame just arrived; the device timestamp is kept
        # separately because it is on the sensor clock.
        capture_us = time.time_ns() // 1000
        device_us = int(depth_frame.get_timestamp_us())
        raw = np.frombuffer(
            depth_frame.get_data(), dtype=np.uint16).reshape(
                depth_frame.get_height(), depth_frame.get_width()).copy()
        started = time.perf_counter()
        try:
            result = self.source.measure(raw)
        except DepthTargetError as error:
            self.get_logger().warn(
                'no depth target: {}'.format(error))
            return
        processing_ms = (time.perf_counter() - started) * 1e3
        stamp = datetime.datetime.fromtimestamp(
            capture_us / 1e6, datetime.timezone.utc).isoformat()
        source_info = dict(self._source_info)
        source_info.update({
            'device_timestamp_us': device_us,
            'capture_host_us': capture_us,
            'processing_ms': round(processing_ms, 3),
        })
        processed_at = datetime.datetime.now(
            datetime.timezone.utc).isoformat()
        payload = build_payload(
            result, scale=self.source.scale,
            scale_source=self.source.scale_source,
            source=source_info, stamp=stamp, processed_at=processed_at)
        if self.source.view_bias is not None:
            payload = shift_target(payload, self.source.view_bias)
        message = String()
        message.data = json.dumps(payload, sort_keys=True)
        self.publisher.publish(message)
        self.published += 1
        self.get_logger().info(
            'published #{} center=({:.4f},{:.4f},{:.4f}) yaw={:.2f} '
            'source={} dims={:.1f}x{:.1f} capture={} processing={:.0f} ms'
            .format(
                self.published, *payload['center_m'], result.yaw_deg,
                result.yaw_source, result.length_m * 1e3,
                result.width_m * 1e3, stamp, processing_ms))
        if self.max_frames and self.published >= self.max_frames:
            self.get_logger().info('max frames reached; shutting down')
            rclpy.shutdown()

    def close(self):
        try:
            self.pipeline.stop()
        except Exception as error:  # pragma: no cover - device cleanup
            self.get_logger().warn('pipeline stop: {}'.format(error))


def _domain_ok(domain_id):
    return int(domain_id) == CAPABILITY_DOMAIN


def _rate_hz(value):
    rate = float(value)
    if not 0.5 <= rate <= 5.0:
        raise argparse.ArgumentTypeError(
            'rate must be within 0.5..5.0 Hz, got {}'.format(value))
    return rate


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--serial', default='CP2C8630023G')
    parser.add_argument('--cell', default=DEFAULT_CONFIG)
    parser.add_argument('--depth-config', default=DEFAULT_DEPTH_CONFIG)
    parser.add_argument('--frame', default=DEFAULT_FRAME)
    parser.add_argument('--topic', default=DEFAULT_TOPIC)
    parser.add_argument('--rate-hz', type=_rate_hz, default=2.0)
    parser.add_argument('--max-frames', type=int, default=0,
                        help='stop after N published frames (0 = run)')
    parser.add_argument('--downsample', type=int, default=2, choices=(1, 2, 4),
                        help='depth subsample factor; 2 keeps the node above '
                             '1 Hz on the Orin (the full-res label loop is ~1.1 s)')
    parser.add_argument('--domain-id', type=int, default=CAPABILITY_DOMAIN)
    parser.add_argument('--scale', type=float, default=None,
                        help='override the depth config camera.depth_scale')
    args = parser.parse_args(argv)

    if not _domain_ok(args.domain_id):
        print('domain {} is not the capability domain {}'.format(
            args.domain_id, CAPABILITY_DOMAIN), file=sys.stderr)
        return 2
    if rclpy is None:
        print('rclpy is not importable; source the ROS 2 environment',
              file=sys.stderr)
        return 2
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)

    depth_config = _load_yaml(args.depth_config)
    options, roi = _detector_options(depth_config)
    scale = args.scale
    if scale is None:
        scale = float((depth_config.get('camera') or {}).get(
            'depth_scale', 1.0))
    cell = load_cell_frame(args.cell)
    cell_from_camera = transform_between(cell, 'cell', args.frame)
    view_bias = view_bias_for(cell, args.frame)
    pipeline, camera, source_info = _open_camera(args.serial)
    source = DepthTargetSource(
        camera, cell_from_camera, scale=scale,
        scale_source='depth-config' if args.scale is None else 'argument',
        roi=roi, options=options, downsample=args.downsample,
        view_bias=view_bias)
    source_info['downsample'] = int(args.downsample)
    source_info['native_resolution'] = [camera.width, camera.height]

    rclpy.init(args=None)
    node = DepthTargetNode(
        source, pipeline, topic=args.topic, rate_hz=args.rate_hz,
        max_frames=args.max_frames, source_info=source_info)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
