#!/usr/bin/env python3
"""Capture one registered depth+colour set from an Orbbec Gemini 335L.

Runs on the Orin against the Orbbec SDK v2 Python wheel (``pyorbbecsdk2``), in
a venv that also has numpy and OpenCV. It enables the depth stream and the
colour stream, sets ``D2C_SW`` so the depth is registered to the colour pixel
grid, and writes a capture directory:

* ``depth_raw.npy``    last aligned depth frame, uint16 raw units
* ``depth_frames.npy`` the last N frames, ``(N, height, width)`` uint16
* ``color.png``        the matching colour frame (when colour is enabled)
* ``meta.json``        SDK/device/profile/intrinsic/extrinsic/timestamp record

Example (Orin):
    ~/venvs/orbbec/bin/python scripts/depth_capture.py \
      --frames 10 --out ~/depth_captures/20261201_1600

The raw unit is recorded as reported; the cell-consistent scale is a
post-processing calibration (see ``scripts/depth_target.py`` and
``config/cell_piper_x_depth.yaml``). Pass ``--depth-scale`` to record a
calibrated value in the meta.
"""

import argparse
import datetime
import json
import os
import sys

import numpy as np


def _load_sdk():
    try:
        import pyorbbecsdk  # noqa: F401
    except ImportError as error:
        raise SystemExit(
            'pyorbbecsdk is not importable ({}). Run inside the Orin venv, '
            'e.g. ~/venvs/orbbec/bin/python scripts/depth_capture.py'.format(
                error))
    return sys.modules['pyorbbecsdk']


def _serial_of(device):
    return device.get_device_info().get_serial_number()


def _open_device(ob, serial):
    context = ob.Context()
    devices = context.query_devices()
    for index in range(devices.get_count()):
        device = devices.get_device_by_index(index)
        if serial is None or _serial_of(device) == serial:
            return device
    raise SystemExit('device {} not found ({} present)'.format(
        serial, devices.get_count()))


def _profile_summary(profile):
    return [
        int(profile.get_width()),
        int(profile.get_height()),
        int(profile.get_fps()),
        str(profile.get_format()),
    ]


def _camera_meta(ob, pipeline):
    param = pipeline.get_camera_param()
    payload = {
        'depth_intrinsic': {
            name: float(getattr(param.depth_intrinsic, name))
            for name in ('fx', 'fy', 'cx', 'cy', 'width', 'height')},
        'rgb_intrinsic': {
            name: float(getattr(param.rgb_intrinsic, name))
            for name in ('fx', 'fy', 'cx', 'cy', 'width', 'height')},
        'depth_distortion': {
            name: float(getattr(param.depth_distortion, name))
            for name in ('k1', 'k2', 'k3', 'p1', 'p2')},
        'rgb_distortion': {
            name: float(getattr(param.rgb_distortion, name))
            for name in ('k1', 'k2', 'k3', 'p1', 'p2')},
        'depth_to_color_transform': {
            'rotation': [float(value) for value in np.asarray(
                param.transform.rot, dtype=np.float64).ravel()],
            'translation_mm': [float(value) for value in np.asarray(
                param.transform.transform, dtype=np.float64).ravel()],
        },
    }
    return payload


def _decode_color(ob, frame):
    import cv2

    buffer = np.frombuffer(frame.get_data(), dtype=np.uint8)
    if frame.get_format() == ob.OBFormat.MJPG:
        image = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
        if image is None:
            raise SystemExit('cannot decode the MJPG colour frame')
        return image
    width = frame.get_width()
    height = frame.get_height()
    return buffer.reshape(height, width, 3)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--serial', default='CP2C8630023G')
    parser.add_argument('--out', required=True)
    parser.add_argument('--frames', type=int, default=10)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=int, default=30)
    parser.add_argument('--no-color', action='store_true')
    parser.add_argument('--depth-scale', type=float, default=None,
                        help='cell-consistent multiplier on the raw '
                             'millimetre-nominal depth (recorded in meta)')
    args = parser.parse_args(argv)

    ob = _load_sdk()
    device = _open_device(ob, args.serial)
    info = device.get_device_info()
    pipeline = ob.Pipeline(device)
    config = ob.Config()
    depth_profiles = pipeline.get_stream_profile_list(
        ob.OBSensorType.DEPTH_SENSOR)
    depth_profile = depth_profiles.get_video_stream_profile(
        args.width, args.height, ob.OBFormat.Y16, args.fps)
    colour_profile = None
    if not args.no_color:
        colour_profiles = pipeline.get_stream_profile_list(
            ob.OBSensorType.COLOR_SENSOR)
        colour_profile = colour_profiles.get_video_stream_profile(
            args.width, args.height, ob.OBFormat.MJPG, args.fps)
    config.enable_stream(depth_profile)
    if colour_profile is not None:
        config.enable_stream(colour_profile)
        config.set_align_mode(ob.OBAlignMode.SW_MODE)

    os.makedirs(args.out, exist_ok=True)
    pipeline.start(config)
    try:
        meta = _camera_meta(ob, pipeline)
        frames = []
        colour = None
        timestamps = []
        for _ in range(max(1, args.frames)):
            depth_frame = None
            colour_frame = None
            for _ in range(60):
                frame_set = pipeline.wait_for_frames(2000)
                if frame_set is None:
                    continue
                depth_frame = frame_set.get_depth_frame()
                if colour_profile is None:
                    colour_frame = None
                else:
                    colour_frame = frame_set.get_color_frame()
                if depth_frame is not None and (
                        colour_profile is None or colour_frame is not None):
                    break
            if depth_frame is None:
                raise SystemExit('no depth frame arrived')
            depth = np.frombuffer(
                depth_frame.get_data(), dtype=np.uint16).reshape(
                    depth_frame.get_height(), depth_frame.get_width()).copy()
            frames.append(depth)
            timestamps.append({
                'depth_us': int(depth_frame.get_timestamp_us()),
                'host_us': int(
                    datetime.datetime.now().timestamp() * 1e6),
            })
            if colour_frame is not None:
                colour = _decode_color(ob, colour_frame)
                timestamps[-1]['colour_us'] = int(
                    colour_frame.get_timestamp_us())
        if colour_profile is not None and colour is None:
            raise SystemExit(
                'colour stream is enabled but no colour frame arrived')
        stack = np.stack(frames, axis=0)
        last = stack[-1]
        # The SDK marks invalid pixels with 65535 in Y16; keep them out
        # of the statistics as well as out of the geometry.
        valid = last[(last > 0) & (last < 60000)]
        meta.update({
            'sdk': ob.get_version(),
            'serial': _serial_of(device),
            'device_name': info.get_name(),
            'firmware': info.get_firmware_version(),
            'connection': info.get_connection_type(),
            'depth_profile': _profile_summary(depth_profile),
            'color_profile': None if colour_profile is None
            else _profile_summary(colour_profile),
            'align_mode': 'D2C_SW' if colour_profile is not None
            else 'DISABLED',
            # get_depth_scale() returns millimetres per raw unit.
            'depth_scale_reported_mm': float(
                depth_frame.get_depth_scale()),
            'depth_scale': args.depth_scale,
            'captured_frames': int(stack.shape[0]),
            'depth_stats': {
                'valid_fraction': float(valid.size / last.size),
                'p5': int(np.percentile(valid, 5)) if valid.size else 0,
                'p50': int(np.percentile(valid, 50)) if valid.size else 0,
                'p95': int(np.percentile(valid, 95)) if valid.size else 0,
                'max': int(valid.max()) if valid.size else 0,
                'invalid_high': int((last >= 60000).sum()),
            },
            'timestamps': timestamps,
            'host_time': datetime.datetime.now(
                datetime.timezone.utc).isoformat(),
        })
        np.save(os.path.join(args.out, 'depth_raw.npy'), last)
        np.save(os.path.join(args.out, 'depth_frames.npy'), stack)
        if colour is not None:
            import cv2
            cv2.imwrite(os.path.join(args.out, 'color.png'), colour)
        with open(os.path.join(args.out, 'meta.json'), 'w',
                  encoding='utf-8') as handle:
            json.dump(meta, handle, indent=1)
        print(json.dumps({
            'out': os.path.abspath(args.out),
            'serial': meta['serial'],
            'sdk': meta['sdk'],
            'depth_profile': meta['depth_profile'],
            'color_profile': meta['color_profile'],
            'align_mode': meta['align_mode'],
            'frames': meta['captured_frames'],
            'depth_stats': meta['depth_stats'],
        }, indent=1))
    finally:
        pipeline.stop()
    return 0


if __name__ == '__main__':
    sys.exit(main())
