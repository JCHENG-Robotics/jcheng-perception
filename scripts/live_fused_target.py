#!/usr/bin/env python3
"""Live dual-camera fused servo target (camera only, no arm motion).

Opens the top Gemini 335L and the left wrist Gemini 305 by serial through the
Orbbec SDK, measures the tray top in each view, fuses the two cell-frame
observations with the distance/role weighting, and writes a
`servo_target.v1` JSON for `deploy/piper-cell/servo_mve.py`.

The wrist camera pose is `T_cell_base @ FK(base -> flange) @ T_flange_cam`.
With `--gateway` the measured joints are re-read every `--state-every` frames,
so the wrist extrinsic tracks a moving arm; `--state-json` is a stationary
snapshot. This script never calls a motion route.

Example on the Orin:

    ~/venvs/orbbec/bin/python scripts/live_fused_target.py \
      --state-json /tmp/state.json \
      --out /tmp/servo_target.json --duration-s 10
"""

from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import math
import os
import signal
from pathlib import Path
import sys
import time

import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "ros2_ws" / "src" / "jcheng_perception_core"
if str(CORE) not in sys.path:
    sys.path.insert(0, str(CORE))

from jcheng_perception_core.cell_frame import (  # noqa: E402
    load_cell_frame,
    transform_between,
)
from jcheng_perception_core.servo_observation import (  # noqa: E402
    ServoObservationError,
    align_long_axis,
    fuse_servo_target,
    load_servo_configs,
    quaternion_from_yaw,
    top_observation,
    wrist_observation,
    yaw_from_quaternion,
)
from jcheng_perception_core.servo_tracker import ShadowTracker  # noqa: E402
from jcheng_perception_core.types import Phase  # noqa: E402


def _load_sdk():
    try:
        import pyorbbecsdk  # noqa: F401
    except ImportError as error:
        raise SystemExit(
            "pyorbbecsdk is not importable ({}); run on the Orin in the "
            "Orbbec venv".format(error))
    return sys.modules["pyorbbecsdk"]


def _serial(device):
    return device.get_device_info().get_serial_number()


def _open(ob, serial):
    context = ob.Context()
    devices = context.query_devices()
    for index in range(devices.get_count()):
        device = devices.get_device_by_index(index)
        if _serial(device) == serial:
            return device
    present = [_serial(devices.get_device_by_index(index))
               for index in range(devices.get_count())]
    raise SystemExit("camera {} not found (present: {})".format(serial, present))


def _open_with_retry(ob, serial, timeout_s=20.0):
    """Open a device, retrying while a stale owner releases it.

    Device enumeration opens UVC, so a process still holding the camera (or a
    crashed SDK session) raises here until it lets go. A missing serial is a
    configuration error and is not retried.
    """
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return _open(ob, serial)
        except SystemExit:
            raise
        except Exception:
            if time.monotonic() >= deadline:
                raise
            time.sleep(1.0)


def _decode_color(ob, frame, tap=None):
    import cv2

    buffer = np.frombuffer(frame.get_data(), dtype=np.uint8)
    fmt = frame.get_format()
    if fmt == ob.OBFormat.MJPG:
        if tap is not None:
            tap.publish(bytes(buffer))
        image = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
        if image is None:
            raise SystemExit("cannot decode the MJPG colour frame")
        return image
    image = buffer.reshape(frame.get_height(), frame.get_width(), 3)
    if fmt == ob.OBFormat.RGB:
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    elif fmt == ob.OBFormat.YUYV:
        image = cv2.cvtColor(image, cv2.COLOR_YUV2BGR_YUYV)
    if tap is not None:
        ok, jpeg = cv2.imencode(".jpg", image)
        if ok:
            tap.publish(jpeg.tobytes())
    return image


def _color_profile(ob, pipeline):
    """Return the first colour profile the camera actually streams.

    MJPG is preferred because the tap re-publishes the camera's own bytes
    without a re-encode. The 2026-12-03 Orin tree delivers no MJPG frames at
    all on either Gemini camera, so fall back to RGB and then YUYV instead of
    starting a pipeline that never produces a frame.
    """
    profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    formats = [getattr(ob.OBFormat, name, None)
               for name in ("MJPG", "RGB", "YUYV")]
    for fmt in [fmt for fmt in formats if fmt is not None]:
        try:
            return profiles.get_video_stream_profile(640, 480, fmt, 30)
        except Exception:  # noqa: BLE001 - an unsupported format raises
            continue
    return profiles.get_default_video_stream_profile()


class _JpegTap:
    """Publish the camera's frames as JPEG copies for the other tools.

    Only one process may own an Orbbec device, so every other consumer (the
    calibration capture, diagnostics) reads these copies instead of opening
    the camera. MJPG frames are written through unchanged; RGB/YUYV frames are
    encoded once. Best-effort: a write failure never affects the stream.
    """

    def __init__(self, directory, name):
        self.directory = Path(directory).expanduser()
        self.name = name
        self.path = self.directory / (name + ".jpg")
        self.frames = 0

    def publish(self, buffer) -> None:
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            tmp = self.directory / (self.name + ".jpg.tmp")
            tmp.write_bytes(bytes(buffer))
            os.replace(tmp, self.path)
            self.frames += 1
        except OSError:
            pass


def _open_pipelines(ob, args, top_device, wrist_device, timeout_s=10.0):
    """Start both SDK pipelines, retrying while a stale owner releases them.

    The producer is the only process that opens the cameras; other tools read
    the JPEG copies it publishes. A device still held by a previous process
    (or by a crashed SDK session) is retried for ``timeout_s``.
    """
    deadline = time.monotonic() + timeout_s
    while True:
        top = wrist = None
        try:
            top = ob.Pipeline(top_device)
            if wrist_device is not None:
                wrist = ob.Pipeline(wrist_device)
            top_config = ob.Config()
            wrist_config = ob.Config()
            top_config.enable_stream(_color_profile(ob, top))
            if wrist is not None:
                wrist_config.enable_stream(_color_profile(ob, wrist))
                wrist_config.enable_stream(
                    wrist.get_stream_profile_list(
                        ob.OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
                            640, 480, ob.OBFormat.Y16, 30))
                wrist_config.set_align_mode(ob.OBAlignMode.SW_MODE)
            top.start(top_config)
            if wrist is not None:
                wrist.start(wrist_config)
            return top, wrist, top_config, wrist_config
        except Exception:
            for pipeline in (top, wrist):
                if pipeline is not None:
                    try:
                        pipeline.stop()
                    except Exception:  # noqa: BLE001 - a dead pipeline
                        pass
            if time.monotonic() >= deadline:
                raise
            time.sleep(1.0)


def _state_from_json(path):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if "joints_deg" in payload:
        names = list(payload["joints_deg"])
        values = [math.radians(float(payload["joints_deg"][name]))
                  for name in names]
        return names, values
    return ([str(name) for name in payload["joint_names"]],
            [float(value) for value in payload["positions"]])


def _state_from_gateway(url, token_file):
    token = Path(token_file).read_text(encoding="utf-8").strip()
    from urllib.request import Request, urlopen

    request = Request(url.rstrip("/") + "/v1/state",
                      headers={"authorization": "Bearer " + token})
    with urlopen(request, timeout=5.0) as response:
        payload = json.load(response)
    if payload.get("fresh") is False:
        raise RuntimeError("gateway state is stale")
    return ([str(name) for name in payload["joint_names"]],
            [float(value) for value in payload["positions"]])


def _load_state(args):
    if args.state_json:
        return _state_from_json(args.state_json)
    if args.gateway and args.token_file:
        return _state_from_gateway(args.gateway, args.token_file)
    raise SystemExit("provide --state-json or --gateway with --token-file")


def _camera_pose(args, kin, chain, cell_registry, phi, state,
                 wrist_chain=None):
    """Return (T_cell_cam_top, T_cell_cam_wrist, joints_used).

    ``wrist_chain`` overrides the kinematics used for the wrist extrinsic
    only (the calibrated working-range model); the joint order is still
    checked against the system chain.
    """
    cell_from_base = transform_between(cell_registry, "cell", "base_link")
    names, values = state
    if names != list(chain.joints):
        raise SystemExit(
            "state joint order {!r} does not match {!r}".format(
                names, list(chain.joints)))
    base_from_flange = kin.forward(wrist_chain or chain, values)
    tool = next((tool for tool in cell_registry.tools
                 if tool.name == args.wrist_tool), None)
    if tool is None:
        raise SystemExit("cell registry has no tool {}".format(args.wrist_tool))
    top_from_camera = transform_between(
        cell_registry, "cell", args.top_frame)
    wrist_from_camera = cell_from_base @ base_from_flange @ tool.matrix
    return top_from_camera, wrist_from_camera, values


def _view_record(observation, error):
    """Return a JSON-ready summary of one view's observation or rejection."""
    if observation is None:
        return {"ok": False, "error": str(error)[:160] if error else ""}
    yaw = yaw_from_quaternion(observation.orientation_base)
    return {
        "ok": True,
        "position_m": [float(value) for value in observation.position_base],
        "yaw_deg": math.degrees(((yaw + math.pi / 2.0) % math.pi)
                                - math.pi / 2.0),
        "depth_m": float(observation.depth_m),
        "sigma_xy_m": float(math.sqrt(observation.covariance_base[0][0])),
        "sigma_yaw_rad": float(observation.orientation_sigma_rad or 0.0),
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--top-serial", default="CP2C8630023G")
    parser.add_argument("--wrist-serial", default="CV2F861000LH")
    parser.add_argument("--top-frame", default="camera_color_optical_frame")
    parser.add_argument("--wrist-tool", default="wrist_camera_left")
    parser.add_argument("--cell", default=str(ROOT / "config"
                                              / "cell_piper_x.yaml"))
    parser.add_argument("--servo-config",
                        default=str(ROOT / "config" / "servo_fusion.yaml"))
    parser.add_argument("--system-root", default=str(Path.home()
                                                      / "jcheng-system"))
    parser.add_argument("--kinematics", default=None)
    parser.add_argument("--wrist-kinematics", default=None,
                        help="optional kinematics YAML for the wrist FK only "
                             "(the calibrated working-range model in "
                             "config/wrist_kinematics_piper_x.yaml)")
    parser.add_argument("--state-json", default=None)
    parser.add_argument("--gateway", default=None)
    parser.add_argument("--token-file", default=None)
    parser.add_argument("--out", required=True)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--state-every", type=int, default=1,
                        help="refresh the measured joints (wrist extrinsic) "
                             "every N frames; 0 = only at startup")
    parser.add_argument("--duration-s", type=float, default=15.0)
    parser.add_argument("--frames", type=int, default=0,
                        help="stop after N fused targets (0 = duration)")
    parser.add_argument("--height-m", type=float, default=0.017)
    parser.add_argument("--wrist-depth-scale", type=float, default=None,
                        help="metres per raw depth unit; default uses the "
                             "SDK frame's reported scale")
    parser.add_argument("--allow-single-view", action="store_true")
    parser.add_argument("--max-target-jump-mm", type=float, default=0.0,
                        help="reject a cell-frame target that moves more than "
                             "this from the last accepted target (0 disables)")
    parser.add_argument("--max-target-yaw-jump-deg", type=float, default=0.0,
                        help="reject a target whose long-axis yaw jumps more "
                             "than this (mod 180); 0 disables")
    parser.add_argument("--view", default="both",
                        choices=("both", "top", "wrist"),
                        help="debug: use only one view")
    parser.add_argument("--debug-dir", default=None,
                        help="save colour/depth frames for bring-up")
    parser.add_argument("--preview-jpeg", default=None,
                        help="directory for the <top|wrist>.jpg frame copies "
                             "that other tools read instead of opening the "
                             "camera")
    parser.add_argument("--view-log", default=None,
                        help="write one JSONL record per frame with the top "
                             "and wrist observations (accepted or rejected)")
    parser.add_argument("--phase", default="FINE",
                        choices=("COARSE", "ACQUIRE", "FINE"))
    parser.add_argument("--tracker", default="off",
                        choices=("off", "shadow"),
                        help="shadow: also run the pose tracker and write a "
                             "sidecar log; the published target is unchanged")
    parser.add_argument("--tracker-log", default=None,
                        help="sidecar JSONL path for --tracker shadow "
                             "(default: <out>.tracker.jsonl)")
    parser.add_argument("--tracker-hold-mps", type=float, default=0.015,
                        help="hold instead of predicting below this speed")
    args = parser.parse_args(argv)

    def _terminate(signum, _frame):
        # Unwind through the finally so the Orbbec pipelines stop cleanly;
        # SIGTERM otherwise skips the cleanup and wedges the UVC interface.
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, _terminate)

    system_root = Path(args.system_root).expanduser()
    system_core = system_root / "ros2_ws" / "src" / "jcheng_system_core"
    if not system_core.is_dir():
        raise SystemExit("system core not found at {}".format(system_core))
    sys.path.insert(0, str(system_core))
    from jcheng_system_core.kinematics import ArmChain  # noqa: E402
    import jcheng_system_core.kinematics as kin  # noqa: E402

    kinematics = Path(args.kinematics) if args.kinematics else (
        system_root / "configs" / "robots" / "piper_x" / "kinematics.yaml")
    chain = ArmChain.from_file(kinematics)
    wrist_chain = chain
    if args.wrist_kinematics:
        wrist_chain = ArmChain.from_file(
            Path(args.wrist_kinematics).expanduser())
    cell_registry = load_cell_frame(args.cell)
    specs, fusion = load_servo_configs(args.servo_config)
    top_spec = specs["top_335l"]
    wrist_spec = specs["wrist_305"]
    state = _load_state(args)
    top_from_camera, wrist_from_camera, _ = _camera_pose(
        args, kin, chain, cell_registry, None, state, wrist_chain=wrist_chain)
    phase = getattr(Phase, args.phase)

    # This producer is the only process that opens the cameras. With
    # --preview-jpeg it publishes JPEG copies of both views so the calibration
    # capture and diagnostics can read frames without touching a device.
    preview_top = preview_wrist = None
    if args.preview_jpeg:
        preview_top = _JpegTap(args.preview_jpeg, "top")
        preview_wrist = _JpegTap(args.preview_jpeg, "wrist")

    ob = _load_sdk()
    top_device = _open_with_retry(ob, args.top_serial)
    wrist_device = (None if args.view == "top"
                    else _open_with_retry(ob, args.wrist_serial))
    out_path = Path(args.out)
    view_log = None
    if args.view_log:
        view_log = open(Path(args.view_log).expanduser(), "w",
                        encoding="utf-8")
    shadow = None
    shadow_log = None
    if args.tracker == "shadow":
        shadow = ShadowTracker(hold_below_mps=args.tracker_hold_mps)
        shadow_path = (Path(args.tracker_log).expanduser()
                       if args.tracker_log else out_path.with_suffix(
                           out_path.suffix + ".tracker.jsonl"))
        shadow_log = open(shadow_path, "w", encoding="utf-8")

    def _shadow(record):
        if shadow_log is None:
            return
        shadow_log.write(json.dumps(record, sort_keys=True) + "\n")
        shadow_log.flush()

    def _shadow_miss(stamp_ns, reason):
        if shadow is not None:
            _shadow(shadow.miss(stamp_ns, reason))

    interval = 1.0 / max(0.1, args.rate_hz)
    started = time.monotonic()
    next_tick = started
    count = 0
    frame_index = 0
    last_target = None
    top_pipeline = wrist_pipeline = None
    try:
        top_pipeline, wrist_pipeline, _, _ = _open_pipelines(
            ob, args, top_device, wrist_device)
        while True:
            # Deadline pacing: frame processing (segmentation + fusion) is
            # part of the period, not an addition to it, so a 5 Hz stream
            # stays at 5 Hz instead of dropping to 3-4 Hz.
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            next_tick += interval
            if time.monotonic() - next_tick > interval:
                next_tick = time.monotonic()  # fell two periods behind
            if args.frames and count >= args.frames:
                break
            if time.monotonic() - started >= args.duration_s:
                break
            top_set = top_pipeline.wait_for_frames(2000)
            if top_set is None:
                continue
            top_frame = top_set.get_color_frame()
            if top_frame is None:
                continue
            wrist_set = (wrist_pipeline.wait_for_frames(2000)
                         if wrist_pipeline is not None else None)
            wrist_frame = wrist_set.get_color_frame() if wrist_set else None
            wrist_depth_frame = (wrist_set.get_depth_frame()
                                 if wrist_set else None)
            # The wrist is eye-in-hand: refresh the measured joints so the
            # cell-frame extrinsic tracks the moving arm. The state is read
            # after the frames arrive, not once at startup.
            frame_index += 1
            if args.state_every and (frame_index - 1) % args.state_every == 0:
                try:
                    state = _load_state(args)
                    top_from_camera, wrist_from_camera, _ = _camera_pose(
                        args, kin, chain, cell_registry, None, state,
                        wrist_chain=wrist_chain)
                except Exception as error:
                    print("state refresh rejected:", error, flush=True)
                    continue
            top_color = _decode_color(ob, top_frame, preview_top)
            wrist_color = wrist_depth = None
            depth_scale = 0.0
            reported_mm = 0.0
            if wrist_frame is not None and wrist_depth_frame is not None:
                wrist_color = _decode_color(ob, wrist_frame, preview_wrist)
                wrist_depth = np.frombuffer(
                    wrist_depth_frame.get_data(), dtype=np.uint16).reshape(
                        wrist_depth_frame.get_height(),
                        wrist_depth_frame.get_width()).copy()
                reported_mm = float(wrist_depth_frame.get_depth_scale())
                depth_scale = (args.wrist_depth_scale
                               if args.wrist_depth_scale is not None
                               else reported_mm / 1000.0)
            if args.debug_dir:
                debug = Path(args.debug_dir)
                debug.mkdir(parents=True, exist_ok=True)
                cv2.imwrite(str(debug / "top_{:04d}.png".format(frame_index)),
                            top_color)
                if wrist_color is not None:
                    cv2.imwrite(
                        str(debug / "wrist_{:04d}.png".format(frame_index)),
                        wrist_color)
                    np.save(debug / "wrist_depth_{:04d}.npy".format(
                        frame_index), wrist_depth)
            stamp_ns = int(top_frame.get_timestamp_us()) * 1000
            observations = []
            wrist_seen = None
            wrist_error = None
            if wrist_color is not None and wrist_depth is not None:
                try:
                    wrist_seen = wrist_observation(
                    wrist_color,
                    wrist_depth,
                        camera_matrix=wrist_spec.intrinsics,
                        distortion=wrist_spec.distortion,
                        cell_from_camera=wrist_from_camera,
                        depth_scale_m=depth_scale,
                        height_m=args.height_m,
                        camera_id="wrist_305",
                        capture_ns=stamp_ns,
                    )
                except Exception as error:
                    wrist_error = error
                    print("wrist view rejected:", error, flush=True)
            # The tray is static: prefer the last accepted target as the top
            # candidate prior; before the first target, the close-range wrist
            # view seeds it. Both are cell-frame (x, y) hints.
            prior = None
            if last_target is not None:
                prior = last_target["position"][:2]
            elif wrist_seen is not None:
                prior = wrist_seen.position_base[:2]
            top_seen = None
            top_error = None
            try:
                top_seen = top_observation(
                    top_color,
                    camera_matrix=top_spec.intrinsics,
                    distortion=top_spec.distortion,
                    cell_from_camera=top_from_camera,
                    height_m=args.height_m,
                    camera_id="top_335l",
                    capture_ns=stamp_ns,
                    position_prior=prior,
                )
            except Exception as error:
                top_error = error
                print("top view rejected:", error, flush=True)
            if view_log is not None:
                joints = ([float(value) for value in state[1]]
                          if state is not None else None)
                view_log.write(json.dumps({
                    "stamp_ns": stamp_ns,
                    "frame_index": frame_index,
                    "joints_rad": joints,
                    "wrist_depth_scale_m": depth_scale,
                    "top": _view_record(top_seen, top_error),
                    "wrist": _view_record(wrist_seen, wrist_error),
                }, sort_keys=True) + "\n")
                view_log.flush()
            if top_seen is not None and wrist_seen is not None:
                # The top sees the whole rectangle; use its long axis to
                # resolve a cropped wrist view's 90 degree ambiguity. This is
                # the same +/-90 deg choice as the hint path, without paying
                # for a second wrist observation every frame.
                hint = yaw_from_quaternion(top_seen.orientation_base)
                wrist_yaw = yaw_from_quaternion(wrist_seen.orientation_base)
                aligned = align_long_axis(wrist_yaw, hint)
                if abs(aligned - wrist_yaw) > 1e-9:
                    wrist_seen = dataclasses.replace(
                        wrist_seen,
                        orientation_base=quaternion_from_yaw(aligned),
                    )
            if top_seen is not None:
                observations.append(top_seen)
            if wrist_seen is not None:
                observations.append(wrist_seen)
            if len(observations) < 2 and not args.allow_single_view:
                print("waiting for both views (single-view disabled)",
                      flush=True)
                _shadow_miss(stamp_ns, "single view")
                continue
            if args.view == "top":
                observations = [observation for observation in observations
                                if observation.camera_id == "top_335l"]
            elif args.view == "wrist":
                observations = [observation for observation in observations
                                if observation.camera_id == "wrist_305"]
            try:
                target = fuse_servo_target(
                    observations, specs, fusion, phase=phase,
                    frame_seq=count)
            except ServoObservationError as error:
                print("fusion rejected:", error, flush=True)
                _shadow_miss(stamp_ns, "fusion rejected")
                continue
            if target is None:
                print("fusion produced no target", flush=True)
                _shadow_miss(stamp_ns, "no target")
                continue
            # The tray is static during a servo session: a large jump in the
            # cell frame is a segmentation outlier, not a moved target. Hold
            # the last accepted target instead of feeding it to the client.
            if last_target is not None and args.max_target_jump_mm > 0.0:
                jump = math.dist(target["position"], last_target["position"])
                yaw_jump = abs(
                    ((target["yaw_deg"] - last_target["yaw_deg"] + 90.0)
                     % 180.0) - 90.0)
                if (jump > args.max_target_jump_mm / 1000.0
                        or (args.max_target_yaw_jump_deg > 0.0
                            and yaw_jump > args.max_target_yaw_jump_deg)):
                    print("target jump rejected: {:.1f} mm / {:.1f} deg".format(
                        jump * 1e3, yaw_jump), flush=True)
                    _shadow_miss(target.get("stamp_ns", stamp_ns), "jump")
                    continue
            last_target = target
            if shadow is not None:
                _shadow(shadow.observe(
                    target["position"], math.radians(target["yaw_deg"]),
                    target["stamp_ns"]))
            target["host_time"] = datetime.datetime.now(
                datetime.timezone.utc).isoformat()
            target["serials"] = {"top": args.top_serial,
                                 "wrist": args.wrist_serial}
            target["wrist_depth_scale_m"] = depth_scale
            target["wrist_depth_scale_reported_mm"] = reported_mm
            target["wrist_from_camera"] = wrist_from_camera.tolist()
            target["top_from_camera"] = top_from_camera.tolist()
            tmp = out_path.with_suffix(out_path.suffix + ".tmp")
            tmp.write_text(json.dumps(target, indent=2) + "\n",
                           encoding="utf-8")
            os.replace(tmp, out_path)
            count += 1
            print("target {:3d} pos {}".format(
                count - 1,
                [round(value, 4) for value in target["position"]]),
                "yaw {:.2f} weights {}".format(
                    target["yaw_deg"],
                    {key: round(value, 2)
                     for key, value in target["weights"].items()}),
                "at " + target["host_time"],
                flush=True)
    finally:
        if view_log is not None:
            view_log.close()
        if shadow_log is not None:
            shadow_log.close()
        for pipeline in (top_pipeline, wrist_pipeline):
            if pipeline is None:
                continue
            try:
                pipeline.stop()
            except Exception:  # a pipeline that never started may raise
                pass
    print("wrote {} fused targets to {}".format(count, out_path))
    return 0 if count else 1


if __name__ == "__main__":
    raise SystemExit(main())
