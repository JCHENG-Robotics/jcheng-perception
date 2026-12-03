#!/usr/bin/env python3
"""Independent camera preview service for the PiPER cell (operator side).

Owns the cameras and serves MJPEG. Separate from piper_web.py: no arm, no
leader/follower, no dataset. Cameras are exclusive; a device owned by another
process is reported unavailable instead of stolen.

Two backends:

* Orbbec Gemini cameras (serial numbers like CP2C8630023G) are opened through
  pyorbbecsdk's colour stream. Raw V4L2 cannot use them: the first node of the
  device is the IR stream, the colour node is raw Bayer without auto-exposure,
  and MJPG only exists once the vendor SDK owns the device. The SDK gives the
  real 640x480 colour stream (already JPEG) and turns on AE.
* Everything else (ordinary UVC cameras) goes through V4L2. Each node's pixel
  formats are enumerated and the colour one is chosen and decoded explicitly
  (MJPG / YUYV / BA81 / YV12 / NV12 / GREY).

GET /api/status, GET /api/stream/{cam}. Token: JCHENG_PREVIEW_TOKEN or --token,
accepted as X-Piper-Token, Authorization: Bearer or ?token=.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

try:  # Orbbec colour stream; only required for Gemini cameras.
    import pyorbbecsdk as ob
except Exception:  # noqa: BLE001 - a missing SDK just disables that backend
    ob = None

_SDK_LOCK = threading.Lock()
_SDK_CONTEXT = None


def _sdk_context():
    global _SDK_CONTEXT
    if _SDK_CONTEXT is None and ob is not None:
        _SDK_CONTEXT = ob.Context()
    return _SDK_CONTEXT


def _sdk_device(serial: str):
    """Return (device, device_list) for a serial, or (None, None)."""
    context = _sdk_context()
    if context is None:
        return None, None
    with _SDK_LOCK:
        devices = context.query_devices()
        for index in range(devices.get_count()):
            device = devices.get_device_by_index(index)
            if device.get_device_info().get_serial_number() == serial:
                return device, devices
    return None, None


def _usb_name_for_serial(serial: str) -> str | None:
    for dev in Path("/sys/bus/usb/devices").iterdir():
        try:
            value = (dev / "serial").read_text().strip()
        except OSError:
            continue
        if value and value == serial:
            return dev.name
    return None


def _node_index(name: str) -> int:
    match = re.search(r"\d+", name)
    return int(match.group(0)) if match else 0


def _video_nodes_of(usb_name: str) -> list[str]:
    nodes: list[str] = []
    for node in sorted(Path("/dev").glob("video*"), key=lambda p: _node_index(p.name)):
        try:
            target = Path(f"/sys/class/video4linux/{node.name}/device").resolve()
        except OSError:
            continue
        if usb_name in target.as_posix():
            nodes.append(str(node))
    return nodes


def resolve_nodes(spec: str) -> tuple[list[str], str | None]:
    spec = spec.strip()
    if not spec:
        return [], "unconfigured camera"
    if spec.startswith("/dev/"):
        return [spec], None
    usb_name = _usb_name_for_serial(spec)
    if usb_name is None:
        return [], f"no USB device with serial {spec}"
    nodes = _video_nodes_of(usb_name)
    if not nodes:
        return [], f"USB device {spec} has no V4L2 node (owned by the vendor SDK?)"
    return nodes, None


def list_formats(node: str) -> list[str]:
    """Return the FOURCCs a node advertises, via v4l2-ctl."""
    try:
        result = subprocess.run(
            ["v4l2-ctl", "-d", node, "--list-formats"],
            capture_output=True,
            text=True,
            timeout=3,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    return re.findall(r"\[\d+\]:\s+'([A-Za-z0-9 ]{4})'", result.stdout)


# Colour formats first. GREY (the IR stream on depth cameras) is a last resort.
# BA81 is ranked above YUYV: on the Gemini devices the YUYV node is a stub that
# opens but never delivers a frame.
FORMAT_PREF = {"MJPG": 6, "BA81": 5, "YUYV": 4, "YV12": 3, "NV12": 2, "GREY": 1}


def request_active(path):
    """True while the perception producer's request file names a live PID.

    The Orbbec SDK holds a UVC handle for the life of the process, so another
    process can only take the camera after this one exits; the request file is
    the mode switch between the camera service and the relay-only service. A
    stale request (dead PID) is removed.
    """
    if path is None:
        return False
    try:
        pid = int(Path(path).read_text().strip() or "0")
    except (OSError, ValueError):
        pid = 0
    if pid > 0 and not Path(f"/proc/{pid}").exists():
        try:
            Path(path).unlink()
        except OSError:
            pass
        return False
    return Path(path).exists()


def _rank(formats: list[str]) -> tuple[int, str | None]:
    best_fmt, best_score = None, -1
    for fmt in formats:
        score = FORMAT_PREF.get(fmt.upper(), 0)
        if score > best_score:
            best_fmt, best_score = fmt.upper(), score
    return best_score, best_fmt


def order_candidates(nodes: list[str]) -> list[tuple[str, str]]:
    """Order (node, format) pairs, colour nodes before IR/depth nodes."""
    scored: list[tuple[int, int, str, str]] = []
    for node in nodes:
        score, fmt = _rank(list_formats(node))
        if fmt is None:
            continue
        scored.append((score, -_node_index(node), node, fmt))
    scored.sort(reverse=True)
    return [(node, fmt) for _, _, node, fmt in scored]


class Camera:
    def __init__(self, name, spec, width, height, fps, quality, relay=None,
                 relay_only=False):
        self.name = name
        self.spec = spec
        self.width = width
        self.height = height
        self.fps = fps
        self.quality = quality
        self.node = None
        self.format = None
        self.error = None
        self.relay = Path(relay).expanduser() if relay else None
        self.request = (self.relay.parent / "perception-owner"
                        if self.relay else None)
        self._relay_key = None
        self._jpeg = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.relay_only = relay_only
        self._backend = ("relay" if relay_only
                         else ("sdk" if _sdk_device(spec)[0] is not None
                               else "v4l2"))
        self._thread = threading.Thread(
            target=self._run, name=f"cam-{name}", daemon=True
        )
        self._thread.start()

    def snapshot(self):
        with self._lock:
            return self._jpeg

    def status(self):
        with self._lock:
            return {
                "available": self._jpeg is not None,
                "node": self.node,
                "format": self.format,
                "backend": self._backend,
                "width": self.width,
                "height": self.height,
                "fps": self.fps,
                "error": self.error,
            }

    def stop(self):
        self._stop.set()

    def join(self, timeout=3.0):
        self._thread.join(timeout)

    # -- shared ------------------------------------------------------------
    def _set_error(self, message):
        with self._lock:
            self.error = message

    def _publish(self, jpeg):
        with self._lock:
            self._jpeg = jpeg
            if jpeg is not None:
                self.error = None

    def _relay_frame(self):
        """Publish the producer's MJPG tap while the device is SDK-owned.

        The servo producer (live_fused_target.py --preview-jpeg) writes the
        camera's own MJPG frames to a shared file; while it owns the device
        this service cannot open it, so it relays that file instead. Frames
        older than 1.5 s are ignored (the producer stopped).
        """
        if self.relay is None:
            return False
        try:
            info = self.relay.stat()
        except OSError:
            return False
        if time.time() - info.st_mtime > 1.5:
            return False
        key = (info.st_mtime_ns, info.st_size)
        if key == self._relay_key:
            return False
        try:
            jpeg = self.relay.read_bytes()
        except OSError:
            return False
        if not jpeg:
            return False
        self._relay_key = key
        with self._lock:
            self.node = f"relay:{self.relay}"
            self.format = "MJPG(relay)"
            self.error = None
        self._publish(jpeg)
        return True

    def _relay_until_retry(self, seconds):
        deadline = time.monotonic() + seconds
        while not self._stop.is_set() and time.monotonic() < deadline:
            self._relay_frame()
            time.sleep(0.05)

    def _yield_requested(self):
        """True while the perception producer holds the camera request.

        The producer writes <preview dir>/perception-owner with its PID; this
        service releases the SDK pipelines so the producer can open the
        device, and relays the tap files instead. A stale request (dead PID)
        is removed so a crashed producer cannot strand the preview.
        """
        if self.request is None:
            return False
        try:
            pid = int(self.request.read_text().strip() or "0")
        except (OSError, ValueError):
            pid = 0
        if pid > 0 and not Path(f"/proc/{pid}").exists():
            try:
                self.request.unlink()
            except OSError:
                pass
            return self.request.exists()
        return self.request.exists()

    def _run(self):
        if self.relay_only:
            self._run_relay()
        elif self._backend == "sdk":
            self._run_sdk()
        else:
            self._run_v4l2()

    def _run_relay(self):
        """Serve the producer's tap file without touching the camera."""
        while not self._stop.is_set():
            if not self._relay_frame():
                self._stop.wait(0.05)

    # -- Orbbec SDK backend -------------------------------------------------
    def _run_sdk(self):
        while not self._stop.is_set():
            if self._yield_requested():
                # Drop the SDK device reference so libusb releases the UVC
                # handle before the producer tries to open it.
                device = _devices = None
                self._relay_until_retry(1.0)
                continue
            device, _devices = _sdk_device(self.spec)
            if device is None:
                self._set_error(f"Orbbec device {self.spec} not found")
                self._relay_until_retry(2.0)
                continue
            pipeline = None
            try:
                pipeline = ob.Pipeline(device)
                config = ob.Config()
                profiles = pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
                try:
                    profile = profiles.get_video_stream_profile(
                        self.width, self.height, ob.OBFormat.MJPG, self.fps
                    )
                except Exception:  # noqa: BLE001 - fall back to the default mode
                    profile = profiles.get_default_video_stream_profile()
                config.enable_stream(profile)
                # A producer may have requested the camera while the pipeline
                # was being created; never start against an active request.
                if self._yield_requested():
                    raise RuntimeError(
                        "yielding to the perception producer (pre-start)")
                pipeline.start(config)
                with self._lock:
                    self.node = f"orbbec:{self.spec}"
                    self.format = "MJPG(sdk)"
                    self.width = profile.get_width()
                    self.height = profile.get_height()
                    self.error = None
                self._sdk_read_loop(pipeline)
            except Exception as exc:  # noqa: BLE001 - busy, replugged, SDK error
                self._set_error(f"Orbbec SDK: {exc}")
                # The failed Device object can still hold the UVC handle.
                device = _devices = None
                self._relay_until_retry(2.0)
            finally:
                if pipeline is not None:
                    try:
                        pipeline.stop()
                    except Exception:  # noqa: BLE001
                        pass
                self._publish(None)

    def _sdk_read_loop(self, pipeline):
        empty_waits = 0
        while not self._stop.is_set():
            if self._yield_requested():
                raise RuntimeError("yielding to the perception producer")
            frames = pipeline.wait_for_frames(1000)
            if frames is None:
                empty_waits += 1
                if empty_waits >= 5:
                    raise RuntimeError("no colour frames for 5 s")
                continue
            colour = frames.get_color_frame()
            if colour is None:
                empty_waits += 1
                if empty_waits >= 5:
                    raise RuntimeError("no colour frames for 5 s")
                continue
            empty_waits = 0
            data = np.frombuffer(colour.get_data(), dtype=np.uint8)
            if colour.get_format() == ob.OBFormat.MJPG:
                jpeg = data.tobytes()
            else:
                width, height = colour.get_width(), colour.get_height()
                image = data.reshape(height, width, 3)
                if colour.get_format() == ob.OBFormat.RGB:
                    image = image[:, :, ::-1]
                ok, buffer = cv2.imencode(
                    ".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality]
                )
                jpeg = buffer.tobytes() if ok else b""
            if jpeg:
                self._publish(jpeg)

    # -- V4L2 backend -------------------------------------------------------
    def _run_v4l2(self):
        while not self._stop.is_set():
            if self._yield_requested():
                self._relay_until_retry(1.0)
                continue
            nodes, error = resolve_nodes(self.spec)
            if error is not None:
                with self._lock:
                    self.node = None
                    self.format = None
                self._set_error(error)
                self._relay_until_retry(2.0)
                continue
            cap = self._open_first(order_candidates(nodes))
            if cap is None:
                self._relay_until_retry(2.0)
                continue
            self._read_loop(cap)
            self._stop.wait(1.0)

    def _open_first(self, candidates):
        for node, fmt in candidates:
            if self._stop.is_set():
                return None
            cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
            if not cap.isOpened():
                cap.release()
                continue
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fmt))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            if fmt != "MJPG":
                # Raw formats come back as packed bytes, not BGR.
                cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                continue
            actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) or self.width
            actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) or self.height
            with self._lock:
                self.node = node
                self.format = fmt
                self.width = actual_w
                self.height = actual_h
                self.error = None
            return cap
        self._set_error("camera cannot be opened (busy or unsupported format)")
        return None

    @staticmethod
    def _to_bgr(frame, width: int, height: int, fmt: str):
        """Decode one raw V4L2 buffer into a BGR image."""
        if frame.ndim == 3 and frame.shape[2] == 3 and fmt == "MJPG":
            return frame
        raw = np.asarray(frame).reshape(-1)
        if fmt == "YUYV":
            return cv2.cvtColor(raw.reshape(height, width, 2), cv2.COLOR_YUV2BGR_YUYV)
        if fmt == "BA81":
            return cv2.cvtColor(raw.reshape(height, width), cv2.COLOR_BayerBG2BGR)
        if fmt == "YV12":
            return cv2.cvtColor(
                raw.reshape(height * 3 // 2, width), cv2.COLOR_YUV2BGR_YV12
            )
        if fmt == "NV12":
            return cv2.cvtColor(
                raw.reshape(height * 3 // 2, width), cv2.COLOR_YUV2BGR_NV12
            )
        if fmt == "GREY":
            return cv2.cvtColor(raw.reshape(height, width), cv2.COLOR_GRAY2BGR)
        # Unknown but already BGR-shaped buffer: use it as-is.
        return frame

    def _read_loop(self, cap):
        period = 1.0 / max(1.0, float(self.fps))
        fmt = self.format
        try:
            while not self._stop.is_set():
                if self._yield_requested():
                    self._set_error("yielding to the perception producer")
                    return
                started = time.monotonic()
                ok, frame = cap.read()
                if not ok or frame is None:
                    self._set_error("read failed (camera unplugged or taken)")
                    return
                with self._lock:
                    width, height = self.width, self.height
                try:
                    if fmt == "MJPG":
                        ok, buffer = True, np.asarray(frame).reshape(-1).tobytes()
                    else:
                        image = self._to_bgr(frame, width, height, fmt)
                        ok, buffer = cv2.imencode(
                            ".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), self.quality]
                        )
                        buffer = buffer.tobytes() if ok else b""
                except (cv2.error, ValueError) as exc:
                    self._set_error(f"decode failed for {fmt}: {exc}")
                    return
                if ok and buffer:
                    self._publish(buffer)
                remaining = period - (time.monotonic() - started)
                if remaining > 0:
                    time.sleep(remaining)
        finally:
            cap.release()
            self._publish(None)


class Handler(BaseHTTPRequestHandler):
    server_version = "PiperPreview/1.0"
    cameras = {}
    token = None

    def log_message(self, fmt, *args):
        if os.getenv("PREVIEW_VERBOSE"):
            super().log_message(fmt, *args)

    def _authorised(self, query):
        if not self.token:
            return True
        header = self.headers.get("X-Piper-Token", "")
        auth = self.headers.get("Authorization", "")
        if auth.lower().startswith("bearer "):
            header = header or auth[7:]
        if header == self.token:
            return True
        return (query.get("token") or [""])[0] == self.token

    def _json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        if not self._authorised(query):
            self._json(401, {"ok": False, "error": "unauthorized"})
            return
        if parsed.path == "/api/status":
            self._json(
                200,
                {
                    "ok": True,
                    "cameras": {n: c.status() for n, c in self.cameras.items()},
                },
            )
            return
        if parsed.path.startswith("/api/stream/"):
            name = parsed.path[len("/api/stream/"):]
            camera = self.cameras.get(name)
            if camera is None:
                self._json(404, {"ok": False, "error": f"unknown camera {name}"})
                return
            if camera.snapshot() is None:
                self._json(503, {"ok": False, "error": camera.error or "no frame yet"})
                return
            self._stream(camera)
            return
        self._json(404, {"ok": False, "error": "not found"})

    def _stream(self, camera):
        boundary = "piperframe"
        period = 1.0 / max(1.0, float(camera.fps))
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary}")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = None
        try:
            while True:
                jpeg = camera.snapshot()
                if jpeg is not None and jpeg is not last:
                    last = jpeg
                    self.wfile.write(
                        (
                            f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                            f"Content-Length: {len(jpeg)}\r\n\r\n"
                        ).encode()
                    )
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError):
            return


def parse_camera(value):
    if "=" not in value:
        raise argparse.ArgumentTypeError("use name=node_or_serial")
    name, spec = value.split("=", 1)
    if not name.strip():
        raise argparse.ArgumentTypeError("camera name is empty")
    return name.strip(), spec.strip()


def main():
    parser = argparse.ArgumentParser(description="Independent PiPER camera preview")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8082)
    parser.add_argument("--token", default=os.getenv("JCHENG_PREVIEW_TOKEN", ""))
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--quality", type=int, default=70)
    parser.add_argument("--camera", action="append", type=parse_camera, default=[],
                        metavar="NAME=NODE_OR_SERIAL")
    parser.add_argument("--relay", action="append", type=parse_camera, default=[],
                        metavar="NAME=JPEG_PATH",
                        help="serve this producer tap while the device is busy")
    parser.add_argument("--request-file", default=None,
                        help="producer request file that switches this service "
                             "between camera and relay-only modes "
                             "(default: <relay dir>/perception-owner)")
    args = parser.parse_args()
    if not args.camera:
        parser.error("at least one --camera NAME=NODE_OR_SERIAL is required")
    if not args.token:
        print("WARNING: no token set; the preview is unauthenticated", flush=True)
    relays = dict(args.relay)
    request_path = None
    if args.request_file:
        request_path = Path(args.request_file).expanduser()
    elif relays:
        request_path = (Path(next(iter(relays.values()))).expanduser().parent
                        / "perception-owner")
    relay_mode = request_active(request_path)
    cameras = {
        name: Camera(name, spec, args.width, args.height, args.fps,
                     args.quality, relay=relays.get(name),
                     relay_only=relay_mode)
        for name, spec in args.camera
    }
    Handler.cameras = cameras
    Handler.token = args.token or None
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True

    def _monitor_modes():
        # The SDK holds the UVC handle until this process exits, so a mode
        # change is a process restart (the supervisor starts the next mode).
        while True:
            if request_active(request_path) != relay_mode:
                print("mode change: " + ("producer released the camera"
                                         if relay_mode else
                                         "producer holds the camera"),
                      flush=True)
                server.shutdown()
                return
            time.sleep(0.25)

    if request_path is not None:
        threading.Thread(target=_monitor_modes, name="mode-monitor",
                         daemon=True).start()

    def _terminate(_signum, _frame):
        # systemd sends SIGTERM; unwinding lets each camera stop its pipeline
        # so the Orbbec devices are released for the next start.
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)
    print(
        f"preview on http://{args.host}:{args.port} cameras="
        + ", ".join(f"{n}:{s or '-'}" for n, s in args.camera),
        flush=True,
    )
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for camera in cameras.values():
            camera.stop()
        server.server_close()
        for camera in cameras.values():
            camera.join(3.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
