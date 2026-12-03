"""Tests for the operator camera preview service (versioned deploy copy)."""

import importlib.util
import os
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SERVICE = ROOT / "deploy" / "preview" / "camera_preview.py"


def _load_service():
    spec = importlib.util.spec_from_file_location("camera_preview", SERVICE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_order_candidates_prefers_colour_formats(monkeypatch) -> None:
    service = _load_service()
    formats = {"/dev/video2": ["MJPG", "YUYV"], "/dev/video6": ["GREY"]}
    monkeypatch.setattr(service, "list_formats", lambda node: formats[node])
    order = service.order_candidates(["/dev/video6", "/dev/video2"])
    assert order[0] == ("/dev/video2", "MJPG")
    assert order[-1] == ("/dev/video6", "GREY")


def test_request_active_reads_a_live_pid(tmp_path) -> None:
    service = _load_service()
    path = tmp_path / "perception-owner"
    path.write_text(str(os.getpid()), encoding="utf-8")
    assert service.request_active(path) is True


def test_request_active_removes_a_stale_pid(tmp_path) -> None:
    service = _load_service()
    path = tmp_path / "perception-owner"
    path.write_text("999999", encoding="utf-8")
    assert service.request_active(path) is False
    assert not path.exists()


def test_request_active_missing_file(tmp_path) -> None:
    service = _load_service()
    assert service.request_active(tmp_path / "perception-owner") is False
    assert service.request_active(None) is False


def _wait_for_snapshot(camera, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while camera.snapshot() is None and time.monotonic() < deadline:
        time.sleep(0.02)
    return camera.snapshot()


def test_relay_only_camera_publishes_the_tap_file(tmp_path) -> None:
    service = _load_service()
    tap = tmp_path / "top.jpg"
    payload = b"\xff\xd8\xff\xe0fake-jpeg"
    tap.write_bytes(payload)
    camera = service.Camera("top", "none", 640, 480, 10, 70, relay=tap,
                            relay_only=True)
    try:
        assert _wait_for_snapshot(camera) == payload
        assert camera.status()["backend"] == "relay"
    finally:
        camera.stop()
        camera.join(1.0)


def test_relay_only_camera_ignores_a_stale_tap(tmp_path) -> None:
    service = _load_service()
    tap = tmp_path / "top.jpg"
    tap.write_bytes(b"\xff\xd8stale")
    old = time.time() - 10.0
    os.utime(tap, (old, old))
    camera = service.Camera("top", "none", 640, 480, 10, 70, relay=tap,
                            relay_only=True)
    try:
        time.sleep(0.3)
        assert camera.snapshot() is None
    finally:
        camera.stop()
        camera.join(1.0)
