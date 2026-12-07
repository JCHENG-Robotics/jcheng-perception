# Retention observer evidence — 2026-12-06

> **Status: synthetic-only classifier.** No camera was opened, no robot was
> started and no motion was authorized. The tests use generated ArUco images
> and synthetic feature windows; no real slip accuracy is claimed.

## Baseline

| Field | Value |
|---|---|
| Repository | `jcheng-perception`, branch `feat/retention-observer-20261206` |
| Base | `origin/main` `9fb3910` |
| Python | 3.12; OpenCV 4.6.0 (ArUco), pytest 7.4.4 (host) |
| Module | `jcheng_perception_core/retention.py` |
| Acquisition helper | `scripts/inhand_retention.py` (ArUco tag, offline images) |

## Files

| File | Result |
|---|---|
| `pytest.txt` | **28 passed** locally — 21 feature-window tests + 7 synthetic ArUco image tests. The ArUco tests skip where `cv2.aruco.detectMarkers`/`drawMarker` is unavailable (the CI opencv-python build); the 21 core tests always run. |
| `gate.txt` | `bash scripts/check_repo.sh` **pass** (full suite 412 passed, 2 skipped) |

## What this supports

- The retention state machine is deterministic and fail-closed:
  `HELD` / `NOT_HELD` / `SLIPPING` / `OCCLUDED` / `UNKNOWN` / `INVALID`.
- A gripper close command is never a `HELD` positive.
- A single missing frame is not a drop; a confirmed absence is required.
- Occlusion is not absence.
- A monotonic shift beyond the caller threshold is `SLIPPING`; a non-monotonic
  shift is `UNKNOWN`.
- A malformed, stale, out-of-order, mixed-identity or mixed-source window is
  `INVALID`.
- The ArUco acquisition helper wires a generated marker sequence to the
  classifier and reports a missing tag as occlusion.

## What it does not support

- Real object detection or general (untagged) retention.
- A real slip detection rate, false-positive/false-negative rate or accuracy.
- A hardware run, a camera session or a motion authorization.
- A claim that the top-camera tag path works during a real transport; the tag
  must be visible and calibrated, and the top-camera field of view limits it.

## Data gap

There is no labelled PiPER in-hand sequence in the workspace. The 2026-12-01
pick/place evidence has stills, the 2026-12-05 session has top/side stills, and
the JCR-MMR-002/AR5 corpus is a different embodiment without in-hand labels. A real
retention/slip result needs a supervised capture with independent labels.

## Reproduce

```bash
cd jcheng-perception
python3 -m pytest -q tests/test_retention_observer.py tests/test_inhand_retention.py
bash scripts/check_repo.sh
```
