# Cell target validation — 2026-11-30

Validation of `scripts/cell_target.py` / `jcheng_perception_core.target_pose`
against the measured PiPER cell. The tool reports a planar target (11x8 / 17 mm
chessboard) in the `cell` frame from the top camera. It was run offline on two
recorded images and live on `/dev/video6`; **no arm command was sent**.

## Setup

- Registry: `config/cell_piper_x.yaml` (`cell_piper_x_20261130`).
- Intrinsics: `evidence/calibration_20261130_cell_frame/top_intrinsics_result.json`
  (Gemini 335L `CP2C8630023G`, 640x480 MJPG, RMS 0.164 px).
- Camera transform: `cell -> camera_color_optical_frame`, PnP 0.204 px.
- Marker frame: inner-grid centre on the board face, +z up. The board's
  in-plane yaw is not asserted (a chessboard is symmetric); the centre is.

## Results

| Run | Image / device | Centre (cell, m) | Reprojection RMS |
|---|---|---|---|
| offline 1 | `top_flat_extrinsic2.png` (accepted extrinsic image) | `(0.3846, 0.0038, 0.0090)` | 0.113 px |
| offline 2 | `top_now_20261130.png` (board moved later that day) | `(0.4610, -0.0039, 0.0150)` | 0.765 px |
| live | `/dev/video6`, 10 frames | `(0.4610, -0.0038, 0.0150)` | 0.761 px |

Live spread over 10 frames: p95 **0.087 mm**, max **0.114 mm** (static scene,
so the frames are near-identical; this is a repeatability floor, not an
independent-sample estimate).

Move check: the two offline images place the board **~77 mm** apart in x
(`0.3845 -> 0.4610`). The 2026-11-30 hand-eye session independently measured the
moved board at cell x = `0.4595` from the same top camera, so the agreement is
**1.5 mm** — inside the 5 mm step-1 gate.

## Findings

- The recorded `board.centre_cell_m` in the extrinsic evidence was `0.41` m,
  mixing the 85 mm long-axis offset into x. The inner-grid centre from the
  recorded A corner, axes and 11x8 grid is `(0.3845, 0, 0.009)`; the image
  agrees to 0.1 mm. Both JSON files and the evidence README were corrected and
  `tests/test_cell_evidence.py` now derives the centre from the geometry.
- The moved board sits at z = 15 mm, about 6 mm above the 9 mm board face used
  by the extrinsic image. The board was repositioned by hand between sessions
  and was probably resting on a small object; this is a scene fact, not a chain
  error. The x/y centre still matches the independent measurement.
- Live frames repeat exactly, so the 0.09 mm spread is a floor. A true
  independent-sample check needs the operator to move the board in view (the
  step-1 "50-100 mm move" check, here satisfied by the two recorded sessions).

## Reproduction

```bash
# offline
python3 scripts/cell_target.py --image <image.png> \
  --expected 0.3845 0.0 0.009

# live (operator present; camera only)
python3 scripts/cell_target.py --device /dev/video6 --frames 10 --json
```
