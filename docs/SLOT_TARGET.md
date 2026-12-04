# Place slot from a seated tray (top camera)

The black place fixture is a poor known-rectangle target: its outer contour is
convex and it has no usable inner pocket edge. A seated tray is the
measurement aid. The tray is a snug fit, so its top-face edges are the pocket
walls. `scripts/slot_target.py` fits the near black rim at rim height and the
tray's long/far edges at top height, then applies the known pocket size to
recover the slot centre and yaw in the cell frame.

Status: **Partially verified** (one seated image, one fixture; no
repeatability). Evidence:
[`evidence/slot_target_20261201/`](../evidence/slot_target_20261201/README.md).
The 2026-12-01 result, corrected 2026-12-04 (the two long walls are constrained
to the known 86 mm), is `(0.19905, 0.00248)` m, yaw `0.973 deg`. The free
long-side pair measures 75.2 mm and sits -2.04 mm off the tray midline, so the
transverse centre comes from the tray silhouette, not from those two lines.

## Capture

The image is an SDK-by-serial capture, not a V4L2 `/dev/video*` frame. When
both Orbbec cameras are connected, the Gemini 335L colour stream can enumerate
as a BA81 raw V4L2 node (`/dev/video10`); `cv2.VideoCapture` then returns a
mosaic. Use the Orbbec SDK through `scripts/depth_capture.py`:

```bash
# on the Orin, camera only, no arm
~/venvs/orbbec/bin/python scripts/depth_capture.py \
  --serial CP2C8630023G --frames 3 --depth-scale 0.8446 \
  --out ~/depth_captures/slot_20261201
```

The capture directory has `color.png`, `depth_raw.npy` and `meta.json`. The
slot CLI uses `color.png` and can take `meta.json` for provenance. The
`--device /dev/video6` path in `box_target.py` remains for a single-camera
bench; the cell chain uses the SDK capture plus `--image`.

## Run

```bash
python3 scripts/slot_target.py \
  --image evidence/slot_target_20261201/color.png \
  --meta evidence/slot_target_20261201/meta.json \
  --out /tmp/place_slot.json --preview /tmp/slot_overlay.png
```

The defaults are the 2026-12-01 cell: config `config/cell_piper_x.yaml`,
intrinsics `evidence/calibration_20261130_cell_frame/top_intrinsics_result.json`,
`--rim-z 0.0048`, `--top-z 0.017`, `--length 0.128`, `--width 0.086`, and the
fixture window `--roi 0.145 0.290 -0.060 0.075`. For another fixture or
placement, pass the matching window and pocket size.

The CLI exits non-zero and writes nothing when a gate rejects the fit.

## Method and gates

1. Undistort with the registered top intrinsics.
2. Project the cell `--roi` at top height; mask the white/bluish tray
   (`b - r > 15`, `b >= g - 10`, `b > 110`); take the largest contour.
3. Split the contour into the four min-area-rect sides and fit a robust 2-D
   line per side at `--top-z`.
4. Fit the black strip's inner edge at `--rim-z` (the near short wall).
5. Combine the near line, two long lines and the far short line with the known
   pocket. The centre is half the length from the near line and at the
   midpoint of the two long sides.

Fail-closed gates:

| Gate | Default |
|---|---|
| Long sides / short sides | at least 2 / at least 1 |
| Line inliers | at least 8 per side |
| Line RMS | at most 2.0 mm |
| Measured length/width vs prior | at most 15 mm |
| Centre window | `x 0.10..0.33`, `y -0.09..0.11` m |

The tray top face measures ~126.4 x 75.2 mm when seated; the 86 mm is the
lower outer wall/step. The width prior therefore does not locate the slot:
`y` comes from the two symmetric long-side midpoints and `x` from the near rim
plus the 128 mm half-length.

## Output

A `jcheng.cell_target.slot_measurement.v1` payload:

| Field | Meaning |
|---|---|
| `center_m` | slot centre `[x, y, z]` in the cell frame, z = rim height |
| `yaw_deg` | long-axis yaw; +x is the long side, +z up |
| `transform` | `cell -> slot` rigid transform |
| `length_m`, `width_m`, `height_m` | the known pocket and rim height |
| `measured_length_mm`, `measured_width_mm` | the fitted tray extent (diagnostic) |
| `line_fit` | per-line RMS, max and inliers |
| `image`, `capture_meta`, `stamp`, `algorithm` | provenance |

The payload is accepted by `jcheng-system`'s
`deploy/piper-cell/target_source.py` colour path:

```bash
python3 deploy/piper-cell/grasp_mve.py --stage place --execute \
  --confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT \
  --cell .../cell_piper_x.yaml \
  --place-target /tmp/place_slot.json
```

## Limits

- The slot is measured with the tray seated; if the fixture moves, re-seat the
  tray and re-measure. The evidence records a pixel-level base-moved check,
  not a fixture pose.
- One seated image at 2026-12-01 is not a repeatability result. A re-seat
  sweep (N placements, centre/yaw spread) is the next measurement.
- The supervised place with this target was on the rim, not seated; the
  post-place residual (~4 mm / 3.8 deg) is in the grasp/transport offset, not
  the slot pose.
- No ROS node and no arm command is used here. The script is offline.
