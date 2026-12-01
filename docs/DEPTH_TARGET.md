# Depth target measurement (top Gemini 335L)

The top camera of the fixed PiPER X cell is an **Orbbec Gemini 335L**. Its
depth stream is registered to the calibrated colour camera and used to
measure a table object's top-face rectangle directly: centre, yaw, length,
width and height in the cell frame. This page covers the source profile, the
depth-scale calibration and the two CLIs. The measured evidence is in
[`evidence/depth_target_20261201/`](../evidence/depth_target_20261201/README.md).

Status: **Partially verified** (live stream, no arm motion). The synthetic
geometry recovers sub-mm; the live translucent box carries ~2 mm centre
repeatability and ~2 deg yaw noise. It is not a metrology claim.

## Source profile

`config/cell_piper_x_depth.yaml` (`jcheng.perception.depth_source.v1`):

| Field | Value |
|---|---|
| Frame | `camera_color_optical_frame` (the registered cell edge) |
| Camera | Gemini 335L, serial `CP2C8630023G` |
| Streams | depth 640x480 @30 Y16, colour 640x480 @30 MJPG |
| Registration | `D2C_SW`, depth warped to the colour pixel grid |
| `camera.depth_scale` | `0.8446` (multiplier on the raw millimetre-nominal values) |
| `depth_scale_reported_mm` | `1.0` (the SDK/device claim, mm per unit) |
| Table check window | `x 0.05..0.55`, `y -0.30..0.30` m |
| Detector window | `x 0.05..0.55`, `y -0.25..0.30` m; `z 4..150 mm`; top band 10 mm; `min_bottom_m 30 mm` |

The camera pose is **not** duplicated here: the depth target uses the same
`cell -> camera_color_optical_frame` edge as the colour detector. The depth
source profile only adds the stream parameters and the metric scale.

## Depth scale

The SDK reports a 1.0 mm depth unit, but with unit 1.0 the registered table
plane sits ~88 mm off `z = 0`. For each pixel the registered cell transform
predicts the z-depth where its ray meets the table; the measured/predicted
ratio is stable at ~1.184 (1.193 with the chessboard intrinsics), so the
cell-consistent multiplier is **0.8446**. With it, 10 live frames put the
table at mean `z = 0.0 mm`, plane RMS 0.9 mm, tilt 0.67 deg, and the scale
itself is stable to 1e-5.

`depth_target.py --check-table` re-estimates the scale from any frame and
prints the residual; `--auto-scale` uses the estimate. The factor is anchored
to the cell chain (itself `Partially verified`), so it is a source
calibration, not a claim about the sensor or the cell chain alone.

The 2026-12-01 board check discriminates it. An 11 x 8 board with 17 mm
squares (the recorded calibration board, 9 mm thick) placed on the table
lands at cell `z = 9.1 mm` through the registered edge, and the aligned depth
measures the board 9.01 mm thick after the 0.8446 multiplier — within 0.01 mm
of the caliper value. The scale from the thickness (9.0 / 10.67) is 0.8435,
0.12 % from the table-plane value. A 14 mm square-size hypothesis would float
the flat board 89 mm above the table and is rejected. On the opaque board the
depth detector matches the independent chessboard PnP to 0.3 mm in x, 0.5 deg
in yaw and 1.1 mm in height (the 9.2 mm y offset is the outer board edge vs
the inner grid centre). Evidence:
[`evidence/depth_board_check_20261201/`](../evidence/depth_board_check_20261201/README.md).

## Running

Device capture (Orin, SDK venv, no arm motion):

```bash
~/venvs/orbbec/bin/python scripts/depth_capture.py --frames 10 \
  --out ~/depth_captures/20261201 --depth-scale 0.8446
```

Offline measurement (host, ROS-free core):

```bash
python3 scripts/depth_target.py \
  --depth ~/depth_captures/20261201/depth_raw.npy \
  --meta ~/depth_captures/20261201/meta.json \
  --check-table --json \
  --color ~/depth_captures/20261201/color.png --preview preview.png
```

The payload carries `center_m`, `transform` (`cell -> target`, origin at the
top-face centre, +x along the long side, +z up), `yaw_deg`, `dimensions_m`,
`height_m`, `fill`, `boundary_rms_mm`, the table fit and the resolved
`depth_scale`. It is shaped like the colour `box_target.py` payload so the
transport MVE can parse either.

## Algorithm and limits

`jcheng_perception_core.depth_target` (numpy only) undistorts the depth
pixels, back-projects, transforms to the cell frame and splits by height.
Points within `z_min..z_max` are clustered with a small dilation; a cluster
must touch the table (`p5 z <= 30 mm`) so a hanging gripper is rejected. The
top band (within 10 mm of the cluster's p95 height) is density-filtered and
fitted with a minimum-area rectangle (convex hull + rotating calipers).

Translucent objects are the documented hard case: the depth sees the rim and
sometimes a soft top, so the rectangle is fitted to that band. `fill` and
`boundary_rms_m` say how hollow it is (open rim: 0.22 / 1.4 mm; soft
translucent lid: 0.85 / 18 mm; opaque top: 0.99 / 19 mm). The yaw is the
noisiest field on a near-square translucent footprint.

No ROS node exists yet: the gap between the top-camera stream and a
`CellTarget` publisher is unchanged. The two CLIs are the current
measurement path; nothing here commands the arm.
