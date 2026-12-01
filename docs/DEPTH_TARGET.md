# Depth target measurement (top Gemini 335L)

The top camera of the fixed PiPER X cell is an **Orbbec Gemini 335L**. Its
depth stream is registered to the calibrated colour camera and used to
measure a table object's top-face rectangle directly: centre, yaw, length,
width and height in the cell frame. This page covers the source profile, the
depth-scale calibration and the two CLIs. The measured evidence is in
[`evidence/depth_target_20261201/`](../evidence/depth_target_20261201/README.md).

Status: **Partially verified** (live stream, no arm motion). The synthetic
geometry recovers sub-mm; the live translucent box now carries ~0.6 mm centre
repeatability and **0.24 deg yaw noise** (side-wall refinement, 10 frames;
the min-area rectangle alone was 2.08 deg). It is not a metrology claim.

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
~/venvs/orbbec/bin/python scripts/depth_capture.py --serial CP2C8630023G \
  --frames 10 --out ~/depth_captures/20261201 --depth-scale 0.8446
```

The capture opens the Gemini 335L by serial through the Orbbec SDK. Do not use
a V4L2 `/dev/video*` node for the colour stream on the two-Orbbec host: the
335L can enumerate as a BA81 raw node (`/dev/video10`) and `cv2.VideoCapture`
returns a mosaic. The `--device` option in `box_target.py`/`cell_target.py`
remains a single-camera bench path; the cell uses the SDK capture plus
`--image`. See [SLOT_TARGET.md](SLOT_TARGET.md) for the seated-tray slot
measurement that uses the same capture.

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
fitted with a minimum-area rectangle (convex hull + rotating calipers). The
yaw is then refined before the final pose is written.

## Yaw refinement

The min-area rectangle's yaw on the translucent lidded box swung 2.08 deg
over 10 frames (range 6.4 deg): the top band sees a soft, rounded lid, and
the extreme outline points move frame to frame. `detect_depth_target` now
takes three yaw estimates in order and records which one it used in
`yaw_source`:

1. **`side_wall` (preferred).** In the band below the top face
   (`max(z_min, 0.12 h) .. min(0.55 h, h - 6 mm)`) a vertical wall projects
   to a long straight line in the cell XY plane. RANSAC picks the line with
   the most inliers, a MAD pass removes corner contamination, and the line
   must span at least half the seed length, contain 30 % of the band and
   stay within 15 deg of the seed yaw. A flat object has no such band and
   skips this step.
2. **`top_edge`.** Otherwise a raised top is fitted with one TLS line per
   long side (all four sides when the footprint is near-square), combined
   with a 4-theta circular mean; at least two sides must contribute.
3. **`seed`.** The min-area rectangle remains the fallback, e.g. for the
   9 mm board where neither a wall band nor a raised top exists.

The centre and extents are then re-measured from symmetric 0.2 % quantiles
along the refined axes, which removes the extreme-point jitter. The top band
also gets a RANSAC plane fit (`top_plane` in the payload: tilt, RMS, inliers)
as a flatness diagnostic.

| 10 frames, translucent lidded box (114 x 75 x 37 mm) | Before | After |
|---|---|---|
| Yaw std / range (sample std, n=10) | 2.08 / 6.38 deg | **0.24 / 0.61 deg** |
| Yaw mean | 12.79 deg | 10.27 deg |
| Centre std x / y / z | 0.73 / 1.30 / 0.42 mm | 0.59 / 0.66 / 0.44 mm |
| Measured top face | 114 x 75 mm | 109 x 73 mm |

The refined yaw lands 0.2 deg from the colour known-rectangle yaw (10.1 deg)
on the same frame; the seed mean differed by 2.7 deg (1.5 deg on the single
frame the colour detector measured). On the opaque 251 x 201 mm board the
wall gate does not fire and the seed keeps 0.41 deg over 10 frames. The
top-face size shrinks by a few millimetres because the 0.2 % quantiles
measure the visible lid, which is inset from the outer rim; the transport
use is centre + yaw. Evidence:
[`evidence/depth_topface_20261201/`](../evidence/depth_topface_20261201/README.md).

Translucent objects remain the documented hard case: the depth sees the rim
and sometimes a soft top, so the top-band rectangle is fitted to that band.
`fill` and `boundary_rms_m` say how hollow it is (open rim: 0.22 / 1.4 mm;
soft translucent lid: 0.85 / 18 mm; opaque top: 0.99 / 19 mm).

## ROS node

`scripts/depth_target_node.py` wraps the core in a thin `rclpy` node. It owns
the Orin Gemini 335L (`D2C_SW`) and publishes the CLI payload as
`std_msgs/String` JSON on `/perception/cell_target` (domain 42, best effort
depth 1) at 1-5 Hz. `stamp` is the frame **capture** time; `processed_at`
and `source.processing_ms` are separate. The default 2x depth downsample
keeps the node at 2 Hz (the full-res label loop is ~1.1 s/frame on the
Orin); on the board the yaw stays within 0.5 deg of the full-res mean and the
centre moves by ~2 mm. The JSON-string transport is temporary until a
`CellTarget` message is contracted in `jcheng-interfaces`. Deployment:
[`deploy/orin/`](../deploy/orin/README.md); live evidence:
[`evidence/depth_target_node_20261201/`](../evidence/depth_target_node_20261201/README.md).
The node sends no motion command and joins no vendor DDS domain.

The two CLIs remain the measurement path for offline work; nothing here
commands the arm.
