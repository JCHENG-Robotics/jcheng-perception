# Depth top-face yaw refinement — 2026-12-01

> **Status: Partially verified (live depth stream, no arm motion).** The
> side-wall refinement puts the translucent lidded box's 10-frame yaw std at
> **0.24 deg** (range 0.61 deg), down from **2.08 deg** (range 6.4 deg) for
> the min-area rectangle on the same frames. The centre repeats to
> 0.59 / 0.66 mm in x/y. This is repeatability, not absolute accuracy: the
> depth and colour poses still have no independent ground truth.

## 1. Setup

| Item | Value |
|---|---|
| Host | `ckw@192.168.5.31:22` (AGX Orin) |
| Camera | Orbbec Gemini 335L, serial `CP2C8630023G` |
| SDK / registration | pyorbbecsdk2 2.0.18 / Orbbec SDK 2.7.6, `D2C_SW` |
| Streams | depth 640x480 @30 `Y16`, colour 640x480 @30 `MJPG` |
| Depth scale | 0.8446, the cell-consistent multiplier in `config/cell_piper_x_depth.yaml` |
| Capture | 10 frames, `2026-12-01T08:12:48Z`, 0.41 s wall time |
| Scene | the translucent lidded box from `evidence/depth_target_20261201/`, on the table; the arm parked, no motion |
| Detector | `jcheng_perception_core.depth_target` with the `cell -> camera_color_optical_frame` edge; ROI `x 0.05..0.55`, `y -0.25..0.30` |

The raw colour frame is deliberately **not** committed: it contains a
bystander. The depth stack carries no personal data, and every number below
is reproducible from it.

## 2. Method

The pre-refinement detector fitted a minimum-area rectangle to the top band
(within 10 mm of the cluster's p95 height). On a translucent, rounded lid the
extreme outline points move frame to frame and the rectangle's yaw swings by
degrees. `detect_depth_target` now refines the yaw after the top band:

1. **Side wall (`side_wall`).** A vertical wall projects to a long straight
   line in the cell XY plane. In the band below the top face
   (`max(z_min, 0.12 h) .. min(0.55 h, h - 6 mm)`) a RANSAC line with 3 mm
   inliers picks the dominant edge; one MAD pass removes corner
   contamination. The line must span at least half the seed length, hold
   30 % of the band, have RMS <= 4 mm, and stay within 15 deg of the seed
   yaw.
2. **Top-band outline (`top_edge`).** Otherwise a raised top is fitted with
   one TLS line per long side (all four sides when the footprint is
   near-square), combined with a 4-theta circular mean.
3. **Seed (`seed`).** The min-area rectangle remains the fallback, e.g. for
   a flat board with no wall band and no raised top.

The centre and extents are then re-measured from symmetric 0.2 % quantiles
along the refined axes. The top band also gets a RANSAC plane fit
(`top_plane`: tilt, RMS, inliers) as a flatness diagnostic.

## 3. Live repeatability

Same 10 frames, 640x480:

| Frame | Yaw (deg) | Centre x / y (mm) | Top face (mm) | Wall span (mm) | Top tilt / RMS (deg, mm) |
|---|---|---|---|---|---|
| 0 | 10.072 | 277.64 / 221.40 | 107.7 x 71.1 | 115.5 | 2.17 / 1.39 |
| 1 | 10.311 | 278.31 / 221.92 | 107.8 x 72.3 | 112.8 | 1.68 / 1.36 |
| 2 | 10.043 | 279.20 / 222.38 | 110.1 x 72.5 | 99.6 | 2.28 / 1.35 |
| 3 | 10.056 | 278.76 / 221.90 | 108.7 x 72.2 | 111.9 | 2.19 / 1.48 |
| 4 | 10.418 | 278.71 / 221.20 | 107.9 x 74.1 | 113.1 | 1.40 / 1.42 |
| 5 | 10.507 | 278.69 / 221.15 | 108.4 x 71.6 | 112.1 | 2.01 / 1.37 |
| 6 | 10.647 | 278.93 / 220.26 | 110.4 x 72.7 | 111.7 | 1.71 / 1.29 |
| 7 | 10.537 | 279.89 / 221.78 | 108.6 x 72.3 | 103.1 | 3.41 / 1.49 |
| 8 | 10.049 | 279.18 / 221.72 | 109.3 x 74.8 | 106.6 | 1.88 / 1.46 |
| 9 | 10.041 | 278.73 / 222.52 | 110.7 x 72.7 | 113.2 | 1.63 / 1.42 |

| Summary (10 frames) | Value | Prior (seed rectangle) |
|---|---|---|
| Yaw std / range | **0.243 / 0.605 deg** | 2.08 / 6.38 deg |
| Yaw mean | 10.27 deg | 12.79 deg |
| Centre std x / y / z | 0.59 / 0.66 / 0.44 mm | 0.73 / 1.30 / 0.42 mm |
| Top-face length / width | 109.0 x 72.6 mm (std 1.1 / 1.1) | 113.6 x 74.2 mm (std 1.9 / 1.0) |
| Height | 37.06 mm (std 0.44) | 37.06 mm (std 0.41) |
| Yaw source | `side_wall` on all 10 frames | — |

The acceptance target was 10-frame yaw std < 1 deg; the measurement is
**0.243 deg**.

The std values in this page are the sample standard deviation (ddof=1); the
prior evidence's 1.97 deg is the population std of the same seed yaw values
(2.08 deg with ddof=1).

### Cross-checks

- **Colour.** The known-rectangle detector on the matching colour frame gave
  10.1 deg in the prior evidence; the refined depth yaw is 10.27 deg
  (0.17 deg apart). The seed rectangle was 12.79 deg mean, 1.5-2.7 deg off.
- **Opaque board.** On the 251 x 201 mm board (10 frames, same capture
  session) the wall gate does not fire and the seed path keeps
  **0.41 deg** std, so the refinement does not degrade a clean top.
- **Synthetic scenes** (`tests/test_depth_target.py`, no device): the solid
  128 x 86 x 17 mm box at 10 deg gives yaw 9.987 deg (`side_wall`, 0.01 deg
  error); 10 renders with 1.5 mm depth noise give 0.026 deg std; the open
  thin-walled rim uses `top_edge` and gives 10.10 deg mean / 0.059 deg std;
  a 9 mm flat slab keeps `seed` at 9.99 deg.

## 4. Limits

- **Visibility, not accuracy.** The refinement needs the object's long side
  wall to be visible. A flat or wall-less object stays on the seed path,
  which is fine for a clean top and noisy for a rounded one.
- **No absolute claim.** The 10.27 deg mean and the 0.24 deg repeatability
  are referenced to the depth stream and the registered cell edge, both
  `Partially verified`. The 0.17 deg agreement with the colour detector is
  consistency, not ground truth.
- **Top-face size is inset.** The 0.2 % quantiles measure the visible lid,
  about 5 mm smaller than the outer rim on this box (109 x 73 vs 114 x 75).
  The transport use is centre + yaw.
- **No ROS node and no motion.** The measurement is offline; the top-camera
  ROS node remains the open gap. Nothing here commanded the arm.

## 5. Reproduce

```bash
# offline, no device:
python3 scripts/depth_repeatability.py \
  --capture evidence/depth_topface_20261201 \
  --meta evidence/depth_topface_20261201/meta_1201.json \
  --frames evidence/depth_topface_20261201/depth_frames_1201.npy \
  --json

# one frame through the CLI (extract a 2-D frame first):
python3 -c "import numpy as np; np.save('/tmp/depth.npy', np.load('evidence/depth_topface_20261201/depth_frames_1201.npy')[-1])"
python3 scripts/depth_target.py --depth /tmp/depth.npy \
  --meta evidence/depth_topface_20261201/meta_1201.json \
  --check-table --json
```

The `--plot` option writes `<name>.png` (the rectangle on the cropped colour
frame) and `<name>_depth.png` (a colourised depth preview); the colour frame
is not in this directory, so the committed `overlay_1201.png` was rendered
from the working capture before the bystander crop.

## Files

| File | Content |
|---|---|
| `depth_frames_1201.npy` | 10 aligned depth frames, uint16 raw units (10 x 640 x 480) |
| `meta_1201.json` | SDK/device/profile/intrinsics/extrinsic/timestamp record |
| `repeatability_1201.json` | per-frame measurements and the summary (script output) |
| `overlay_1201.png` | refined rectangle on the cropped colour frame (no bystander) |
| `overlay_1201_depth.png` | colourised depth preview of the last frame |
