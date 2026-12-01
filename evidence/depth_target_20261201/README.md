# Depth target measurement — 2026-12-01

> **Status: Partially verified (live depth stream, no arm motion).** The
> Gemini 335L depth stream is registered to the calibrated colour camera and
> the ROS-free core recovers a table object's top-face rectangle in the cell
> frame. Synthetic scenes recover the pose to sub-mm; the live 10-frame
> repeatability is 2.3 mm at p95 in x/y and 0.4 mm in height. The live
> absolute pose on the current translucent box is **not** claimed as
> metrology: the colour known-rectangle fit on the same frame differs by
> 23 mm in y and 1.5 deg in yaw, and neither detector has an independent
> reference.

## 1. Setup

| Item | Value |
|---|---|
| Host | `ckw@192.168.5.31:22` (AGX Orin) |
| Camera | Orbbec Gemini 335L, serial `CP2C8630023G`, USB 3.2, firmware `1.4.60` |
| SDK | `pyorbbecsdk2` 2.0.18 (Orbbec SDK 2.7.6) in `~/venvs/orbbec` |
| Streams | depth 640x480 @30 `Y16`; colour 640x480 @30 `MJPG` |
| Registration | `D2C_SW` (depth warped to the colour pixel grid) |
| Depth unit | SDK `get_depth_scale()` reports `1.0` mm/unit (meta `depth_scale_reported_mm`) and the device flexible-unit property reads `1.0`; the cell-consistent scale is **0.8446** (§2) |

The wheel was installed with `pip install --no-deps` (no Python deps; numpy
and OpenCV come from the system site-packages in a `--system-site-packages`
venv). The SDK cannot open the USB device until Orbbec's bundled
`99-obsensor-libusb.rules` is installed under `/etc/udev/rules.d/`
(`usbEnumerator openUsbDevice failed!` without it); that one-time `sudo cp`
was run by the operator and `udevadm trigger` applied it. The wheel ships the
rule at
`~/venvs/orbbec/lib/python3.12/site-packages/pyorbbecsdk/shared/99-obsensor-libusb.rules`.

Factory calibration read from the device (640x480):

| Stream | fx | fy | cx | cy | distortion |
|---|---|---|---|---|---|
| colour | 369.264 | 369.338 | 321.307 | 243.516 | k1 -0.0321, k2 0.0360, p1 -0.0003, p2 0.0004, k3 -0.0125 |
| depth | 371.962 | 371.962 | 318.800 | 239.500 | all zero |

Depth-to-colour extrinsic: rotation within 0.15 deg of identity; translation
`[-23.70, 0.02, 0.12]` mm. The 2026-11-30 chessboard intrinsics
(`fx 366.48, fy 369.15, cx 322.81, cy 249.11`; `D = [-0.053, 0.348, 0, 0,
-1.14]`) are within ~1.5 % of the factory values, so the registered
`cell -> camera_color_optical_frame` edge still describes the same optical
frame.

Reproduce:

```bash
# on the Orin, device only, no arm:
~/venvs/orbbec/bin/python scripts/depth_capture.py --frames 10 \
  --out ~/depth_captures/20261201 --depth-scale 0.8446

# offline on the host:
python3 scripts/depth_target.py \
  --depth evidence/depth_target_20261201/depth_raw_1201.npy \
  --meta evidence/depth_target_20261201/capture_meta_1201.json \
  --check-table --json --color evidence/depth_target_20261201/color_1201.png \
  --preview /tmp/preview.png
```

## 2. Depth scale against the cell frame

With the SDK's `1.0 mm` unit, the registered table plane does not sit on
`z = 0`. For every pixel with a valid depth, the registered
`cell -> camera` transform predicts the z-depth at which its ray meets the
table; over the table window (`x 0.05..0.55`, `y -0.30..0.30`) the ratio
measured / predicted is stable at **1.184** (the earlier per-pixel check over
a smaller window with the chessboard intrinsics gave 1.193; the ~0.8 %
spread is the intrinsics/window choice). Scaling the raw values by
**0.8446** puts the observed table back on `z = 0`:

| Quantity (10 frames, scale 0.8446) | Value |
|---|---|
| Table mean z | 0.0 mm |
| Table-plane RMS | 0.9 mm |
| Table-plane tilt | 0.67 deg |
| Table-plane offset at the cell origin (extrapolated) | 3.6 mm |
| Scale that nulls the mean z | 0.84450 |
| Frame-to-frame scale spread | std 9e-6, min 0.844487, max 0.844515 |

The scale is recorded in `config/cell_piper_x_depth.yaml` as
`camera.depth_scale` (a multiplier on the raw millimetre-nominal values), not
as a change to the registered camera edge. `--check-table` re-estimates it
from any frame and reports the plane residual; `--auto-scale` uses the
estimate for the measurement.

This is a **calibration against the cell frame**, not a claim about the
sensor's factory unit. It is also not independent of the cell chain: the
`cell -> camera_color_optical_frame` edge is `Partially verified` (0.29 mm
board RMS, 88 views). A physical opaque target of known size is the next
check that can separate "depth unit" from "cell-chain scale" (see §6).

## 3. Target measurement

Scene at capture: the translucent lidded box used in the afternoon session,
in front of the black place fixture; the camera was not moved during the
capture. One frame (the committed `depth_raw_1201.npy`):

| Quantity | Value |
|---|---|
| Top-face centre (cell) | `(0.27844, 0.22346, 0.03660)` m |
| Yaw (long side) | 11.56 deg |
| Footprint | 114.0 x 75.2 mm |
| Top height | 36.6 mm (top-band p5..p95 spread 9.5 mm) |
| Points / top-band points | 3727 / 2873 |
| Fill (5 mm cells occupied) | 0.85 |
| Boundary RMS | 18.1 mm |

The object is a *different* object from the 128 x 86 mm reagent tray of the
pick evidence: the depth measures 114 x 75 mm and a 37 mm top. Its lid is
translucent, so the top surface returns are partial and noisy; the fill 0.85
and boundary RMS 18 mm are the signature of a mostly filled but soft top, not
of the clean rectangle the synthetic opaque case gives (fill 0.99, boundary
19 mm) or the open rim (fill 0.22, boundary 1.4 mm).

10-frame repeatability, fixed scale 0.8446:

| Metric | Value |
|---|---|
| Centre std (x, y, z) | 0.73 / 1.30 / 0.42 mm |
| Centre spread p95 / max | 2.26 / 2.57 mm |
| Yaw std | 1.97 deg |
| Length / width std | 1.87 / 1.02 mm |
| Height std | 0.41 mm |
| Table scale std | 9e-6 |

The yaw is the weak field on this box: the near-square 114 x 75 footprint
plus the noisy translucent top leaves ~2 deg of frame-to-frame swing. The
synthetic opaque case gives 0.01 deg, and 1.5 mm-depth-noise gives 0.26 deg.

## 4. Colour cross-check

The same colour frame was run through the known-rectangle detector
(`scripts/box_target.py`, whole-table search) with the depth-measured
footprint and height (114.0 x 75.2 mm, 36.6 mm):

| Source | Centre (cell) | Yaw |
|---|---|---|
| Depth top-face rectangle | `(0.2784, 0.2235)` m | 11.6 deg |
| Colour known-rectangle | `(0.2784, 0.2001)` m | 10.1 deg |
| Difference | `(0.0, +23.4)` mm | +1.5 deg |

`overlay_depth_vs_colour_1201.png` draws both quads on the frame (green
depth, red colour). The x agreement is exact; the 23 mm y difference and the
1.5 deg yaw difference are unresolved on a translucent object. Neither
result is ground truth and no absolute-accuracy claim follows. The colour
detector is also using the depth-measured size here, so the comparison is
"same target, two independent pixel paths", not an accuracy audit.

## 5. Synthetic validation

`tests/test_depth_target.py` (9 tests, no device) renders the table plus one
box with the registered cell transform and the top-camera intrinsics:

| Case | Result |
|---|---|
| Opaque 128 x 86 x 17 mm box at (0.25, 0.10), yaw 10 deg | centre 0.4 mm, yaw 0.01 deg, size 0.1 mm, height 0.6 mm, fill 0.99 |
| Open thin-walled rim (0.128 x 0.086 x 0.017) | centre 0.4 mm, size 0.1 mm, boundary 1.4 mm, fill 0.22 |
| Same box + 1.5 mm depth noise | centre 0.7 mm, length 2.8 mm, yaw 0.26 deg, height 2.2 mm |
| Scale recovery from the table | 0.8393 for a 0.8385 stream (0.1 %) |
| Plane-only / wrong ROI | rejected (`DepthTargetError`) |
| Offline CLI | centre within 3 mm, scale and table check in the payload |

## 6. Limitations and next

- **Translucent tops.** The depth sees the rim and the soft lid but not a
  clean top face. The rectangle is fitted to the top band; the yaw and the
  footprint carry ~2 mm / ~2 deg of live noise on this box. An opaque target
  is easier for both the depth and the colour paths.
- **The 0.8446 scale is anchored to the cell chain, but no longer only to
  it.** The SDK/device both claim a 1.0 mm unit. The 2026-12-01 board check
  (`evidence/depth_board_check_20261201/`) shows the same 1.190 ratio on the
  17 mm board and on the table, and the board's caliper thickness (9 mm)
  divided by the raw depth thickness (10.67) gives 0.8435, 0.12 % from the
  table-plane value. The depth stream is the outlier; the multiplier's root
  cause (SDK/device unit vs firmware) is still unknown. The cell chain remains
  `Partially verified`.
- **No ROS node.** The pipeline is `scripts/depth_capture.py` (device) plus
  `scripts/depth_target.py` (offline core). The top-camera ROS-node gap is
  unchanged; the target JSON is `CellTarget`-compatible but no node publishes
  it.
- **No arm motion.** Nothing here commanded the follower; the gateway was not
  used. The `min_bottom_m = 30 mm` gate that rejects a hanging gripper is
  exercised only in simulation.
- **Next:** a top-face plane fit for the yaw on translucent tops, then feed
  the depth target into the transport MVE as a seed-free target source.

## Files

| File | Content |
|---|---|
| `depth_raw_1201.npy` | aligned depth, uint16 raw units (640 x 480) |
| `capture_meta_1201.json` | SDK/device/profile/intrinsics/extrinsic/timestamps |
| `color_1201.png` | matching colour frame |
| `depth_target_1201.json` | CLI payload for the frame |
| `color_target_1201.json` | colour known-rectangle payload on the same frame |
| `repeatability_1201.json` | per-frame results + summary over 10 frames |
| `overlay_depth_vs_colour_1201.png` | depth quad (green) vs colour quad (red) |
| `preview_overlay_1201.png` | CLI preview (depth quad on the colour frame) |
| `depth_preview_1201.png` | raw depth colormap (200..2000 mm) |
