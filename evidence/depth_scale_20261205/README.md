# Depth-scale investigation, 2026-12-05 (static frames only)

Goal: decide whether `depth_scale = 0.8446` (`config/cell_piper_x_depth.yaml`)
is a real unit correction or a shim compensating for something else.

## What the measurements say

Static frames of a 39.4 mm cube, a four-block column (157.6 mm) and the seated
tray, plus the table around them. Two things were tested: the depth
**convention** (z-depth vs range along the ray) and the **scale**.

| convention | scale | table plane z (p10/p50/p90) mm | spread |
|---|---|---|---|
| z-depth | 0.8446 | +1.6 / +3.7 / +6.1 | **4.5 mm (flat, at zero)** |
| z-depth | 1.0000 | -83.3 / -80.8 / -78.0 | 5.3 mm (flat, 80 mm low) |
| range | 0.8446 | +21.1 / +49.4 / +76.1 | 55 mm (curved) |
| range | 1.0000 | -60.2 / -26.7 / +4.9 | 65 mm (curved) |

So the deprojection **is** a z-depth formula and it is correct; only the
z-depth rows keep the table flat. The "range" hypothesis is refuted.

## Why this is not a scale fix

A constant depth-scale error `delta` keeps the table plane **flat** and moves
it by `-delta * camera_height`. Fitting the scale to put the plane at z = 0
therefore drives `delta` to zero by construction: the table constraint cannot
determine the scale, and after the fit the depths should be metrically right.

They are not, by a consistent margin:

| known object | measured | true | ratio |
|---|---|---|---|
| tray width (depth cluster) | 108 mm | 128 mm | 0.844 |
| four-block height (face z) | 0.138 m | 0.158 m | 0.874 |
| single block height (face z) | 0.0325 m | 0.0394 m | 0.825 |

So there is a **~12-16 % shortfall that is not a depth scale**: sizes and
heights shrink while the table stays flat at zero. Candidates are the
extrinsic tilt/z at the working height, the D2C registration, or a depth bias
that grows with the return signal (the targets are small, pale and at grazing
incidence). Nothing in this record separates them, and no config value was
changed.

## Consequence

- The depth channel is **not** used as a length or height reference anywhere
  in the study (the plane height is fitted from the colour detector, and the
  depth is only a fail-closed gate).
- A dedicated depth-metrology session needs a **large, opaque, matte target**
  (e.g. an A3-size board with a printed 200 mm square) closer to the camera,
  two distances, and a plane fit per distance. Until then `0.8446` stays.
- Files: `scripts/depth_scale_check.py` (the measurement tool) and this
  record. Raw frames stayed on the cell host (`/home/ckw/tmp/dsc`).
