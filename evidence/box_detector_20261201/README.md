# Known-rectangle tray detector — offline validation, 2026-12-01

> **Status: Partially verified (offline on a recorded hardware frame).** This
> bundle runs the reusable detector on the top-camera frame committed with the
> 2026-12-01 box-pose evidence. No device was opened, no ROS node ran and no
> arm motion was commanded. It is not a live-detector or absolute-accuracy
> claim.

## Input

| Item | Value |
|---|---|
| Image | `../box_pose_20261201/top_box_1201.png` (640 x 480, top Gemini 335L) |
| Intrinsics | `../calibration_20261130_cell_frame/top_intrinsics_result.json` |
| Cell registry | `config/cell_piper_x.yaml` (`cell_piper_x_20261130`) |
| Transform | `cell -> camera_color_optical_frame`, `Partially verified` |
| Rectangle | 128 x 86 mm top face, height 0.017 m |
| Seed | cell `(0.2094, 0.1288)` m, yaw `1.48 deg` (the 2026-12-01 measurement) |

## Method

`jcheng_perception_core.known_rectangle.detect_known_rectangle` refines the
seed: it projects the seed rectangle onto the registered cell plane, samples
the far `-x` and right `+y` top-face edges along their inward normals, fits
each edge robustly in the cell plane, intersects the two lines and applies the
known rectangle dimensions. The long `+x` edge fixes the yaw; the far edge
must be perpendicular and fixes the corner. The detector rejects a result
that moves more than 20 mm / 6 deg from the seed, an edge with fewer than 50%
inliers, an edge RMS above 3 mm or an edge contrast below 2 grey levels.

The seed is part of the contract. This is a local refinement around a manual
grasp/place calibration; it is not a whole-scene object search. The 2026-12-01
box-pose evidence gives the pose uncertainty as about +/-3 mm in x/y and
+/-1.5 deg in yaw.

## Result

Run command:

```bash
python3 scripts/box_target.py \
  --image evidence/box_pose_20261201/top_box_1201.png \
  --expected 0.2094 0.1288 1.48 --json \
  > evidence/box_detector_20261201/results.json
```

| Quantity | Value |
|---|---|
| Centre (cell) | `(0.20990, 0.12881, 0.01700)` m |
| Yaw | `1.480 deg` |
| Seed shift | `0.50 mm / 0.00 deg` |
| Far / right edge inliers | 53 / 56 |
| Edge RMS (worst) | `0.99 mm` |
| Edge max (worst) | `2.24 mm` |
| Reprojection RMS | `0.285 px` |

The centre is 0.5 mm from the seed and the yaw is unchanged. Because the
seed is the prior measurement, this is a reproduction of that measurement by
the committed code, not an independent accuracy estimate. The test suite also
runs a 3 mm x-seed offset and requires the result to stay within 4 mm of the
recorded pose.

## Timing (offline, this host)

- Core `detect_known_rectangle` on the undistorted 640 x 480 frame: median
  **16.3 ms**, p95 **19.3 ms**, max **20.5 ms** over 50 runs (Python 3.12,
  OpenCV 4.6, dev laptop).
- CLI end to end (Python/OpenCV startup, image load, undistort, detection,
  JSON): **0.38-0.49 s** over five runs.

These are dev-host numbers, not Orin or ROS-node numbers. The detector is a
one-shot CLI today; it has no capture-to-actuation budget or continuous loop.

## Tests

```bash
python3 -m pytest -q tests/test_known_rectangle.py
```

The suite covers the plane homography round trip, the rotation convention,
a synthetic rectangle rendered with the measured camera model and a 3 mm /
2 deg seed offset, the recorded frame at the exact seed and with a 3 mm
offset, blank-image and far-seed rejection, invalid inputs, the CLI JSON
shape, and this bundle's result against a fresh run.

## Limitations

- One object, one recorded frame, one session. No live `/dev/video6` run and
  no independent metrology were performed in this bundle.
- The seed must be within the configured shift bound; a 12 mm / 6 deg seed
  was observed to lock onto the wrong edges and is rejected by the quality
  gates rather than returned.
- Height is fixed at 0.017 m (the source evidence bounds it to about +/-4 mm);
  height error moves the recovered x/y slightly.
- The rectangle is symmetric under 180 deg, so yaw is reported modulo 180 deg.
- The image stamp is the processing time, not a camera capture time.

## Next

1. Run the CLI on the live top camera (camera only) and compare the result
   against an independent reference (touch points or a metrology target).
2. Feed the JSON into the system-side pick/place MVE (the `CellTarget` parser
   accepts `center_m` and `transform`; the MVE derives the long-axis yaw from
   the transform).
3. Repeat over at least five placements before treating the detector as a
   hardware-verified component.
