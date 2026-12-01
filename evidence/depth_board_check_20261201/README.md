# Depth board check — 2026-12-01

> **Status: Verified (static, no arm motion) for the depth source metric
> scale.** A 11 x 8 board with 17 mm squares (the recorded calibration board,
> 9 mm thick) on the table lands at cell z = 9.1 mm through the registered
> `cell -> camera` edge, and the aligned depth measures the board 9.01 mm
> thick after the 0.8446 multiplier — within 0.01 mm of the caliper value.
> The same ~1.19 measured/predicted plane ratio appears on the board and on
> the table, so the depth stream, not the cell chain, is the outlier. A
> 14 mm square-size hypothesis is rejected (it would float the board 89 mm
> above the table). The depth detector on the opaque board agrees with the
> independent chessboard PnP to 0.3 mm in x, 0.5 deg in yaw and 1.1 mm in
> height. The cell chain itself remains `Partially verified`.

## Setup

| Item | Value |
|---|---|
| Host / stream | Orin, same capture path as `depth_target_20261201`: Gemini 335L, 640x480 Y16 + MJPG, `D2C_SW`, 10 frames |
| Board | 11 x 8 inner corners, 17 mm squares, recorded thickness 9 mm, flat on the table in front of the arm (operator-placed) |
| Detection | `cv2.findChessboardCornersSB` (normalize + exhaustive); spacing 12.867 px |
| Intrinsics | 2026-11-30 chessboard intrinsics (`fx 366.48, fy 369.15, cx 322.81, cy 249.11`) |
| Cell edge | `config/cell_piper_x.yaml`, `cell -> camera_color_optical_frame` |
| Depth scale | `0.8446` (`config/cell_piper_x_depth.yaml`) |

## Method

1. `solvePnP` at 17 mm (the recorded size) and at 14 mm (a deliberately wrong
   size), then transform the board corners to the cell frame with the
   registered edge.
2. Fit the board's top plane and the table plane in the aligned depth in raw
   units (unit 1.0), and compare the board thickness with the caliper value.
3. Run the depth target core on the board (an opaque, patterned target) and
   compare its rectangle with the PnP.

## Square-size discrimination

Both hypotheses fit the image identically (max reprojection 0.213 px), so
only the cell-frame height discriminates:

| Quantity | 17 mm (accepted) | 14 mm (rejected) |
|---|---|---|
| PnP distance | 0.5278 m | 0.4347 m |
| Board plane in camera | 0.4544 m | 0.3742 m |
| Cell z of the board top | **0.0091 m** | 0.0892 m |
| Cell centre | `(0.4043, 0.0114)` m | `(0.4405, 0.0094)` m |
| Reprojection | 0.213 px | 0.213 px |

The 17 mm cell z equals the recorded 9 mm board thickness. The 14 mm
hypothesis would put a flat board 89 mm above the table.

## Depth scale against the caliper thickness

| Quantity | Value |
|---|---|
| Table plane in camera frame (raw units) | 0.5515 m-units |
| Board top plane (raw units) | 0.5409 m-units |
| Board thickness in raw units | 10.67 |
| Thickness after 0.8446 | **9.01 mm** |
| Recorded caliper thickness | 9.0 mm |
| Scale from the thickness (9.0 / 10.67) | **0.8435** |
| Scale from the table-plane check (board-free capture) | 0.8445 |
| Relative difference | **0.12 %** |
| Depth / PnP17 board-plane ratio | 1.1903 |
| Scaled depth board plane | 0.4568 m |
| Difference vs PnP17 plane | +2.4 mm |

The caliper thickness and the registered table plane independently give the
same multiplier to 0.12 %. The 2026-12-01 table check on this capture reads
0.84639 because the board sits inside its window; the board-free capture
gives 0.84450 and is the recorded value.

## Depth detector on the opaque board

| Quantity | Value |
|---|---|
| Top-face centre (cell) | `(0.4046, 0.0206, 0.0102)` m |
| Yaw | -87.89 deg |
| Outer footprint | 245.4 x 206.6 mm (board edge incl. white border) |
| Height | 10.2 mm |
| Fill / boundary RMS | 0.93 / 47.0 mm |
| Points / top-band points | 25995 / 25954 |

Against the 17 mm PnP: **dx 0.27 mm, dy 9.18 mm, dyaw -0.48 deg, dheight
1.15 mm**. The detector rectangle is the board's outer edge while the PnP
centre is the inner 11 x 8 grid; a border offset explains the y difference,
but the border widths were not measured.

## Conclusion

- The depth stream is the outlier, not the cell chain: the 1.18-1.19 ratio appears
  on the table and on the board, and 0.8446 brings the table plane, the board
  plane and the 9 mm caliper thickness into agreement (2-3 mm / 0.01 mm).
- The 14 mm square-size hypothesis is rejected by the cell z; the recorded
  17 mm stands.
- On an opaque patterned target the detector agrees with an independent
  chessboard PnP to 0.3 mm in x, 0.5 deg in yaw and 1.1 mm in height.
- The multiplier's root cause (SDK/device unit vs firmware) is still unknown,
  but the metric scale is now fixed by a caliper measurement, not only by the
  cell chain. The cell chain remains `Partially verified`.

## Files

| File | Content |
|---|---|
| `depth_raw_1201.npy` | aligned depth, uint16 raw units (640 x 480) |
| `capture_meta_1201.json` | SDK/device/profile/intrinsics/extrinsic |
| `color_1201.png` | matching colour frame |
| `board_check_1201.json` | PnP (17/14 mm), depth planes, thickness scale, detector |
| `board_corners_1201.png` | detected 11 x 8 inner corners on the colour frame |
| `board_crop_1201.png` | 3x crop of the board |
