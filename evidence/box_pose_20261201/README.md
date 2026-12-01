# Box pose from the top camera — 2026-12-01

> **Status: prototype measurement (one object, one session).** The pose below
> is what the first supervised pick-and-place consumed; it is not a reusable
> detector yet. No ROS node, no device and no arm motion was run from this
> repository.

## Setup

- Top camera Gemini 335L, `/dev/video6`, 640x480 MJPG (intrinsics and the
  registered `cell -> camera_color_optical_frame` from
  `evidence/calibration_20261130_cell_frame/`).
- Cell registry `config/cell_piper_x.yaml` (`cell_piper_x_20261130`).
- Object: white translucent compartment tray, operator dimensions 128 x 86 mm,
  height ~17 mm, placed by hand with the 128 mm side along cell x.
- Frame: printed black frame with a 128 x 86 mm inner pocket; its pose came
  from the 2026-12-01 four-corner touch fit (inner centre cell
  `(0.2060, 0.0145)` m, yaw `0.63 deg`).

## Method (scratch prototype)

1. Mask: blue-minus-red `B - R > 10` on the ROI isolates the translucent tray
   from the wood table; morphology + the largest component.
2. Edges: the two strongest top-face edges border the table (the far `-x` edge
   and the right `+y` edge). The gradient peak along each edge normal is found
   per sample and the line is fitted with outlier rejection.
3. Pose: with the known 128 x 86 mm top face, the two edge lines and their
   intersection (the `(-64, +43)` mm corner) give the yaw and the centre in
   the cell frame; height enters only through the corner back-projection.
4. Cross-checks: the touch-fitted frame quad projects onto the black pocket
   (2–3 px), and the box's start quad projects onto the white tray in the same
   frame (`top_box_1201.png`).

The four-corner homography route was tried and rejected: the near and left
rim edges are weak (the side faces are nearly table-coloured), so the quad is
not consistent enough for a 128 x 86 decomposition.

## Result

| Quantity | Value | Basis |
|---|---|---|
| Box top centre (cell) | `(0.2094, 0.1288)` m | two-edge fit, residuals < 0.4 px |
| Yaw | `+1.5 deg` (far-only 2.75, right-only 1.2) | edge directions |
| Top face z | `~0.017` m | front-face strip height ±4 mm |
| Frame inner centre (cell) | `(0.2060, 0.0145)` m, yaw `0.63 deg` | touch fit |

Uncertainty: about **±3 mm in x/y and ±1.5 deg in yaw** (soft translucent
edges, rim width, few-pixel fits). The box and frame centres are 114 mm apart
in y; the operator placed the box with the 128 mm side along x as intended.

## Images

- `top_box_1201.png` — box at its start pose, frame empty.
- `frame_check.png` — the touch-fitted frame quad projected on the frame.
- `top_grasped_1201.png` — after the first lift (box in the jaws).
- `top_preinsert_1201.png`, `top_rim_1201.png` — the alignment frames before
  the seat (box 7 mm / 1.7 mm above the rim top).
- `top_placed_1201.png`, `placed_proj.png` — after release; the projected
  128 x 86 mm box/frame quads overlay the seated box within a few pixels.

## Used by

`jcheng-system/deploy/piper-cell/evidence/20261201_pick_place/` — the first
supervised pick-and-place. The box pose was operator-supplied from this
measurement; the motion side did not run a closed-loop visual correction.

## Limitations / next

- The prototype script is not in the repository; a reusable
  `known-rectangle` detector (module + tests + a CLI) is the next deliverable.
- The near/left edges need a texture- or shading-aware line fit before the
  four-corner homography can replace the two-edge estimate.
- Height is estimated to ±4 mm only; the pick-and-place used it only for the
  grasp-depth margin (the fingers span the walls regardless).
