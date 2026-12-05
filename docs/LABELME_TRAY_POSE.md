# labelme → tray pose → pick target

The operator's own clicks are the label source for the top-view tray pose. This
page documents the four tools that turn those clicks into (a) a training
dataset, (b) a pick target, and the two rules that came out of the 2026-12-05
real-machine session.

## 1. Annotate

Three shapes per top-camera frame, in `labelme` with a fixed label list:

| label | tool | meaning |
|---|---|---|
| `tray` | Create Polygon | tray **top face**, 4 corners |
| `tray_center` | Create Point | top-face centre = the TCP alignment point |
| `grasp` | Create Point ×2 | midpoints of the two **outer** long edges |

`slot` + `slot_center` use the same file format for the placement fixture
(`slot` = the pocket floor, which is ~1 mm larger than the tray per side).

`labelme <dir> --labels labels.txt --validate-label exact` — the label list is
loaded at start-up, so **restart labelme after editing `labels.txt`**.

## 2. Build a pose dataset

```
scripts/labelme_to_yolo_pose.py --src <dir> [--keypoints centre_grasp|corners]
```

* `centre_grasp` (default, 3 keypoints): `tray_center`, `grasp_a` (+cell-y long
  edge), `grasp_b`. The jaw closes across `a-b`, so the tray long-axis yaw is
  that direction + 90 deg. `flip_idx: [0, 2, 1]`.
* `corners` (4 keypoints) matches the 2026-12-02 tray-pose convention:
  BL, BR, FR, FL as `known_rectangle.rectangle_corners` orders them.

Keypoint order is fixed by the cell +y image direction, not by the order the
operator drew the points, so it survives a horizontal flip and a re-draw.

`scripts/boot_pose_labels.py --frames <dir> --out <dir>` drafts the same three
shapes from the 4-corner detector for a review pass. Measured 2026-12-05: the
drafts are 5–18 px from the human labels (2.7 px/mm here), so drafts save
drawing, not review.

Training (outside the repository, like every dataset): 150 epochs,
`mosaic=0` for small sets — mosaic turns a 60 px tray into a 20 px one and the
model learns nothing. 9 frames reach a usable centre but the grasp pair
collapses (opening 27–44 mm against 67 mm); 39 frames fix it: val pose
mAP50 0.995, centre error 1.8 px median, grasp 6.5 px, yaw 6.9 deg. That val
split is one sweep session, so it is same-session generalisation only.

## 3. Annotate → target

```
scripts/labelme_to_target.py --json top_F1.json [--height 0.044] [--dense]
```

Prints the cell seed (`center_m`, `yaw_deg`), the grasp opening and a set of
`CHECK` lines (opening vs the quad's short side, centre vs the grasp midpoint,
quad size vs the known 128 × 86 mm). `--dense` stages the frame on the Orin and
runs the seeded edge fit (`top_camera.dense_refine`).

`scripts/pose_to_target.py --weights <best.pt> --image <frame> [--dense]` does
the same starting from a pose model, with the same seed JSON schema. A
half-out-of-frame tray produces an implausible opening and is refused.

## 4. The two rules (2026-12-05, measured on the real cell)

**Project every shape at its own physical height.** The same pixels mean
different cell points on different planes: on one hand-seated frame, the tray
at its top-face plane (0.044 m) and the slot at the pocket floor (0.0048 m) are
0.9 mm / 1.9 mm apart, but forcing both onto one plane fabricates **+33 mm**.
A 4 cm height error is worth tens of millimetres laterally at 0.2 m off-axis.

**Never compare a pixel-measured polygon with a rectangle built from a nominal
size.** The top-camera calibration shrinks every hand annotation by ~20 %
(a 128 × 86 mm tray measures 104–111 × 67–75 mm), so a nominal-size rectangle
against a measured one is biased by the size difference — 20 mm on the five
point fit.

Consequence for the place target: with both shapes at their own heights the
hand-seated tray is 0.9 mm / 1.9 mm from the operator's slot annotation, while
the older `slot_target` measurement (same 0.0048 plane) is **14.4 mm** away.
The annotation is the better target.

## 5. What vision cannot do here

The pocket has ~1 mm clearance per side. On the same known-good frame the
4-corner detector is 17.9 mm off and the 3-keypoint model 17.8 mm off in y;
hand annotations reach ~2 mm. The side camera (2.65 px/mm) reliably separates
*down* from *not down* (contour drop 68 px seated vs 24–44 px standing on the
rim) but no lateral estimator tested — coverage centre, apron gap, bright-edge
gap, black-wedge width — produced a usable signal, because the seated tray's
contact line is occluded by the near apron and the translucent tray does not
separate from the wooden table.

So a 1 mm insertion needs contact/self-centring (biased descent + spiral), not
vision. The place stage of `grasp_mve.py` has neither yet; the spiral exists
only in the pick path.

## Status

Scripts: verified offline (projection round trip, label formatting, and the
targets reproduce the independently measured values). The real-machine chain
was exercised through pick + place dry-runs and supervised attempts; the pose
model is same-session only. Do not quote the 39-frame mAP as cross-session
accuracy.

## 6. Alignment and insertion tools

Same branch, same "operator clicks are the reference" idea:

| script | what it does | status |
|---|---|---|
| `five_point_align.py` | 4 corners + centre of the tray against the same five points of the slot -> rigid `(dx, dy, dyaw)` with per-point residuals | verified offline; on a hand-seated frame it reports 0.9 mm / 1.9 mm against the annotation |
| `slot_zone.py` | the placement gate: the slot footprint extruded from the rim up (`--rise-mm`, owner: 100 mm), with `--check x y z` | verified offline (`--check` inside/outside/z window) |
| `side_slot_check.py` | side camera: is the tray down? contour difference against an **empty-slot** frame (`drop`), plus span centre/width | verified on four real frames (seated 68 px / rim 44 / 24 / empty 0) |
| `insert_servo.py` | measure -> correct -> repeat at the pre-insert height, then hand over to the seat step | **not yet run on hardware**; the loop needs a place-side spiral/bias first |

`five_point_align.py` takes either labelme annotations or a pose seed. Neither
detector is good enough to skip the human reference: on one known-good frame
the 4-corner model was 17.9 mm off in y and the 3-keypoint model 17.8 mm, while
the hand annotations reach ~2 mm.

`side_slot_check.py` needs an empty-slot frame from the same camera pose. It
refuses to compare frames whose plate x-range moved by more than 4 px ("the
camera moved, re-shoot the empty reference") - a fixed tripod is a prerequisite.
