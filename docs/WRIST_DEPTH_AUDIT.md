# Wrist tray measurement audit (2026-12-03)

Status: **investigation + code fixes**. The two-view 15 mm bound is still not
met and the wrist metric stays Unverified; no hardware re-test has run yet.
Top-primary stands.

## Finding: the wrist depth path never ran

All 143 wrist observations across the four P3 captures and the 2026-12-03
calibrated-chain retest logged `z = 0.0170` and `sigma_xy = 0.006` — the exact
constants of the fixed-height monocular fallback
(`servo_observation.py`, `wrist_observation` fallback branch). No depth sample
ever reached the measurement, so the earlier conclusion that "the residual is
the wrist depth/plane tray fit" was wrong: there was no depth/plane fit.

Why the depth gate rejects the P3 views:

* the wrist contour is the **visible band of a cropped, jaw-occluded
  silhouette**, not the top face: in the 20 saved wrist frames every
  min-area-rect corner lies outside the image at least once, the four corner
  depths scatter 95 mm median (12-115 mm), and the 3D "sides" recovered from
  them measure 99-316 mm against a 128 x 86 mm tray;
* the gate (fewer than 3 valid corners, > 20 mm corner-z spread, mean > 20 mm
  from the 17 mm plane) therefore always falls back;
* the fallback deprojects the **biased pixel rectangle centre** onto the
  assumed 17 mm plane and reports a confident 6 mm sigma.

The residual is lateral, not radial: dy is +16..+52 mm in every capture and
is chain-invariant (the calibrated-chain A/B moves the wrist 41 mm in x while
the residual stays 52.5 mm); dx changes sign. No single tray height explains
it (the implied heights span -0.34..+0.12 m) and the height sensitivity is
only `tan(tilt)` (0.1-0.5 mm/mm) at the measured camera tilt (5-29 deg), so the
fixed 17 mm contributes at most ~10 mm.

## Code fixes in this change

* `_sample_corner_depth`: a corner outside the frame is NaN instead of a
  wrapped slice (the old `depth[max(0, y-2):y+3]` read almost a whole column
  for a negative y, i.e. `depth[0:-k]`); the 5x5 patch is clamped to the
  frame; the Orbbec invalid sentinel (65535) and zeros are dropped instead of
  counted as far depth.
* The fallback deprojects the **undistorted** corners through the plane
  homography (`_plane_corners`), matching the top view; the raw min-area-rect
  corners biased it by the distortion.

Tests: `test_corner_depth_rejects_sentinels_and_out_of_frame_corners`,
`test_plane_corners_round_trip_through_the_projection_homography`
(`tests/test_servo_observation.py`).

## What this means

* The P3 15 mm bound stays **not met** and the wrist metric stays Unverified.
* The earlier note in `docs/KINEMATIC_CALIBRATION.md` ("the residual is the
  wrist depth/plane tray fit") is corrected: the depth path did not run; the
  residual is the monocular fallback's pixel rectangle under a cropped,
  oblique view.

## Next experiment (hardware, separately authorized)

1. Re-capture 3-5 P3-like poses with `--debug-dir` so the colour frame, the
   raw Y16 depth, the joints / `T_cell_cam` and the logged result all exist;
   the P3 and retest runs saved no frames, so 52.6 mm cannot be re-analysed.
2. Offline: replay `wrist_observation` on the saved frames and require the
   depth path to engage (`z != 0.017`, `sigma_xy != 0.006`) with corner depths
   agreeing within 20 mm; cross-check the wrist pose against the top view.
3. If the depth still fails the gate at P3 poses, replace the corner sampling
   with a RANSAC plane fit over the tray band (rejecting the side walls and
   the jaws). If the view is simply too cropped/oblique at those poses, keep
   top-primary and use the wrist only as a seed.
