# Multi-point top-camera check, first real point — 2026-12-04

One seated-tray position measured three independent ways. It was meant to be
the first of four; it already forces a revision of the `view_bias` story.

## 1. What was measured

Cell `(0, 0, 0)` at the table under the base front edge, +x forward, +y left.

| method | top-camera pose | note |
|---|---|---|
| colour detector, h = 0.017 m (deployed default) | `(0.2015, -0.0105)` yaw -0.52° | `config/cell_piper_x.yaml` extrinsic, no view_bias |
| colour detector, h = 0.044 m | `(0.2228, 0.0056)` | tray is 44 mm tall (operator, caliper) |
| depth channel, no plane-height assumption | ring median `(0.2228, 0.0056)`, z median 0.036 / p90 0.045 | same extrinsic, table check z ≈ 0.004 |
| hand-guided edge touches + FK | **`(0.1938, 0.0023)`** | see §3 |
| recorded slot (wrist, 2026-12-01/04) | `(0.19905, 0.00248)` | `slot_target` long-side fix |

`slot2/` holds the frame, the depth frame and its metadata.

## 2. The plane-height assumption is not the assumed 17 mm

The detector back-projects the fitted rectangle through a plane at
`--height` (default 0.017 m). This tray is **44 mm tall**, and the sweep is
steep:

| h (m) | detected x | edge rms |
|---|---|---|
| 0.0048 | 0.1876 | 0.00 mm |
| 0.0090 | 0.1912 | 0.00 mm |
| 0.0120 | 0.1962 | 0.00 mm |
| 0.0170 | 0.2015 | 0.00 mm |

≈ **1.14 mm of x per mm of plane height** (and the edge RMS stays at zero, so
the fit cannot tell which plane is right). At h = 0.044 the same image gives
x = 0.2228, i.e. 29 mm away from the touch truth.

Is the effective edge height 17 mm, 44 mm or something else? Solving against
the touch truth gives **h ≈ 0.010 m** — the outer silhouette the edge fit
locks onto is near the tray's lower wall, not its rim. The 0.017 default is
therefore plausible for the *edge*, and the 44 mm top face is *not* what the
detector measures. Either way, **the height is a free parameter worth 1.14 mm
of x per mm**, and nothing in the current pipeline pins it.

## 3. Hand-guided edge touches

Procedure: `teach_guard` stopped, operator pressed the physical teach key,
guided the closed (0.2 mm) jaws to the tray's two edges, bus joints read at
each stop, then teach exited with the key. CAN frames (`0x150 drag_teach=0` +
`0x151`) did **not** leave teach on this firmware; only the key did.

FK with the measured 150 mm fingertip offset (the deployed `tcp_left` carries
the +7 mm in-jaw offset, which must not be used for a fingertip contact):

```
touch 1  joints 4.58, 67.31, -35.99, 59.12, 3.95, 0.00  -> cell (0.2578, 0.0034, z=0.0282)
touch 2  joints 10.09, 86.71, -53.61, 64.30, -0.46, 9.35 -> cell (0.3140, 0.0474, z=0.0281)
```

z = 0.028 is inside the tray's side wall (0-0.044), so both are real wall
contacts. With yaw ≈ 1° the two constraints are `c·u = A·u ± L/2` and
`c·v = B·v ∓ W/2`; the four sign combinations give:

| A on | B on | centre | vs touch-record | vs camera h=0.017 |
|---|---|---|---|---|
| -u far | +v | (0.3218, 0.0044) | 122.8 mm | 99.0 mm |
| -u far | -v | (0.3218, 0.0904) | 151.0 mm | 130.4 mm |
| **+u near** | **+v** | **(0.1938, 0.0023)** | **5.2 mm** | 29.0 mm |
| +u near | -v | (0.1938, 0.0904) | 88.1 mm | 89.6 mm |

Only one candidate is physically possible, and it lands 5.2 mm from the
recorded slot. The operator's first touch was the far short edge, not the
near one (my instruction was inverted for their seat); the second matched.

## 4. What the three measurements imply

Using the touch result as truth at the slot:

| point | camera (h=0.017) | truth | camera error |
|---|---|---|---|
| slot x | 0.2015 | 0.1938 | **+7.7 mm** |
| slot y | -0.0105 | 0.0023 | **-12.8 mm** |
| pick x (2026-12-04, session 20.10) | 0.3483 | 0.3683 + f ≈ 0.3753 | **-20 mm** |

The x error **changes sign across the table**: +7.7 mm near x ≈ 0.20 and
-20 mm near x ≈ 0.35. A constant `view_bias` of +27 mm cannot represent that;
a scale about the ground principal point `(0.2434, 0.0213)` does, with
`k ≈ 1.18` at the slot and `k ≈ 1.26` at the pick — the same order, and both
≫ 1.

The y error is **one sign and one size** at the slot (-12.8 mm). The pick
needed `+Y 0.007` by hand, the same direction. So the y term looks like a
constant **view bias of ≈ +8…13 mm**, and the "finger lateral offset" that
was going to be written into `tcp_left` was probably this same bias.

Consequence for the deployed correction: the `view_bias (+27, 0, 0)` that
landed in `config/cell_piper_x.yaml` on 2026-12-04 fits the pick region and
*worsens* the slot region. It is a two-point measurement, and the second
point says the model is wrong.

## 5. Limits of this record (read before quoting the numbers)

1. **The touch truth is FK-based, and the FK has known absolute error.** The
   2026-12-03 working-range package needed link-length corrections of
   -34/-37/-21 mm to match the wrist camera, so URDF FK is not
   centimetre-true. The 5.2 mm agreement with the recorded slot may be two
   shared errors cancelling.
   The useful consequence: **differences between positions cancel a constant
   FK bias**, so the scale question survives; the absolute centre does not.
2. One position cannot fit a scale. `top_calib_multipoint.py` needs ≥ 3
   points for a similarity and ≥ 5 for an affine.
3. The effective edge height is inferred (h ≈ 0.010), not measured. Until it
   is pinned, every detection carries a ±5 mm x ambiguity (1.14 mm/mm over a
   ±4 mm height uncertainty).
4. The tray's y at the slot is not independent of the slot record either:
   both come from FK-based chains.

## 6. Next steps (in order)

1. **Pin the edge height** physically: put a thin straight edge of known
   height beside the tray and measure the plateau the fit reports; or take
   one image with the tray on a known-height block and solve h against the
   touch truth. Do this once, then set the default.
2. Two more positions (one near y ≈ +0.15, one near x ≈ 0.35) with the same
   touch procedure, then run
   `top_calib_multipoint.py --truth-sigma-mm 5` and let it decide
   translation vs similarity.
3. Only then revisit `view_bias`: a similarity needs a new config block and a
   `shift_target` change; a translation means replacing the offset.
4. Do not add the y term to `tcp_left` as a "finger offset" until the y bias
   is separated from the jaw geometry with a second grasp pose.

## 7. Second position and why the touch method fails at extended poses

A second position (flat tray on the bare table, camera raw at h = 0.017:
`(0.2739, 0.1614)` yaw 0.57°) was measured with the same two-touch procedure.

| touch | joints (deg) | URDF FK cell |
|---|---|---|
| short edge | 35.42, 102.11, -71.45, 63.62, 0.00, 36.22 | (0.3458, 0.2061, z=0.0225) |
| adjacent long edge | 37.37, 112.09, -86.14, 65.22, 3.97, 34.13 | (0.3990, 0.2458, z=0.0240) |

Four-candidate resolution (yaw 0.57°) leaves one sensible centre,
`(0.2818, 0.2016)`, but it is **41 mm** from the camera estimate
(cf. 15 mm at the slot). The tray did not move: the post-touch frame shows it
in place (the gripper occludes it, so the detector cannot re-fit).

The distance is a **pose-dependent FK error**, not noise:

- at the slot the touch pose was j2 ≈ 67°, j3 ≈ -36°;
- here it was j2 ≈ 102–112°, j3 ≈ -71…-86°, i.e. the arm nearly extended;
- the 2026-12-03 working-range fit needed link-length corrections of
  -34/-37/-21 mm precisely over this kind of range, so URDF FK cannot be
  assumed better than several centimetres at the extended end.

Recomputing both positions with the calibrated chain
(`config/wrist_kinematics_piper_x.yaml`) makes it worse, not better: the slot
touch would imply a centre 45 mm from the recorded slot. That package is
documented as a wrist-view-only model whose length corrections "are not
physical", so it is not a TCP model either.

**Conclusion: hand-guided edge touches + FK are usable near the slot pose
(~5–15 mm) and unusable at extended poses (~40 mm).** The method cannot
resolve a 20 mm scale question across the table.

### Recommended truth source for the next attempt

Use the **wrist camera chain** as the independent truth at each position:
hover the arm over the tray, take a wrist frame, and fit the known rectangle
through the calibrated wrist chain (held-out error 4.5/2.4/7.0 mm over the
working range, 2026-12-03). It is independent of the top-camera path (the two
share only the `cell -> base_link` design translation, good to ~5 mm), and
the arm pose is chosen by the operator at each hover, so no single pose
dominates the error.

Touch-based truth should stay as a *check* at one position, not the primary
source.

## 8. Third position resolves cleanly and still cannot be used

Tray flat at cell ≈ (0.31, -0.18) (camera raw `(0.3097, -0.1823)`, yaw 0.39°),
the quadrant farthest from the ground principal point `(0.2434, 0.0213)` and
therefore the most discriminating position available.

| touch | joints (deg) | URDF FK cell |
|---|---|---|
| short edge | -32.75, 100.96, -69.47, 59.14, 0.48, -32.03 | (0.3623, -0.1989, z=0.0215) |
| adjacent long edge | -22.79, 106.72, -77.62, 63.12, 1.10, -22.45 | (0.4130, -0.1538, z=0.0212) |

Four candidates: **19.1 mm** (the resolved one), 71.7, 117.5, 136.3 mm from the
camera estimate — topologically unambiguous, centre `(0.2983, -0.1976)`.

The three positions now disagree with each other:

| point | camera | touch truth | error = truth - camera (mm) |
|---|---|---|---|
| slot | (0.2015, -0.0105) | (0.1938, 0.0023) | (-7.7, +12.8) |
| P3 | (0.3097, -0.1823) | (0.2983, -0.1976) | (-11.4, -15.3) |
| pick (20.10) | (0.3483, …) | ≈ (0.368, …) | (+20, …) |

- x: the two touch points say the camera is 8-11 mm high over x ∈ [0.20, 0.31],
  but the pick needed +20 mm at x ≈ 0.35. A translation cannot do both, and a
  scale fitted to the two touch points is a *shrink* (k ≈ 0.966) that cannot
  reach the pick either.
- y: the error flips sign between the two positions (+12.8 / -15.3 mm).

The only explanation that fits all three is **pose-dependent FK error of
20-40 mm in the touch truth itself**, the same order as the effect. The touch
method is therefore closed: it gives a usable answer only near the slot pose
(where it reproduced the recorded slot to 5 mm) and nothing reliable at the
extended poses needed to span the table.

### What survives

- `view_bias (+27, 0, 0)` is **not supported**: both touch points say the
  camera is *high*, not low, in the tested x band.
- The pick-region +20 mm is still unexplained by these data.
- No change to `config/cell_piper_x.yaml` follows from this record.

### What would answer it

1. **Wrist-chain truth** (validated 4.5/2.4/7.0 mm held-out, 2026-12-03) at
   each position, arm hovered over the tray; independent of the top-camera
   path except for the `cell -> base_link` design translation (~5 mm).
2. Or a **pinned calibration plate**: a rigid plate with locating pins at
   known cell coordinates, so the tray's position is set mechanically rather
   than measured.
3. Pin the detector's effective edge height first (§2): 1.14 mm of x per mm
   of assumed height, currently ±5 mm of x uncertainty.

## 9. Decision 2026-12-05: baseline restored, correction withdrawn

Owner decision after §8: keep the original calibration baseline and do **not**
adopt a global `+27 mm`; determine the edge height first; use a 9-fit +
3-validation study with wrist-chain truth and independent physical
references; revise the model gate; allow `inconclusive`.

Implemented here:

- `config/cell_piper_x.yaml`: the `view_bias` block is **removed**. The
  top-camera edge is the untouched measured PnP matrix, and the detector
  emits raw poses. `tcp_left` keeps its `f = +7 mm` (a different, physical
  measurement).
- `scripts/top_edge_height.py`: solves the height the edge fit effectively
  measures from one independent truth point. On `slot2/color.png` with the
  slot touch truth `(0.1938, 0.0023)`:
  **h = 0.012 m, +-0.003 m (truth sigma 5 mm)**, x residual +2.4 mm, y
  residual -9.6 mm, slope **1.84 mm of x per mm of height** at that point
  (1.0-1.8 mm/mm across the sweep). Report: `edge_height_slot.json`.
  The residual y does not vanish at any height, which is the independent
  evidence that a y error source exists beyond the plane height.
  The default stays 0.017 until a **known-height physical check** (a straight
  edge of known height beside the tray) confirms the value: the dependence is
  a property of the edge appearance, not of the ray geometry.
- Model gate revised (`plane_calib.recommend`): residual gate
  `max(3 mm, 2 sigma)`; a similarity needs >= 5 fit points and must beat the
  translation by >= 1 sigma; validation points (`role: validation`) are
  scored with `evaluate_holdout` and **veto** a model that fails them; every
  other outcome is `inconclusive`, which is a legitimate result.
- Study protocol: `docs/TOP_CALIB_MULTIPOINT.md` §0 - 9 fit + 3 validation
  positions, wrist-chain truth (4.5/2.4/7.0 mm held-out) plus physical
  references, real-machine motion only when the session's safety conditions
  are met.

## 10. 2026-12-05 known-height attempt: what it proved and what it did not

Setup: one 39.4 mm cube, then four of them stacked (157.6 mm) beside the tray;
static frames only (`evidence/height_check_20261205/` once committed).

**Proved (solid):**

1. **The colour intrinsics are not the problem.** The Orbbec SDK reports
   `fx = fy = 369.3, cx = 321.3, cy = 243.5` for the 640x480 colour stream,
   consistent with `top_intrinsics_result.json` (366.5 / 369.2, 322.8 / 249.1).
   No resolution or stream-scale mismatch.
2. **`depth_scale = 0.8446` breaks the metric scale.** Metrically known
   things measured through the depth channel come out ~16-18 % small:
   tray width 108 mm (true 128), stack height 0.1320 m (true 0.1576), single
   block 0.0325 m (true 0.0394) - ratios 0.844, 0.838, 0.825, i.e. exactly
   the shim factor. The raw Y16 values are already millimetres; the +88 mm
   table-plane offset that motivated the shim is more likely an
   extrinsic-z / registration issue. Until the depth scale is re-derived
   against a known size *without* losing the table plane, the depth channel
   cannot be a height reference.
3. **The vertical-parallax method needs more pixels than a 39 mm cube gives.**
   The cube's front wall is ~8 px, the four-block column ~26 px (hand-read
   from intensity profiles). The inverse projection itself is exact
   (forward-then-inverse residual < 0.2 mm), but at 8-30 px a single-pixel
   reading error is 5-20 % of the height. Worse, the observed spans came out
   ~2.5x shorter than the model predicts for that image location, which could
   not be explained without a controlled target; the numbers from this
   experiment are therefore **not used** for any calibration change.

**Consequences for the protocol (adopted):**

- The plane height **cannot be pinned before the study**, because at one tray
  height `h` and a lateral translation are degenerate (both shift every
  detection by a constant). `h` becomes a **fitted parameter** of the 9+3
  study, together with the translation/similarity choice.
- To make `h` identifiable the study needs **two tray heights**: 6 positions
  flat on the table (top 44 mm) and 3 positions on the four-block riser
  (top 44 + 157.6 = 201.6 mm), with the 3 validation points mixed across both.
- The riser only needs a caliper height (4 x 39.4 mm), not metrology grade,
  because it enters as a known *offset*, not as an absolute scale.
- The depth-scale finding above is tracked separately from the top-camera
  work: it belongs to the depth path (`config/cell_piper_x_depth.yaml`), and
  is the reason the depth channel is no longer used as a height reference
  here.
