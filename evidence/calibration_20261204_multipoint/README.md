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
