# 2026-12-03/04 — absolute anchor attempt for the wrist chain

Status: **negative result, recorded**. The wrist chain's absolute error is not a
rigid offset, so a single anchored board pose does not remove it.

## What was captured

* Five poses, board fixed, both views see it: wrist PnP 0.058-0.077 px, top PnP
  0.131 px. Joints `[0, 76.1, -102.9, 85.1/80.1/75.1/70.0, 3.5, 3.0]` and
  `[10.0, 76.0, -100.0, 68.0, 11.9, 3.0]`.
* The board pose was measured from the **top** camera (`board_base.json`,
  reproj 0.131 px) and used to anchor the fit.

## Results

| fit | poses | board | result |
|---|---|---|---|
| anchored only | 5 | fixed (top) | 4.19 mm / 0.19 deg, **6 parameters at bounds** (only j4 varies) |
| free (control) | 16 | free | 4.31 mm / 0.62 deg |
| joint anchored + free | 21 | 16 free + 5 fixed | **26.4 mm / 0.61 deg**, parameters at bounds |

The joint fit cannot satisfy both placements with one chain and one absolute
board pose, so the absolute error is not a rigid offset absorbed by the free
board group.

## Cross-checks

* Top camera against the known seated-tray slot `(0.19908, 0.00044)`:
  **21-22 mm** at two poses, so the top is roughly right.
* Top vs wrist on the *same fixed board*: a constant
  `(-11.5, +60.9, +23.9) mm / 2.6 deg` across all five poses (base frame, and
  the cell frame is axis-aligned with base).
* Wrist on the **seated tray** (depth path engaged, sigma 0.002) vs the same
  slot: `(-59.5, +31.9)` and `(-64.1, +26.4) mm` at two poses. The directions
  disagree with the board delta (cosine -0.63), so the tray measurement carries
  its own bias of about `(-48, -29) mm` on top of the chain error.

## Interpretation

Two separate defects:

1. **Chain absolute error** ~`(-11, +61, +24) mm / 2.6 deg` in the j4 60-89
   band, constant across the sampled poses. A constant base-frame offset is not
   representable as a hand-eye change (it does not commute with FK), so it
   cannot be folded into the calibrated package; it needs a registration-level
   fix or a joint-value-dependent model term.
2. **Tray-fit bias** ~`(-48, -29) mm` from the grid/rim geometry, independent of
   the chain. This is the same class of error the monocular fallback produced.

The two-view `<= 15 mm` gate is not met. Top-primary stands; the wrist metric
stays Unverified.

## Residual analysis of the 16-pose set (2026-12-04)

Per-pose residual of the package (`inv(board) @ fk @ handeye @ T_cam_board`)
over the 16 poses: max **4.31 mm / 0.62 deg**, median 1.6 mm. The largest is
the j3 -108.2 pose; the j4 sweep (57-85) drifts monotonically from 0.3 mm to
2.5 mm in x. No residual approaches the ~61 mm absolute discrepancy, and the
correlation of the residual with each joint is weak (|r| <= 0.77, dominated by
the dx/j2 pair).

Conclusion: the **relative** model is sound across the covered range, so an
additional kinematic basis term is not what closes the gap. The 61 mm is an
absolute-datum disagreement between the wrist chain and the top camera; both
sides are PnP-calibrated and the tray-slot reference used here was itself
derived from the top camera, so no internal measurement can decide which one
is right. An external measurement (tape distance from the base front edge to
the board centre) is required before either chain is corrected.

## Same-point experiment (2026-12-04)

The board was placed **on the tray slot**, whose centre the operator measured
with a tape at **210 mm forward / 0 mm lateral** from the base front edge. Both
cameras then solved the same board at the pose
`[0.0, 83.0, -80.5, 86.9, 1.5, 26.8]` deg (corner centroid = board centre, so no
corner-convention assumption):

| source | reproj | board centre (cell, front edge) | error |
|---|---|---|---|
| tape | — | (0.210, 0.000) | — |
| top | 0.14 px | (0.247, +0.015) | **+37 mm / +15 mm** |
| wrist | 0.09 px | (0.185, +0.022) | **-25 mm / +22 mm** |

Both chains are 25-37 mm from a tape measurement at a 0.21 m range, in
*opposite* directions, and disagree with each other by 62 mm (matching the
board-delta measured earlier). The y agreement (both ~+18 mm) points at the
cell y datum rather than at the chains.

Consequences:

* The earlier reading that the wrist chain was "6 cm off" is wrong: at the same
  point it is 25 mm short while the top is 37 mm long.
* A rigid datum shift cannot reconcile them (they straddle the truth), and the
  kinematic package is already 4.3 mm consistent relative to its own board.
* The `<= 15 mm` two-view gate needs both chains within ~7 mm of absolute
  truth; today's data put each at ~30 mm. That is a camera-calibration and
  datum problem, not a servo or fusion problem.

## Tray-at-slot check (2026-12-04): the depth gauge

The tray was seated in its slot and the board removed, at the pose
`[0.0, 82.9, -80.5, 86.9, 1.5, 26.8]` deg. The top camera had already been
validated against a tape measurement at this exact slot (210.4 mm vs 210 mm),
so it serves as the reference here.

| source | tray centre (cell) | difference from the top |
|---|---|---|
| top (reference) | (0.2117, +0.0193) | — |
| wrist | (0.1393, +0.0286) | **-72 mm / +9 mm** |

At the *same physical point* the wrist's **board** PnP read 0.185 (-25 mm) in
the earlier session while its **tray** reading is 0.139 (-72 mm). The board
path takes its distance from the PnP metric (17 mm squares) and only uses the
chain for the flange transform; the tray path projects the pixel ray through
`cell_from_camera`, so the difference isolates a **~47 mm depth error of the
wrist chain along the viewing ray** - exactly the gauge freedom a free board
pose absorbs and the reason the 16-pose fit could never see it.

The wrist depth plane engaged on only 1 of 67 frames at this pose (the tray is
translucent and the grid recesses scatter the samples), so the depth gate is
also still marginal on this object.

Next: pair the tray measurement with the top reference over 3-4 poses (j4
sweep). A constant depth offset is a hand-eye translation correction; a
pose-dependent one is FK.

## Relative inlier gate: tried and reverted (2026-12-04)

Relaxing the plane inlier test to a *relative* reference (median sample height,
+/-30 mm) so a chain depth offset cannot reject every sample made the gate
engage on 18 of 67 frames at j4 80, but the accepted plane was not the tray:
the reading was (0.272, +0.195, -0.021) against the top reference
(0.212, +0.016) - 180 mm off in y and below the table. A permissive gate that
picks the wrong plane is worse than a rejection, so the strict
absolute-height gate (fail closed) is kept.

Order of work that follows: correct the wrist chain's ~47 mm depth offset
first, then this tray can be measured with the strict gate.

## Depth scale and tray stability (2026-12-04)

**Wrist depth scale.** Comparing the wrist depth at the board centre with the
board PnP distance (both in the camera frame, so no chain involved) over five
poses at 0.42-0.45 m gives depth/PnP = **1.207 +/- 0.010**, i.e. the true depth
unit is about **0.000083 m/unit**, not the 0.0001 the SDK reports (a 17-20 %
overestimate). This is the direct cause of the strict plane gate rejecting
every grid sample: 20 % of 0.25-0.45 m is 50-90 mm, far outside the +/-30 mm
window.

**Tray detector stability.** Two consecutive runs at the same pose with no
motion:

| run | top tray | wrist tray |
|---|---|---|
| 1 | (0.2135, +0.0192) | (0.2891, +0.0827) |
| 2 | (0.1820, +0.0138) | (0.1365, +0.0267) |

The top camera's own tray reading moved **31 mm** between runs, and the wrist's
moved with the depth scale. The earlier "top matches the tape to 0.4 mm" was a
single sample and does not survive as a reference.

**Consequence.** The tray is not a usable `<= 15 mm` acceptance target: its
detection noise alone exceeds the gate. The board PnP is stable to < 1 mm across
poses and should be the two-view validation target. The 62 mm chain
disagreement on the board remains open and still needs an external length.
