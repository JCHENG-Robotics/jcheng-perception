# Object retention observability

> Status: **offline, synthetic-only classifier** as of 2026-12-06. The
> `jcheng_perception_core.retention` observer classifies a supplied feature
> window. There is **no labelled PiPER in-hand sequence** in the repository and
> no real slip accuracy is claimed. No camera, robot, DDS or motion path is
> opened by the observer.

## 1. Why retention is not a gripper command

A closed gripper is not a held object. The 2026-12-01 evidence includes a
58.1 mm close that was followed by a lift and a seated place, but also a
54.1/47.1 mm close that jammed and sagged, and a later place where the tray
left the jaws and missed the slot. `0x2A8` close travel is one piece of
evidence; it is not retention. The retention observer therefore consumes an
independent observation of the object, not the gripper command.

## 2. Available sources and what each can see

| Source | What it observes | What it cannot observe | Existing evidence |
|---|---|---|---|
| Top camera (fixed, Gemini 335L) | The object/tag in the cell plane, its position and yaw; a tagged tray rim is visible while held | Objects outside the top-camera field of view; a tag that is occluded by the jaws/object; depth is unreliable for the tray | `servo_session/runs_20261205` top frames; `jcheng-system` after-lift/after-place stills; `jcheng-perception` tray/pose docs |
| Wrist camera | The object near the jaws | A stable metric pose: the wrist depth is unreliable for the tray; the wrist chain was ~6 cm off the top view on 2026-12-04 | `docs/WRIST_DEPTH_AUDIT.md`, `docs/KINEMATIC_CALIBRATION.md` |
| Fixed side camera | The object down/not-down in the slot; contour drop against an empty reference | Lateral identity/pose; a general in-hand view; the side check needs an empty reference and a fixed camera | `docs/LABELME_TRAY_POSE.md`; `side_slot_check.py` |
| Gripper `0x2A8` close travel | Jaw travel and presence of a feedback frame | Object identity, retention, slip or force; the scale is device/object-specific | `jcheng-system` `grasp_mve.py`, `CHANGELOG.md` |
| ArUco tag on the object | A sub-pixel tag pose in the camera frame when the tag is visible | Untagged objects; an occluded tag; a tag outside the field of view; true force/slip | `servo_session/inhand_tag.py` (tool only; **no historical tag sequence**) |

The top camera is the only source with a plausible in-hand pose today, and only
for a **tagged** object. The side camera answers "down or not"; it does not
answer "still held".

## 3. Data inventory

| Candidate | Location | What it contains | Retention use | Gap |
|---|---|---|---|---|
| 2026-12-01 pick/place | `jcheng-system` `deploy/piper-cell/evidence/20261201_pick_place/` | `after_lift.png`, `after_place.png`, `after_place_overlay.png`; one supervised trial | Still images of a held and a placed box | No time series, no tag, no slip label |
| 2026-12-01 tray retry | `jcheng-system` `.../20261201_tray_retry_pick_place/` | post-sag/release/after-place crops; the place failed | Failure stills | No in-hand sequence; no label for the moment of slip |
| 2026-12-05 top/side session | `servo_session/runs_20261205/` | top and side frames, labelme annotations, slot/side references | Side down/not-down; top tray pose | No in-hand sequence, no tag images, no slip labels |
| 2026-12-05 labelme | `servo_session/labelme_*_20261205/` | tray/slot annotations | Alignment, not retention | No object-in-gripper labels |
| JCR-MMR-002/AR5 corpus | `jcheng-learning/runs/historical-experience-mining/HXM-20261202/`; 978 episodes / 565k frames (video on the Orin) | AR5/JCR-MMR-002 teleop episodes | Temporal logic and a future cross-embodiment test | Not PiPER; no in-hand label; cross-embodiment, not a transfer |
| Own-real PiPER | `jcheng-learning` native dataset runs | action/state episodes; camera calibration bundle | A future observation source | No retention label; no synchronized wrist/top sequence in this workspace |

**Conclusion:** there is no labelled PiPER in-hand sequence and no real slip
sample. The observer can be tested for logic with synthetic features; it must
not report a real slip detection rate.

## 4. Feature contract (proposal)

A retention window is a time-ordered list of frames:

| Field | Type | Meaning |
|---|---|---|
| `frame_id` | int | Strictly increasing within the window |
| `stamp_s` | float | Source timestamp; strictly increasing |
| `object_id` | string | Identity; one identity per window |
| `object_present` | bool/null | True, False or not observed |
| `object_confidence` | float 0..1/null | Detector/tag confidence |
| `shift_m` | float/null | Object displacement from a calibrated reference, metres |
| `gripper_closed` | bool/null | Context only; never a positive |
| `occluded` | bool | The source cannot see the object |
| `valid` | bool | The frame is usable |
| `source` | string | One source per window |

The observer result carries `state`, `reason`, counts, `shift_m`,
`slip_assessed`, the object/source/window, and limitations. A future
`jcheng.retention_observation.v1` schema can be proposed to
`jcheng-interfaces`; this document is the field proposal, not a contract.

## 5. States and rules

| State | Meaning |
|---|---|
| `HELD` | The object was present and stable for at least the minimum positive frames; if at least 3 shift samples exist, the shift is not a monotonic slip trend |
| `NOT_HELD` | The object was absent for the confirmation count, not occluded |
| `SLIPPING` | The relative shift increased monotonically beyond the caller's threshold |
| `OCCLUDED` | The object was not observable for the whole window |
| `UNKNOWN` | Insufficient positive frames, a single missing frame at the end, a visible object with an open gripper, or a non-monotonic shift |
| `INVALID` | Empty, stale, out-of-order, mixed identity/source, non-finite, invalid frame or an invalid threshold |

Rules that are deliberate:

1. `gripper_closed` is never a HELD positive.
2. One missing detection is not a drop; absence needs the confirmation count.
3. Occlusion is not absence.
4. A window with no relative-motion samples is `HELD` with
   `slip_assessed: false`, not a slip claim.
5. A non-monotonic shift is `UNKNOWN`; a jitter is not a slip.
6. A malformed window is `INVALID`, not a best-effort guess.

The thresholds (`slip_threshold_m`, `min_positive_frames`,
`absent_confirm_frames`, `min_confidence`, `max_window_s`) are caller-supplied.
None is a universal device constant.

## 6. Traditional A / B / multimodal / learned

| Approach | Evidence | Status |
|---|---|---|
| Traditional A: tag geometry (top camera) | A visible ArUco tag gives a pose; the shift from a grasped reference is a direct displacement | **Implemented as a feature/acquisition path** (`scripts/inhand_retention.py`); no historical tag sequence, so only synthetic tests |
| Traditional B: temporal relative motion | A monotonic shift across at least 3 frames is a slip trend | **Implemented in the classifier**; synthetic tests only |
| Multimodal: tag/presence + gripper + side | Gripper close is context; side answers down/not-down; tag answers shift | Design only; no synchronized dataset |
| Learned candidate | A temporal in-hand classifier | **Not started**; needs labelled sequences and a fair protocol; no weights in this repository |

## 7. Failure taxonomy

| Code | Condition |
|---|---|
| `retention_occluded` | The object is not observable for the whole window |
| `retention_not_held` | Confirmed absence |
| `retention_slipping` | Monotonic shift beyond the threshold |
| `retention_insufficient` | Too few positive frames or no relative-motion samples |
| `retention_mixed_observation` | Mixed object identity or source |
| `retention_stale` | The window exceeds the caller's maximum duration |
| `retention_invalid` | Malformed frame, non-finite value, negative shift or invalid threshold |
| `retention_open_gripper` | The object is visible while the gripper is reported open |

A consumer (the skills `verification.verify_retention` provider) must map these
to `retained` / `not_retained` / `unknown` without turning `occluded` or
`insufficient` into `not_retained`.

## 8. Evidence and limits

- `tests/test_retention_observer.py`: 21 synthetic feature-window tests.
- `tests/test_inhand_retention.py`: 7 synthetic ArUco image tests (generated
  markers, not camera frames). They skip automatically where
  `cv2.aruco.detectMarkers`/`drawMarker` is unavailable (the CI
  opencv-python build lacks the contrib module); the 21 feature-window
  tests always run.
- `evidence/20261206_retention_observer/`: pytest log and the synthetic-only
  statement.
- **No real slip accuracy, no real object detection, no hardware run.**
- The tag path requires a tag on the object and a calibrated px/mm; a missing
  tag is occlusion, not absence.
- The top camera field of view limits the observation; a transport outside it
  is unobserved.
- A single camera cannot distinguish a slip from a tag/object rotation or a
  calibration drift without the reference and the identity checks.

## 9. Next

1. A supervised capture with a tagged object, top + side + wrist frames and an
   independent operator label (held / not held / slipped), with a per-session
   authorization. No motion is authorized by this document.
2. A dataset manifest with frame/episode identity, hashes and label provenance.
3. A `jcheng.retention_observation.v1` schema proposal to
   `jcheng-interfaces` once the capture format is stable.
4. A skills `verification.verify_retention` provider that consumes the
   observer result; the current skills definition is Mock-only.

## Related

- [Depth target](DEPTH_TARGET.md)
- [Labelme tray pose](LABELME_TRAY_POSE.md)
- [Kinematic calibration](KINEMATIC_CALIBRATION.md)
- [Wrist depth audit](WRIST_DEPTH_AUDIT.md)
- [Servo tracker](SERVO_TRACKER.md)
- `jcheng-skills` `verification.verify_retention` and PR #3 audit
