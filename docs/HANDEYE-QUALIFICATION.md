# Hand-eye qualification gate (D18)

Status: consumer-side gate landed in `jcheng_perception_core` and the `wrist_tf`
loader. ROS-free core; no camera/robot connection. Provenance: A16 D18;
Ti5 right-wrist provisional record; `phase1-d18` MVE (9 tests).

## Behavior

`wrist_tf.yaml` may keep its existing shape. The gate is **opt-in by claim**:

- no `valid` / `deployable` key → legacy behavior, config loads as before;
- `valid: true` or `deployable: true` → every gate below must pass, otherwise
  `_load_config` raises and the node refuses to start.

A config can carry the quality fields directly (or under `T_flange_cam`); when
they are absent, the record fails closed.

## Gates

| Gate | Threshold | Reason |
|---|---|---|
| deployable | `true` | `PROVISIONAL` |
| poses | `poses_used >= 8` | `POSES_INSUFFICIENT` |
| C translation | `<= 5 mm` | `C_TRANSLATION` |
| C rotation | `<= 1°` | `C_ROTATION` |
| LOO translation | `<= 5 mm` | `LOO_TRANSLATION` |
| LOO rotation | `<= 1°` | `LOO_ROTATION` |
| reprojection | all `<= 1 px` | `REPROJECTION` |
| transform | finite `t_m` (3), unit `q_wxyz` (4, ±1e-3) | `TRANSFORM_INVALID` |
| intrinsics | `intrinsics.qualified=true` | `INTRINSICS_UNQUALIFIED` |
| clock | `clock.qualified=true` | `CLOCK_UNQUALIFIED` |
| evidence | `qualification.valid=true` + `sha256:<64 hex>` | `EVIDENCE_MISSING` |

When the config has `link4_camera` but no `T_flange_cam`, the gate derives the
translation/quaternion from the matrix (already orthonormality-checked by
`_as_matrix`).

## Example claim

```yaml
valid: true
poses_used: [p01, p02, ...]          # >= 8
C_consistency: {max_translation_m: 0.00226, max_rotation_deg: 0.49}
leave_one_out: {max_dt_mm: 1.62, max_dr_deg: 0.15}
reprojection_rms_px: {p01: 0.03, ...} # all <= 1
intrinsics: {qualified: true}
clock: {qualified: true, source: local_qualified}
qualification: {valid: true, evidence_sha256: "sha256:..."}
```

The Ti5 `handeye_provisional.json` is not qualified (factory intrinsics, no
clock qualification, no signed evidence), so it cannot be turned into a
`valid: true` config by this gate.

## Tests

`tests/test_handeye_qualification.py`: qualified record passes; provisional
fails; each threshold; invalid transform; legacy config untouched; claim
without evidence fails; full claim passes; wrist_tf loader rejects an
unqualified claim and accepts the existing config (the two loader tests skip
when `rclpy` is absent). Full suite: 249 passed, 3 skipped.
