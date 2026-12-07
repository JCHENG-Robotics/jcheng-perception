# JCR-MMR-002 bottle-brand detector (YOLO-World + DINOv2)

- **Type**: reference/planning record; **not** a runtime default
- **Date**: 2026-12-03
- **Source**: 5090 `~/PycharmProjects/JCR-MMR-002-Agent/` (`YOLO-World/stream.py`,
  `YOLO-World/diag.py`, `YOLO-World/add_neg.py`, `jcr-mmr-002_agent/offline_annot/detector.py`)
- **Related**: [ADR 0005](adr/0005-promptable-detector-licence-boundary.md),
  [config/jcr-mmr-002_bottle_brand.yaml](../config/jcr-mmr-002_bottle_brand.yaml)
- **Status**: documentation/config only. The detector code is **not** in this
  repository; no weights or reference images are copied.

## 1. What it does

Two-stage, promptable bottle detection for the JCR-MMR-002 pick task:

1. **Open-vocabulary detection** with Ultralytics **YOLO-World**
   (`yolov8m-worldv2.pt` for quality, `yolov8s-worldv2.pt` for speed) at
   `imgsz=1280`, `conf=0.2`, `iou=0.5`. Text prompts cover the bottle classes.
2. **Brand verification** on each detection: a **DINOv2** embedding
   (`timm` `vit_small_patch14_dinov2.lvd142m`) compared with per-brand reference
   images, plus an HSV check for the transparent/glass cases. Each brand has 2
   reference images (8 total) and the negative set has 4 chip-bag crops.

The online demo (`stream.py`) runs the two stages in one loop; the offline
annotation (`offline_annot/detector.py`) is a deliberate port for dataset
labelling and QA (frame alignment, resume, wrist event windows, JSONL →
parquet).

## 2. Parameters (documented profile)

| Parameter | Value |
|---|---|
| `imgsz` | 1280 |
| `conf` / `iou` | 0.2 / 0.5 |
| Camera | 640×480 MJPG, 30 fps (the 1015 dataset is 25 fps) |
| Gripper close window | `0.3 s` before / `0.1 s` after, `20` frame pad |
| Wrist event window | `-1.0 s` … `+1.5 s` around the grasp |
| Brands / tasks | 4 bottle tasks mapped to brand names |
| References | 2 images per brand (8), 4 negative chip-bag crops |

## 3. Known weaknesses

- Only 2 reference images per brand; DINOv2 similarity margins are thin on
  reflective/transparent bottles.
- Clear glass depends on `imgsz` and HSV thresholds; the result changes with
  lighting.
- The negative set is four chips bags only; other distractors are untested.
- The 1015 dataset is 25 fps, the live camera 30 fps; the wrist windows are
  frame-based, not time-normalised.
- The brand reference images have **no recorded provenance**; they look like
  vendor packshots. Do not redistribute them.

## 4. Licence boundary (blocking for any runtime default)

- Ultralytics `YOLO-World` is **AGPL-3.0** (code and distributed weights). The
  vendor's stated position is stricter than the usual library use; see
  [`reports/20261126-ultralytics-repository-review.md`](https://github.com/JCHENG-Robotics/jcheng-research/blob/main/reports/20261126-ultralytics-repository-review.md).
- The detector therefore stays an **optional, non-default** path. No weights
  enter git; the operator supplies them under the AGPL or a commercial licence.
- The JCR-MMR-002 dataset (`1015`, Owner-Teleop-collected) is internal-only: `consent: not
  recorded`, `redistribution: none`. Annotation outputs inherit that.
- This repository contains only the algorithm/parameter documentation and the
  config profile. The optional code lives in `jcheng-learning` as an `annot`
  extra once the licence decision closes; the perception runtime does not import
  it.

## 5. Related records

- [ADR 0005](adr/0005-promptable-detector-licence-boundary.md) — the licence
  boundary decision.
- [config/jcr-mmr-002_bottle_brand.yaml](../config/jcr-mmr-002_bottle_brand.yaml) — the
  documented parameters.
- `jcheng-research` `references/system/jcr-mmr-002-agx-docs.md` and
  `reports/20261203-jcr-mmr-002-instruction-grasp-absorption.md` — the JCR-MMR-002-AGX delivery
  and instruction-grasp evidence (sanitized).
