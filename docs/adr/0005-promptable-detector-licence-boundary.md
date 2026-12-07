# ADR 0005 — Promptable detector licence boundary (Ultralytics YOLO-World)

- Status: **proposed**, 2026-12-03
- Date: 2026-12-03
- Related: [JCR-MMR-002 bottle-brand detector](../JCR-MMR-002_BOTTLE_BRAND.md), [LICENSE-REVIEW](../../LICENSE-REVIEW.md)

## Context

The JCR-MMR-002 bottle-brand detector uses Ultralytics **YOLO-World** for the first
stage (open-vocabulary detection) and DINOv2/HSV for the brand check. The
detector is useful, but Ultralytics is **AGPL-3.0** for both its code and the
distributed `yolov8*-worldv2.pt` weights, and the vendor's stated position is
stricter than ordinary library use. This repository already treats Ultralytics
as an optional GPU backend, never a default, and never commits weights. The JCR-MMR-002
work adds a second, standalone use of the same dependency.

The JCR-MMR-002 dataset (`1015`, Owner-Teleop-collected) is internal-only: consent is not
recorded and redistribution is not permitted. The brand reference images have no
recorded provenance and look like vendor packshots.

## Decision

1. The promptable detector stays **optional and non-default**. It is not wired
   into the perception runtime and this repository does not import Ultralytics
   for it.
2. This repository carries only the algorithm/parameter documentation and the
   config profile ([JCR-MMR-002_BOTTLE_BRAND.md](../JCR-MMR-002_BOTTLE_BRAND.md),
   [jcr-mmr-002_bottle_brand.yaml](../../config/jcr-mmr-002_bottle_brand.yaml)); no weights and
   no reference images enter git.
3. The optional offline annotation code lives in `jcheng-learning` as an `annot`
   extra with lazy imports, after the licence decision closes. It is not a
   default dependency of any runtime image.
4. Any integration that makes the detector a default, ships an image containing
   Ultralytics code or weights, or offers it as a network service requires a
   legal sign-off or a commercial Ultralytics licence.
5. Do not redistribute the current brand reference images. Replace them with
   own captures before any publication.
6. Annotation outputs derived from `1015` inherit the dataset's internal-only
   status.

## Consequences

- The perception runtime stays independent of AGPL code; the JCR-MMR-002 detector is a
  documented, opt-in path.
- The JCR-MMR-002 annotation pipeline is reproducible only with a user-supplied
  Ultralytics install and weights; the operator is responsible for the licence.
- The JCR-MMR-002 evidence (detection parameters, weaknesses, dataset rights) is
  recorded without shipping restricted material.
- If the legal review rejects AGPL, the detector must be replaced by an
  Apache-2.0 detector or kept entirely outside the ecosystem.

## Alternatives rejected

- **Make YOLO-World the default detector**: rejected; would put the whole
  perception image under AGPL and contradict the existing optional-backend
  policy.
- **Use the AILab-CVC/YOLO-World research repository**: rejected for now; the
  local weights are Ultralytics v2 exports and the research repository's licence
  is not present in the tree.
- **Ship the weights with the repository**: rejected; weights are outside git
  and subject to the Ultralytics licence.
- **Copy the brand reference images**: rejected; provenance/trademark risk.

## References

- [`reports/20261126-ultralytics-repository-review.md`](https://github.com/JCHENG-Robotics/jcheng-research/blob/main/reports/20261126-ultralytics-repository-review.md)
- [`LICENSE-REVIEW.md`](../../LICENSE-REVIEW.md) — Ultralytics AGPL row and the
  weight policy.
- 5090 `~/PycharmProjects/JCR-MMR-002-Agent/` — `YOLO-World/stream.py`,
  `jcr-mmr-002_agent/offline_annot/detector.py`, `HANDOFF_5090.md`.
