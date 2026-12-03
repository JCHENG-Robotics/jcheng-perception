# Architecture decision records

| ADR | Decision | Status |
|---|---|---|
| [0001](0001-edge-gpu-split.md) | Pi 5 edge / laptop GPU split; no YOLO on the robot | accepted |
| [0002](0002-capture-timestamp-contract.md) | Capture timestamp is the matching key; GPU never rewrites it | accepted |
| [0003](0003-distance-weighted-fusion.md) | Distance/quality-aware two-view information fusion | accepted |
| [0004](0004-camera-device-ownership.md) | One RealSense owner with aligned depth; retire the split UVC colour path | **proposed** |
| [0005](0005-promptable-detector-licence-boundary.md) | Promptable detector licence boundary: AGPL optional, no weights, no default | **proposed** |

New ADRs should record context, decision, consequences and the alternatives
that were rejected. Decisions that change a topic contract also require a
contract review against `jcheng-interfaces`.
