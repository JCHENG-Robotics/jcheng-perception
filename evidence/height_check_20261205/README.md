# Known-height check, 2026-12-05 (static frames only)

Two frames: one 39.4 mm cube (`single_block_color.png`) and four stacked
(157.6 mm, `four_block_color.png`), both beside the flat tray. Depth frames
stay in the cell host under `/home/ckw/tmp/hc2` and `/home/ckw/tmp/hc3` (the
raw `.npy` is large); the numbers measured from them are quoted in
`../calibration_20261204_multipoint/README.md` §10.

Outcome: the depth scale (`0.8446`) is shown to break the metric scale
(16-18 % small on three known objects), and the hand-read vertical parallax is
too coarse at 8-26 px to pin the plane height. No calibration value was
changed from this experiment; the height became a fitted parameter with two
tray heights in the study design.
