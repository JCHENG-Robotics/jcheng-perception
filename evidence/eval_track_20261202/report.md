# Offline tray-target benchmark

Generated 2026-12-02T12:08:25+00:00 by `scripts/eval_track.py`. No camera, arm or DDS was used.

## Inputs

* labels: `labels.jsonl` sha256 `b630826fdde5fb63` (90 frames: test 9, train 68, val 13)
* sources: production, colour-fit, seg-fit, keypoint, keypoint-fit, keypoint-crop
* reference labels are known-rectangle detector measurements, not human clicks; the `production` and `*-fit` rows therefore measure agreement with that fit, and the cross-session split is the independent accuracy test.
* corner errors are in the undistorted top-camera frame, symmetry-invariant, on the label visibility flags.

## Results

| source | frames | ok | fail % | corner med px | corner p95 px | centre med mm | centre p95 mm | yaw med deg | yaw p95 deg | time p50 ms | time p95 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|
| production | 90 | 58 | 36 | 12.92 | 29.67 | 12.30 | 34.17 | 7.16 | 87.29 | 3.8 | 4.6 |
| colour-fit | 90 | 54 | 40 | 0.56 | 2.04 | 0.82 | 2.48 | 0.34 | 1.93 | 21.0 | 23.5 |
| seg-fit | 90 | 68 | 24 | 0.62 | 1.49 | 0.86 | 2.16 | 0.40 | 1.46 | 30.7 | 34.4 |
| keypoint | 90 | 90 | 0 | 4.64 | 16.18 | - | - | - | - | 9.5 | 11.5 |
| keypoint-fit | 90 | 53 | 41 | 0.66 | 1.78 | 0.74 | 2.69 | 0.31 | 1.50 | 29.7 | 32.1 |
| keypoint-crop | 90 | 90 | 0 | 5.01 | 19.35 | - | - | - | - | 20.2 | 22.0 |

## Per split


### test

| source | frames | ok | corner med px | corner p95 px | centre med mm | yaw med deg |
|---|---|---|---|---|---|---|
| production | 9 | 7 | 5.25 | 86.18 | 8.38 | 1.62 |
| colour-fit | 9 | 3 | 0.54 | 1.55 | 1.04 | 0.36 |
| seg-fit | 9 | 7 | 0.99 | 1.10 | 0.67 | 0.70 |
| keypoint | 9 | 9 | 6.74 | 11.29 | - | - |
| keypoint-fit | 9 | 4 | 1.08 | 1.69 | 1.20 | 0.52 |
| keypoint-crop | 9 | 9 | 6.60 | 12.57 | - | - |

### train

| source | frames | ok | corner med px | corner p95 px | centre med mm | yaw med deg |
|---|---|---|---|---|---|---|
| production | 68 | 38 | 9.84 | 29.67 | 12.30 | 6.39 |
| colour-fit | 68 | 42 | 0.55 | 2.49 | 0.77 | 0.35 |
| seg-fit | 68 | 53 | 0.63 | 1.59 | 0.86 | 0.42 |
| keypoint | 68 | 68 | 3.84 | 9.26 | - | - |
| keypoint-fit | 68 | 49 | 0.64 | 1.69 | 0.72 | 0.31 |
| keypoint-crop | 68 | 68 | 4.53 | 15.89 | - | - |

### val

| source | frames | ok | corner med px | corner p95 px | centre med mm | yaw med deg |
|---|---|---|---|---|---|---|
| production | 13 | 13 | 13.67 | 18.41 | 12.72 | 12.98 |
| colour-fit | 13 | 9 | 0.83 | 1.25 | 1.10 | 0.23 |
| seg-fit | 13 | 8 | 0.57 | 1.17 | 0.77 | 0.33 |
| keypoint | 13 | 13 | 12.26 | 20.22 | - | - |
| keypoint-fit | 13 | 0 | - | - | - | - |
| keypoint-crop | 13 | 13 | 11.68 | 23.67 | - | - |

## Failures

* `production`: no bluish-white tray in the frame x2, no plausible top tray footprint x30
* `colour-fit`: far edge has too few inliers x2, far edge is not straight x21, right edge has too few inliers x1, right edge is not straight x12
* `seg-fit`: mask seed failed the fit: far edge has too few inliers x5, mask seed failed the fit: far edge is not straight x6, mask seed failed the fit: right edge is not straight x9, mask seed failed the fit: the two edges are not perpendicular x1, no segmentation mask x1
* `keypoint`: no failures
* `keypoint-fit`: far edge has too few inliers x1, far edge is not straight x12, measured yaw moved N deg from the seed x16, right edge has too few inliers x1, right edge is not straight x6, the two edges are not perpendicular x1
* `keypoint-crop`: no failures

## Environment

* python 3.12.3 on Linux-7.0.0-44-generic-x86_64-with-glibc2.39
* numpy 1.26.4
* opencv 4.6.0
* ultralytics 8.4.216
* config cell_piper_x.yaml
* intrinsics top_intrinsics_result.json
* seg_weights best.pt (sha256 1ff311cfaf91e85c)
* keypoint_weights best.pt (sha256 a3cbbde8b68722b3)
* keypoint_crop_weights best.pt (sha256 b56cb28f95194136)
