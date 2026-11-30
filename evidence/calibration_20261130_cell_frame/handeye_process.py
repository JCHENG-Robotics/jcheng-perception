#!/usr/bin/env python3
"""Wrist hand-eye processing for the PiPER cell (operator-side, evidence copy).

Reads the adapter trajectory JSONL + the wrist-camera frames captured during
the run, rebuilds the measured joint pose at every frame from the CAN feedback
counter clock, solves the board PnP with the measured wrist intrinsics, and
runs cv2.calibrateHandEye (TSAI). Writes one JSON row per frame so the
calibration can be re-run with a different subsample without re-detecting.

Usage (on the Orin, lerobot python):
    python3 -I handeye_process.py detect  <handeye_dir> [--step 3]
    python3 -I handeye_process.py calibrate <handeye_dir> [--every-s 0.5]
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import sys
from datetime import datetime

import cv2
import numpy as np

PATTERN = (11, 8)
SQUARE_M = 0.017


def _rot(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def _hom(r: np.ndarray, t: np.ndarray) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = r
    m[:3, 3] = t
    return m


def _rz(q: float) -> np.ndarray:
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


# piper_x_description.urdf, base_link -> link6 (flange). All joint signs positive;
# verified against the four touch points to 0.3 mm mean.
CHAIN = (
    (np.array([0.0, 0.0, 0.123]), (0.0, 0.0, np.pi)),
    (np.array([0.0, 0.0, 0.0]), (-np.pi / 2, -3.005806, -np.pi)),
    (np.array([0.28503, 0.0, 0.0]), (0.0, 0.0, 2.8380798)),
    (np.array([0.27364, 0.0, 0.0]), (0.0, 0.0, 0.0806342)),
    (np.array([0.07466, 0.0, 0.0]), (-np.pi / 2, np.pi / 2, 0.0)),
    (np.array([0.0, -0.035, 0.0]), (np.pi / 2, 0.0, 0.0)),
)


def fk_flange(joints_deg: list[float]) -> np.ndarray:
    t = np.eye(4)
    for i, (xyz, rpy) in enumerate(CHAIN):
        t = t @ _hom(_rot(*rpy), xyz) @ _hom(_rz(np.deg2rad(joints_deg[i])), np.zeros(3))
    return t


def _iso(ts: str) -> float:
    return datetime.fromisoformat(ts).timestamp()


def _m4(m: np.ndarray) -> list[float]:
    return [float(v) for v in np.asarray(m, dtype=float).reshape(-1)]


def load_trajectory(path: str) -> tuple[list[dict], np.ndarray, np.ndarray]:
    rows = [json.loads(line) for line in open(path) if line.strip()]
    start = next(r for r in rows if r.get("event") == "start")
    end = next(r for r in rows if r.get("event") == "end")
    t0, t1 = _iso(start["ts"]), _iso(end["ts"])
    rx0, rx1 = float(start["rx_before"]), float(end["rx_after"])
    rate = (rx1 - rx0) / (t1 - t0)
    ticks = [r for r in rows if r.get("event") == "tick"]
    tick_t = np.array([t0 + (float(r["rx_packets"]) - rx0) / rate for r in ticks])
    joints = np.array([r["state"]["joints_deg"] for r in ticks], dtype=float)
    return rows, tick_t, joints


def interp_joints(tick_t: np.ndarray, joints: np.ndarray, times: np.ndarray) -> np.ndarray:
    out = np.empty((len(times), 6))
    for j in range(6):
        out[:, j] = np.interp(times, tick_t, joints[:, j])
    return out


def detect(args: argparse.Namespace) -> int:
    base = args.dir
    traj = os.path.join(base, args.trajectory)
    _, tick_t, joints = load_trajectory(traj)
    calib = json.load(open(os.path.join(base, "wrist_intrinsics_result.json")))
    k = np.array(calib["K"])
    d = np.array(calib["D"])
    frames_dir = os.path.join(base, args.frames)
    frames = [json.loads(line) for line in open(os.path.join(frames_dir, "frames.jsonl"))]
    times = np.array([float(r["ts"]) for r in frames])
    poses = interp_joints(tick_t, joints, times)

    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 60, 1e-3)
    obj = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:PATTERN[0], 0:PATTERN[1]].T.reshape(-1, 2) * SQUARE_M

    out_path = os.path.join(base, args.output)
    kept = seen = 0
    with open(out_path, "w", encoding="utf-8") as handle:
        for idx in range(0, len(frames), args.step):
            seen += 1
            row = frames[idx]
            img = cv2.imread(row["path"], cv2.IMREAD_GRAYSCALE)
            if img is None:
                continue
            ok, corners = cv2.findChessboardCornersSB(
                img, PATTERN, flags=cv2.CALIB_CB_EXHAUSTIVE + cv2.CALIB_CB_ACCURACY
            )
            if not ok:
                continue
            corners = cv2.cornerSubPix(img, corners, (5, 5), (-1, -1), crit)
            ok, rvec, tvec = cv2.solvePnP(obj, corners, k, d, flags=cv2.SOLVEPNP_IPPE)
            if not ok:
                continue
            reproj = cv2.projectPoints(obj, rvec, tvec, k, d)[0].reshape(-1, 2)
            err = float(np.linalg.norm(reproj - corners.reshape(-1, 2), axis=1).mean())
            r, _ = cv2.Rodrigues(rvec)
            t_cam_board = _hom(r, tvec.ravel())
            handle.write(
                json.dumps(
                    {
                        "index": row["index"],
                        "t_rel": round(times[idx] - tick_t[0], 4),
                        "joints_deg": [round(float(v), 4) for v in poses[idx]],
                        "T_base_flange": _m4(fk_flange(poses[idx])),
                        "T_cam_board": _m4(t_cam_board),
                        "reproj_px": round(err, 4),
                    }
                )
                + "\n"
            )
            kept += 1
    print(json.dumps({"detected": kept, "sampled": seen, "out": out_path}))
    return 0


def calibrate(args: argparse.Namespace) -> int:
    base = args.dir
    rows = [json.loads(line) for line in open(os.path.join(base, args.output))]
    rows = [r for r in rows if r["reproj_px"] < 1.0]
    if len(rows) < 3:
        print(json.dumps({"error": "fewer than 3 detections", "n": len(rows)}))
        return 1
    # Subsample by time so near-identical frames do not dominate the solve.
    keep = []
    last_t = -1e9
    for r in rows:
        if r["t_rel"] - last_t >= args.every_s:
            keep.append(r)
            last_t = r["t_rel"]
    if len(keep) < 3:
        keep = rows

    r_g2b, t_g2b, r_t2c, t_t2c = [], [], [], []
    for r in keep:
        g = np.array(r["T_base_flange"]).reshape(4, 4)
        c = np.array(r["T_cam_board"]).reshape(4, 4)
        r_g2b.append(g[:3, :3])
        t_g2b.append(g[:3, 3].reshape(3, 1))
        r_t2c.append(c[:3, :3])
        t_t2c.append(c[:3, 3].reshape(3, 1))

    r_cam, t_cam = cv2.calibrateHandEye(
        r_g2b, t_g2b, r_t2c, t_t2c, method=cv2.CALIB_HAND_EYE_TSAI
    )
    t_flange_cam = _hom(r_cam, t_cam.ravel())

    # Fixed-board consistency: every pose maps the board to the same base pose.
    base_board = np.array(
        [
            np.array(r["T_base_flange"]).reshape(4, 4)
            @ t_flange_cam
            @ np.array(r["T_cam_board"]).reshape(4, 4)
            for r in keep
        ]
    )
    pos = base_board[:, :3, 3]
    rot = base_board[:, :3, :3]
    center = pos.mean(axis=0)
    spread = float(np.max(np.linalg.norm(pos - center, axis=1)))
    ang = []
    for i in range(len(rot)):
        for j in range(i + 1, len(rot)):
            d = rot[i].T @ rot[j]
            ang.append(np.rad2deg(np.arccos(np.clip((np.trace(d) - 1) / 2, -1, 1))))
    axis = r_cam[:, 2]
    tilt = float(np.rad2deg(np.arccos(np.clip(abs(axis[2]), -1, 1))))

    result = {
        "method": "TSAI",
        "frames_used": len(keep),
        "detections": len(rows),
        "every_s": args.every_s,
        "T_flange_cam": _m4(t_flange_cam),
        "camera_pos_m": [float(v) for v in t_cam.ravel()],
        "camera_axis_in_flange": [float(v) for v in axis],
        "axis_tilt_from_flange_z_deg": round(tilt, 2),
        "board_base_center_m": [float(v) for v in center],
        "board_base_max_spread_mm": round(spread * 1000, 2),
        "board_base_max_rot_spread_deg": round(max(ang), 2),
        "per_pose_base_board_pos": [[round(float(v), 5) for v in p] for p in pos],
    }
    out = os.path.join(base, args.result)
    json.dump(result, open(out, "w"), indent=2)
    print(json.dumps(result, indent=2))
    return 0


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["detect", "calibrate"])
    ap.add_argument("dir")
    ap.add_argument("--step", type=int, default=3)
    ap.add_argument("--every-s", type=float, default=0.5)
    ap.add_argument("--trajectory", default="trajectory4.jsonl")
    ap.add_argument("--frames", default="frames")
    ap.add_argument("--output", default="pnp4.jsonl")
    ap.add_argument("--result", default="handeye4.json")
    args = ap.parse_args(argv)
    return detect(args) if args.mode == "detect" else calibrate(args)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
