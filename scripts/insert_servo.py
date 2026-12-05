#!/usr/bin/env python3
"""Pre-insert five-point servo: measure the tray against the slot, correct, repeat.

At the pre-insert height (tray ~25 mm above the pocket) both quads are fully
visible in the top view, so the tray's 4 corners + centre and the slot's 4
corners + centre can be compared with one estimator on one frame. The rigid
fit gives (dx, dy, dyaw); the loop feeds that back as a new hover target.

Two hard rules, learned on 2026-12-05:

* every shape is converted at **its own physical height** - forcing both onto
  one plane fabricates ~33 mm of lateral error;
* never compare a pixel-measured polygon with a rectangle built from a nominal
  size - the calibration shrinks every hand annotation by ~20 %.

Modes:

    # measure only, no motion (safe)
    python3 insert_servo.py --once --image frame.png --tray-labelme ann.json
    # full loop: hover -> capture -> measure -> correct (needs the Orin)
    python3 insert_servo.py --loop --slot labelme_slot_20261205/slot1.json

The loop calls the Orin for the capture and for ``grasp_mve.py --stage place
--phase hover``; it never descends or releases, so it cannot collide with the
fixture.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import five_point_align as fpa  # noqa: E402
import labelme_to_target as lt  # noqa: E402

ORIN = "ckw@192.168.5.31"
KEY = str(Path.home() / ".ssh/id_ed25519_armpi")
SYS_ROOT = "/home/ckw/jcheng-system-servo-20261202"
PERCEPTION = "/home/ckw/jcheng-perception-servo-20261202"
CELL = f"{PERCEPTION}/config/cell_piper_x.yaml"
TOKEN = "/home/ckw/tmp/lm_token"
POSE4 = "/opt/jcheng/models/tray_pose_20261202/best.pt"
POSE3 = str(HERE / "traypose_20261205b/weights/best.pt")


def _ssh(cmd, timeout=120):
    return subprocess.run(
        ["ssh", "-o", "ConnectTimeout=8", "-B", "-i", KEY, ORIN, cmd],
        text=True, capture_output=True, timeout=timeout)


WORKDIR = Path.home() / "servo-runs" / "insert_servo"


def capture_top(remote_dir="/home/ckw/tmp/insert_servo"):
    cmd = (f"PERC={PERCEPTION}; d={remote_dir}; mkdir -p $d; "
           f"PYTHONPATH=$PERC/ros2_ws/src/jcheng_perception_core "
           f"/home/ckw/Projects/piper-collection/bin/camera_owner_run.sh "
           f"/home/ckw/venvs/orbbec/bin/python $PERC/scripts/depth_capture.py "
           f"--serial CP2C8630023G --out $d --frames 3 >/dev/null 2>&1; "
           f"echo $d/color.png")
    result = _ssh(cmd, timeout=90)
    remote = result.stdout.strip().splitlines()[-1] if result.stdout else ""
    if not remote:
        raise SystemExit(f"capture failed: {result.stderr[-400:]}")
    local = WORKDIR / "servo_frame.png"
    local.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["scp", "-q", "-o", "ConnectTimeout=8", "-i", KEY,
                    f"{ORIN}:{remote}", str(local)], check=True)
    return local


def tray_points(image, source, height_m, labelme_path=None):
    """5 points of the tray in cell coordinates (4 corners + centre)."""
    if source == "labelme":
        if not labelme_path:
            raise SystemExit("--tray-labelme needed for --tray-source labelme")
        return fpa.load_labelme(labelme_path, "tray", "tray_center", height_m)
    if source == "pose4":
        from ultralytics import YOLO

        result = YOLO(POSE4).predict(str(image), imgsz=640, conf=0.25,
                                     device=0, verbose=False)[0]
        if not len(result.boxes):
            raise SystemExit("pose4: no tray detected")
        best = int(np.argmax([float(c) for c in result.boxes.conf]))
        kp = np.asarray([[float(v) for v in p]
                         for p in result.keypoints.xy[best]])
        if len(kp) != 4:
            raise SystemExit(f"pose4 model gave {len(kp)} keypoints")
        cell = lt.cell_points(kp, height_m)
        return fpa._shape_from_corners(cell)
    if source == "pose3":
        from ultralytics import YOLO

        result = YOLO(POSE3).predict(str(image), imgsz=640, conf=0.25,
                                     device=0, verbose=False)[0]
        if not len(result.boxes):
            raise SystemExit("pose3: no tray detected")
        best = int(np.argmax([float(c) for c in result.boxes.conf]))
        kp = np.asarray([[float(v) for v in p]
                         for p in result.keypoints.xy[best]])
        cell = lt.cell_points(kp, height_m)
        centre = cell[0]
        axis = cell[1] - cell[2]
        yaw = math.degrees(math.atan2(axis[1], axis[0])) + 90.0
        return fpa._rect_points(centre, yaw, 0.128, 0.086)
    raise SystemExit(f"unknown tray source {source!r}")


def measure(tray_shape, slot_shape):
    tray = fpa._order(tray_shape)
    slot = fpa._order(slot_shape)
    best = None
    for shift in range(4):
        perm = np.concatenate([np.roll(slot[:4], shift, axis=0), slot[4:]])
        cost = float(np.sum(np.linalg.norm(tray - perm, axis=1)))
        if best is None or cost < best[0]:
            best = (cost, perm)
    target = best[1]
    R, t = fpa.rigid_fit(tray, target)
    moved = (R @ tray.T).T + t
    residual = np.linalg.norm(moved - target, axis=1) * 1000.0
    return {
        "dx_mm": float(t[0]) * 1000.0,
        "dy_mm": float(t[1]) * 1000.0,
        "dyaw_deg": math.degrees(math.atan2(R[1, 0], R[0, 0])),
        "residual_mm": [float(v) for v in residual],
        "residual_max_mm": float(residual.max()),
    }


def write_place_target(slot, dx_mm, dy_mm, dyaw_deg, out_path):
    centre = slot["centre_m"]
    target = dict(slot["payload"])
    x = centre[0] - dx_mm / 1000.0
    y = centre[1] - dy_mm / 1000.0
    yaw = slot["yaw_deg"] - dyaw_deg
    cosine, sine = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    target["center_m"] = [x, y, target["center_m"][2]]
    target["yaw_deg"] = yaw
    target["transform"] = [[cosine, -sine, 0.0, x],
                           [sine, cosine, 0.0, y],
                           [0.0, 0.0, 1.0, target["center_m"][2]],
                           [0.0, 0.0, 0.0, 1.0]]
    Path(out_path).write_text(json.dumps(target, indent=1), encoding="utf-8")
    return out_path


def hover(place_target, phase="hover"):
    cmd = (f"R={SYS_ROOT}; cd $R && PYTHONPATH=$R/ros2_ws/src/jcheng_system_core "
           f"/home/ckw/venvs/orbbec/bin/python deploy/piper-cell/grasp_mve.py "
           f"--stage place --phase {phase} --execute "
           f"--confirm I_HAVE_A_CLEAR_WORKSPACE_AND_SUPPORT --cell {CELL} "
           f"--token-file {TOKEN} --place-target {place_target} "
           f"--report /home/ckw/tmp/servo_hover.json")
    result = _ssh(cmd, timeout=180)
    tail = [line for line in result.stdout.splitlines() if "outcome" in line]
    return result.returncode, (tail[-1] if tail else result.stdout[-200:])


def main(argv=None):
    global WORKDIR
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--image")
    ap.add_argument("--tray-source", choices=("labelme", "pose4", "pose3"),
                    default="pose4")
    ap.add_argument("--tray-labelme")
    ap.add_argument("--tray-height", type=float, default=0.044,
                    help="tray top-face height (its own plane)")
    ap.add_argument("--slot", required=True,
                    help="labelme JSON with slot + slot_center")
    ap.add_argument("--slot-height", type=float, default=0.0048)
    ap.add_argument("--tol-mm", type=float, default=0.7)
    ap.add_argument("--tol-deg", type=float, default=0.5)
    ap.add_argument("--iters", type=int, default=4)
    ap.add_argument("--slot-seed", help="slot_measurement payload for targets")
    ap.add_argument("--workdir", default=str(WORKDIR),
                    help="where frames and corrected targets are written")
    args = ap.parse_args(argv)
    WORKDIR = Path(args.workdir).expanduser()
    WORKDIR.mkdir(parents=True, exist_ok=True)

    slot_shape = fpa.load_labelme(args.slot, "slot", "slot_center",
                                  args.slot_height)
    slot_payload = (json.loads(Path(args.slot_seed).read_text())
                    if args.slot_seed else None)

    def report(shape, label):
        m = measure(shape, slot_shape)
        aligned = (abs(m["dx_mm"]) <= args.tol_mm
                   and abs(m["dy_mm"]) <= args.tol_mm
                   and abs(m["dyaw_deg"]) <= args.tol_deg)
        print(f"{label:22} dx={m['dx_mm']:+7.2f} mm  dy={m['dy_mm']:+7.2f} mm  "
              f"dyaw={m['dyaw_deg']:+6.2f} deg  maxres={m['residual_max_mm']:5.2f}"
              f"  -> {'ALIGNED' if aligned else 'off'}")
        return m, aligned

    if args.once:
        image = Path(args.image) if args.image else capture_top()
        shape = tray_points(image, args.tray_source, args.tray_height,
                            args.tray_labelme)
        report(shape, f"once[{args.tray_source}]")
        return 0

    if not args.loop:
        ap.error("give --once or --loop")
    if not args.slot_seed:
        ap.error("--loop needs --slot-seed (the place payload to correct)")
    slot = {"centre_m": np.asarray(slot_payload["center_m"][:2], float),
            "yaw_deg": float(slot_payload["yaw_deg"]), "payload": slot_payload}
    dx = dy = dyaw = 0.0
    for attempt in range(1, args.iters + 1):
        target_path = WORKDIR / f"servo_target_{attempt}.json"
        write_place_target(slot, dx, dy, dyaw, target_path)
        subprocess.run(["scp", "-q", "-o", "ConnectTimeout=8", "-i", KEY,
                        str(target_path),
                        f"{ORIN}:/home/ckw/tmp/servo_target.json"], check=True)
        code, line = hover("/home/ckw/tmp/servo_target.json")
        print(f"attempt {attempt}: hover rc={code} {line}")
        if code != 0:
            return code
        image = capture_top()
        shape = tray_points(image, args.tray_source, args.tray_height,
                            args.tray_labelme)
        m, aligned = report(shape, f"attempt {attempt}")
        if aligned:
            print("aligned - ready for pre-insert")
            return 0
        dx, dy, dyaw = dx + m["dx_mm"], dy + m["dy_mm"], dyaw + m["dyaw_deg"]
    print("not aligned within the iteration budget")
    return 3


if __name__ == "__main__":
    sys.exit(main())
