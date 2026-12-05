#!/usr/bin/env python3
"""Registered top-camera geometry, shared by the annotation/pick-target tools.

Single home for the calibration that used to be copied between bench scripts:

* ``K`` / ``D`` - the top-camera intrinsics from
  ``evidence/calibration_20261130_cell_frame/top_intrinsics_result.json``;
* ``T_CELL_TOP`` - cell-from-camera-optical transform from
  ``config/cell_piper_x.yaml`` (``calib_cell_to_top_20261130``);
* :func:`pixel_to_cell` / :func:`cell_to_pixel` - the two directions, with the
  distortion model applied.

Everything is expressed in the **cell** frame: +x forward, +y left, +z up.

One rule, learned the hard way (2026-12-05): each measured shape must be
projected at **its own physical height**. Forcing the tray and the slot onto a
single plane fabricates lateral errors of tens of millimetres, because a 4 cm
height error at 0.2 m off-axis is already ~36 mm.

Status: Partially verified - the intrinsics and transform are the 2026-11-30
calibration; the tool tests check the round trip, not the absolute accuracy.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import numpy as np

# top_intrinsics_result.json, calib_cell_to_top_20261130
K = np.array([[366.48227303407725, 0.0, 322.8106993653774],
              [0.0, 369.1516157846233, 249.1101376213048],
              [0.0, 0.0, 1.0]])
D = np.array([-0.052734516155638615, 0.3483639575022497,
              -0.0004873470578038294, 0.0005890504721055756,
              -1.1435362334907324])
T_CELL_TOP = np.array([
    [0.066616304069, 0.782413595112, -0.619185944783, 0.609461515535],
    [0.997755595136, -0.056456426108, 0.036006170652, 0.000000000000],
    [-0.006785308113, -0.620194838849, -0.784418460682, 0.462862133881],
    [0.0, 0.0, 0.0, 1.0]])

TOP_SERIAL = "CP2C8630023G"

DEFAULT_HOST = "ckw@192.168.5.31"
DEFAULT_PERCEPTION = "/home/ckw/jcheng-perception-servo-20261202"


def _undistort(u, v):
    """Pixel -> normalised undistorted image point (iterative, k1..k3, p1, p2)."""
    x = (u - K[0, 2]) / K[0, 0]
    y = (v - K[1, 2]) / K[1, 1]
    x0, y0 = x, y
    k1, k2, p1, p2, k3 = D
    for _ in range(30):
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        dx = 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        dy = p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x = (x0 - dx) / radial
        y = (y0 - dy) / radial
    return x, y


def pixel_to_cell(u, v):
    """Pixel -> the cell point where that ray meets the plane z = 0."""
    x, y = _undistort(u, v)
    d_cell = T_CELL_TOP[:3, :3] @ np.array([x, y, 1.0])
    scale = -T_CELL_TOP[2, 3] / d_cell[2]
    return T_CELL_TOP[:3, 3] + scale * d_cell


def cell_to_pixel(x, y, height_m):
    """Cell (x, y) on the plane z = height_m -> pixel, with distortion."""
    direction = T_CELL_TOP[:3, :3].T @ (np.array([x, y, height_m])
                                        - T_CELL_TOP[:3, 3])
    xn, yn = direction[0] / direction[2], direction[1] / direction[2]
    k1, k2, p1, p2, k3 = D
    r2 = xn * xn + yn * yn
    radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    dx = 2 * p1 * xn * yn + p2 * (r2 + 2 * xn * xn)
    dy = p1 * (r2 + 2 * yn * yn) + 2 * p2 * xn * yn
    return (K[0, 0] * (xn * radial + dx) + K[0, 2],
            K[1, 1] * (yn * radial + dy) + K[1, 2])


def ssh(host, key, command, capture=False):
    return subprocess.run(
        ["ssh", "-o", "ConnectTimeout=10", "-o", "BatchMode=yes", "-i", key,
         host, command], check=True, text=True, capture_output=capture)


def scp(src, dst, key):
    subprocess.run(["scp", "-q", "-o", "ConnectTimeout=10",
                    "-o", "BatchMode=yes", "-i", key, src, dst], check=True)


def dense_refine(host, key, perception, image_remote, seed_x, seed_y,
                 radius_mm, step_mm, yaw_deg=None, height_m=None,
                 scripts_local=None):
    """Run the dense seeded edge fit on the Orin and return the CellTarget.

    ``scripts_local`` defaults to ``tray_grid_seed.py`` next to this file.
    Returns ``None`` when the scan finds no ``known_rectangle``.
    """
    scripts_local = Path(scripts_local) if scripts_local else (
        Path(__file__).resolve().parent / "tray_grid_seed.py")
    if yaw_deg is None:
        yaw_arg = "-2,0,2"
    else:
        yaw_arg = f"{yaw_deg - 2.0:.1f},{yaw_deg:.1f},{yaw_deg + 2.0:.1f}"
    remote_script = "/home/ckw/tmp/tray_grid_seed.py"
    scp(str(scripts_local), f"{host}:{remote_script}", key)
    pyenv = f"PYTHONPATH={perception}/ros2_ws/src/jcheng_perception_core"
    cmd = (f"cd {perception} && {pyenv} /home/ckw/venvs/orbbec/bin/python "
           f"{remote_script} --image {image_remote} "
           f"--config {perception}/config/cell_piper_x.yaml "
           f"--intrinsics /home/ckw/top_intrinsics_result.json "
           f"--scripts {perception}/scripts --seed-x {seed_x:.4f} "
           f"--seed-y {seed_y:.4f} --radius-mm {radius_mm:.1f} "
           f"--step-mm {step_mm:.1f} --yaw-deg={yaw_arg}"
           + (f" --height {height_m:.4f}" if height_m is not None else "")
           + " --json")
    result = subprocess.run(
        ["ssh", "-o", "ConnectTimeout=10", "-o", "BatchMode=yes", "-i", key,
         host, cmd], text=True, capture_output=True)
    brace = result.stdout.find("{")
    if result.returncode != 0 or brace < 0:
        return None
    import json as _json
    try:
        payload = _json.loads(result.stdout[brace:])
    except ValueError:
        return None
    return payload if payload.get("frame_id") == "known_rectangle" else None
