#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fit the table plane from the wrist depth camera and draw a bubble level.

Use this to check/align the table, the camera bracket or the ruler.  The
depth stream is D2C-aligned to colour, so the colour intrinsics apply.

The bubble is the table normal projected into the image.  When the camera
looks perpendicular to the table the bubble sits in the centre; the printed
pitch/roll values tell you how much to shim/rotate the mount.

    python tools/plane_check.py
    python tools/plane_check.py --no-save
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)

# D2C-aligned colour intrinsics reported by the live Orbbec service.
FX = 487.9035339355469
FY = 487.9035339355469
CX = 324.9945068359375
CY = 210.25233459472656
W, H = 640, 480


def depth_points(depth_mm: np.ndarray, step: int = 6) -> np.ndarray:
    ys, xs = np.mgrid[0:H:step, 0:W:step]
    z = depth_mm[ys, xs].astype(np.float64) / 1000.0
    ok = (z > 0.12) & (z < 2.0)
    xs = xs[ok].astype(np.float64)
    ys = ys[ok].astype(np.float64)
    z = z[ok]
    x = (xs - CX) * z / FX
    y = (ys - CY) * z / FY
    return np.column_stack([x, y, z])


def fit_plane_ransac(points: np.ndarray, *, threshold_m: float = 0.003, iters: int = 600):
    rng = np.random.default_rng(7)
    best = None
    best_count = 0
    n = len(points)
    if n < 20:
        raise SystemExit("not enough valid depth points")
    for _ in range(iters):
        idx = rng.choice(n, 3, replace=False)
        p0, p1, p2 = points[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-9:
            continue
        normal /= norm
        d = -float(normal @ p0)
        dist = np.abs(points @ normal + d)
        count = int(np.count_nonzero(dist < threshold_m))
        if count > best_count:
            best_count = count
            best = (normal, d)
    if best is None:
        raise SystemExit("plane fit failed")
    normal, d = best
    dist = np.abs(points @ normal + d)
    inliers = points[dist < threshold_m]
    if len(inliers) < 20:
        raise SystemExit("not enough plane inliers")
    centre = inliers.mean(axis=0)
    _u, _s, vt = np.linalg.svd(inliers - centre, full_matrices=False)
    normal = vt[-1]
    nrm = np.linalg.norm(normal)
    if nrm < 1e-9:
        raise SystemExit("degenerate plane")
    normal /= nrm
    d = -float(normal @ centre)
    # Point the normal back towards the camera (+d for n.p + d = 0).
    if d < 0:
        normal = -normal
        d = -d
    dist = np.abs(inliers @ normal + d)
    rms = float(np.sqrt(np.mean(dist**2)) * 1000.0)
    return normal, d, inliers, rms, float(len(inliers) / max(1, len(points)))


def bubble_overlay(frame: np.ndarray, normal: np.ndarray, tilt_x: float, tilt_y: float, total: float, rms: float, distance: float) -> np.ndarray:
    out = frame.copy()
    cx, cy = W // 2, H // 2
    radius = 150
    cv2.circle(out, (cx, cy), radius, (255, 255, 255), 2)
    for frac in (0.25, 0.5, 0.75):
        cv2.circle(out, (cx, cy), int(radius * frac), (180, 180, 180), 1)
    cv2.line(out, (cx - radius, cy), (cx + radius, cy), (150, 150, 150), 1)
    cv2.line(out, (cx, cy - radius), (cx, cy + radius), (150, 150, 150), 1)
    # Bubble: normal x/y slope, 250 px per unit.
    bx = int(round(cx + normal[0] * 250.0))
    by = int(round(cy + normal[1] * 250.0))
    bx = min(cx + radius - 8, max(cx - radius + 8, bx))
    by = min(cy + radius - 8, max(cy - radius + 8, by))
    cv2.circle(out, (cx, cy), 7, (0, 200, 0), 2)
    cv2.circle(out, (bx, by), 16, (0, 0, 255), -1)
    cv2.line(out, (cx, cy), (bx, by), (0, 0, 255), 2)
    lines = [
        f"table normal = ({normal[0]:+.4f}, {normal[1]:+.4f}, {normal[2]:+.4f})",
        f"tilt x={tilt_x:+.2f} deg  y={tilt_y:+.2f} deg  total={total:.2f} deg",
        f"flatness RMS={rms:.2f} mm  camera-to-table={distance*1000:.1f} mm",
        "centre the red bubble to make the camera level with the table",
    ]
    y = 26
    for line in lines:
        cv2.putText(out, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        y += 22
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default=config.camera_host())
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument("--step", type=int, default=6)
    ap.add_argument("--no-save", action="store_true")
    args = ap.parse_args()

    frame, depth = C.grab(args.host, args.port)
    if frame is None:
        print("ABORT: no colour frame")
        return 1
    if depth is None:
        print("ABORT: no depth frame")
        return 1
    points = depth_points(depth, step=args.step)
    normal, d, inliers, rms, inlier_ratio = fit_plane_ransac(points)
    # Camera +Z looks at the table; the table normal points back at the camera.
    # A level camera has normal ~= (0,0,-1).
    tilt_x = math.degrees(math.atan2(normal[0], -normal[2]))
    tilt_y = math.degrees(math.atan2(normal[1], -normal[2]))
    total = math.degrees(math.acos(max(-1.0, min(1.0, -normal[2]))))
    print(f"points: {len(points)}  inliers: {len(inliers)} ({inlier_ratio*100:.1f}%)")
    print(f"plane normal (camera): {np.round(normal, 5)}")
    print(f"plane distance: {d * 1000:.1f} mm")
    print(f"flatness RMS: {rms:.2f} mm")
    print(f"tilt: x={tilt_x:+.2f} deg  y={tilt_y:+.2f} deg  total={total:.2f} deg")
    print("level check: " + ("LEVEL" if total < 0.5 else "NOT LEVEL / camera tilted"))
    payload = {
        "version": 1,
        "kind": "nero_table_plane",
        "normal_camera": [round(float(v), 6) for v in normal],
        "distance_m": round(float(d), 6),
        "flatness_rms_mm": round(rms, 3),
        "inlier_ratio": round(float(inlier_ratio), 4),
        "tilt_x_deg": round(tilt_x, 3),
        "tilt_y_deg": round(tilt_y, 3),
        "tilt_total_deg": round(total, 3),
        "intrinsics": {"fx": FX, "fy": FY, "cx": CX, "cy": CY, "width": W, "height": H},
    }
    if not args.no_save:
        out_json = CALIB_DIR / "table_plane.json"
        out_json.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        out_img = CAPTURES_DIR / "table_level.jpg"
        out_img.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_img), bubble_overlay(frame, normal, tilt_x, tilt_y, total, rms, d))
        print(f"saved: {out_json}")
        print(f"saved: {out_img}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
