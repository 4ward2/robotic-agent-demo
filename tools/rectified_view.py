#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Corrected live view: lens-undistorted colour + world vertical axis.

The wrist camera is pitched forward, so a standing can projects with its top
near the bottom of the raw frame.  That is perspective, not a lying can.  This
window shows the same frame with the colour lens distortion removed and the
world Z axis drawn at the can base, so the true vertical is visible.

    python tools/rectified_view.py --xy=-0.3611,-0.0059 --top-z 0.089
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)
import depth_map as D  # noqa: E402

FX = 487.9035339355469
FY = 487.9035339355469
CX = 324.9945068359375
CY = 210.25233459472656
K = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]])
# Orbbec colour distortion from the live meta.
DIST = np.array([0.07199019193649292, -0.09790748357772827,
                 -0.0003291544271633029, 9.24612904782407e-05, 0.0])
WIN = "NERO Corrected | raw vs undistorted + world Z | q=quit"


def project(t_base_cam: np.ndarray, p_base: np.ndarray) -> tuple[float, float] | None:
    p_cam = t_base_cam[:3, :3].T @ (p_base - t_base_cam[:3, 3])
    if p_cam[2] <= 1e-6:
        return None
    return (
        float(FX * p_cam[0] / p_cam[2] + CX),
        float(FY * p_cam[1] / p_cam[2] + CY),
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--xy", default="-0.3611,-0.0059", help="can base x,y m")
    ap.add_argument("--top-z", type=float, default=0.089)
    ap.add_argument("--table-z", type=float, default=-0.0259)
    ap.add_argument("--calib", default=str(CALIB_DIR / "depth_map.json"))
    args = ap.parse_args()
    parts = [float(v) for v in args.xy.split(",")]
    if len(parts) != 2:
        raise SystemExit("--xy needs x,y")
    base_xy = np.array([parts[0], parts[1]])
    calib = json.loads(Path(args.calib).read_text(encoding="utf-8"))
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 1280, 500)
    frames = 0
    t0 = time.time()
    fps = 0.0
    while True:
        color, _depth = C.grab()
        if color is None:
            time.sleep(0.05)
            continue
        q = C.current_q()
        if q is None:
            q = calib.get("q_deg") or []
        try:
            live = D.with_q(calib, [float(v) for v in q]) if len(q) == 7 else calib
            t_base_cam = np.asarray(live["T_base_cam"], dtype=float)
        except Exception:
            t_base_cam = np.asarray(calib["T_base_cam"], dtype=float)
        corrected = cv2.undistort(color, K, DIST)
        # World vertical axis at the can base.
        p_base = np.array([base_xy[0], base_xy[1], args.table_z])
        p_top = np.array([base_xy[0], base_xy[1], args.top_z])
        pb = project(t_base_cam, p_base)
        pt = project(t_base_cam, p_top)
        for img, label in ((color.copy(), "RAW (camera perspective)"),
                           (corrected, "UNDISTORTED + WORLD Z")):
            if pb and pt:
                pb_i = (int(round(pb[0])), int(round(pb[1])))
                pt_i = (int(round(pt[0])), int(round(pt[1])))
                cv2.line(img, pb_i, pt_i, (0, 255, 0), 2, cv2.LINE_AA)
                cv2.circle(img, pb_i, 6, (0, 255, 0), -1)
                cv2.circle(img, pt_i, 6, (0, 0, 255), -1)
                cv2.putText(img, "world +Z / can axis", (pt_i[0] + 8, pt_i[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 2, cv2.LINE_AA)
                cv2.putText(img, "base", (pb_i[0] + 8, pb_i[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1, cv2.LINE_AA)
                cv2.putText(img, "top", (pt_i[0] + 8, pt_i[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1, cv2.LINE_AA)
            cv2.putText(img, label, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 255), 1, cv2.LINE_AA)
        out = np.hstack([color, corrected])
        frames += 1
        now = time.time()
        if now - t0 >= 1.0:
            fps = frames / (now - t0)
            frames = 0
            t0 = now
        cv2.putText(out, f"q={[round(float(v),1) for v in q]}  fps={fps:.0f}",
                    (12, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, f"q={[round(float(v),1) for v in q]}  fps={fps:.0f}",
                    (12, out.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(WIN, out)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
