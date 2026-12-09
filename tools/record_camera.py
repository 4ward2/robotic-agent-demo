#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Record the wrist colour stream to an MP4 for the acceptance demo."""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", default=str(CAPTURES_DIR / "acceptance_raw.mp4"))
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--stop-file", default=str(CAPTURES_DIR / "acceptance.stop"))
    ap.add_argument("--duration", type=float, default=0.0)
    ap.add_argument("--title", default="NERO SAM search / grasp / place")
    args = ap.parse_args()
    stop = Path(args.stop_file)
    if stop.exists():
        stop.unlink()
    first, _ = C.grab()
    if first is None:
        raise SystemExit("no camera frame")
    h, w = first.shape[:2]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(out), cv2.VideoWriter_fourcc(*"mp4v"), float(args.fps), (w, h)
    )
    if not writer.isOpened():
        raise SystemExit("cannot open video writer")
    t0 = time.time()
    frames = 0
    try:
        while True:
            if args.duration and time.time() - t0 >= args.duration:
                break
            if stop.exists():
                break
            frame, _depth = C.grab()
            if frame is None:
                time.sleep(0.03)
                continue
            stamp = time.strftime("%H:%M:%S")
            cv2.circle(frame, (w - 24, 24), 8, (0, 0, 255), -1)
            cv2.putText(
                frame, f"REC {stamp}", (w - 150, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2, cv2.LINE_AA,
            )
            cv2.putText(
                frame, args.title, (12, h - 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA,
            )
            writer.write(frame)
            frames += 1
            time.sleep(max(0.0, 1.0 / max(1.0, args.fps) - 0.005))
    finally:
        writer.release()
    print({"out": str(out), "frames": frames, "seconds": round(time.time() - t0, 2)})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
