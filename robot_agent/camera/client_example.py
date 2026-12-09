"""Minimal consumer for capture_service.py.

Connects, prints metadata, receives N frames, saves one set, and reports
throughput.  Copy this into your game/engine bridge.
"""
from __future__ import annotations

import argparse
import json
import socket
import time
from pathlib import Path

import numpy as np

from robot_agent import config  # noqa: E402
from robot_agent.camera.protocol import (  # noqa: E402
    FMT_JPEG,
    FMT_RGB24,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FrameReader,
)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=config.camera_host())
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument("--frames", type=int, default=90)
    ap.add_argument("--save", default=None)
    args = ap.parse_args()

    sock = socket.create_connection((args.host, args.port), timeout=5)
    reader = FrameReader(sock)
    meta = reader.read_meta()
    print(json.dumps(meta, indent=2)[:1200])
    t0 = time.time()
    n = 0
    bytes_total = 0
    saved = False
    try:
        while n < args.frames:
            frame = reader.read_frame()
            if frame is None:
                break
            n += 1
            bytes_total += sum(len(s.payload) for s in frame.streams)
            if args.save and not saved:
                out = Path(args.save)
                out.mkdir(parents=True, exist_ok=True)
                (out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
                for s in frame.streams:
                    if s.sid == SID_DEPTH:
                        a = np.frombuffer(s.payload, np.uint16).reshape(s.height, s.width)
                        np.save(out / "depth_mm.npy", a)
                    elif s.sid == SID_IR:
                        a = np.frombuffer(s.payload, np.uint16).reshape(s.height, s.width)
                        np.save(out / "ir.npy", a)
                    elif s.sid == SID_COLOR:
                        if s.fmt == FMT_JPEG:
                            (out / "color.jpg").write_bytes(s.payload)
                        elif s.fmt == FMT_RGB24:
                            np.save(
                                out / "color_rgb.npy",
                                np.frombuffer(s.payload, np.uint8).reshape(s.height, s.width, 3),
                            )
                saved = True
    finally:
        sock.close()
    dt = time.time() - t0
    print(f"frames={n} in {dt:.2f}s -> {n/dt:.1f} fps, {bytes_total/dt/1e6:.1f} MB/s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
