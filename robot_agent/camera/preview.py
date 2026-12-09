"""Live preview client for capture_service.py.

    python -m robot_agent.camera.preview
    python -m robot_agent.camera.preview --port 7777 --depth-max 4000 --scale 0.75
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
    FMT_U16,
    FMT_U16_MM,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FrameReader,
    FramePacket,
)

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def decode(frame: FramePacket) -> dict:
    out = {}
    for s in frame.streams:
        if s.sid == SID_COLOR:
            if s.fmt == FMT_JPEG:
                img = cv2.imdecode(np.frombuffer(s.payload, np.uint8), cv2.IMREAD_COLOR)
            elif s.fmt == FMT_RGB24:
                img = np.frombuffer(s.payload, np.uint8).reshape(s.height, s.width, 3)[:, :, ::-1].copy()
            else:
                continue
            out["COLOR"] = img
        elif s.sid in (SID_DEPTH, SID_IR) and s.fmt in (FMT_U16_MM, FMT_U16):
            out["DEPTH" if s.sid == SID_DEPTH else "IR"] = np.frombuffer(
                s.payload, np.uint16
            ).reshape(s.height, s.width)
    return out


def depth_view(d: np.ndarray, max_mm: float) -> np.ndarray:
    v = np.clip(d.astype(np.float32) / max_mm, 0.0, 1.0)
    img = (v * 255).astype(np.uint8)
    img[d == 0] = 0
    return cv2.applyColorMap(img, cv2.COLORMAP_JET)


def ir_view(ir: np.ndarray) -> np.ndarray:
    a = ir.astype(np.float32)
    nz = a[a > 0]
    if nz.size:
        lo, hi = np.percentile(nz, [1, 99])
    else:
        lo, hi = 0.0, 1.0
    if hi <= lo:
        hi = lo + 1.0
    img = np.clip((a - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def panel(img: np.ndarray, w: int, h: int) -> np.ndarray:
    ih, iw = img.shape[:2]
    scale = min(w / iw, h / ih)
    nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
    canvas = np.zeros((h, w, 3), np.uint8)
    x, y = (w - nw) // 2, (h - nh) // 2
    canvas[y : y + nh, x : x + nw] = resized
    return canvas


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default=config.camera_host())
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument("--depth-max", type=float, default=5000.0)
    ap.add_argument("--scale", type=float, default=0.75)
    ap.add_argument("--duration", type=float, default=0.0, help="auto-quit after N seconds")
    ap.add_argument("--save-dir", default=str(config.data_dir() / "snapshots"))
    args = ap.parse_args()

    if cv2 is None:
        print("preview needs opencv-python: python -m pip install opencv-python")
        return 1

    try:
        sock = socket.create_connection((args.host, args.port), timeout=5)
    except OSError as e:
        print(f"cannot connect to {args.host}:{args.port}: {e}")
        print("start capture_service.py first")
        return 1
    sock.settimeout(None)
    reader = FrameReader(sock)
    meta = reader.read_meta()
    print(json.dumps(meta.get("intrinsics", {}), indent=2))
    print("streams:", meta.get("streams"))
    print("keys: q/esc quit, s snapshot")

    win = "NERO cam  (q quit, s snapshot)"
    counts = {"COLOR": 0, "DEPTH": 0, "IR": 0}
    t0 = time.time()
    start_t = t0
    last = None
    saved = 0
    try:
        while True:
            if args.duration and time.time() - start_t >= args.duration:
                break
            frame = reader.read_frame()
            if frame is None:
                print("server closed")
                break
            imgs = decode(frame)
            last = imgs
            for k in counts:
                if k in imgs:
                    counts[k] += 1

            pw, ph = int(480 * args.scale), int(360 * args.scale)
            panels = []
            if "COLOR" in imgs:
                c = imgs["COLOR"].copy()
                cv2.putText(c, f"COLOR {c.shape[1]}x{c.shape[0]}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1, cv2.LINE_AA)
                panels.append(panel(c, pw, ph))
            if "DEPTH" in imgs:
                d = depth_view(imgs["DEPTH"], args.depth_max)
                cv2.putText(d, f"DEPTH {imgs['DEPTH'].shape[1]}x{imgs['DEPTH'].shape[0]}", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
                panels.append(panel(d, pw, ph))
            if "IR" in imgs:
                ir = ir_view(imgs["IR"])
                cv2.putText(ir, "IR", (8, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
                panels.append(panel(ir, pw, ph))
            if not panels:
                continue
            canvas = np.hstack(panels)
            dt = time.time() - t0
            if dt >= 1.0:
                fps = {k: v / dt for k, v in counts.items() if v}
                counts = {k: 0 for k in counts}
                t0 = time.time()
            else:
                fps = {}
            cv2.putText(canvas, f"seq={frame.seq}  " + "  ".join(f"{k}:{v:.1f}" for k, v in fps.items()),
                        (8, canvas.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (200, 200, 200), 1, cv2.LINE_AA)
            cv2.imshow(win, canvas)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("s") and last is not None:
                saved += 1
                out = Path(args.save_dir) / f"snap_{time.strftime('%Y%m%d_%H%M%S')}_{saved}"
                out.mkdir(parents=True, exist_ok=True)
                if "COLOR" in last:
                    cv2.imwrite(str(out / "color.jpg"), last["COLOR"])
                if "DEPTH" in last:
                    cv2.imwrite(str(out / "depth.png"), last["DEPTH"])
                if "IR" in last:
                    cv2.imwrite(str(out / "ir.png"), last["IR"])
                (out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
                print("saved", out)
    finally:
        try:
            sock.close()
        except OSError:
            pass
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
