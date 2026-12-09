"""Camera service without a camera.

Serves the exact NRC1 TCP protocol of ``capture_service`` (see
docs/camera-protocol.md), so every client — preview, MCP server, object
tracking, calibration tools, the Bevy app — works on a laptop with no
hardware.

Sources:

* ``--dir RECORDING``: a folder written by
  ``python -m robot_agent.camera.capture_service --record RECORDING``
  (``meta.json`` + ``meta.jsonl`` + ``color/*.jpg``, ``depth/*.png``,
  ``ir/*.png``).  Frames loop forever.  Needs OpenCV or Pillow to read images.
* default: synthetic scene — a tilted table plane in depth, a green box
  standing on it that slowly moves, a colour gradient background and a
  matching IR image.  Needs only numpy.

Examples:
    python -m robot_agent.camera.replay_service
    python -m robot_agent.camera.replay_service --fps 15 --port 7777
    python -m robot_agent.camera.replay_service --dir recordings/run1
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import socket
import sys
import threading
import time
from pathlib import Path
from typing import Iterator

import numpy as np

from robot_agent import config
from robot_agent.camera.protocol import (
    FMT_JPEG,
    FMT_RGB24,
    FMT_U16,
    FMT_U16_MM,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FramePacket,
    StreamPacket,
    meta_line,
)

# A plausible DC1-like pinhole model for the synthetic scene (colour 640x480).
SYNTH_W, SYNTH_H = 640, 480
SYNTH_FX = SYNTH_FY = 520.0


def synthetic_meta(width: int, height: int, fps: float, jpeg: bool) -> dict:
    fx = SYNTH_FX * width / SYNTH_W
    fy = SYNTH_FY * height / SYNTH_H
    intr = {"fx": fx, "fy": fy, "cx": width / 2.0, "cy": height / 2.0, "width": width, "height": height}
    zero = {n: 0.0 for n in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")}
    streams = [
        {"id": SID_DEPTH, "name": "DEPTH", "format": "U16_MM", "width": width, "height": height, "fps": fps},
        {"id": SID_IR, "name": "IR", "format": "U16", "width": width, "height": height, "fps": fps},
        {"id": SID_COLOR, "name": "COLOR", "format": "JPEG" if jpeg else "RGB24",
         "width": width, "height": height, "fps": fps},
    ]
    return {
        "magic": "NERO-CAM",
        "version": 1,
        "created_ns": time.time_ns(),
        "source": "synthetic",
        "depth_aligned_to_color": True,
        "depth_units": "millimetre",
        "rotation_deg": {"depth": 0, "ir": 0},
        "streams": streams,
        "intrinsics": {
            "depth_intrinsic": dict(intr),
            "color_intrinsic": dict(intr),
            "depth_distortion": dict(zero),
            "color_distortion": dict(zero),
            "depth_to_color": {"rot": [1, 0, 0, 0, 1, 0, 0, 0, 1], "trans": [0.0, 0.0, 0.0]},
            "is_mirrored": False,
        },
    }


class SyntheticScene:
    """Table plane + one moving green box (a stand-in for the tracked can), rendered as colour (RGB), depth (mm) and IR."""

    def __init__(self, width: int = SYNTH_W, height: int = SYNTH_H, box_rgb=(40, 190, 70)):
        self.w, self.h = width, height
        self.box_rgb = np.array(box_rgb, np.uint8)
        v, u = np.mgrid[0:height, 0:width].astype(np.float32)
        self.u, self.v = u, v
        # Table: ~650 mm at the top of the image rising to ~450 mm at the bottom
        # (camera looking down and forward at a table).
        self.table_mm = (650.0 - 200.0 * (v / max(1, height - 1))).astype(np.float32)
        grad_r = (60 + 80 * u / width).astype(np.uint8)
        grad_g = (90 + 60 * v / height).astype(np.uint8)
        grad_b = np.full_like(grad_r, 120)
        self.background = np.dstack([grad_r, grad_g, grad_b])

    def box_rect(self, t: float) -> tuple[int, int, int, int]:
        bw, bh = self.w // 8, self.h // 5
        cx = self.w / 2 + self.w * 0.25 * math.sin(t * 0.6)
        cy = self.h * 0.55 + self.h * 0.08 * math.sin(t * 0.9)
        x0 = int(cx - bw / 2)
        y0 = int(cy - bh / 2)
        return x0, y0, bw, bh

    def render(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        color = self.background.copy()
        depth = self.table_mm.copy()
        x0, y0, bw, bh = self.box_rect(t)
        xs = slice(max(0, x0), min(self.w, x0 + bw))
        ys = slice(max(0, y0), min(self.h, y0 + bh))
        color[ys, xs] = self.box_rgb
        # Box top face is 80 mm closer to the camera than the table under it.
        depth[ys, xs] = depth[ys, xs] - 80.0
        rng = np.random.default_rng(int(t * 1000) & 0xFFFFFFFF)
        depth = depth + rng.normal(0.0, 1.5, depth.shape).astype(np.float32)
        depth_u16 = np.clip(depth, 0, 65535).astype(np.uint16)
        ir = (color.mean(axis=2) * 4.0).astype(np.uint16)
        return color, depth_u16, ir


def _encode_jpeg_from_rgb(rgb: np.ndarray, quality: int) -> bytes:
    try:
        import cv2

        ok, buf = cv2.imencode(".jpg", rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, quality])
        if not ok:
            raise RuntimeError("JPEG encode failed")
        return buf.tobytes()
    except ImportError:
        from io import BytesIO

        from PIL import Image

        out = BytesIO()
        Image.fromarray(rgb).save(out, format="JPEG", quality=quality)
        return out.getvalue()


def _read_image(path: Path, unchanged: bool) -> np.ndarray:
    """Read colour as RGB uint8, or 16-bit PNG unchanged."""
    try:
        import cv2

        img = cv2.imread(str(path), cv2.IMREAD_UNCHANGED if unchanged else cv2.IMREAD_COLOR)
        if img is None:
            raise FileNotFoundError(path)
        return img if unchanged else img[:, :, ::-1]
    except ImportError:
        from PIL import Image

        im = Image.open(path)
        return np.asarray(im) if unchanged else np.asarray(im.convert("RGB"))


def pack_rgbd(seq: int, color_rgb: np.ndarray | None, depth: np.ndarray | None,
              ir: np.ndarray | None, jpeg_quality: int) -> FramePacket:
    streams = []
    if depth is not None:
        d = np.ascontiguousarray(depth, dtype=np.uint16)
        streams.append(StreamPacket(SID_DEPTH, FMT_U16_MM, d.shape[1], d.shape[0], d.tobytes()))
    if ir is not None:
        i = np.ascontiguousarray(ir, dtype=np.uint16)
        streams.append(StreamPacket(SID_IR, FMT_U16, i.shape[1], i.shape[0], i.tobytes()))
    if color_rgb is not None:
        c = np.ascontiguousarray(color_rgb, dtype=np.uint8)
        if jpeg_quality > 0:
            streams.append(StreamPacket(SID_COLOR, FMT_JPEG, c.shape[1], c.shape[0],
                                        _encode_jpeg_from_rgb(c, jpeg_quality)))
        else:
            streams.append(StreamPacket(SID_COLOR, FMT_RGB24, c.shape[1], c.shape[0], c.tobytes()))
    return FramePacket(seq, time.time_ns(), tuple(streams))


class RecordingSource:
    """Loop over a capture_service recording."""

    def __init__(self, root: Path):
        self.root = Path(root)
        index = self.root / "meta.jsonl"
        if not index.is_file():
            raise FileNotFoundError(f"{index} not found (expected a capture_service --record folder)")
        self.entries = [json.loads(line) for line in index.read_text(encoding="utf-8").splitlines() if line.strip()]
        if not self.entries:
            raise ValueError(f"{index} has no frames")
        meta_path = self.root / "meta.json"
        self.meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else None

    def frames(self) -> Iterator[tuple[np.ndarray | None, np.ndarray | None, np.ndarray | None]]:
        while True:
            for entry in self.entries:
                color = _read_image(self.root / entry["COLOR"], False) if "COLOR" in entry else None
                depth = _read_image(self.root / entry["DEPTH"], True) if "DEPTH" in entry else None
                ir = _read_image(self.root / entry["IR"], True) if "IR" in entry else None
                yield color, depth, ir

    def build_meta(self, fps: float, jpeg: bool) -> dict:
        color, depth, _ir = next(self.frames())
        ref = color if color is not None else depth
        h, w = ref.shape[:2]
        meta = synthetic_meta(w, h, fps, jpeg)
        if self.meta:
            meta.update({k: v for k, v in self.meta.items() if k not in ("streams", "created_ns")})
            for s in meta["streams"]:
                if s["id"] == SID_COLOR:
                    s["format"] = "JPEG" if jpeg else "RGB24"
        meta["source"] = f"replay:{self.root.name}"
        meta["created_ns"] = time.time_ns()
        return meta


class _Client(threading.Thread):
    def __init__(self, server: "ReplayService", sock: socket.socket):
        super().__init__(daemon=True)
        self.server = server
        self.sock = sock
        self.q: queue.Queue[bytes] = queue.Queue(maxsize=2)

    def offer(self, wire: bytes) -> None:
        try:
            self.q.put_nowait(wire)
        except queue.Full:
            try:
                self.q.get_nowait()
            except queue.Empty:
                pass
            try:
                self.q.put_nowait(wire)
            except queue.Full:
                pass

    def run(self) -> None:
        try:
            self.sock.settimeout(5.0)
            self.sock.sendall(self.server.meta_bytes)
            while not self.server.stop_event.is_set():
                try:
                    wire = self.q.get(timeout=0.5)
                except queue.Empty:
                    continue
                self.sock.sendall(wire)
        except OSError:
            pass
        finally:
            try:
                self.sock.close()
            except OSError:
                pass
            self.server.remove(self)


class ReplayService:
    def __init__(self, bind: str, port: int, fps: float, jpeg_quality: int, source_dir: str | None,
                 width: int = SYNTH_W, height: int = SYNTH_H):
        self.bind, self.port, self.fps = bind, port, max(1.0, float(fps))
        self.jpeg_quality = int(jpeg_quality)
        self.stop_event = threading.Event()
        self.clients: list[_Client] = []
        self.lock = threading.Lock()
        self.server_sock: socket.socket | None = None
        if source_dir:
            self.recording: RecordingSource | None = RecordingSource(Path(source_dir))
            meta = self.recording.build_meta(self.fps, self.jpeg_quality > 0)
            self.scene = None
        else:
            self.recording = None
            self.scene = SyntheticScene(width, height)
            meta = synthetic_meta(width, height, self.fps, self.jpeg_quality > 0)
        self.meta = meta
        self.meta_bytes = meta_line(meta)

    def remove(self, client: _Client) -> None:
        with self.lock:
            if client in self.clients:
                self.clients.remove(client)

    def start(self) -> int:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.bind, self.port))
        srv.listen(8)
        srv.settimeout(0.5)
        self.server_sock = srv
        self.port = srv.getsockname()[1]
        threading.Thread(target=self._accept_loop, daemon=True).start()
        threading.Thread(target=self._frame_loop, daemon=True).start()
        return self.port

    def _accept_loop(self) -> None:
        assert self.server_sock is not None
        while not self.stop_event.is_set():
            try:
                sock, _addr = self.server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            client = _Client(self, sock)
            with self.lock:
                self.clients.append(client)
            client.start()

    def _frame_loop(self) -> None:
        period = 1.0 / self.fps
        frames = self.recording.frames() if self.recording else None
        t0 = time.monotonic()
        seq = 0
        next_t = t0
        while not self.stop_event.is_set():
            seq += 1
            if frames is not None:
                color, depth, ir = next(frames)
            else:
                color, depth, ir = self.scene.render(time.monotonic() - t0)
            with self.lock:
                clients = list(self.clients)
            if clients:
                wire = pack_rgbd(seq, color, depth, ir, self.jpeg_quality).pack()
                for c in clients:
                    c.offer(wire)
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                next_t = time.monotonic()

    def stop(self) -> None:
        self.stop_event.set()
        if self.server_sock is not None:
            try:
                self.server_sock.close()
            except OSError:
                pass


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Replay / synthetic camera service (NRC1 protocol)")
    ap.add_argument("--dir", default=None, help="capture_service --record folder to loop; omit for synthetic frames")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument("--fps", type=float, default=15.0)
    ap.add_argument("--jpeg-quality", type=int, default=0, help="0 = raw RGB24, 1..100 = JPEG colour")
    ap.add_argument("--width", type=int, default=SYNTH_W, help="synthetic frame width")
    ap.add_argument("--height", type=int, default=SYNTH_H, help="synthetic frame height")
    ap.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0 = forever)")
    ap.add_argument("--print-meta", action="store_true")
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    service = ReplayService(args.bind, args.port, args.fps, args.jpeg_quality, args.dir, args.width, args.height)
    port = service.start()
    if args.print_meta:
        print(json.dumps(service.meta, indent=2), flush=True)
    print(f"[replay] {service.meta.get('source')} camera on {args.bind}:{port} at {service.fps:g} fps", flush=True)
    try:
        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        while deadline is None or time.monotonic() < deadline:
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        service.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
