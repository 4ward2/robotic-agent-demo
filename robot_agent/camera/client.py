"""Small client helpers for the camera service (real or replay).

    from robot_agent.camera.client import grab
    color_bgr, depth_mm = grab()            # uses RA_CAMERA_HOST / RA_CAMERA_PORT

``CameraStream`` keeps one connection open for continuous reading.
Colour images are returned as BGR ``uint8`` (OpenCV convention), depth as
``uint16`` millimetres aligned to colour when the service reports
``depth_aligned_to_color``.
"""

from __future__ import annotations

import socket
from typing import Any

import numpy as np

from robot_agent import config
from robot_agent.camera.protocol import (
    FMT_GRAY8,
    FMT_JPEG,
    FMT_RGB24,
    FMT_U16,
    FMT_U16_MM,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FramePacket,
    FrameReader,
    StreamPacket,
)


def _decode_jpeg_bgr(payload: bytes) -> np.ndarray | None:
    try:
        import cv2

        return cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
    except ImportError:
        from io import BytesIO

        from PIL import Image

        rgb = np.asarray(Image.open(BytesIO(payload)).convert("RGB"))
        return np.ascontiguousarray(rgb[:, :, ::-1])


def decode_stream(s: StreamPacket) -> np.ndarray | None:
    """Decode one stream packet into a numpy image (colour as BGR)."""
    if s.fmt == FMT_JPEG:
        return _decode_jpeg_bgr(s.payload)
    if s.fmt == FMT_RGB24:
        rgb = np.frombuffer(s.payload, np.uint8).reshape(s.height, s.width, 3)
        return np.ascontiguousarray(rgb[:, :, ::-1])
    if s.fmt in (FMT_U16_MM, FMT_U16):
        return np.frombuffer(s.payload, np.uint16).reshape(s.height, s.width).copy()
    if s.fmt == FMT_GRAY8:
        return np.frombuffer(s.payload, np.uint8).reshape(s.height, s.width).copy()
    return None


def decode_frame(frame: FramePacket) -> dict[str, Any]:
    """Return ``{"seq", "ts_ns", "color", "depth", "ir"}`` (missing streams are None)."""
    out: dict[str, Any] = {"seq": frame.seq, "ts_ns": frame.ts_ns, "color": None, "depth": None, "ir": None}
    names = {SID_COLOR: "color", SID_DEPTH: "depth", SID_IR: "ir"}
    for s in frame.streams:
        name = names.get(s.sid)
        if name:
            out[name] = decode_stream(s)
    return out


class CameraStream:
    """A persistent connection to the camera service."""

    def __init__(self, host: str | None = None, port: int | None = None, timeout: float = 5.0):
        self.host = host or config.camera_host()
        self.port = int(port or config.camera_port())
        self.sock = socket.create_connection((self.host, self.port), timeout=timeout)
        self.reader = FrameReader(self.sock)
        self.meta: dict[str, Any] = self.reader.read_meta()

    def read(self) -> dict[str, Any] | None:
        frame = self.reader.read_frame()
        return decode_frame(frame) if frame is not None else None

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def __enter__(self) -> "CameraStream":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def grab(host: str | None = None, port: int | None = None, tries: int = 4):
    """Connect, return the first frame with colour as ``(color_bgr, depth_mm)``.

    Returns ``(None, None)`` if no colour frame arrived within ``tries`` frames.
    """
    with CameraStream(host, port) as cam:
        for _ in range(tries):
            frame = cam.read()
            if frame is None:
                break
            if frame["color"] is not None:
                return frame["color"], frame["depth"]
    return None, None


def read_meta(host: str | None = None, port: int | None = None) -> dict[str, Any]:
    """Return the service metadata line (streams, intrinsics, rotation)."""
    with CameraStream(host, port) as cam:
        return cam.meta
