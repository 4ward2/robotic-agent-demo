"""Threaded frame sources for the local vision demo.

* ``CameraStream``        a webcam through OpenCV (``RA_VISION_CAMERA=0``, ``1``, ...)
* ``ServiceCameraStream`` colour frames from the RGB-D camera service, real or
  replay (``RA_VISION_CAMERA=service``); see robot_agent.camera
* ``open_camera(spec)``   picks one from a spec string
"""

from __future__ import annotations

import threading
import time

import cv2


class CameraStream:
    """Continuously read frames from a camera in a background thread."""

    def __init__(
        self,
        index: int = 0,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
    ) -> None:
        self.index = index
        self.requested_width = width
        self.requested_height = height
        self.requested_fps = fps

        self.actual_width = 0
        self.actual_height = 0
        self.actual_fps = 0.0

        self.error: str | None = None
        self._cap: cv2.VideoCapture | None = None
        self._frame = None
        self._lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self) -> bool:
        self._cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)
        if not self._cap.isOpened():
            self._cap.release()
            self._cap = cv2.VideoCapture(self.index)
        if not self._cap.isOpened():
            self._cap.release()
            self._cap = None
            self.error = f"cannot open camera index={self.index} / 无法打开摄像头"
            return False

        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.requested_width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.requested_height)
        self._cap.set(cv2.CAP_PROP_FPS, self.requested_fps)
        self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        self.actual_width = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.actual_height = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.actual_fps = float(self._cap.get(cv2.CAP_PROP_FPS))

        self._running = True
        self._thread = threading.Thread(target=self._loop, name="camera", daemon=True)
        self._thread.start()
        return True

    def _loop(self) -> None:
        failures = 0
        while self._running:
            if self._cap is None:
                break
            ok, frame = self._cap.read()
            if not ok or frame is None:
                failures += 1
                time.sleep(0.02)
                if failures == 30:
                    self.error = "camera read failed (busy?) / 摄像头读取失败（可能被其他程序占用）"
                continue
            failures = 0
            self.error = None
            with self._lock:
                self._frame = frame

    def read(self):
        """Return a copy of the latest BGR frame, or None."""
        with self._lock:
            if self._frame is None:
                return None
            return self._frame.copy()

    def info(self) -> dict:
        return {
            "index": self.index,
            "width": self.actual_width,
            "height": self.actual_height,
            "fps": round(self.actual_fps, 1),
            "error": self.error,
        }

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        with self._lock:
            self._frame = None


class ServiceCameraStream:
    """Read colour frames from the NRC1 camera service in a background thread.

    Same interface as :class:`CameraStream`; reconnects if the service restarts.
    """

    def __init__(self, host: str | None = None, port: int | None = None) -> None:
        from robot_agent import config

        self.host = host or config.camera_host()
        self.port = int(port or config.camera_port())
        self.index = f"service {self.host}:{self.port}"
        self.actual_width = 0
        self.actual_height = 0
        self.actual_fps = 0.0
        self.error: str | None = None
        self._frame = None
        self._lock = threading.Lock()
        self._running = False
        self._thread: threading.Thread | None = None

    def start(self) -> bool:
        from robot_agent.camera.client import CameraStream as _Stream

        try:
            stream = _Stream(self.host, self.port)
        except OSError as exc:
            self.error = f"camera service not reachable at {self.host}:{self.port}: {exc}"
            return False
        for s in stream.meta.get("streams", []):
            if s.get("name") == "COLOR":
                self.actual_width = int(s.get("width") or 0)
                self.actual_height = int(s.get("height") or 0)
                self.actual_fps = float(s.get("fps") or 0.0)
        self._running = True
        self._thread = threading.Thread(target=self._loop, args=(stream,), name="camera", daemon=True)
        self._thread.start()
        return True

    def _loop(self, stream) -> None:
        from robot_agent.camera.client import CameraStream as _Stream

        while self._running:
            try:
                if stream is None:
                    stream = _Stream(self.host, self.port)
                frame = stream.read()
                if frame is None:
                    raise OSError("camera service closed the connection")
                if frame["color"] is not None:
                    self.error = None
                    with self._lock:
                        self._frame = frame["color"]
            except OSError as exc:
                self.error = str(exc)
                if stream is not None:
                    stream.close()
                stream = None
                time.sleep(1.0)
        if stream is not None:
            stream.close()

    def read(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def info(self) -> dict:
        return {
            "index": self.index,
            "width": self.actual_width,
            "height": self.actual_height,
            "fps": round(self.actual_fps, 1),
            "error": self.error,
        }

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        with self._lock:
            self._frame = None


def open_camera(spec: str | int = 0, width: int = 1280, height: int = 720):
    """``"service"`` -> camera service; an integer (or digit string) -> webcam index."""
    text = str(spec).strip().lower()
    if text in ("service", "rgbd", "orbbec", "replay"):
        return ServiceCameraStream()
    return CameraStream(int(text or 0), width, height)
