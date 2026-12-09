"""Low-rate SAM 2.1 anchor for the can_track CSRT tracker.

SAM is promptable but expensive on CPU (~1.5 s/frame at 640).  This worker runs
it in a background thread and only uses the result as an anchor; CSRT tracks at
camera rate between anchors.  The anchor validates the object by mask score,
fill and area/aspect similarity, which rejects a thin window frame even when
CSRT drifts onto it.

Usage (from can_track):
    sam = SamAnchor(model_path, device="cpu", imgsz=640, min_score=0.70)
    sam.submit(frame, box)
    res = sam.latest()
    if res is not None and sam.validate(res):
        ...
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass
class SamResult:
    seq: int
    timestamp: float
    bbox: tuple[int, int, int, int]
    score: float
    area: int
    fill: float
    aspect: float
    mask: np.ndarray | None = None


class SamAnchor:
    def __init__(
        self,
        model_path: str | Path,
        device: str = "cpu",
        imgsz: int = 640,
        min_score: float = 0.70,
        area_min_ratio: float = 0.35,
        area_max_ratio: float = 2.5,
        aspect_min_ratio: float = 0.45,
        aspect_max_ratio: float = 2.2,
        min_fill: float = 0.30,
    ) -> None:
        self.model_path = str(model_path)
        self.device = str(device)
        self.imgsz = int(imgsz)
        self.min_score = float(min_score)
        self.area_min_ratio = float(area_min_ratio)
        self.area_max_ratio = float(area_max_ratio)
        self.aspect_min_ratio = float(aspect_min_ratio)
        self.aspect_max_ratio = float(aspect_max_ratio)
        self.min_fill = float(min_fill)
        self._model = None
        self._lock = threading.Lock()
        self._request = None
        self._event = threading.Event()
        self._result: SamResult | None = None
        self._reference: tuple[int, float] | None = None
        self._seq = 0
        self._running = True
        self._thread = threading.Thread(
            target=self._loop, name="sam-anchor", daemon=True
        )
        self._thread.start()

    def _load(self):
        if self._model is None:
            from ultralytics import SAM

            self._model = SAM(self.model_path)
        return self._model

    def submit(self, frame, box) -> None:
        if frame is None or box is None:
            return
        with self._lock:
            self._request = (
                frame.copy(),
                tuple(int(round(v)) for v in box[:4]),
                time.time(),
            )
        self._event.set()

    def latest(self) -> SamResult | None:
        with self._lock:
            return self._result

    def reference(self):
        with self._lock:
            return self._reference

    def validate(self, result: SamResult | None) -> bool:
        if result is None:
            return False
        if result.score < self.min_score:
            return False
        if result.fill < self.min_fill:
            return False
        with self._lock:
            ref = self._reference
            if ref is None:
                if result.score >= 0.80 and result.fill >= 0.40:
                    self._reference = (int(result.area), float(result.aspect))
                    return True
                return False
        area0, aspect0 = ref
        area_ratio = float(result.area) / max(1.0, float(area0))
        if not (self.area_min_ratio <= area_ratio <= self.area_max_ratio):
            return False
        aspect_ratio = float(result.aspect) / max(1e-6, float(aspect0))
        if not (self.aspect_min_ratio <= aspect_ratio <= self.aspect_max_ratio):
            return False
        return True

    def _loop(self) -> None:
        while self._running:
            if not self._event.wait(0.10):
                continue
            self._event.clear()
            with self._lock:
                request = self._request
                self._request = None
            if request is None:
                continue
            frame, box, _t = request
            result = None
            try:
                model = self._load()
                x, y, w, h = box
                x2 = min(frame.shape[1] - 1, x + w)
                y2 = min(frame.shape[0] - 1, y + h)
                prediction = model.predict(
                    source=frame,
                    bboxes=[[x, y, x2, y2]],
                    device=self.device,
                    imgsz=self.imgsz,
                    verbose=False,
                )
                item = prediction[0]
                if item.masks is not None and len(item.masks.data):
                    mask = (
                        item.masks.data[0].cpu().numpy() > 0.5
                    ).astype(np.uint8)
                    ys, xs = np.where(mask > 0)
                    if len(xs) > 0:
                        bx, by, bw, bh = cv2.boundingRect(mask)
                        area = int(mask.sum())
                        score = (
                            float(item.boxes.conf[0])
                            if item.boxes is not None
                            else 0.0
                        )
                        result = SamResult(
                            seq=0,
                            timestamp=time.time(),
                            bbox=(int(bx), int(by), int(bw), int(bh)),
                            score=score,
                            area=area,
                            fill=area / max(1, bw * bh),
                            aspect=bw / max(1, bh),
                            mask=mask,
                        )
            except Exception as exc:  # noqa: BLE001 - worker must not die
                print(f"sam anchor error: {type(exc).__name__}: {exc}")
                result = None
            with self._lock:
                if result is not None:
                    self._seq += 1
                    result.seq = self._seq
                self._result = result

    def stop(self) -> None:
        self._running = False
        self._event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
