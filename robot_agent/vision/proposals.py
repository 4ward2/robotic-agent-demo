"""Class-agnostic object proposals via FastSAM.

FastSAM is used as an adaptive sliding window: instead of a fixed grid, it
returns masks/boxes for everything object-like in the frame. The DINO memory
then decides which proposal (if any) is a known object.
"""

from __future__ import annotations

import threading

import cv2
import numpy as np


class FastSAMProposer:
    def __init__(
        self,
        model_path: str,
        device: str | int = 0,
        imgsz: int = 640,
        conf: float = 0.35,
        iou: float = 0.9,
        max_det: int = 40,
        max_boxes: int = 20,
    ) -> None:
        self.model_path = str(model_path)
        self.device = device
        self.imgsz = imgsz
        self.conf = conf
        self.iou = iou
        self.max_det = max_det
        self.max_boxes = max_boxes
        self._model = None
        self._lock = threading.Lock()

    def _load(self):
        from ultralytics import FastSAM

        self._model = FastSAM(self.model_path)

    @staticmethod
    def _iou(a, b) -> float:
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        x0, y0 = max(ax, bx), max(ay, by)
        x1, y1 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
        inter = max(0, x1 - x0) * max(0, y1 - y0)
        return inter / (aw * ah + bw * bh - inter + 1e-9)

    def propose(self, frame: np.ndarray) -> list[tuple[int, int, int, int]]:
        if frame is None or frame.size == 0:
            return []
        with self._lock:
            if self._model is None:
                self._load()
            try:
                results = self._model(
                    frame,
                    device=self.device,
                    retina_masks=True,
                    imgsz=self.imgsz,
                    conf=self.conf,
                    iou=self.iou,
                    max_det=self.max_det,
                    verbose=False,
                )
            except TypeError:
                # Older Ultralytics versions may not accept max_det here.
                results = self._model(
                    frame,
                    device=self.device,
                    retina_masks=True,
                    imgsz=self.imgsz,
                    conf=self.conf,
                    iou=self.iou,
                    verbose=False,
                )

        if not results or results[0].boxes is None:
            return []
        xyxy = results[0].boxes.xyxy.detach().cpu().numpy()
        confs = results[0].boxes.conf.detach().cpu().numpy()
        h_frame, w_frame = frame.shape[:2]
        frame_area = float(h_frame * w_frame)

        boxes = []
        for box, score in zip(xyxy, confs):
            x0, y0, x1, y1 = [float(v) for v in box]
            w, h = x1 - x0, y1 - y0
            if w < 20 or h < 20:
                continue
            area = (w * h) / frame_area
            if area < 0.001 or area > 0.55:
                continue
            if not (0.20 < w / max(1.0, h) < 5.0):
                continue
            x = int(round(max(0, min(w_frame - 1, x0))))
            y = int(round(max(0, min(h_frame - 1, y0))))
            bw = int(round(min(w_frame - x, w)))
            bh = int(round(min(h_frame - y, h)))
            if bw < 20 or bh < 20:
                continue
            boxes.append((float(score), (x, y, bw, bh)))

        boxes.sort(key=lambda item: item[0], reverse=True)
        out = []
        for _, box in boxes:
            if any(self._iou(box, kept) > 0.80 for kept in out):
                continue
            out.append(box)
            if len(out) >= self.max_boxes:
                break
        return out
