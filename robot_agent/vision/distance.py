"""Visible-light distance estimation.

Two independent cues:
  - pinhole: Z = f * real_height / box_height (known object size)
  - monocular metric depth: Depth Anything V2 Metric Indoor (meters)

They are fused and smoothed. Neither needs a depth sensor.
"""

from __future__ import annotations

import threading

import cv2
import numpy as np
import torch


def pinhole_distance(focal_px: float, real_height_m: float, box_h_px: float) -> float | None:
    if focal_px <= 0 or real_height_m <= 0 or box_h_px <= 0:
        return None
    return float(focal_px * real_height_m / box_h_px)


def fuse_distance(
    z_pinhole: float | None,
    z_depth: float | None,
    prev: float | None = None,
) -> float | None:
    values = [v for v in (z_pinhole, z_depth) if v is not None and 0.05 < v < 20.0]
    if not values:
        return None
    z = float(np.median(values))
    if prev is not None and prev > 0:
        z = 0.70 * prev + 0.30 * z
    return round(float(np.clip(z, 0.05, 20.0)), 3)


class MetricDepthEstimator:
    """Depth Anything V2 Metric Indoor Small, lazy-loaded."""

    def __init__(self, model_path: str, device: str | None = None) -> None:
        self.model_path = str(model_path)
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self._processor = None
        self._model = None
        self._failed = False
        self._lock = threading.Lock()

    def _load(self) -> bool:
        if self._model is not None:
            return True
        if self._failed:
            return False
        try:
            from transformers import AutoImageProcessor, AutoModelForDepthEstimation

            self._processor = AutoImageProcessor.from_pretrained(self.model_path)
            self._model = (
                AutoModelForDepthEstimation.from_pretrained(self.model_path)
                .eval()
                .to(self.device)
            )
            return True
        except Exception:
            self._failed = True
            self._model = None
            self._processor = None
            return False

    def warmup(self) -> bool:
        with self._lock:
            return self._load()

    def estimate(self, frame_bgr: np.ndarray, box) -> float | None:
        if frame_bgr is None or frame_bgr.size == 0:
            return None
        with self._lock:
            if not self._load():
                return None
            try:
                from PIL import Image

                rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
                image = Image.fromarray(rgb)
                inputs = self._processor(images=image, return_tensors="pt").to(self.device)
                with torch.inference_mode():
                    with torch.autocast(
                        device_type="cuda",
                        dtype=torch.float16,
                        enabled=self.device == "cuda",
                    ):
                        outputs = self._model(**inputs)
                    depth = outputs.predicted_depth
                depth = torch.nn.functional.interpolate(
                    depth.unsqueeze(1),
                    size=frame_bgr.shape[:2],
                    mode="bicubic",
                    align_corners=False,
                )[0, 0].float().cpu().numpy()
            except Exception:
                return None

        h_frame, w_frame = frame_bgr.shape[:2]
        x, y, w, h = [int(round(v)) for v in box]
        x0 = max(0, x + int(w * 0.15))
        x1 = min(w_frame, x + int(w * 0.85))
        y0 = max(0, y + int(h * 0.15))
        y1 = min(h_frame, y + int(h * 0.85))
        if x1 <= x0 or y1 <= y0:
            return None
        region = depth[y0:y1, x0:x1]
        region = region[np.isfinite(region)]
        if region.size == 0:
            return None
        value = float(np.median(region))
        return value if 0.05 < value < 20.0 else None
