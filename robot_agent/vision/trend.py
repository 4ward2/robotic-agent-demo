"""Relative near/far trend from apparent object scale.

No metric distance, no focal length, no depth model:
if the object mask area grows the object is approaching; if it shrinks it is
receding. A median split + hysteresis keeps segmentation jitter from
flickering.
"""

from __future__ import annotations

from collections import deque
from statistics import median


class AreaTrend:
    """Sliding-window mask-area trend.

    Area is normalised by frame area, so it is independent of image size.
    Growth over the window > threshold => approaching; < -threshold => receding.
    """

    def __init__(self, window: int = 8, threshold: float = 0.05) -> None:
        self.window = max(4, int(window))
        self.threshold = float(threshold)
        self.values: deque[float] = deque(maxlen=self.window)
        self.state = "stable"
        self.growth = 0.0
        self.area_ratio = 0.0

    def reset(self) -> None:
        self.values.clear()
        self.state = "stable"
        self.growth = 0.0
        self.area_ratio = 0.0

    def update_area(self, ratio: float) -> tuple[str, float, float]:
        ratio = max(0.0, float(ratio))
        self.values.append(ratio)
        self.area_ratio = ratio

        if len(self.values) < 4:
            return "stable", 0.0, ratio

        values = list(self.values)
        mid = len(values) // 2
        first = median(values[:mid])
        last = median(values[mid:])
        growth = (last - first) / max(1e-9, first)
        self.growth = growth

        if growth > self.threshold:
            self.state = "approaching"
        elif growth < -self.threshold:
            self.state = "receding"
        else:
            self.state = "stable"
        return self.state, growth, ratio

    def update(self, box, frame_shape) -> tuple[str, float, float]:
        h_frame, w_frame = frame_shape[:2]
        x, y, w, h = [float(v) for v in box]
        area = max(1.0, w * h)
        return self.update_area(area / float(max(1, w_frame * h_frame)))


class ScaleTrend:
    def __init__(
        self,
        alpha: float = 0.20,
        threshold: float = 0.035,
        confirm: int = 2,
    ) -> None:
        self.alpha = float(alpha)
        self.threshold = float(threshold)
        self.confirm = int(confirm)
        self.scale_ema: float | None = None
        self.up = 0
        self.down = 0
        self.state = "stable"

    def reset(self) -> None:
        self.scale_ema = None
        self.up = 0
        self.down = 0
        self.state = "stable"

    def update(self, box) -> tuple[str, float]:
        x, y, w, h = [float(v) for v in box]
        scale = max(1.0, (max(1.0, w) * max(1.0, h)) ** 0.5)
        if self.scale_ema is None:
            self.scale_ema = scale
            return "stable", 1.0

        ratio = scale / self.scale_ema
        self.scale_ema = (1.0 - self.alpha) * self.scale_ema + self.alpha * scale

        if ratio > 1.0 + self.threshold:
            self.up += 1
            self.down = 0
        elif ratio < 1.0 - self.threshold:
            self.down += 1
            self.up = 0
        else:
            self.up = max(0, self.up - 1)
            self.down = max(0, self.down - 1)

        if self.up >= self.confirm:
            self.state = "approaching"
        elif self.down >= self.confirm:
            self.state = "receding"
        else:
            self.state = "stable"
        return self.state, float(ratio)
