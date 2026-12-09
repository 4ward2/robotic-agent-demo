"""Short-term tracker + template-based re-detection."""

from __future__ import annotations

import cv2
import numpy as np


class KcfTracker:
    """KCF tracker on a downscaled frame, using (x, y, w, h) boxes.

    Tracking at 640 px wide keeps KCF around 4 ms on the laptop GPU/CPU
    instead of ~30-80 ms at 1280 px, while the returned box stays in the
    original frame coordinates.
    """

    def __init__(self, frame: np.ndarray, box, max_width: int = 640):
        self.ok = False
        self.scale = min(1.0, float(max_width) / float(frame.shape[1]))
        self.small_size = (
            max(16, int(round(frame.shape[1] * self.scale))),
            max(16, int(round(frame.shape[0] * self.scale))),
        )
        self._tracker = None
        try:
            small = cv2.resize(frame, self.small_size, interpolation=cv2.INTER_AREA)
            sbox = tuple(int(round(v * self.scale)) for v in box)
            self._tracker = cv2.TrackerKCF_create()
            self._tracker.init(small, sbox)
            self.ok = True
        except Exception:
            self._tracker = None

    def update(self, frame: np.ndarray):
        if not self.ok or self._tracker is None:
            return None
        try:
            small = cv2.resize(frame, self.small_size, interpolation=cv2.INTER_AREA)
            ok, box = self._tracker.update(small)
        except Exception:
            return None
        if not ok:
            return None
        x, y, w, h = [v / self.scale for v in box]
        x, y, w, h = int(round(x)), int(round(y)), int(round(w)), int(round(h))
        if w <= 4 or h <= 4:
            return None
        return (x, y, w, h)


class CsrtTracker:
    """CSRT tracker on a downscaled frame (more robust than KCF here).

    CSRT handles scale changes and mild rotation better; at 640 px wide it
    costs ~30 ms on this laptop, versus ~84 ms at full 1280 px.
    """

    def __init__(self, frame: np.ndarray, box, max_width: int = 640):
        self.ok = False
        # A target taller/wider than ~45% of the frame makes CSRT's search
        # window huge. 400 px keeps it at ~45 ms instead of ~100 ms.
        if (
            float(box[2]) > 0.45 * frame.shape[1]
            or float(box[3]) > 0.45 * frame.shape[0]
        ):
            max_width = min(int(max_width), 400)
        self.scale = min(1.0, float(max_width) / float(frame.shape[1]))
        self.small_size = (
            max(16, int(round(frame.shape[1] * self.scale))),
            max(16, int(round(frame.shape[0] * self.scale))),
        )
        self._tracker = None
        try:
            small = cv2.resize(frame, self.small_size, interpolation=cv2.INTER_AREA)
            sbox = tuple(int(round(v * self.scale)) for v in box)
            self._tracker = cv2.TrackerCSRT_create()
            self._tracker.init(small, sbox)
            self.ok = True
        except Exception:
            self._tracker = None

    def update(self, frame: np.ndarray):
        if not self.ok or self._tracker is None:
            return None
        try:
            small = cv2.resize(frame, self.small_size, interpolation=cv2.INTER_AREA)
            ok, box = self._tracker.update(small)
        except Exception:
            return None
        if not ok:
            return None
        x, y, w, h = [v / self.scale for v in box]
        x, y, w, h = int(round(x)), int(round(y)), int(round(w)), int(round(h))
        if w <= 4 or h <= 4:
            return None
        return (x, y, w, h)


def template_redetect(
    frame: np.ndarray,
    template: np.ndarray,
    last_box,
    search_scale: float = 3.0,
    scales=(0.80, 1.0, 1.25),
):
    """Search around `last_box` for `template`; return (score, box) or (0, None)."""
    if template is None or template.size == 0 or last_box is None:
        return 0.0, None

    h_frame, w_frame = frame.shape[:2]
    x, y, w, h = [int(round(v)) for v in last_box]
    if w <= 4 or h <= 4:
        return 0.0, None

    sw = max(w + 8, int(w * search_scale))
    sh = max(h + 8, int(h * search_scale))
    sx0 = max(0, x + w // 2 - sw // 2)
    sy0 = max(0, y + h // 2 - sh // 2)
    sx1 = min(w_frame, sx0 + sw)
    sy1 = min(h_frame, sy0 + sh)
    if sx1 - sx0 < 16 or sy1 - sy0 < 16:
        return 0.0, None

    search = frame[sy0:sy1, sx0:sx1]
    search_gray = cv2.cvtColor(search, cv2.COLOR_BGR2GRAY)
    tmpl_gray = cv2.cvtColor(template, cv2.COLOR_BGR2GRAY)

    best_score = 0.0
    best_box = None
    for scale in scales:
        tw = max(8, int(round(template.shape[1] * scale)))
        th = max(8, int(round(template.shape[0] * scale)))
        if tw >= search_gray.shape[1] or th >= search_gray.shape[0]:
            continue
        tmpl = cv2.resize(tmpl_gray, (tw, th), interpolation=cv2.INTER_AREA)
        if float(tmpl.std()) < 1e-3:
            continue
        res = cv2.matchTemplate(search_gray, tmpl, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)
        if max_val > best_score:
            best_score = float(max_val)
            best_box = (sx0 + int(max_loc[0]), sy0 + int(max_loc[1]), tw, th)
    return best_score, best_box
