"""Model-free object mask/area measurement.

Enrollment: GrabCut + contour -> reference mask, area, normalized contour.
Runtime: GrabCut (classical) inside the tracker ROI, run by a background
worker. The box is only a region proposal; the area/likelihood uses the
mask, not the box edges. No deep model is involved.
"""

from __future__ import annotations

import threading
from dataclasses import dataclass

import cv2
import numpy as np

from .segmenter import mask_bbox, segment_box


@dataclass
class ReferenceMask:
    mask: np.ndarray
    area: int
    bbox: tuple[int, int, int, int]
    contour: np.ndarray  # normalized to bbox, Nx1x2 float32


@dataclass
class MaskResult:
    area: int
    bbox: tuple[int, int, int, int] | None
    mask: np.ndarray
    shape_score: float


def _largest_contour(mask: np.ndarray):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    return max(contours, key=cv2.contourArea)


def _normalized_contour(mask: np.ndarray) -> np.ndarray:
    contour = _largest_contour(mask)
    if contour is None or len(contour) < 5:
        return np.zeros((0, 1, 2), dtype=np.float32)
    x, y, w, h = cv2.boundingRect(contour)
    if w <= 0 or h <= 0:
        return np.zeros((0, 1, 2), dtype=np.float32)
    pts = contour.reshape(-1, 2).astype(np.float32)
    pts[:, 0] = (pts[:, 0] - x) / w
    pts[:, 1] = (pts[:, 1] - y) / h
    return pts.reshape(-1, 1, 2)


def build_reference(
    frame: np.ndarray,
    box,
    margin: float = 0.06,
    max_side: int = 160,
    iters: int = 1,
) -> ReferenceMask:
    mask = segment_box(frame, box, margin=margin, max_side=max_side, iters=iters)
    contour = _largest_contour(mask)
    if contour is not None:
        clean = np.zeros_like(mask)
        cv2.drawContours(clean, [contour], -1, 255, -1)
        mask = clean
    area = int((mask > 0).sum())
    bbox = mask_bbox(mask) or tuple(int(v) for v in box)
    return ReferenceMask(
        mask=mask,
        area=max(1, area),
        bbox=bbox,
        contour=_normalized_contour(mask),
    )


class MaskTracker:
    """Measure actual mask area with classical GrabCut."""

    def __init__(
        self,
        frame: np.ndarray,
        box,
        measure_every: int = 3,
        margin: float = 0.06,
        max_side: int = 160,
    ) -> None:
        self.ref = build_reference(
            frame, box, margin=margin, max_side=max_side, iters=1
        )
        self.mask = self.ref.mask.copy()
        self.last_bbox = self.ref.bbox
        self.last_area = self.ref.area
        self.last_shape = 1.0
        self.measure_every = max(1, int(measure_every))
        # A tight tracker box clips the object at its edges; a small margin
        # lets GrabCut see the whole silhouette. 0.02 was too tight on the
        # live camera, 0.15 starts swallowing background.
        self.margin = float(margin)
        self.max_side = max(64, int(max_side))
        self.tick = 0

    def _shape_score(self, mask: np.ndarray) -> float:
        if self.ref.contour.size == 0:
            return 1.0
        contour = _largest_contour(mask)
        if contour is None or len(contour) < 5:
            return 0.0
        x, y, w, h = cv2.boundingRect(contour)
        if w <= 0 or h <= 0:
            return 0.0
        pts = contour.reshape(-1, 2).astype(np.float32)
        pts[:, 0] = (pts[:, 0] - x) / w
        pts[:, 1] = (pts[:, 1] - y) / h
        dist = cv2.matchShapes(
            self.ref.contour, pts.reshape(-1, 1, 2), cv2.CONTOURS_MATCH_I1, 0
        )
        return float(1.0 / (1.0 + 8.0 * dist))

    def update(self, frame: np.ndarray, roi_box) -> MaskResult:
        self.tick += 1
        if self.tick % self.measure_every != 0:
            return MaskResult(
                area=self.last_area,
                bbox=self.last_bbox,
                mask=self.mask,
                shape_score=self.last_shape,
            )

        box = roi_box or self.last_bbox
        mask = segment_box(
            frame, box, margin=self.margin, max_side=self.max_side, iters=1
        )
        area = int((mask > 0).sum())

        # A tiny region means the object is gone; keep it as 0 so the
        # likelihood can collapse to absent. A huge region is still a real
        # measurement (too close), so keep it.
        if area < 0.02 * self.ref.area:
            self.mask = mask
            self.last_area = area
            self.last_bbox = None
            self.last_shape = 0.0
            return MaskResult(area=area, bbox=None, mask=mask, shape_score=0.0)

        bbox = mask_bbox(mask) or tuple(int(v) for v in box)
        shape = self._shape_score(mask)
        self.mask = mask
        self.last_bbox = bbox
        self.last_area = area
        self.last_shape = shape
        return MaskResult(area=area, bbox=bbox, mask=mask, shape_score=shape)


class MaskWorker:
    """Run GrabCut off the tracking thread and publish the newest result.

    The main loop only submits the current frame/box and reads the latest
    mask; a 60-80 ms GrabCut no longer stalls CSRT or the MJPEG stream.
    """

    def __init__(self, frame: np.ndarray, box, **kwargs) -> None:
        # The worker runs every request at its own pace; measure every time
        # instead of skipping frames (the main loop never waits for it).
        kwargs.setdefault("measure_every", 1)
        self._tracker = MaskTracker(frame, box, **kwargs)
        self.ref_area = self._tracker.ref.area
        self._calibrated = False
        self._lock = threading.Lock()
        self._request = None
        self._result = MaskResult(
            area=self._tracker.last_area,
            bbox=self._tracker.last_bbox,
            mask=self._tracker.mask,
            shape_score=1.0,
        )
        self._event = threading.Event()
        self._running = True
        self._thread = threading.Thread(
            target=self._loop, name="mask-worker", daemon=True
        )
        self._thread.start()

    @property
    def mask(self) -> np.ndarray:
        with self._lock:
            return self._result.mask

    def submit(self, frame: np.ndarray, box) -> None:
        with self._lock:
            self._request = (frame, tuple(int(v) for v in box))
        self._event.set()

    def latest(self) -> MaskResult:
        with self._lock:
            return self._result

    def _loop(self) -> None:
        while self._running:
            if not self._event.wait(timeout=0.05):
                continue
            self._event.clear()
            with self._lock:
                request = self._request
                self._request = None
            if request is None:
                continue
            frame, box = request
            try:
                result = self._tracker.update(frame, box)
            except Exception:
                result = MaskResult(0, None, self._tracker.mask, 0.0)
            with self._lock:
                self._result = result
                # Calibrate the presence baseline to the first real runtime
                # measurement (same frame/box/params as the tracking loop).
                if (
                    not self._calibrated
                    and result.area > 0
                    and 0.2 * self._tracker.ref.area
                    <= result.area
                    <= 3.0 * self._tracker.ref.area
                ):
                    self.ref_area = int(result.area)
                    self._calibrated = True

    def stop(self) -> None:
        self._running = False
        self._event.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
