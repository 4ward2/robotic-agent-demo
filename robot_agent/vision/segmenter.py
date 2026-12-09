"""Box-prompted segmentation.

The first version uses GrabCut so the demo has no extra model dependency.
`segment_box` is intentionally a drop-in point for SAM 2 later: the rest of
the pipeline only needs a uint8 mask.
"""

from __future__ import annotations

import cv2
import numpy as np


def _fallback_mask(shape, box) -> np.ndarray:
    x, y, w, h = [int(round(v)) for v in box]
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(shape[1], x + w), min(shape[0], y + h)
    mask = np.zeros(shape[:2], dtype=np.uint8)
    if x1 <= x0 or y1 <= y0:
        return mask
    # Rounded rectangle inside the prompt box.
    radius = max(4, int(min(x1 - x0, y1 - y0) * 0.12))
    cv2.rectangle(mask, (x0 + radius, y0), (x1 - radius, y1), 255, -1)
    cv2.rectangle(mask, (x0, y0 + radius), (x1, y1 - radius), 255, -1)
    cv2.circle(mask, (x0 + radius, y0 + radius), radius, 255, -1)
    cv2.circle(mask, (x1 - radius, y0 + radius), radius, 255, -1)
    cv2.circle(mask, (x0 + radius, y1 - radius), radius, 255, -1)
    cv2.circle(mask, (x1 - radius, y1 - radius), radius, 255, -1)
    return mask


def segment_box(
    frame: np.ndarray,
    box,
    margin: float = 0.08,
    max_side: int = 256,
    iters: int = 2,
) -> np.ndarray:
    """GrabCut segmentation from an (x, y, w, h) box, returned full-frame."""
    h_frame, w_frame = frame.shape[:2]
    x, y, w, h = [int(round(v)) for v in box]
    if w <= 4 or h <= 4:
        return np.zeros((h_frame, w_frame), dtype=np.uint8)

    mx, my = int(round(w * margin)), int(round(h * margin))
    x0 = max(0, x - mx)
    y0 = max(0, y - my)
    x1 = min(w_frame, x + w + mx)
    y1 = min(h_frame, y + h + my)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return _fallback_mask((h_frame, w_frame), (x, y, w, h))

    crop = frame[y0:y1, x0:x1].copy()

    # GrabCut on a <=max_side px crop: ~0.15-0.2 s instead of ~0.8 s at full res.
    scale = min(1.0, float(max_side) / float(max(crop.shape[:2])))
    if scale < 1.0:
        small = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    else:
        small = crop

    gc_mask = np.zeros(small.shape[:2], dtype=np.uint8)
    rect = (2, 2, max(1, small.shape[1] - 4), max(1, small.shape[0] - 4))
    bgd = np.zeros((1, 65), np.float64)
    fgd = np.zeros((1, 65), np.float64)

    try:
        cv2.grabCut(small, gc_mask, rect, bgd, fgd, max(1, int(iters)), cv2.GC_INIT_WITH_RECT)
        mask_small = np.where(
            (gc_mask == cv2.GC_FGD) | (gc_mask == cv2.GC_PR_FGD), 255, 0
        ).astype(np.uint8)
    except cv2.error:
        mask_small = np.full(small.shape[:2], 255, dtype=np.uint8)

    if scale < 1.0:
        mask = cv2.resize(
            mask_small, (crop.shape[1], crop.shape[0]), interpolation=cv2.INTER_NEAREST
        )
    else:
        mask = mask_small

    kernel3 = np.ones((3, 3), np.uint8)
    kernel5 = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel3)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel5)

    # Keep the largest connected component only.
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if contours:
        largest = max(contours, key=cv2.contourArea)
        clean = np.zeros_like(mask)
        cv2.drawContours(clean, [largest], -1, 255, -1)
        mask = clean

    area_ratio = float((mask > 0).mean())
    if area_ratio < 0.03 or area_ratio > 0.98:
        fallback = _fallback_mask(crop.shape, (2, 2, crop.shape[1] - 4, crop.shape[0] - 4))
        mask = fallback

    full = np.zeros((h_frame, w_frame), dtype=np.uint8)
    full[y0:y1, x0:x1] = mask
    return full


def mask_bbox(mask: np.ndarray):
    """Return the tight (x, y, w, h) bbox of a mask, or None."""
    ys, xs = np.where(mask > 0)
    if len(xs) == 0:
        return None
    x0, x1 = int(xs.min()), int(xs.max())
    y0, y1 = int(ys.min()), int(ys.max())
    return (x0, y0, x1 - x0 + 1, y1 - y0 + 1)


def draw_mask(frame: np.ndarray, mask: np.ndarray, color=(80, 220, 160), alpha=0.25):
    """Blend a coloured mask onto a copy of the frame."""
    out = frame.copy()
    overlay = out.copy()
    overlay[mask > 0] = color
    cv2.addWeighted(overlay, alpha, out, 1 - alpha, 0, dst=out)
    return out
