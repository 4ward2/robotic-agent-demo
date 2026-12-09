"""Can tracking preview + visual aim for the NERO wrist camera.

Subcommands
-----------
preview : live window with the CSRT tracking box (vision/tracker.py) on the color
          frame, a target crosshair (jaw-gap midpoint) and the current error.
aim     : closed loop that moves J6 (yaw) and J4 (pitch) through the gamepad
          teleop broker so the tracked object sits on the target crosshair.
follow  : continuous visual servo.  A sliding window of tracker centres
          estimates the can's pixel velocity and aims at the predicted centre,
          so the arm leads a moving target instead of chasing a stale frame.
          By default targets are streamed without waiting for each move to
          settle; ``--wait`` restores the old stop-and-go behaviour.

The broker is the only motion path: this script never opens CAN, so the gamepad
keeps priority and can take over at any time.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
# Shared camera + broker helpers live in tools/rig.py (also used by the
# calibration tools); make that folder importable when run as a script.
sys.path.insert(0, str(ROOT / "tools"))

from robot_agent import config  # noqa: E402
from robot_agent.vision.tracker import CsrtTracker, template_redetect  # noqa: E402
from rig import (  # noqa: E402
    RESTORE_POSE,
    TARGET_U,
    TARGET_V,
    arm_fault as _explore_fault,
    broker_state,
    current_q,
    grab,
    move_joints,
    move_pose_stepped,
    send_joint_target,
    send_sweep,
)

STATE_DIR = config.data_dir() / "object_track"
STATE_DIR.mkdir(parents=True, exist_ok=True)


# -------------------------------------------------------------- detection ---
GREEN_LO = (35, 70, 50)
GREEN_HI = (85, 255, 255)
GREEN_MIN_SCORE = 0.55
TARGET_MODE = "green"
TARGET_LABELS = {
    "green": "绿色罐 / green can",
    "white": "白色盒子 / White Box",
    "silver": "银色物品 / Silver",
    "sam": "SAM Anchor",
}


def green_shape_score(w: int, h: int, area: float, frame_area: float) -> float:
    """Can-likeness score for one green blob: tall, filled, sane size.

    A safety-exit sign is green but wide/flat; it fails the aspect term even
    when its area is large.  A drink can is tall and mostly green.
    """
    if w <= 0 or h <= 0:
        return 0.0
    aspect = float(h) / float(w)
    aspect_score = math.exp(-0.5 * ((aspect - 2.0) / 0.9) ** 2)
    if aspect < 1.0:
        aspect_score *= 0.2
    fill = float(area) / float(max(1, w * h))
    fill_score = min(1.0, max(0.0, (fill - 0.30) / 0.45))
    size_ratio = float(area) / max(1.0, float(frame_area))
    if size_ratio < 0.0005:
        size_score = size_ratio / 0.0005
    elif size_ratio > 0.12:
        size_score = max(0.2, 1.0 - (size_ratio - 0.12) / 0.20)
    else:
        size_score = 1.0
    score = 0.55 * aspect_score + 0.30 * fill_score + 0.15 * size_score
    return float(np.clip(score, 0.0, 1.0))


def green_stats(frame, box):
    """Largest green component inside a box: (ratio, score, area, w, h)."""
    x, y, w, h = [int(round(v)) for v in box]
    h_frame, w_frame = frame.shape[:2]
    x = max(0, min(w_frame - 1, x))
    y = max(0, min(h_frame - 1, y))
    w = max(0, min(w_frame - x, w))
    h = max(0, min(h_frame - y, h))
    if w < 8 or h < 8:
        return 0.0, 0.0, 0, 0, 0
    roi = frame[y : y + h, x : x + w]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
    n, _lab, stats, _cents = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return 0.0, 0.0, 0, 0, 0
    best = max(range(1, n), key=lambda i: stats[i, 4])
    area = int(stats[best, 4])
    bw = int(stats[best, 2])
    bh = int(stats[best, 3])
    ratio = float(area) / float(max(1, w * h))
    score = green_shape_score(bw, bh, area, float(frame.shape[0] * frame.shape[1]))
    return ratio, score, area, bw, bh


def detect_green(frame, near=None, min_area=250, min_score=None):
    """Return the best can-like green blob, or None.

    ``min_score`` defaults to the module-level ``GREEN_MIN_SCORE`` (0.55), so a
    green safety-exit sign is rejected by its wide/flat shape before it can
    become a tracking target.
    """
    if min_score is None:
        min_score = GREEN_MIN_SCORE
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _lab, stats, cents = cv2.connectedComponentsWithStats(mask)
    frame_area = float(frame.shape[0] * frame.shape[1])
    best = None
    best_score = 1e18
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < min_area:
            continue
        shape_score = green_shape_score(w, h, area, frame_area)
        if shape_score < float(min_score):
            continue
        cx, cy = cents[i]
        if near is None:
            # No hint: prefer the largest can-like green blob.  Connected
            # components are ordered top-to-bottom/left-to-right, so a zero
            # score would always pick the upper-left blob.
            score = -float(area)
        else:
            score = (cx - near[0]) ** 2 + (cy - near[1]) ** 2
        if score < best_score:
            best_score = score
            best = (int(x), int(y), int(w), int(h))
    return best


def pad_box(box, pad=6, shape=None):
    x, y, w, h = box
    x, y, w, h = x - pad, y - pad, w + 2 * pad, h + 2 * pad
    if shape is not None:
        H, W = shape[:2]
        x, y = max(0, x), max(0, y)
        w, h = min(W - x, w), min(H - y, h)
    return (int(x), int(y), int(w), int(h))


def box_center(box):
    x, y, w, h = box
    return (x + w / 2.0, y + h / 2.0)


def green_ratio(frame, box) -> float:
    """Fraction of green pixels inside a box; 0 for an empty/off-frame box."""
    x, y, w, h = [int(round(v)) for v in box]
    h_frame, w_frame = frame.shape[:2]
    x = max(0, min(w_frame - 1, x))
    y = max(0, min(h_frame - 1, y))
    w = max(0, min(w_frame - x, w))
    h = max(0, min(h_frame - y, h))
    if w < 8 or h < 8:
        return 0.0
    roi = frame[y : y + h, x : x + w]
    if roi.size == 0:
        return 0.0
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, GREEN_LO, GREEN_HI)
    return float(cv2.countNonZero(mask)) / float(w * h)


def box_iou(a, b) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x0, y0 = max(ax, bx), max(ay, by)
    x1, y1 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    return inter / (aw * ah + bw * bh - inter + 1e-9)


def tracker_box_ok(
    frame, box, min_ratio: float = 0.08, min_score: float | None = None
) -> bool:
    """Reject a drifted CSRT box that no longer looks like the green can."""
    if box is None:
        return False
    x, y, w, h = [int(round(v)) for v in box]
    if w < 8 or h < 8:
        return False
    ratio, score, _area, _bw, _bh = green_stats(frame, box)
    threshold = GREEN_MIN_SCORE if min_score is None else float(min_score)
    return ratio >= float(min_ratio) and score >= threshold


def reseed_green(frame, box, pad: int = 6):
    """Find the nearest can-like green blob and return a padded seed box.

    ``detect_green`` applies the shape/confidence threshold, so a wide green
    safety-exit sign is not accepted.  With no hint it picks the largest
    can-like blob, not the first connected component.
    """
    near = box_center(box) if box is not None else None
    green = detect_green(frame, near=near)
    if green is None:
        return None
    green = pad_box(green, pad, frame.shape)
    ratio, score, _area, _bw, _bh = green_stats(frame, green)
    if ratio < 0.02 or score < GREEN_MIN_SCORE:
        return None
    return green


WHITE_LO = (50, 0, 180)
WHITE_HI = (180, 30, 255)
WHITE_MIN_SCORE = 0.60


def white_shape_score(
    w: int, h: int, area: float, frame_area: float, cy: float, frame_h: float
) -> float:
    """Box-likeness score for one bright, low-saturation rectangle."""
    if w <= 0 or h <= 0:
        return 0.0
    fill = float(area) / float(max(1, w * h))
    aspect = float(w) / float(h)
    fill_score = min(1.0, max(0.0, (fill - 0.45) / 0.40))
    aspect_score = math.exp(-0.5 * ((aspect - 2.0) / 0.9) ** 2)
    size_ratio = float(area) / max(1.0, float(frame_area))
    if size_ratio < 0.005:
        size_score = size_ratio / 0.005
    elif size_ratio > 0.10:
        size_score = max(0.2, 1.0 - (size_ratio - 0.10) / 0.20)
    else:
        size_score = 1.0
    lower_score = min(
        1.0, max(0.0, (float(cy) / max(1.0, float(frame_h)) - 0.30) / 0.40)
    )
    return float(
        np.clip(
            0.35 * fill_score
            + 0.30 * aspect_score
            + 0.20 * size_score
            + 0.15 * lower_score,
            0.0,
            1.0,
        )
    )


def white_stats(frame, box):
    """Largest bright-white component inside a box: (ratio, score, area, w, h)."""
    x, y, w, h = [int(round(v)) for v in box]
    h_frame, w_frame = frame.shape[:2]
    x = max(0, min(w_frame - 1, x))
    y = max(0, min(h_frame - 1, y))
    w = max(0, min(w_frame - x, w))
    h = max(0, min(h_frame - y, h))
    if w < 8 or h < 8:
        return 0.0, 0.0, 0, 0, 0
    roi = frame[y : y + h, x : x + w]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, WHITE_LO, WHITE_HI)
    n, _lab, stats, _cents = cv2.connectedComponentsWithStats(mask)
    if n <= 1:
        return 0.0, 0.0, 0, 0, 0
    best = max(range(1, n), key=lambda i: stats[i, 4])
    area = int(stats[best, 4])
    bw = int(stats[best, 2])
    bh = int(stats[best, 3])
    cy_abs = y + float(stats[best, 1]) + bh / 2.0
    ratio = float(area) / float(max(1, w * h))
    score = white_shape_score(
        bw,
        bh,
        area,
        float(frame.shape[0] * frame.shape[1]),
        cy_abs,
        float(frame.shape[0]),
    )
    return ratio, score, area, bw, bh


def detect_white_box(frame, near=None, min_area=3000, min_score=None):
    """Return the best bright-white box-like blob, or None."""
    if min_score is None:
        min_score = WHITE_MIN_SCORE
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, WHITE_LO, WHITE_HI)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, _lab, stats, cents = cv2.connectedComponentsWithStats(mask)
    frame_area = float(frame.shape[0] * frame.shape[1])
    frame_h = float(frame.shape[0])
    best = None
    best_score = 1e18
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if area < min_area:
            continue
        score = white_shape_score(
            int(w), int(h), float(area), frame_area, y + h / 2.0, frame_h
        )
        if score < float(min_score):
            continue
        cx, cy = cents[i]
        if near is None:
            key = -float(area)
        else:
            key = (cx - near[0]) ** 2 + (cy - near[1]) ** 2
        if key < best_score:
            best_score = key
            best = (int(x), int(y), int(w), int(h))
    return best


def white_box_ok(
    frame, box, min_ratio: float = 0.35, min_score: float | None = None
) -> bool:
    if box is None:
        return False
    x, y, w, h = [int(round(v)) for v in box]
    if w < 8 or h < 8:
        return False
    ratio, score, _area, _bw, _bh = white_stats(frame, box)
    threshold = WHITE_MIN_SCORE if min_score is None else float(min_score)
    return ratio >= float(min_ratio) and score >= threshold


def reseed_white(frame, box, pad: int = 6):
    near = box_center(box) if box is not None else None
    found = detect_white_box(frame, near=near)
    if found is None:
        return None
    found = pad_box(found, pad, frame.shape)
    ratio, score, _area, _bw, _bh = white_stats(frame, found)
    if ratio < 0.20 or score < WHITE_MIN_SCORE:
        return None
    return found


SILVER_MIN_SCORE = 0.45
SILVER_MIN_EDGE = 0.030
SILVER_MIN_TEMPLATE = 0.12
SILVER_VALIDATE = True
TARGET_TEMPLATE: np.ndarray | None = None


def silver_stats(frame, box, template=None):
    """(edge_density, template_score, confidence) for a metallic object."""
    x, y, w, h = [int(round(v)) for v in box]
    h_frame, w_frame = frame.shape[:2]
    x = max(0, min(w_frame - 1, x))
    y = max(0, min(h_frame - 1, y))
    w = max(0, min(w_frame - x, w))
    h = max(0, min(h_frame - y, h))
    if w < 12 or h < 12:
        return 0.0, 0.0, 0.0
    crop = frame[y : y + h, x : x + w]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, 60, 160)
    edge_density = float(cv2.countNonZero(edges)) / float(w * h)
    edge_score = min(1.0, max(0.0, (edge_density - 0.015) / 0.085))
    tmpl_score = 0.0
    if template is not None and template.size:
        tpl = template
        if tpl.ndim == 3:
            tpl = cv2.cvtColor(tpl, cv2.COLOR_BGR2GRAY)
        try:
            tpl = cv2.resize(tpl, (w, h), interpolation=cv2.INTER_AREA)
            res = cv2.matchTemplate(gray, tpl, cv2.TM_CCOEFF_NORMED)
            tmpl_score = float(np.nanmax(res)) if res.size else 0.0
            tmpl_score = max(0.0, min(1.0, tmpl_score))
        except cv2.error:
            tmpl_score = 0.0
    confidence = (
        0.60 * tmpl_score + 0.40 * edge_score
        if template is not None
        else edge_score
    )
    return edge_density, tmpl_score, float(np.clip(confidence, 0.0, 1.0))


def silver_box_ok(frame, box, template=None) -> bool:
    if box is None:
        return False
    x, y, w, h = [int(round(v)) for v in box]
    if w < 12 or h < 12:
        return False
    if not SILVER_VALIDATE:
        # Trust CSRT for a short, slow test run; useful on a metallic object
        # whose appearance changes too much for the seed template.
        return True
    edge, tmpl, confidence = silver_stats(frame, box, template)
    # Metallic appearance changes strongly with view angle, so per-frame
    # tracking relies on Canny edge density.  The template is a sanity check
    # and the re-detection seed, not a strict per-frame gate.
    if edge < SILVER_MIN_EDGE:
        return False
    if template is not None and tmpl < SILVER_MIN_TEMPLATE:
        return False
    return True


def reseed_silver(frame, box, template=None, pad: int = 6):
    if template is None or box is None:
        return None
    score, rbox = template_redetect(
        frame,
        template,
        box,
        search_scale=6.0,
        scales=(0.80, 1.00, 1.20),
    )
    if rbox is None or score < 0.22:
        return None
    rbox = pad_box(rbox, pad, frame.shape)
    if silver_box_ok(frame, rbox, template):
        return rbox
    return None


def parse_seed_box(raw: str):
    if not raw:
        return None
    try:
        values = [int(round(float(v))) for v in str(raw).split(",")]
    except ValueError:
        return None
    if len(values) != 4:
        return None
    x, y, w, h = values
    if w <= 0 or h <= 0:
        return None
    return (x, y, w, h)


def _target_mode(target: str | None) -> str:
    return TARGET_MODE if target is None else str(target)


def detect_target(frame, near=None, target: str | None = None):
    target = _target_mode(target)
    if target in ("silver", "sam"):
        # Metallic/arbitrary objects are not separable by colour; the operator
        # provides --seed-box from the current frame (and SAM anchors it).
        return None
    if target == "white":
        return detect_white_box(frame, near=near)
    return detect_green(frame, near=near)


def target_box_ok(frame, box, target: str | None = None) -> bool:
    target = _target_mode(target)
    if target == "sam":
        if box is None:
            return False
        x, y, w, h = [int(round(v)) for v in box]
        return (
            w >= 12
            and h >= 12
            and x + w <= frame.shape[1]
            and y + h <= frame.shape[0]
        )
    if target == "silver":
        return silver_box_ok(frame, box, TARGET_TEMPLATE)
    if target == "white":
        return white_box_ok(frame, box)
    return tracker_box_ok(frame, box)


def reseed_target(frame, box, target: str | None = None):
    target = _target_mode(target)
    if target in ("silver", "sam"):
        return reseed_silver(frame, box, TARGET_TEMPLATE)
    if target == "white":
        return reseed_white(frame, box)
    return reseed_green(frame, box)


class PID2:
    """Small 2-axis image-space PID with integral/derivative clamping."""

    def __init__(
        self,
        kp: float = 0.6,
        ki: float = 0.15,
        kd: float = 0.05,
        integral_max: float = 200.0,
        deriv_filter: float = 0.70,
        out_max: float = 250.0,
    ) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_max = max(0.0, float(integral_max))
        self.deriv_filter = min(0.98, max(0.0, float(deriv_filter)))
        self.out_max = max(1.0, float(out_max))
        self.reset()

    def reset(self) -> None:
        self.integral = np.zeros(2, dtype=np.float64)
        self.last_error = None
        self.last_time = None
        self.filtered_deriv = np.zeros(2, dtype=np.float64)

    def update(self, error, now: float) -> np.ndarray:
        error = np.asarray(error, dtype=np.float64).reshape(2)
        if self.last_time is None:
            dt = 0.05
            self.last_error = error.copy()
            self.last_time = float(now)
            self.filtered_deriv = np.zeros(2, dtype=np.float64)
        else:
            dt = min(0.50, max(1e-3, float(now) - self.last_time))
            raw_deriv = (error - self.last_error) / dt
            self.filtered_deriv = (
                self.deriv_filter * raw_deriv
                + (1.0 - self.deriv_filter) * self.filtered_deriv
            )
            self.integral += error * dt
            self.integral = np.clip(
                self.integral, -self.integral_max, self.integral_max
            )
            self.last_error = error.copy()
            self.last_time = float(now)

        p_term = self.kp * error
        i_term = self.ki * self.integral
        d_term = self.kd * self.filtered_deriv
        output = p_term + i_term + d_term
        return np.clip(output, -self.out_max, self.out_max)

    def describe(self) -> str:
        return (
            f"kp={self.kp:.2f} ki={self.ki:.2f} kd={self.kd:.2f} "
            f"i_max={self.integral_max:.0f} d_f={self.deriv_filter:.2f}"
        )


class CenterWindow:
    """Sliding-window pixel velocity and short-horizon prediction.

    A least-squares line over the last ``window_s`` seconds gives a stable
    velocity estimate; the predicted centre is the newest sample plus that
    velocity times ``lead_s``.  The prediction is clamped to the frame and to
    ``max_predict_px`` so a tracker jump cannot command a huge joint step.
    """

    def __init__(
        self,
        window_s: float = 0.20,
        min_samples: int = 2,
        max_predict_px: float = 40.0,
        max_speed_px_s: float = 600.0,
    ) -> None:
        self.window_s = max(0.05, float(window_s))
        self.min_samples = max(2, int(min_samples))
        self.max_predict_px = max(0.0, float(max_predict_px))
        self.max_speed_px_s = max(0.0, float(max_speed_px_s))
        self._samples: deque[tuple[float, float, float]] = deque()

    def reset(self) -> None:
        self._samples.clear()

    def push(self, t: float, center) -> None:
        cx, cy = float(center[0]), float(center[1])
        if self._samples:
            last_t = self._samples[-1][0]
            if t <= last_t:
                t = last_t + 1e-6
            # A long gap means the tracker was lost/reacquired; stale samples
            # must not produce a velocity spike.
            if t - last_t > max(0.5, self.window_s * 2.5):
                self._samples.clear()
        self._samples.append((float(t), cx, cy))
        cutoff = float(t) - self.window_s
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def velocity(self) -> tuple[float, float]:
        n = len(self._samples)
        if n < self.min_samples:
            return 0.0, 0.0
        t_end = self._samples[-1][0]
        times = np.fromiter(
            (sample[0] - t_end for sample in self._samples),
            dtype=np.float64,
            count=n,
        )
        xs = np.fromiter(
            (sample[1] for sample in self._samples), dtype=np.float64, count=n
        )
        ys = np.fromiter(
            (sample[2] for sample in self._samples), dtype=np.float64, count=n
        )
        times -= times.mean()
        denom = float(np.dot(times, times))
        if denom < 1e-9:
            return 0.0, 0.0
        # Least-squares slope: centre both axes so the position offset does
        # not leak into the velocity.
        return (
            float(np.dot(times, xs - xs.mean()) / denom),
            float(np.dot(times, ys - ys.mean()) / denom),
        )

    def predict(self, lead_s: float, frame_shape=None):
        """Return (u, v, du, dv) at ``now + lead_s`` or None if unreliable."""
        if not self._samples:
            return None
        _t, cx, cy = self._samples[-1]
        vx, vy = self.velocity()
        if self.max_speed_px_s > 0 and float(np.hypot(vx, vy)) > self.max_speed_px_s:
            return None
        lead_s = max(0.0, float(lead_s))
        px, py = cx + vx * lead_s, cy + vy * lead_s
        dx, dy = px - cx, py - cy
        dist = float(np.hypot(dx, dy))
        if self.max_predict_px > 0 and dist > self.max_predict_px:
            scale = self.max_predict_px / dist
            px, py = cx + dx * scale, cy + dy * scale
        if frame_shape is not None:
            h_frame, w_frame = frame_shape[:2]
            px = float(np.clip(px, 0.0, max(0.0, w_frame - 1.0)))
            py = float(np.clip(py, 0.0, max(0.0, h_frame - 1.0)))
        return px, py, vx, vy


class MotionChain(CenterWindow):
    """CenterWindow that drops history on a tracker reseed jump.

    The follow loop re-seeds CSRT after drift.  A jump much larger than the
    last box is a reseed, not object motion; clear the old samples so the
    lost-search direction is not polluted.
    """

    def push(self, t, center, max_jump_px=None) -> None:
        if max_jump_px is not None and self._samples:
            _last_t, last_x, last_y = self._samples[-1]
            jump = math.hypot(
                float(center[0]) - last_x, float(center[1]) - last_y
            )
            if jump > float(max_jump_px):
                self._samples.clear()
        super().push(t, center)


# ------------------------------------------------------------- rendering ----
_FONT_CANDIDATES = (
    "C:/Windows/Fonts/msyh.ttc",                                # Windows
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",   # Debian/Ubuntu
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",        # Arch/Fedora
    "/System/Library/Fonts/PingFang.ttc",                       # macOS
)


def _cjk_font(scale: int):
    """A CJK-capable font for overlay labels (RA_OVERLAY_FONT overrides)."""
    import os

    from PIL import ImageFont

    for path in (os.environ.get("RA_OVERLAY_FONT", ""), *_FONT_CANDIDATES):
        if path and os.path.isfile(path):
            return ImageFont.truetype(path, scale)
    raise OSError("no CJK font found")


def _put_text_cn(img, text, org, color=(0, 255, 0), scale=16):
    try:
        from PIL import Image, ImageDraw

        font = _cjk_font(scale)
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil)
        draw.text(org, text, font=font, fill=(color[2], color[1], color[0]))
        return cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)
    except Exception:
        cv2.putText(img, "target", org, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
        return img


def draw_overlay(color, box, target, label="绿色罐 / green can", fps=None):
    out = color.copy()
    H, W = out.shape[:2]
    tu, tv = int(round(target[0])), int(round(target[1]))
    cv2.drawMarker(out, (tu, tv), (0, 255, 255), cv2.MARKER_CROSS, 22, 2)
    cv2.circle(out, (tu, tv), 26, (0, 255, 255), 1)
    if box is not None:
        x, y, w, h = [int(v) for v in box]
        cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
        L = max(8, min(w, h) // 4)
        for (px, py, dx, dy) in ((x, y, 1, 1), (x + w, y, -1, 1), (x, y + h, 1, -1), (x + w, y + h, -1, -1)):
            cv2.line(out, (px, py), (px + dx * L, py), (0, 255, 0), 3)
            cv2.line(out, (px, py), (px, py + dy * L), (0, 255, 0), 3)
        cx, cy = box_center(box)
        cv2.circle(out, (int(cx), int(cy)), 4, (0, 255, 0), -1)
        cv2.line(out, (int(cx), int(cy)), (tu, tv), (0, 200, 255), 1)
        err = float(np.hypot(cx - tu, cy - tv))
        out = _put_text_cn(out, label, (max(2, x), max(2, y - 22)), (0, 255, 0))
        cv2.putText(
            out,
            f"d=({cx - tu:+.0f},{cy - tv:+.0f})px |e|={err:.0f}",
            (max(2, x), min(H - 6, y + h + 16)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (0, 255, 0),
            1,
            cv2.LINE_AA,
        )
    if fps:
        cv2.putText(out, f"{fps:.0f} fps", (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)
    return out


def clockwise_search(
    frame,
    last_box,
    last_center,
    template,
    target: str | None = None,
    step_deg: int = 20,
    max_radius: float = 1.8,
):
    """Poll candidate boxes clockwise around the last known centre.

    Starts at the last box, then rings at 0.6/1.2/1.8 box widths, angles
    0..360 degrees clockwise in image coordinates.  This is the fast
    image-space re-search before any physical J1 sweep.
    """
    target = _target_mode(target)
    if last_box is None or last_center is None:
        return None
    w, h = int(round(last_box[2])), int(round(last_box[3]))
    if w < 8 or h < 8:
        return None
    h_frame, w_frame = frame.shape[:2]
    for radius in (0.0, 0.6, 1.2, max_radius):
        angles = (0,) if radius == 0.0 else range(0, 360, max(1, int(step_deg)))
        for angle in angles:
            rad = math.radians(float(angle))
            cx = float(last_center[0]) + radius * w * math.cos(rad)
            cy = float(last_center[1]) + radius * h * math.sin(rad)
            x = int(round(cx - w / 2.0))
            y = int(round(cy - h / 2.0))
            if x < 0 or y < 0 or x + w > w_frame or y + h > h_frame:
                continue
            box = (x, y, w, h)
            if target == "silver":
                if template is None:
                    continue
                crop = frame[y : y + h, x : x + w]
                gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                tpl = template
                if tpl.ndim == 3:
                    tpl = cv2.cvtColor(tpl, cv2.COLOR_BGR2GRAY)
                try:
                    if tpl.shape[:2] != (h, w):
                        tpl = cv2.resize(tpl, (w, h), interpolation=cv2.INTER_AREA)
                    res = cv2.matchTemplate(gray, tpl, cv2.TM_CCOEFF_NORMED)
                    score = float(np.nanmax(res)) if res.size else 0.0
                except cv2.error:
                    score = 0.0
                if score >= 0.25 and silver_box_ok(frame, box, template):
                    return pad_box(box, 6, frame.shape)
            else:
                if target_box_ok(frame, box, target):
                    found = detect_target(
                        frame, near=(cx, cy), target=target
                    )
                    if found is not None:
                        return pad_box(found, 6, frame.shape)
                    return pad_box(box, 6, frame.shape)
    return None


def motion_search(
    frame,
    last_box,
    last_center,
    velocity,
    template,
    target: str | None,
    dt_s: float,
    min_speed: float = 25.0,
    max_predict_s: float = 1.0,
):
    """Search along the object's last frame-to-frame motion ray.

    The centre history gives ``(vx, vy)`` in px/s.  The object is expected at
    ``last_center + v * dt``; sample along that ray (including a little
    extrapolation) and accept only a box that still passes the target checks.
    This runs before the undirected clockwise poll.
    """
    if last_box is None or last_center is None:
        return None
    vx, vy = float(velocity[0]), float(velocity[1])
    speed = float(np.hypot(vx, vy))
    if speed < float(min_speed):
        return None
    target = _target_mode(target)
    dt = max(0.0, min(float(max_predict_s), float(dt_s)))
    w, h = int(round(last_box[2])), int(round(last_box[3]))
    if w < 8 or h < 8:
        return None
    H, W = frame.shape[:2]
    for frac in (0.25, 0.5, 0.75, 1.0, 1.5, 2.0):
        t = dt * frac
        cx = float(last_center[0]) + vx * t
        cy = float(last_center[1]) + vy * t
        cx = min(W - w / 2.0 - 1.0, max(w / 2.0 + 1.0, cx))
        cy = min(H - h / 2.0 - 1.0, max(h / 2.0 + 1.0, cy))
        box = (
            int(round(cx - w / 2.0)),
            int(round(cy - h / 2.0)),
            w,
            h,
        )
        if target_box_ok(frame, box, target):
            if target not in ("silver", "sam"):
                found = detect_target(frame, near=(cx, cy), target=target)
                if found is not None and target_box_ok(frame, found, target):
                    return (
                        pad_box(found, 6, frame.shape),
                        f"motion-{target}",
                    )
            return pad_box(box, 6, frame.shape), f"motion-{target}"
    return None


def find_can(
    frame,
    last_box,
    last_center,
    template,
    template_min: float = 0.30,
    target: str | None = None,
    velocity=None,
    lost_at: float | None = None,
):
    """Image-space re-search: target blob first, then a wider template match.

    Returns ``(box, source)`` or None.  No arm motion here; this is the fast
    first stage used before a physical sweep.  When ``velocity``/``lost_at``
    are supplied, the motion ray is searched first.
    """
    target = _target_mode(target)
    if velocity is not None and lost_at is not None:
        motion = motion_search(
            frame,
            last_box,
            last_center,
            velocity,
            template,
            target,
            time.monotonic() - lost_at,
        )
        if motion is not None:
            return motion
    clockwise = clockwise_search(
        frame, last_box, last_center, template, target
    )
    if clockwise is not None:
        return clockwise, f"clockwise-{target}"
    box = detect_target(frame, near=last_center, target=target)
    if box is not None:
        return pad_box(box, 6, frame.shape), target
    if template is not None and last_box is not None:
        score, rbox = template_redetect(
            frame,
            template,
            last_box,
            search_scale=8.0,
            scales=(0.65, 0.80, 1.00, 1.20, 1.40),
        )
        if (
            rbox is not None
            and score >= template_min
            and target_box_ok(frame, rbox, target)
        ):
            return pad_box(rbox, 6, frame.shape), f"template({score:.2f})"
    return None


def motion_scan_for_can(
    args,
    last_box,
    last_center,
    template,
    velocity,
    lost_at,
    q_start=None,
    deadline=None,
):
    """Look in the last motion direction, then right/down/left/up.

    Horizontal looks use J6 (yaw); vertical looks use J4 (pitch).  The motion
    direction from the centre history is tried first; the remaining directions
    are always covered, so a blind loss cannot only search left/up.  Frames are
    checked before and after every small step.  The arm is recentered after
    each direction; the full guide ratchet still runs if this look fails.
    """
    if getattr(args, "observe", False):
        return None
    if last_box is None or last_center is None:
        return None
    vx, vy = float(velocity[0]), float(velocity[1])
    speed = float(np.hypot(vx, vy))
    min_speed = float(getattr(args, "motion_min_speed", 25.0))
    steps = max(1, int(getattr(args, "motion_scan_steps", 2)))
    step_deg = max(1.0, float(getattr(args, "motion_scan_deg", 5.0)))
    move_speed = int(getattr(args, "motion_scan_speed", 10))
    timeout = float(getattr(args, "motion_scan_timeout", 8.0))
    q_center = current_q() or (list(q_start) if q_start is not None else None)
    if q_center is None:
        return None

    all_dirs = [
        (6, 1, "right"),
        (4, 1, "down"),
        (6, -1, "left"),
        (4, -1, "up"),
    ]
    ordered = []
    if speed >= min_speed:
        if abs(vx) >= abs(vy):
            ordered.append(
                (6, 1 if vx > 0 else -1, "right" if vx > 0 else "left")
            )
            ordered.append(
                (4, 1 if vy > 0 else -1, "down" if vy > 0 else "up")
            )
        else:
            ordered.append(
                (4, 1 if vy > 0 else -1, "down" if vy > 0 else "up")
            )
            ordered.append(
                (6, 1 if vx > 0 else -1, "right" if vx > 0 else "left")
            )
    else:
        # Blind default: do not bias the look to left/up.
        ordered.extend([(6, 1, "right"), (4, 1, "down")])
    for item in all_dirs:
        if item not in ordered:
            ordered.append(item)
    print(
        f"lost look: v=({vx:+.0f},{vy:+.0f})px/s order="
        + ", ".join(label for _joint, _dir, label in ordered)
    )

    for joint, direction, label in ordered:
        if deadline is not None and time.monotonic() >= deadline:
            print("lost look: deadline reached")
            return None
        q = current_q()
        if q is None:
            return None
        if max(abs(a - b) for a, b in zip(q, q_center)) > 1.0:
            ok, error = _guide_move(q_center, move_speed, timeout)
            if not ok:
                print(f"lost look: recenter aborted ({error})")
                return None
        print(f"lost look: {label}")
        for _ in range(steps):
            if deadline is not None and time.monotonic() >= deadline:
                print("lost look: deadline reached")
                return None
            q = current_q()
            if q is None:
                return None
            lo, hi = JOINT_LIMITS_DEG[joint]
            target = list(q)
            target[joint - 1] = max(
                lo + 2.0, min(hi - 2.0, q[joint - 1] + direction * step_deg)
            )
            if abs(target[joint - 1] - q[joint - 1]) < 0.2:
                print(f"lost look: J{joint} at limit")
                break
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                found = find_can(
                    frame,
                    last_box,
                    last_center,
                    template,
                    args.redetect_score,
                    target=args.target,
                    velocity=velocity,
                    lost_at=lost_at,
                )
                if found is not None:
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(hold, speed=move_speed, fast=False)
                    print(f"lost look: found via {found[1]}")
                    return found
            ok, error = _guide_move(target, move_speed, timeout)
            if not ok:
                print(f"lost look: aborted ({error})")
                break
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                found = find_can(
                    frame,
                    last_box,
                    last_center,
                    template,
                    args.redetect_score,
                    target=args.target,
                    velocity=velocity,
                    lost_at=lost_at,
                )
                if found is not None:
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(hold, speed=move_speed, fast=False)
                    print(f"lost look: found via {found[1]}")
                    return found
    q = current_q()
    if q is not None and max(abs(a - b) for a, b in zip(q, q_center)) > 1.0:
        _guide_move(q_center, move_speed, timeout)
    print("lost look: not found")
    return None


# Broker helpers (broker_state, broker_send, current_q, send_joint_target,
# send_sweep, move_joints, move_j7_to, move_pose_stepped) come from tools/rig.py.


# --------------------------------------------------------------- guidance ---
def _guide_move(target, speed: int, timeout: float):
    """Move one guidance phase with strict J2/J4 and J1-forward guards."""
    q0 = current_q()
    if q0 is None:
        return False, "no broker q"
    state = broker_state() or {}
    enabled = (state.get("status") or {}).get("enabled") or []
    if len(enabled) < 7 or not enabled[1] or not enabled[3]:
        return False, "STRICT: J2/J4 must stay enabled"
    target = [float(v) for v in target[:7]]
    cap = load_j1_forward_max()
    if cap is not None and target[0] > cap + 0.01:
        print(
            f"guide_j1_forward_cap: {target[0]:.2f} > {cap:.2f}; "
            "clamping J1 to learned contact cap"
        )
        target[0] = cap
    if target[0] < q0[0] - 0.01:
        print(
            f"guide_j1_forward_only: {target[0]:.2f} < {q0[0]:.2f}; "
            "clamping J1 to current"
        )
        target[0] = q0[0]
    for i, (lo, hi) in enumerate(JOINT_LIMITS_DEG.values()):
        target[i] = max(lo, min(hi, target[i]))
    ok, error = send_joint_target(target, speed=speed, fast=False)
    if not ok:
        return False, error
    deadline = time.monotonic() + max(2.0, timeout)
    while time.monotonic() < deadline:
        time.sleep(0.15)
        q = current_q()
        state = broker_state() or {}
        enabled = (state.get("status") or {}).get("enabled") or []
        if len(enabled) >= 7 and (not enabled[1] or not enabled[3]):
            return False, "STRICT: J2/J4 became disabled; aborting guide"
        if q is not None and max(
            abs(a - b) for a, b in zip(q, target)
        ) <= 2.0:
            return True, None
    return False, "guide move timeout"


def j1_forward_max_path() -> Path:
    return STATE_DIR / "nero-j1-forward-max.json"


def load_j1_forward_max() -> float | None:
    try:
        data = json.loads(j1_forward_max_path().read_text(encoding="utf-8"))
        value = float(data.get("j1_forward_max_deg"))
    except Exception:
        return None
    lo, hi = JOINT_LIMITS_DEG[1]
    return max(lo, min(hi, value))


def save_j1_forward_max(value: float, contact_deg: float) -> None:
    path = j1_forward_max_path()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "j1_forward_max_deg": round(float(value), 3),
            "contact_deg": round(float(contact_deg), 3),
            "saved_at": time.time(),
        }
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        tmp.replace(path)
    except Exception as exc:  # noqa: BLE001
        print(f"j1 limit save failed: {type(exc).__name__}: {exc}")


def j1_reverse_min_path() -> Path:
    return STATE_DIR / "nero-j1-reverse-min.json"


def load_j1_reverse_min() -> float | None:
    try:
        data = json.loads(
            j1_reverse_min_path().read_text(encoding="utf-8")
        )
        value = float(data.get("j1_reverse_min_deg"))
    except Exception:
        return None
    lo, hi = JOINT_LIMITS_DEG[1]
    return max(lo, min(hi, value))


def save_j1_reverse_min(value: float, contact_deg: float) -> None:
    path = j1_reverse_min_path()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "j1_reverse_min_deg": round(float(value), 3),
            "contact_deg": round(float(contact_deg), 3),
            "saved_at": time.time(),
        }
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        tmp.replace(path)
    except Exception as exc:  # noqa: BLE001
        print(f"j1 reverse limit save failed: {type(exc).__name__}: {exc}")


def cmd_explore(args):
    """Burst-explore J1 in one direction; stop on contact instead of jamming."""
    q = current_q()
    if q is None:
        print("ABORT: no broker q")
        return 1
    if int(args.explore_joint) != 1:
        print("ABORT: exploration currently supports J1 only")
        return 1
    direction = 1 if int(args.explore_direction) >= 0 else -1
    if direction < 0 and not getattr(args, "allow_j1_reverse", False):
        print(
            "ABORT: J1 reverse exploration needs explicit --allow-j1-reverse"
        )
        return 1
    step = abs(float(args.explore_step))
    if step <= 0.0:
        print("ABORT: --explore-step must be positive")
        return 1
    speed = max(1, min(20, int(args.explore_speed)))
    lo, hi = JOINT_LIMITS_DEG[1]
    if direction > 0:
        learned = load_j1_forward_max()
        limit = min(hi, float(args.explore_max_deg))
        if learned is not None:
            limit = min(limit, learned)
        label = "forward"
    else:
        learned = load_j1_reverse_min()
        limit = max(lo, -abs(float(args.explore_max_deg)))
        if learned is not None:
            limit = max(limit, learned)
        label = "reverse"
    limit = min(hi, max(lo, limit))
    print(
        f"explore J1 {label}: start={q[0]:.1f} limit={limit:.1f} "
        f"step={step:.1f} speed={speed}%"
    )
    if learned is not None:
        print(f"explore: learned {label} cap {learned:.1f} deg")
    if not args.execute:
        print(
            f"DRY RUN: add --execute; {label} bursts, stops on contact and holds"
        )
        return 0
    state = broker_state()
    if state is None:
        print("ABORT: broker not live")
        return 1
    fault = _explore_fault(state.get("status"))
    if fault:
        print(f"ABORT: {fault}; holding")
        return 1

    step_timeout = max(2.0, float(args.explore_timeout))
    contact_s = max(0.20, float(args.explore_contact_s))
    eps = max(0.02, float(args.explore_contact_eps))
    settle_s = max(0.0, float(args.explore_settle_s))
    ramp_s = 0.30

    for step_index in range(1, 1000):
        state = broker_state()
        for _ in range(2):
            if state is not None:
                break
            time.sleep(0.05)
            state = broker_state()
        if state is None:
            print("ABORT: broker stopped responding; holding")
            return 1
        fault = _explore_fault(state.get("status"))
        if fault:
            print(f"ABORT: {fault}; holding")
            return 1
        q = current_q()
        if q is None:
            time.sleep(0.05)
            q = current_q()
        if q is None:
            print("ABORT: no broker q")
            return 1
        angle = float(q[0])
        at_limit = (
            angle >= limit - 0.05
            if direction > 0
            else angle <= limit + 0.05
        )
        if at_limit:
            print(
                f"explore: reached configured {label} limit {angle:.1f}; "
                "holding"
            )
            send_joint_target(q, speed=speed, fast=False)
            return 0
        target = list(q)
        if direction > 0:
            target[0] = min(limit, angle + step)
        else:
            target[0] = max(limit, angle - step)
        ok, error = send_joint_target(target, speed=speed, fast=False)
        if not ok:
            print(f"explore: command rejected ({error}); holding")
            send_joint_target(q, speed=speed, fast=False)
            return 1
        print(f"burst #{step_index}: J1 {angle:.1f} -> {target[0]:.1f}")
        started = time.monotonic()
        ramp_until = started + ramp_s
        last_q = angle
        last_move = started
        reached = False
        contact = None
        misses = 0
        while time.monotonic() - started < step_timeout:
            time.sleep(0.08)
            state = broker_state()
            if state is None:
                misses += 1
                if misses >= 3:
                    print("ABORT: broker stopped responding; holding")
                    return 1
                continue
            misses = 0
            fault = _explore_fault(state.get("status"))
            if fault:
                print(f"CONTACT/FAULT: {fault}; holding")
                send_joint_target(q or target, speed=speed, fast=False)
                if args.explore_save and q is not None:
                    if direction > 0:
                        save_j1_forward_max(
                            max(lo, float(q[0]) - 1.5), float(q[0])
                        )
                    else:
                        save_j1_reverse_min(
                            min(hi, float(q[0]) + 1.5), float(q[0])
                        )
                return 1
            q = current_q()
            if q is None:
                continue
            now = time.monotonic()
            if abs(float(q[0]) - last_q) >= eps:
                last_q = float(q[0])
                last_move = now
            if direction > 0:
                reached = float(q[0]) >= target[0] - 0.3
            else:
                reached = float(q[0]) <= target[0] + 0.3
            if reached:
                break
            if now >= ramp_until and now - last_move >= contact_s:
                contact = float(q[0])
                break
        if contact is not None:
            print(
                f"CONTACT: J1 stopped at {contact:.1f} for "
                f"{contact_s:.2f}s; holding, no further push"
            )
            send_joint_target(q, speed=speed, fast=False)
            if args.explore_save:
                if direction > 0:
                    cap = max(lo, contact - 1.5)
                    save_j1_forward_max(cap, contact)
                    print(f"learned J1 forward cap {cap:.1f} deg")
                else:
                    cap = min(hi, contact + 1.5)
                    save_j1_reverse_min(cap, contact)
                    print(f"learned J1 reverse cap {cap:.1f} deg")
            return 0
        if not reached:
            print(
                f"explore: burst #{step_index} timed out at J1={q[0]:.1f}; "
                "holding (not saved)"
            )
            send_joint_target(q, speed=speed, fast=False)
            return 1
        # Re-anchor on the measured pose so every burst starts from rest.
        send_joint_target(q, speed=speed, fast=False)
        if settle_s:
            time.sleep(settle_s)
    print("explore: step limit reached; holding")
    send_joint_target(q, speed=speed, fast=False)
    return 0


def cmd_home(args):
    """Move to the tracker's horizontal home pose (manual, explicit)."""
    q = current_q()
    if q is None:
        print("ABORT: no broker q")
        return 1
    state = broker_state()
    if state is None:
        print("ABORT: broker not live")
        return 1
    fault = _explore_fault(state.get("status"))
    if fault:
        print(f"ABORT: {fault}; holding")
        return 1
    home_pose = list(RESTORE_POSE)
    if args.home_pose:
        try:
            values = [float(v) for v in args.home_pose.split(",")]
        except ValueError:
            values = []
        if len(values) != 7:
            print("ABORT: --home-pose needs 7 comma-separated degrees")
            return 1
        home_pose = values
    preserve_j1 = bool(args.home_preserve_j1)
    print(
        f"home: current={[round(v, 1) for v in q]} "
        f"target={[round(v, 1) for v in home_pose]} "
        f"preserve_j1={preserve_j1} speed={args.home_speed}%"
    )
    if not args.execute:
        print("DRY RUN: add --execute to move to home")
        return 0
    ok, error = move_pose_stepped(
        home_pose,
        speed=args.home_speed,
        timeout=args.home_timeout,
        preserve_j1=preserve_j1,
    )
    q2 = current_q()
    print(f"home: {ok} {error or ''}")
    if q2 is not None:
        print(f"home q={[round(v, 1) for v in q2]}")
        if not ok:
            send_joint_target(q2, speed=args.home_speed, fast=False)
    return 0 if ok else 1


def build_guide_phases(
    q,
    *,
    yaw_step: float,
    yaw_comp: float,
    yaw_back: float,
    pitch_step: float,
    j2_comp: float,
    j4_comp: float,
    pitch_back: float,
    yaw_dir: int = 0,
    pitch_dir: int = 1,
):
    """Build the four-phase J1-forward-only guidance cycle."""
    yaw_index, j2_index, j4_index, j7_index = 5, 1, 3, 6
    direction = int(yaw_dir)
    j6_lo, j6_hi = JOINT_LIMITS_DEG[6]
    if direction == 0:
        direction = -1 if q[yaw_index] > (j6_lo + j6_hi) / 2 else 1
    j7_direction = 1 if pitch_dir >= 0 else -1
    if q[j7_index] > 75:
        j7_direction = -1
    elif q[j7_index] < -75:
        j7_direction = 1
    j2_direction = -1 if q[j2_index] > -25 else 1
    # J4 always reverse-compensates the J2 pitch: J2 up -> J4 down;
    # J2 down -> J4 up.  Magnitudes are --pitch-j2-comp / --pitch-j4-comp.
    j4_direction = -j2_direction

    p1 = list(q)
    p1[yaw_index] += direction * yaw_step
    p1[0] += abs(float(yaw_comp))
    p2 = list(p1)
    p2[yaw_index] -= direction * yaw_back
    p3 = list(p2)
    p3[j7_index] += j7_direction * pitch_step
    p3[j2_index] += j2_direction * j2_comp
    p3[j4_index] += j4_direction * j4_comp
    p4 = list(p3)
    p4[j7_index] -= j7_direction * pitch_back
    return [
        ("J6 lead + J1 outward", p1),
        ("J6 reverse", p2),
        ("J7 lead + J2/J4 compensation", p3),
        ("J7 reverse", p4),
    ]


def cmd_guide(args):
    q = current_q()
    if q is None:
        print("ABORT: no broker q")
        return 1
    yaw_index = 5
    j2_index, j4_index, j7_index = 1, 3, 6
    yaw_dir = int(args.guide_yaw_dir)
    if yaw_dir == 0:
        yaw_dir = -1 if q[yaw_index] > (JOINT_LIMITS_DEG[6][0] + JOINT_LIMITS_DEG[6][1]) / 2 else 1
    j7_dir = 1 if args.guide_pitch_dir >= 0 else -1
    if q[j7_index] > 75:
        j7_dir = -1
    elif q[j7_index] < -75:
        j7_dir = 1
    j2_dir = -1 if q[j2_index] > -25 else 1
    # J4 always reverse-compensates the J2 pitch: J2 up -> J4 down.
    j4_dir = -j2_dir

    phases = []
    # J6 lead, J1 outward compensation, J6 reverse.
    p1 = list(q)
    p1[yaw_index] += yaw_dir * args.yaw_step
    p1[0] += abs(args.yaw_comp)
    phases.append(("J6 lead + J1 outward", p1))
    p2 = list(p1)
    p2[yaw_index] -= yaw_dir * args.yaw_back
    phases.append(("J6 reverse", p2))
    # J7 lead, J2 primary compensation, small J4 reverse, J7 reverse.
    p3 = list(p2)
    p3[j7_index] += j7_dir * args.pitch_step
    p3[j2_index] += j2_dir * args.pitch_j2_comp
    p3[j4_index] += j4_dir * args.pitch_j4_comp
    phases.append(("J7 lead + J2/J4 compensation", p3))
    p4 = list(p3)
    p4[j7_index] -= j7_dir * args.pitch_back
    phases.append(("J7 reverse", p4))

    print("guide plan:")
    for name, target in phases:
        print(f"  {name}: {[round(v, 2) for v in target]}")
    if not args.execute:
        print("DRY RUN: add --execute to move; J1 only increases, J2/J4 never disabled")
        return 0
    if broker_state() is None:
        print("ABORT: broker not live")
        return 1
    for cycle in range(1, max(1, args.guide_cycles) + 1):
        print(f"guide cycle {cycle}/{args.guide_cycles}")
        current = current_q()
        if current is None:
            return 1
        # Rebuild relative to the current pose each cycle.
        p1 = list(current)
        p1[yaw_index] += yaw_dir * args.yaw_step
        p1[0] += abs(args.yaw_comp)
        p2 = list(p1)
        p2[yaw_index] -= yaw_dir * args.yaw_back
        p3 = list(p2)
        p3[j7_index] += j7_dir * args.pitch_step
        p3[j2_index] += j2_dir * args.pitch_j2_comp
        p3[j4_index] += j4_dir * args.pitch_j4_comp
        p4 = list(p3)
        p4[j7_index] -= j7_dir * args.pitch_back
        for name, target in (
            ("J6 lead + J1 outward", p1),
            ("J6 reverse", p2),
            ("J7 lead + J2/J4 compensation", p3),
            ("J7 reverse", p4),
        ):
            print(f"  {name} -> {[round(v, 1) for v in target]}")
            ok, error = _guide_move(
                target, args.guide_speed, args.guide_timeout
            )
            if not ok:
                print(f"GUIDE ABORT: {error}")
                return 1
            print(f"  q={[round(v, 1) for v in (current_q() or [])]}")
    print("guide complete; J2/J4 still enabled, J1 only increased")
    return 0


# ---------------------------------------------------------------- preview ---
def cmd_preview(args):
    target = (args.target_u, args.target_v)
    frame, depth = grab(args.host, args.port)
    if frame is None:
        print("no camera frame")
        return 1
    global TARGET_TEMPLATE
    seed = parse_seed_box(args.seed_box)
    if seed is not None:
        box = pad_box(seed, 6, frame.shape)
    elif args.target in ("silver", "sam"):
        print(f"ABORT: {args.target} target needs --seed-box x,y,w,h")
        return 1
    else:
        box = detect_target(frame, target=args.target)
    if box is not None:
        box = pad_box(box, 6, frame.shape)
        tracker = CsrtTracker(frame, box)
        template = frame[
            box[1] : box[1] + box[3], box[0] : box[0] + box[2]
        ].copy()
        TARGET_TEMPLATE = template.copy()
    else:
        tracker = None
        template = None
        print(f"{args.target} target not found yet; preview is waiting...")
    last_box = box
    t0 = time.time()
    frames = 0
    outdir = Path(args.out_dir) if args.out_dir else None
    if outdir:
        outdir.mkdir(parents=True, exist_ok=True)
    saved = False
    while True:
        frame, depth = grab(args.host, args.port)
        if frame is None:
            time.sleep(0.05)
            continue
        box = tracker.update(frame) if tracker is not None else None
        if box is not None and not target_box_ok(frame, box, args.target):
            box = None
        if box is None:
            box = reseed_target(frame, last_box, args.target)
            if box is not None:
                tracker = CsrtTracker(frame, box)
                template = frame[
                    box[1] : box[1] + box[3], box[0] : box[0] + box[2]
                ].copy()
        if box is not None:
            last_box = box
        elif template is not None and last_box is not None:
            score, rbox = template_redetect(frame, template, last_box)
            if (
                rbox is not None
                and score >= 0.45
                and target_box_ok(frame, rbox, args.target)
            ):
                box = rbox
                tracker = CsrtTracker(frame, box)
        frames += 1
        fps = frames / max(1e-6, time.time() - t0)
        out = draw_overlay(
            frame,
            box,
            target,
            label=TARGET_LABELS.get(args.target, args.target),
            fps=fps,
        )
        if args.once:
            cv2.imwrite(args.once, out)
            print("saved", args.once, "box:", box)
            return 0
        if depth is not None:
            d = np.clip(depth, 200, 2500).astype(np.float32)
            d = ((d - 200) / 2300 * 255).astype(np.uint8)
            d = cv2.applyColorMap(d, cv2.COLORMAP_JET)
            if box is not None:
                x, y, w, h = box
                cv2.rectangle(d, (x, y), (x + w, y + h), (0, 255, 0), 2)
            out = np.hstack([out, d])
        window_title = (
            f"NERO Track | {TARGET_LABELS.get(args.target, args.target)}"
        )
        cv2.imshow(window_title, out)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("r"):
            frame2, _ = grab(args.host, args.port)
            b = detect_target(frame2, target=args.target)
            if b is not None:
                box = pad_box(b, 6, frame2.shape)
                tracker = CsrtTracker(frame2, box)
                last_box = box
        if key == ord("s") and outdir:
            name = outdir / f"track-{time.strftime('%H%M%S')}.png"
            cv2.imwrite(str(name), out)
            print("saved", name)
        if args.snapshot_every and outdir and frames % args.snapshot_every == 0 and not saved:
            name = outdir / f"track-start-{time.strftime('%H%M%S')}.png"
            cv2.imwrite(str(name), out)
            saved = True
    cv2.destroyAllWindows()
    return 0


# -------------------------------------------------------------------- aim ---
def cmd_aim(args):
    target = (args.target_u, args.target_v)
    st = broker_state()
    if st is None:
        print("ABORT: broker not live (gamepad teleop must own CAN)")
        return 1
    q = current_q()
    if q is None:
        print("ABORT: no joint state from broker")
        return 1
    print("start q:", [round(v, 2) for v in q])

    frame, _ = grab(args.host, args.port)
    if frame is None:
        print("ABORT: no camera frame")
        return 1
    global TARGET_TEMPLATE
    seed = parse_seed_box(args.seed_box)
    if seed is not None:
        box = pad_box(seed, 6, frame.shape)
    elif args.target in ("silver", "sam"):
        print(f"ABORT: {args.target} target needs --seed-box x,y,w,h")
        return 1
    else:
        box = detect_target(frame, target=args.target)
    if box is None and seed is None and args.restore_pose:
        print("target not visible -> restoring known-good pose")
        ok, err = move_joints(RESTORE_POSE, speed=args.speed, timeout=25)
        print("restore:", ok, err)
        time.sleep(0.4)
        frame, _ = grab(args.host, args.port)
        box = detect_target(frame, target=args.target)
    if box is None:
        print(f"ABORT: {args.target} target not found (move it into view first)")
        return 1
    box = pad_box(box, 6, frame.shape)
    tracker = CsrtTracker(frame, box)
    TARGET_TEMPLATE = frame[
        box[1] : box[1] + box[3], box[0] : box[0] + box[2]
    ].copy()
    last_box = box
    print("seed box:", box, "center:", box_center(box))

    if not args.execute:
        out = draw_overlay(
            frame, box, target, label=TARGET_LABELS.get(args.target, args.target)
        )
        if args.out:
            cv2.imwrite(args.out, out)
            print("saved", args.out)
        print("PREVIEW only (add --execute to aim)")
        return 0

    for it in range(1, args.iters + 1):
        frame, _ = grab(args.host, args.port)
        if frame is None:
            return 1
        b = tracker.update(frame)
        if b is not None and not target_box_ok(frame, b, args.target):
            b = None
        if b is None:
            b = reseed_target(frame, last_box, args.target)
            if b is not None:
                tracker = CsrtTracker(frame, b)
        if b is None:
            print(f"ABORT: tracker lost and no {args.target} target")
            return 1
        last_box = b
        cx, cy = box_center(b)
        err = np.array([target[0] - cx, target[1] - cy])
        print(f"iter {it}: box={b} center=({cx:.0f},{cy:.0f}) err=({err[0]:+.1f},{err[1]:+.1f})")
        if float(np.hypot(*err)) <= args.tol_px:
            print("target reached")
            break

        q0 = current_q()
        if q0 is None:
            print("ABORT: lost broker state")
            return 1
        cols = []
        for jidx in (args.yaw_joint, args.pitch_joint):
            qt = list(q0)
            qt[jidx - 1] += args.probe_deg
            ok, merr = move_joints(qt, speed=args.speed)
            if not ok:
                print(f"ABORT: probe J{jidx} rejected: {merr}")
                return 1
            time.sleep(0.25)
            f2, _ = grab(args.host, args.port)
            b2 = tracker.update(f2) if f2 is not None else None
            if (
                b2 is not None
                and f2 is not None
                and not target_box_ok(f2, b2, args.target)
            ):
                b2 = None
            if b2 is None and f2 is not None:
                b2 = reseed_target(f2, b, args.target)
                if b2 is not None:
                    tracker = CsrtTracker(f2, b2)
            if b2 is None:
                print(f"ABORT: lost the can during J{jidx} probe")
                move_joints(q0, speed=args.speed)
                return 1
            c2 = box_center(b2)
            cols.append(np.array([(c2[0] - cx) / args.probe_deg, (c2[1] - cy) / args.probe_deg]))
            print(f"  J{jidx} probe: d(px)/d(deg)=({cols[-1][0]:+.1f},{cols[-1][1]:+.1f})")
            ok, merr = move_joints(q0, speed=args.speed)
            if not ok:
                print(f"ABORT: restore after J{jidx} probe failed: {merr}")
                return 1
            time.sleep(0.2)
            box = b
            last_box = b

        J = np.column_stack(cols)
        try:
            step, *_ = np.linalg.lstsq(J, err, rcond=None)
        except np.linalg.LinAlgError:
            print("ABORT: singular image Jacobian")
            return 1
        step = np.clip(step, -args.max_step, args.max_step)
        qt = list(q0)
        qt[args.yaw_joint - 1] += float(step[0])
        qt[args.pitch_joint - 1] += float(step[1])
        print(
            f"  step: J{args.yaw_joint} {qt[args.yaw_joint-1]:.2f}  "
            f"J{args.pitch_joint} {qt[args.pitch_joint-1]:.2f}"
        )
        ok, merr = move_joints(qt, speed=args.speed)
        if not ok:
            print(f"ABORT: aim move rejected: {merr}")
            return 1
        time.sleep(0.25)

    frame, _ = grab(args.host, args.port)
    b = tracker.update(frame) if frame is not None else None
    out = (
        draw_overlay(
            frame, b, target, label=TARGET_LABELS.get(args.target, args.target)
        )
        if frame is not None
        else None
    )
    if out is not None and args.out:
        cv2.imwrite(args.out, out)
        print("saved", args.out)
    print("final q:", [round(v, 2) for v in (current_q() or [])])
    return 0


def broker_motion_blocked(error) -> bool:
    """True when a broker error means this client may not move the arm."""
    text = str(error or "").lower()
    return any(
        token in text
        for token in ("priority", "not armed", "lease", "not live", "rejected")
    )


JOINT_LIMITS_DEG = {
    1: (-155.0, 155.0),
    2: (-150.0, 100.0),
    3: (-158.0, 158.0),
    4: (-58.0, 123.0),
    5: (-158.0, 158.0),
    6: (-42.0, 55.0),
    7: (-90.0, 90.0),
}
REBOUND_ZONE_DEG = 6.0
REBOUND_INSET_DEG = 4.0
J7_REBOUND_ZONE_DEG = 5.0
J7_REBOUND_INSET_DEG = 3.0


def apply_rebound(qt: list[float], joints) -> list[tuple[int, int]]:
    """Pull wrist targets back inside a soft limit before they reach it.

    Mirrors the teleop's rebound rule: near the high limit target becomes
    ``hi - zone - inset``; near the low limit ``lo + zone + inset``.  Only the
    requested joints are touched.  Returns the ``(joint, side)`` events.
    """
    events: list[tuple[int, int]] = []
    for joint in joints:
        index = int(joint) - 1
        if index < 0 or index >= len(qt):
            continue
        limits = JOINT_LIMITS_DEG.get(int(joint))
        if limits is None:
            continue
        lo, hi = limits
        zone = J7_REBOUND_ZONE_DEG if int(joint) == 7 else REBOUND_ZONE_DEG
        inset = J7_REBOUND_INSET_DEG if int(joint) == 7 else REBOUND_INSET_DEG
        if qt[index] >= hi - zone:
            qt[index] = hi - zone - inset
            events.append((int(joint), 1))
        elif qt[index] <= lo + zone:
            qt[index] = lo + zone + inset
            events.append((int(joint), -1))
    return events


def guide_scan_for_can(
    args, last_box, last_center, template, q_start, deadline=None
):
    """Lost-object scan using the J1-forward-only guidance ratchet."""
    if args.observe:
        return None
    if int(getattr(args, "sweep_joint", 1)) != 1:
        print("lost guide scan: only J1 is supported")
        return None
    q = current_q() or (list(q_start) if q_start is not None else None)
    if q is None:
        print("lost guide scan: no broker q; skip")
        return None
    yaw_step = float(getattr(args, "sweep_yaw_step", 20.0))
    yaw_comp = float(getattr(args, "sweep_yaw_comp", 15.0))
    yaw_back = float(getattr(args, "sweep_yaw_back", 10.0))
    pitch_step = float(getattr(args, "sweep_pitch_step", 10.0))
    j2_comp = float(getattr(args, "sweep_pitch_j2_comp", 8.0))
    j4_comp = float(getattr(args, "sweep_pitch_j4_comp", 3.0))
    pitch_back = float(getattr(args, "sweep_pitch_back", 5.0))
    speed = int(getattr(args, "sweep_guide_speed", 20))
    timeout = float(getattr(args, "sweep_guide_timeout", 10.0))
    max_cycles = max(1, int(getattr(args, "sweep_max_cycles", 30)))
    j1_hi = JOINT_LIMITS_DEG[1][1]
    cap = load_j1_forward_max()
    if cap is not None:
        j1_hi = min(j1_hi, cap)
        print(f"lost guide scan: learned J1 forward cap {cap:.1f} deg")
    print(
        f"lost guide scan: J1 forward-only, yaw={yaw_step:.0f}/"
        f"{yaw_comp:.0f}/{yaw_back:.0f}, "
        f"pitch={pitch_step:.0f}/{j2_comp:.0f}/{j4_comp:.0f}/"
        f"{pitch_back:.0f}, speed={speed}%"
    )

    for cycle in range(1, max_cycles + 1):
        if deadline is not None and time.monotonic() >= deadline:
            print("lost guide scan: search deadline reached")
            return None
        q = current_q()
        if q is None:
            print("lost guide scan: no broker q; abort")
            return None
        frame, _ = grab(args.host, args.port)
        if frame is not None:
            found = find_can(
                frame, last_box, last_center, template, args.redetect_score
            )
            if found:
                box, source = found
                hold = current_q()
                if hold is not None:
                    send_joint_target(hold, speed=speed, fast=False)
                print(f"lost guide scan: found via {source}")
                return box, source
        if float(q[0]) >= j1_hi - 0.3:
            print("lost guide scan: J1 outward limit reached")
            break
        base_yaw = int(getattr(args, "sweep_yaw_dir", 0))
        base_pitch = int(getattr(args, "sweep_pitch_dir", 1))
        if base_yaw == 0:
            yaw_dir = 1 if cycle % 2 == 1 else -1
        else:
            yaw_dir = base_yaw if cycle % 2 == 1 else -base_yaw
        # Alternate the pitch direction too: one cycle up, the next down.
        pitch_dir = base_pitch if cycle % 2 == 1 else -base_pitch
        phases = build_guide_phases(
            q,
            yaw_step=yaw_step,
            yaw_comp=yaw_comp,
            yaw_back=yaw_back,
            pitch_step=pitch_step,
            j2_comp=j2_comp,
            j4_comp=j4_comp,
            pitch_back=pitch_back,
            yaw_dir=yaw_dir,
            pitch_dir=pitch_dir,
        )
        print(
            f"lost guide cycle {cycle}: J1={q[0]:.1f} "
            f"yaw={'right' if yaw_dir > 0 else 'left'} "
            f"pitch={'up' if pitch_dir > 0 else 'down'}"
        )
        for name, target in phases:
            if deadline is not None and time.monotonic() >= deadline:
                print("lost guide scan: search deadline reached")
                return None
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                found = find_can(
                    frame, last_box, last_center, template, args.redetect_score
                )
                if found:
                    box, source = found
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(hold, speed=speed, fast=False)
                    print(f"lost guide scan: found via {source}")
                    return box, source
            ok, error = _guide_move(target, speed, timeout)
            if not ok:
                print(f"lost guide scan: aborted ({error})")
                hold = current_q()
                if hold is not None:
                    send_joint_target(hold, speed=speed, fast=False)
                return None
            print(f"  {name}: q={[round(v, 1) for v in (current_q() or [])]}")
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                found = find_can(
                    frame, last_box, last_center, template, args.redetect_score
                )
                if found:
                    box, source = found
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(hold, speed=speed, fast=False)
                    print(f"lost guide scan: found via {source}")
                    return box, source
    print("lost guide scan: not found")
    return None


def sweep_for_can(args, last_box, last_center, template, q_start, deadline=None):
    """Rotate one joint through its range, checking frames as it moves.

    The default is J1 clockwise from the loss pose to its lower limit, then back
    to the upper limit if ``--sweep-back`` is set.  This covers the full +-155
    degree base range (and, with the camera FOV, the full circle).  Returns
    ``(box, source)`` or None.  Every target still goes through the broker and
    the teleop's guards.
    """
    if args.observe:
        return None
    return guide_scan_for_can(
        args, last_box, last_center, template, q_start, deadline
    )
    joint = int(args.sweep_joint)
    if joint < 1 or joint > 7:
        print(f"lost sweep: bad joint J{joint}")
        return None
    index = joint - 1
    lo, hi = JOINT_LIMITS_DEG.get(joint, (-155.0, 155.0))
    sign = -1.0 if float(args.sweep_sign) < 0 else 1.0
    q = current_q() or (list(q_start) if q_start is not None else None)
    if q is None:
        print("lost sweep: no broker q; skip")
        return None

    start = max(lo, min(hi, float(q[index])))
    if getattr(args, "sweep_full", False):
        # Full clockwise poll: preposition to the start limit, then one
        # continuous clockwise leg through the whole range.  The camera FOV
        # covers the small sector beyond the J1 limits.
        pre = hi if sign < 0 else lo
        main_end = lo if sign < 0 else hi
        legs = []
        if abs(pre - start) > 5.0:
            legs.append(pre)
        legs.append(main_end)
    else:
        first_end = hi if sign > 0 else lo
        legs = [first_end]
        if args.sweep_back:
            other = lo if sign > 0 else hi
            if abs(other - first_end) > 1.0:
                legs.append(other)
    print(
        f"lost sweep: J{joint} start={start:.1f} deg, "
        f"{'cw' if sign < 0 else 'ccw'}, "
        f"speed={args.sweep_speed}% full={getattr(args, 'sweep_full', False)}"
    )

    for leg_number, leg_end in enumerate(legs, start=1):
        q = current_q()
        if q is None:
            print("lost sweep: no broker q; abort")
            return None
        current = float(q[index])
        if abs(leg_end - current) < 1.0:
            continue
        direction = 1 if leg_end > current else -1
        ok, error = send_sweep(
            joint,
            direction,
            args.sweep_speed,
            pitch_joint=int(getattr(args, "sweep_pitch_joint", 0)),
            pitch_amplitude=float(
                getattr(args, "sweep_pitch_amplitude", 0.0)
            ),
            pitch_period=float(getattr(args, "sweep_pitch_period", 3.0)),
        )
        if not ok:
            print(
                f"lost sweep: continuous sweep rejected ({error}); "
                "restart the teleop to load the sweep command"
            )
            return None
        print(
            f"lost sweep leg {leg_number}: J{joint} "
            f"{current:.1f} -> {leg_end:.1f} continuous "
            f"({'ccw' if direction > 0 else 'cw'})"
        )
        last_q = current
        last_move = time.monotonic()
        while True:
            if deadline is not None and time.monotonic() >= deadline:
                print("lost sweep: search deadline reached")
                hold = current_q()
                if hold is not None:
                    send_joint_target(hold, speed=args.sweep_speed, fast=True)
                return None
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                found = find_can(
                    frame, last_box, last_center, template,
                    args.redetect_score,
                )
                if found:
                    box, source = found
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(
                            hold, speed=args.sweep_speed, fast=True
                        )
                    print(f"lost sweep: found via {source}")
                    return box, source
            q = current_q()
            if q is not None:
                current = float(q[index])
                if (
                    direction > 0 and current >= leg_end - 1.0
                ) or (
                    direction < 0 and current <= leg_end + 1.0
                ):
                    break
                if abs(current - last_q) >= 0.25:
                    last_q = current
                    last_move = time.monotonic()
                elif time.monotonic() - last_move > 2.0:
                    print("lost sweep: no joint motion; abort")
                    hold = current_q()
                    if hold is not None:
                        send_joint_target(
                            hold, speed=args.sweep_speed, fast=True
                        )
                    return None
            time.sleep(0.03)

    frame, _ = grab(args.host, args.port)
    if frame is not None:
        found = find_can(
            frame, last_box, last_center, template, args.redetect_score
        )
        if found:
            box, source = found
            hold = current_q()
            if hold is not None:
                send_joint_target(hold, speed=args.sweep_speed, fast=True)
            print(f"lost sweep: found via {source}")
            return box, source
    print("lost sweep: not found in full range")
    return None


def calibrate_image_jacobian(args, tracker, frame, box, target):
    """Probe J6/J4 and measure the local pixel response for the PID loop.

    The static (-7.5,-1)/(-1,-15) Jacobian is only a guess; at an extended
    pose the real J4 response can be ~1 px/deg, which makes vertical alignment
    feel dead.  Probing +--calibrate-deg gives the actual 2x2 matrix.
    """
    q0 = current_q()
    if q0 is None:
        return None
    probe = max(0.5, float(args.calibrate_deg))
    base = box_center(box)
    columns = []
    try:
        for joint in (int(args.yaw_joint), int(args.pitch_joint)):
            qt = list(q0)
            qt[joint - 1] += probe
            ok, error = move_joints(
                qt,
                speed=args.speed,
                timeout=max(4.0, args.move_timeout),
            )
            if not ok:
                print(f"calibrate: J{joint} probe failed ({error})")
                return None
            time.sleep(0.2)
            frame2, _ = grab(args.host, args.port)
            box2 = tracker.update(frame2) if frame2 is not None else None
            if (
                box2 is not None
                and frame2 is not None
                and not target_box_ok(frame2, box2, target)
            ):
                box2 = None
            if box2 is None and frame2 is not None:
                box2 = reseed_target(frame2, box, target)
            if box2 is None:
                print(f"calibrate: target lost during J{joint} probe")
                return None
            center = box_center(box2)
            columns.append(
                [
                    (center[0] - base[0]) / probe,
                    (center[1] - base[1]) / probe,
                ]
            )
            print(
                f"calibrate J{joint}: "
                f"d(px)/d(deg)=({columns[-1][0]:+.1f},{columns[-1][1]:+.1f})"
            )
            ok, error = move_joints(
                q0,
                speed=args.speed,
                timeout=max(4.0, args.move_timeout),
            )
            if not ok:
                print(f"calibrate: restore after J{joint} failed ({error})")
                return None
            time.sleep(0.2)
            frame3, _ = grab(args.host, args.port)
            box3 = tracker.update(frame3) if frame3 is not None else None
            if (
                box3 is not None
                and frame3 is not None
                and target_box_ok(frame3, box3, target)
            ):
                tracker = CsrtTracker(frame3, box3)
                box = box3
                base = box_center(box3)
        matrix = np.column_stack(columns)
        np.linalg.inv(matrix)
        return matrix
    except (np.linalg.LinAlgError, ValueError):
        return None
    finally:
        # Always return to the measured start if a probe aborted.
        current = current_q()
        if current is not None and max(
            abs(a - b) for a, b in zip(current, q0)
        ) > 2.0:
            move_joints(
                q0,
                speed=args.speed,
                timeout=max(4.0, args.move_timeout),
            )


# ---------------------------------------------------------------- assess ---
def _assess_detect(args, near=None):
    frame, _ = grab(args.host, args.port)
    if frame is None:
        return None, None
    box = detect_target(frame, near=near, target=args.target)
    return frame, box


def cmd_assess(args):
    """Measure the local image response and available travel of J6/J4."""
    q0 = current_q()
    if q0 is None:
        print("ABORT: no broker q")
        return 1
    if not args.execute:
        frame, box = _assess_detect(args)
        print(
            f"assess J6/J4 at q=[{', '.join(f'{v:.1f}' for v in q0)}] "
            f"target={args.target} box={box}"
        )
        print("DRY RUN: add --execute to probe +-deg and restore")
        return 0
    state = broker_state()
    if state is None:
        print("ABORT: broker not live")
        return 1
    fault = _explore_fault(state.get("status"))
    if fault:
        print(f"ABORT: {fault}; holding")
        return 1
    frame, box = _assess_detect(args)
    if box is None:
        print(f"ABORT: no {args.target} target visible")
        return 1
    base = box_center(box)
    probe = max(0.5, float(args.assess_deg))
    timeout = max(3.0, float(args.assess_timeout))
    print(
        f"assess: q={[round(v, 1) for v in q0]} box={box} "
        f"center=({base[0]:.0f},{base[1]:.0f}) probe=+-{probe:.1f}deg"
    )

    columns = {}
    samples = []
    try:
        for joint in (6, 4):
            responses = []
            for delta in (probe, -probe):
                qt = list(q0)
                qt[joint - 1] += delta
                lo, hi = JOINT_LIMITS_DEG[joint]
                qt[joint - 1] = max(lo + 2.0, min(hi - 2.0, qt[joint - 1]))
                actual = float(qt[joint - 1] - q0[joint - 1])
                if abs(actual) < 0.2:
                    print(f"J{joint} {delta:+.1f}: skipped at limit")
                    continue
                ok, error = move_joints(
                    qt, speed=args.speed, timeout=timeout, fast=False
                )
                if not ok:
                    print(f"J{joint} {delta:+.1f}: move failed ({error})")
                    continue
                time.sleep(0.35)
                _frame, box2 = _assess_detect(
                    args, near=box_center(box) if box is not None else base
                )
                if box2 is None:
                    print(f"J{joint} {delta:+.1f}: target lost")
                else:
                    center = box_center(box2)
                    du = (center[0] - base[0]) / actual
                    dv = (center[1] - base[1]) / actual
                    responses.append((du, dv))
                    samples.append(
                        {
                            "joint": joint,
                            "delta_deg": round(actual, 3),
                            "du_per_deg": round(du, 3),
                            "dv_per_deg": round(dv, 3),
                            "center": [round(center[0], 1), round(center[1], 1)],
                            "box": [int(v) for v in box2],
                        }
                    )
                    print(
                        f"J{joint} {delta:+.1f}deg: "
                        f"du/d={du:+.2f} dv/d={dv:+.2f} "
                        f"center=({center[0]:.0f},{center[1]:.0f})"
                    )
                ok, error = move_joints(
                    q0, speed=args.speed, timeout=timeout, fast=False
                )
                if not ok:
                    print(f"J{joint} restore failed ({error})")
                time.sleep(0.35)
                _frame, boxr = _assess_detect(args, near=base)
                if boxr is not None:
                    box = boxr
                    base = box_center(boxr)
            if responses:
                arr = np.array(responses)
                columns[joint] = arr.mean(axis=0)
                print(
                    f"J{joint} mean: "
                    f"du/d={columns[joint][0]:+.2f} "
                    f"dv/d={columns[joint][1]:+.2f}"
                )
    finally:
        current = current_q()
        if current is not None and max(
            abs(a - b) for a, b in zip(current, q0)
        ) > 2.0:
            move_joints(q0, speed=args.speed, timeout=timeout, fast=False)

    if 4 in columns:
        j4 = columns[4]
        lo, hi = JOINT_LIMITS_DEG[4]
        q4 = q0[3]
        down_px = (q4 - lo) * abs(float(j4[1]))
        up_px = (hi - q4) * abs(float(j4[1]))
        print(
            f"J4 range {lo:.1f}..{hi:.1f} at {q4:.1f}: "
            f"down {q4-lo:.1f}deg ~{down_px:.0f}px, "
            f"up {hi-q4:.1f}deg ~{up_px:.0f}px"
        )
    if 6 in columns:
        j6 = columns[6]
        lo, hi = JOINT_LIMITS_DEG[6]
        q6 = q0[5]
        right_px = (q6 - lo) * abs(float(j6[0]))
        left_px = (hi - q6) * abs(float(j6[0]))
        print(
            f"J6 range {lo:.1f}..{hi:.1f} at {q6:.1f}: "
            f"right {q6-lo:.1f}deg ~{right_px:.0f}px, "
            f"left {hi-q6:.1f}deg ~{left_px:.0f}px"
        )
    if box is not None:
        c = box_center(box)
        print(
            f"target center=({c[0]:.0f},{c[1]:.0f}) "
            f"margins L={c[0]:.0f} R={640-c[0]:.0f} "
            f"T={c[1]:.0f} B={480-c[1]:.0f}"
        )

    out_dir = Path(args.out_dir) / "assess"
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        payload = {
            "saved_at": time.time(),
            "target": args.target,
            "q0": [round(float(v), 3) for v in q0],
            "probe_deg": probe,
            "samples": samples,
            "jacobian": {
                str(joint): [round(float(v), 3) for v in columns[joint]]
                for joint in columns
            },
        }
        path = out_dir / f"assess-{stamp}.json"
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"assess saved: {path}")
    except Exception as exc:  # noqa: BLE001
        print(f"assess save failed: {type(exc).__name__}: {exc}")
    return 0


def j2_pitch_assist_step(q0, step, raw_err_v, j4_coeff, args):
    """Return (dJ2, dJ4, missing_px) when J4 is commanded past a limit.

    J2 is the coarse pitch backup and J4 reverse-compensates:
    low J4 limit  -> J2 down, J4 up;
    high J4 limit -> J2 up,   J4 down.
    The pair supplies the image motion J4 can no longer reach.
    """
    margin = max(0.0, float(getattr(args, "j4_soft_margin", 0.0)))
    lo4, hi4 = JOINT_LIMITS_DEG[4]
    lo4 += margin
    hi4 -= margin
    if lo4 >= hi4:
        return 0.0, 0.0, 0.0
    desired4 = float(q0[3]) + float(step[1])
    missing = 0.0
    if desired4 < lo4 and raw_err_v > args.deadband:
        missing = (desired4 - lo4) * float(j4_coeff)
    elif desired4 > hi4 and raw_err_v < -args.deadband:
        missing = (desired4 - hi4) * float(j4_coeff)
    if abs(missing) <= 1.0:
        return 0.0, 0.0, 0.0
    coeff = abs(float(args.j2_response)) - abs(
        float(args.j2_j4_ratio)
    ) * abs(float(j4_coeff))
    if coeff <= 2.0:
        return 0.0, 0.0, float(missing)
    d2 = -missing / coeff
    limit = abs(float(args.j2_assist_max_step))
    d2 = max(-limit, min(limit, d2))
    d4 = -float(args.j2_j4_ratio) * d2
    return float(d2), float(d4), float(missing)


# ----------------------------------------------------------------- follow ---
def cmd_follow(args):
    """Autonomous continuous visual servo: the tracker itself keeps the gripper
    aimed at the tracked object (no operator decision per step).

    A sliding window estimates the can's pixel velocity and the servo aims at
    the predicted centre, so the arm leads a moving target instead of chasing
    stale measurements.  By default each new joint target is streamed without
    waiting for the previous move to settle; ``--wait`` restores stop-and-go.
    """
    target = (args.target_u, args.target_v)
    status_path = Path(args.status_json) if args.status_json else None
    stop_path = Path(args.stop_file) if args.stop_file else None

    def publish_status(state: str, **fields) -> None:
        if status_path is None:
            return
        now = time.monotonic()
        if now - publish_status.last < 0.25:
            return
        publish_status.last = now
        payload = {
            "ts": time.time(),
            "state": state,
            "target": args.target,
            **fields,
        }
        try:
            tmp = status_path.with_suffix(".json.tmp")
            tmp.write_text(
                json.dumps(payload, separators=(",", ":")), encoding="utf-8"
            )
            tmp.replace(status_path)
        except OSError:
            pass

    publish_status.last = 0.0
    if not args.observe and broker_state() is None:
        print("ABORT: broker not live")
        return 1
    home_pose = list(RESTORE_POSE)
    if args.home_pose:
        try:
            values = [float(v) for v in args.home_pose.split(",")]
            if len(values) != 7:
                raise ValueError
            home_pose = values
        except ValueError:
            print("ABORT: --home-pose needs 7 comma-separated degrees")
            return 1
    try:
        rebound_joints = [
            int(v) for v in args.rebound_joints.split(",") if v.strip()
        ]
    except ValueError:
        print("ABORT: --rebound-joints must be comma-separated joint numbers")
        return 1
    j6 = np.array(args.j6_response, dtype=float)   # (du/dJ6, dv/dJ6)
    j4 = np.array(args.j4_response, dtype=float)   # (du/dJ4, dv/dJ4)
    J = np.column_stack([j6, j4])
    try:
        J_inv = np.linalg.inv(J)
    except np.linalg.LinAlgError:
        print("ABORT: singular image Jacobian")
        return 1
    predictor = CenterWindow(
        window_s=args.predict_window,
        min_samples=args.predict_min_samples,
        max_predict_px=args.predict_max_px,
        max_speed_px_s=args.predict_max_speed,
    )
    motion_history = MotionChain(
        window_s=max(0.5, float(args.predict_window) * 2.0),
        min_samples=3,
        max_predict_px=0.0,
        max_speed_px_s=0.0,
    )
    pid = PID2(
        kp=args.pid_kp,
        ki=args.pid_ki,
        kd=args.pid_kd,
        integral_max=args.pid_integral_max,
        deriv_filter=args.pid_deriv_filter,
        out_max=args.pid_out_max,
    )
    mode = "observe" if args.observe else ("wait" if args.wait else "servo")
    print(f"image Jacobian deg->px: J6={j6}, J4={j4}")
    print(
        f"target px: ({target[0]:.0f},{target[1]:.0f}) "
        f"deadband={args.deadband}px mode={mode} "
        f"pid={'on' if args.pid else 'off'} "
        f"predict={'on' if (args.predict and not args.pid) else 'off'}"
    )
    if args.pid:
        print(f"pid: {pid.describe()}")
    elif args.predict:
        print(
            f"sliding window: {args.predict_window:.2f}s, lead "
            f"{args.predict_lead:.2f}s, max {args.predict_max_px:.0f}px"
        )
    print(
        f"lost: image={args.image_search_s:.1f}s, "
        f"J{args.sweep_joint} sweep, home after {args.lost_home_s:.1f}s "
        f"(on={args.home_on_lost}); rebound joints={rebound_joints}"
    )

    frame, _ = grab(args.host, args.port)
    if frame is None:
        print("ABORT: no camera frame")
        return 1
    global TARGET_TEMPLATE
    seed = parse_seed_box(args.seed_box)
    if seed is not None:
        box = pad_box(seed, 6, frame.shape)
    elif args.target in ("silver", "sam"):
        print(f"ABORT: {args.target} target needs --seed-box x,y,w,h")
        return 1
    else:
        box = detect_target(frame, target=args.target)
    if box is None and seed is None and args.restore_pose and not args.observe:
        print("target not visible -> restoring known-good pose")
        ok, err = move_joints(RESTORE_POSE, speed=args.speed, timeout=25)
        print("restore:", ok, err)
        time.sleep(0.5)
        frame, _ = grab(args.host, args.port)
        box = detect_target(frame, target=args.target)
    if box is None and getattr(args, "wait_target", False):
        print(f"waiting for {args.target} target...")
        publish_status("waiting")
        deadline = time.monotonic() + max(
            1.0, float(getattr(args, "wait_target_timeout", 120.0))
        )
        while time.monotonic() < deadline:
            if stop_path is not None and stop_path.exists():
                print("stop file detected while waiting; aborting")
                publish_status("stopped")
                return 1
            frame, _ = grab(args.host, args.port)
            if frame is not None:
                box = detect_target(frame, target=args.target)
                if box is not None:
                    print("target found; starting follow")
                    break
                if args.window:
                    out = draw_overlay(
                        frame,
                        None,
                        target,
                        label=TARGET_LABELS.get(args.target, args.target),
                    )
                    cv2.putText(
                        out,
                        "WAIT TARGET",
                        (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.55,
                        (0, 0, 255),
                        2,
                        cv2.LINE_AA,
                    )
                    cv2.imshow("NERO Track | Live", out)
                    cv2.waitKey(1)
            publish_status("waiting")
            time.sleep(0.1)
    if box is None:
        print(f"ABORT: {args.target} target not found")
        if args.window:
            cv2.destroyAllWindows()
        return 1
    box = pad_box(box, 6, frame.shape)
    tracker = CsrtTracker(frame, box)
    predictor.reset(); pid.reset()
    predictor.push(time.monotonic(), box_center(box))
    motion_history.reset()
    motion_history.push(time.monotonic(), box_center(box))
    last_good_box = box
    last_good_center = box_center(box)
    template = frame[
        box[1] : box[1] + box[3], box[0] : box[0] + box[2]
    ].copy()
    TARGET_TEMPLATE = template.copy()
    last_template_time = time.monotonic()
    print("seeded:", box)
    publish_status(
        "tracking",
        box=[int(v) for v in box],
        measured=[round(v, 1) for v in box_center(box)],
        velocity=[0.0, 0.0],
    )

    if args.calibrate and not args.observe:
        calibrated = calibrate_image_jacobian(
            args, tracker, frame, box, args.target
        )
        if calibrated is not None:
            try:
                J_inv = np.linalg.inv(calibrated)
                print(
                    "calibrated Jacobian deg->px: "
                    f"J{args.yaw_joint}={np.round(calibrated[:, 0], 2)}, "
                    f"J{args.pitch_joint}={np.round(calibrated[:, 1], 2)}"
                )
            except np.linalg.LinAlgError:
                print("calibration singular; keeping static Jacobian")
        # Probes moved the camera; take a fresh frame and re-seed cleanly.
        frame, _ = grab(args.host, args.port)
        if frame is not None:
            seed = parse_seed_box(args.seed_box)
            if seed is not None:
                box = pad_box(seed, 6, frame.shape)
            else:
                fresh = detect_target(frame, target=args.target)
                if fresh is not None:
                    box = pad_box(fresh, 6, frame.shape)
            tracker = CsrtTracker(frame, box)
            predictor.reset(); pid.reset()
            predictor.push(time.monotonic(), box_center(box))
            motion_history.reset()
            motion_history.push(time.monotonic(), box_center(box))
            last_good_box = box
            last_good_center = box_center(box)
            template = frame[
                box[1] : box[1] + box[3], box[0] : box[0] + box[2]
            ].copy()
            TARGET_TEMPLATE = template.copy()
            last_template_time = time.monotonic()
            print("post-calibration seed:", box)

    sam = None
    sam_seq = 0
    sam_last_submit = 0.0
    if args.sam or args.target == "sam":
        try:
            from sam_anchor import SamAnchor

            sam_model = str(args.sam_model)
            if not Path(sam_model).is_absolute():
                sam_model = str(config.models_dir() / sam_model)
            sam = SamAnchor(
                sam_model,
                device=args.sam_device,
                imgsz=args.sam_imgsz,
                min_score=args.sam_min_score,
            )
            sam.submit(frame, box)
            sam_last_submit = time.monotonic()
            print(
                f"sam anchor: device={args.sam_device} "
                f"imgsz={args.sam_imgsz} every={args.sam_every:.1f}s"
            )
        except Exception as exc:  # noqa: BLE001
            print(f"sam anchor init failed: {type(exc).__name__}: {exc}")
            sam = None

    frame = None
    b = None
    status_text = f"TRACK {args.target}"
    t_start = time.monotonic()
    lost_at = None
    lost_velocity = (0.0, 0.0)
    sweep_done = False
    frame_count = 0
    moves = 0
    last_log = 0.0
    last_move_log = 0.0
    last_rebound_log = 0.0
    last_j2_log = 0.0
    last_sent = None
    while True:
        if stop_path is not None and stop_path.exists():
            print("stop file detected; follow stopped")
            status_text = "STOPPED"
            publish_status("stopped")
            break
        if args.duration and time.monotonic() - t_start > args.duration:
            print("duration reached; follow stopped")
            publish_status("stopped")
            break
        if args.window and frame is not None:
            out = draw_overlay(
                frame,
                b,
                target,
                label=TARGET_LABELS.get(args.target, args.target),
            )
            cv2.putText(
                out,
                status_text,
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (30, 30, 30),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                out,
                status_text,
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (235, 235, 235),
                1,
                cv2.LINE_AA,
            )
            cv2.imshow("NERO Track | Live", out)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
        frame, _ = grab(args.host, args.port)
        if frame is None:
            time.sleep(0.1)
            continue
        b = tracker.update(frame)
        frame_count += 1
        if sam is not None:
            now_sam = time.monotonic()
            if now_sam - sam_last_submit >= args.sam_every:
                sam.submit(frame, b if b is not None else last_good_box)
                sam_last_submit = now_sam
            sam_result = sam.latest()
            if sam_result is not None and sam_result.seq != sam_seq:
                sam_seq = sam_result.seq
                if sam.reference() is None and sam_result.score < 0.80:
                    # Bootstrap: the object may be clipped at the frame edge.
                    # Keep the operator's CSRT seed instead of re-seeding to a
                    # low-confidence strip; wait for a full mask.
                    print(
                        f"sam warm-up: score={sam_result.score:.2f} "
                        f"fill={sam_result.fill:.2f}; CSRT keeps the seed"
                    )
                elif sam.validate(sam_result):
                    print(
                        f"sam anchor #{sam_result.seq}: "
                        f"score={sam_result.score:.2f} "
                        f"fill={sam_result.fill:.2f} "
                        f"area={sam_result.area} bbox={sam_result.bbox}"
                    )
                    if b is None or box_iou(b, sam_result.bbox) < 0.20:
                        b = pad_box(sam_result.bbox, 6, frame.shape)
                        tracker = CsrtTracker(frame, b)
                        predictor.reset(); pid.reset()
                        print(f"sam re-seed at {b}")
                else:
                    print(
                        f"sam reject: score={sam_result.score:.2f} "
                        f"fill={sam_result.fill:.2f} "
                        f"area={sam_result.area}"
                    )
                    b = None
        if b is not None and not target_box_ok(frame, b, args.target):
            print(f"tracker box lost the {args.target} target; reseeding")
            b = reseed_target(frame, last_good_box, args.target)
            if b is not None:
                tracker = CsrtTracker(frame, b)
                predictor.reset(); pid.reset()
                print(f"reseeded from {args.target}")
        if (
            b is not None
            and args.target not in ("silver", "sam")
            and args.green_check_every > 0
            and frame_count % args.green_check_every == 0
        ):
            check_box = reseed_target(frame, b, args.target)
            if (
                check_box is not None
                and box_iou(b, check_box) < args.green_iou_min
            ):
                print(f"tracker drift; reseeding from {args.target}")
                b = check_box
                tracker = CsrtTracker(frame, b)
                predictor.reset(); pid.reset()
        if b is None:
            status_text = "LOST: motion image search"
            if lost_at is None:
                lost_at = time.monotonic()
                lost_velocity = motion_history.velocity()
                print(
                    "tracker lost; motion "
                    f"v=({lost_velocity[0]:+.0f},{lost_velocity[1]:+.0f})px/s"
                )
                publish_status(
                    "lost",
                    lost_velocity=[
                        round(lost_velocity[0], 1),
                        round(lost_velocity[1], 1),
                    ],
                    last_box=[int(v) for v in last_good_box]
                    if last_good_box is not None
                    else None,
                )
            found = find_can(
                frame,
                last_good_box,
                last_good_center,
                template,
                args.redetect_score,
                velocity=lost_velocity,
                lost_at=lost_at,
            )
            if found is not None:
                b, source = found
                tracker = CsrtTracker(frame, b)
                predictor.reset(); pid.reset()
                motion_history.reset()
                motion_history.push(time.monotonic(), box_center(b))
                print(f"re-found via {source}")
        if b is None and args.lost_search:
            print(f"tracker lost; image search {args.image_search_s:.1f}s")
            image_deadline = time.monotonic() + args.image_search_s
            if args.home_on_lost and lost_at is not None:
                image_deadline = min(
                    image_deadline, lost_at + args.lost_home_s
                )
            while time.monotonic() < image_deadline:
                frame2, _ = grab(args.host, args.port)
                if frame2 is not None:
                    found = find_can(
                        frame2,
                        last_good_box,
                        last_good_center,
                        template,
                        args.redetect_score,
                        velocity=lost_velocity,
                        lost_at=lost_at,
                    )
                    if found is not None:
                        b, source = found
                        frame = frame2
                        tracker = CsrtTracker(frame, b)
                        predictor.reset(); pid.reset()
                        motion_history.reset()
                        motion_history.push(
                            time.monotonic(), box_center(b)
                        )
                        print(f"re-found via {source}")
                        break
                time.sleep(0.03)
        if (
            b is None
            and args.lost_search
            and not args.observe
            and not sweep_done
        ):
            status_text = "LOST: continuous 2D J1 sweep"
            q_loss = current_q()
            full_sweep = bool(getattr(args, "sweep_full", False))
            sweep_deadline = (
                None
                if full_sweep
                else (
                    lost_at + args.lost_home_s
                    if (args.home_on_lost and lost_at is not None)
                    else None
                )
            )
            found = None
            if not args.observe and getattr(args, "motion_scan", True):
                found = motion_scan_for_can(
                    args,
                    last_good_box,
                    last_good_center,
                    template,
                    lost_velocity,
                    lost_at,
                    q_loss,
                    deadline=sweep_deadline,
                )
            if found is None:
                found = sweep_for_can(
                    args,
                    last_good_box,
                    last_good_center,
                    template,
                    q_loss,
                    deadline=sweep_deadline,
                )
            if found is not None:
                frame, _ = grab(args.host, args.port)
                if frame is not None:
                    refine = find_can(
                        frame,
                        found[0],
                        box_center(found[0]),
                        template,
                        args.redetect_score,
                    )
                    b = refine[0] if refine is not None else found[0]
                    tracker = CsrtTracker(frame, b)
                    predictor.reset(); pid.reset()
                    motion_history.reset()
                    motion_history.push(
                        time.monotonic(), box_center(b)
                    )
                    print(f"re-found after lost look via {found[1]}")
            else:
                # One physical sweep per loss episode; after that keep the
                # cheaper image search until the home timeout expires.
                sweep_done = True
                if full_sweep and args.home_on_lost and lost_at is not None:
                    # A full clockwise poll can take longer than lost-home-s;
                    # let it finish, then start a fresh home timer.
                    lost_at = time.monotonic()
                    print("full clockwise poll done; restarting home timer")
        if b is None:
            predictor.reset(); pid.reset()
            elapsed = (
                None if lost_at is None else time.monotonic() - lost_at
            )
            if (
                args.home_on_lost
                and not args.observe
                and elapsed is not None
                and elapsed >= args.lost_home_s
            ):
                status_text = "LOST: homing horizontal"
                publish_status("homing")
                print(
                    f"lost for {args.lost_home_s:.1f}s; "
                    f"homing horizontal {home_pose}"
                )
                ok, err = move_pose_stepped(
                    home_pose,
                    speed=args.home_speed,
                    timeout=args.home_timeout,
                )
                print(f"home: {ok} {err or ''}")
                break
            if (
                not args.home_on_lost
                and elapsed is not None
                and elapsed > args.lost_grace_s
            ):
                print("tracker lost too long; follow stopped (arm holds)")
                break
            if (
                elapsed is not None
                and elapsed >= args.lost_home_s
            ):
                print("lost search timeout; follow stopped (arm holds)")
                break
            time.sleep(0.15)
            continue
        lost_at = None
        lost_velocity = (0.0, 0.0)
        sweep_done = False
        box = b
        now = time.monotonic()
        measured = box_center(box)
        last_good_box = box
        last_good_center = measured
        if now - last_template_time >= args.template_update_s:
            x, y, w, h = [int(v) for v in box]
            crop = frame[
                max(0, y) : max(0, y + h), max(0, x) : max(0, x + w)
            ]
            if crop.size:
                template = crop.copy()
                last_template_time = now
        predictor.push(now, measured)
        motion_history.push(
            now,
            measured,
            max_jump_px=max(60.0, 0.9 * max(box[2], box[3])),
        )
        vx, vy = predictor.velocity()
        publish_status(
            "tracking",
            box=[int(v) for v in box],
            measured=[round(measured[0], 1), round(measured[1], 1)],
            error=[round(target[0] - measured[0], 1), round(target[1] - measured[1], 1)],
            velocity=[round(vx, 1), round(vy, 1)],
        )
        prediction = None
        if args.predict and not args.pid:
            prediction = predictor.predict(args.predict_lead, frame.shape)
        if prediction is not None:
            aim_u, aim_v = float(prediction[0]), float(prediction[1])
        else:
            aim_u, aim_v = measured

        raw_err = np.array([target[0] - measured[0], target[1] - measured[1]])
        err = raw_err if args.pid else np.array(
            [target[0] - aim_u, target[1] - aim_v]
        )
        mag = float(np.hypot(*err))
        status_text = f"TRACK {args.target} |e|={mag:.0f}px"
        if args.pid:
            if mag > args.deadband:
                control = pid.update(raw_err, now)
            else:
                pid.reset()
                control = np.zeros(2, dtype=np.float64)
        else:
            control = err * args.gain
        step = J_inv @ control
        step = np.clip(step, -args.max_step, args.max_step)

        if now - last_log > 1.0:
            print(
                f"err=({err[0]:+.1f},{err[1]:+.1f}) |e|={mag:.1f}px "
                f"raw=({raw_err[0]:+.1f},{raw_err[1]:+.1f}) "
                f"measured=({measured[0]:.0f},{measured[1]:.0f}) "
                f"aim=({aim_u:.0f},{aim_v:.0f}) "
                f"v=({vx:+.0f},{vy:+.0f})px/s box={box}"
            )
            last_log = now
        if args.observe:
            if mag > args.deadband and now - last_move_log >= args.log_s:
                print(
                    f"observe step (not sent): "
                    f"J6 {step[0]:+.2f} deg, J4 {step[1]:+.2f} deg"
                )
                last_move_log = now
            time.sleep(args.loop_s)
            continue
        q0 = current_q()
        if q0 is None:
            print("no broker state; retry")
            time.sleep(0.2)
            continue
        qt = list(q0)
        visual_step = False
        if mag > args.deadband and float(np.max(np.abs(step))) >= args.min_step:
            qt[5] += float(step[0])
            qt[3] += float(step[1])
            visual_step = True
        j4_margin = max(0.0, float(getattr(args, "j4_soft_margin", 0.0)))
        lo4_soft = JOINT_LIMITS_DEG[4][0] + j4_margin
        hi4_soft = JOINT_LIMITS_DEG[4][1] - j4_margin
        qt[3] = max(lo4_soft, min(hi4_soft, qt[3]))
        qt[5] = max(-42.0, min(55.0, qt[5]))
        # Keep the requested lead inside the teleop's own 8 deg guard so the
        # integrator does not wind up a goal far ahead of the measured pose.
        for index in (5, 3):
            lead = qt[index] - q0[index]
            if abs(lead) > args.lead_deg:
                qt[index] = q0[index] + float(np.copysign(args.lead_deg, lead))
        j2_text = ""
        if getattr(args, "j2_pitch_assist", False) and visual_step:
            d2, d4, missing = j2_pitch_assist_step(
                q0, step, raw_err[1], j4[1], args
            )
            if abs(d2) > 1e-6 or abs(d4) > 1e-6:
                lo2, hi2 = JOINT_LIMITS_DEG[2]
                new2 = max(lo2 + 2.0, min(hi2 - 2.0, qt[1] + d2))
                new4 = max(lo4_soft, min(hi4_soft, qt[3] + d4))
                if abs(new2 - qt[1]) > 1e-6:
                    j2_text = f" J2 {q0[1]:.1f}->{new2:.1f}"
                qt[1] = new2
                qt[3] = new4
                if now - last_j2_log >= args.log_s:
                    print(
                        f"J2 assist: J2 {q0[1]:.1f}->{qt[1]:.1f} "
                        f"J4 {q0[3]:.1f}->{qt[3]:.1f} "
                        f"(J4 saturated, missing {missing:+.0f}px)"
                    )
                    last_j2_log = now
        # Self-rescue: if J6/J7 is close to a soft limit, pull the target
        # back inside.  This runs even when the object is centered, so a stuck
        # wrist is nudged inward instead of being held at the limit.
        rebound_events = apply_rebound(qt, rebound_joints)
        if rebound_events and now - last_rebound_log >= args.log_s:
            print(
                "rebound: "
                + ", ".join(
                    f"J{joint} {'high' if side > 0 else 'low'}"
                    for joint, side in rebound_events
                )
            )
            last_rebound_log = now
        if not visual_step and not rebound_events:
            time.sleep(args.idle_s)
            continue
        if last_sent is not None and max(
            abs(a - b) for a, b in zip(qt, last_sent)
        ) < args.min_command_deg:
            time.sleep(args.loop_s)
            continue

        if args.wait:
            ok, merr = move_joints(
                qt,
                speed=args.speed,
                timeout=args.move_timeout,
                fast=args.servo_fast,
            )
            moves += 1
            if now - last_move_log >= args.log_s or not ok:
                print(
                    f"move #{moves}: err=({err[0]:+.0f},{err[1]:+.0f}) -> "
                    f"J6 {q0[5]:.2f}->{qt[5]:.2f} J4 {q0[3]:.2f}->{qt[3]:.2f}"
                    f"{j2_text} "
                    f"[{ok} {merr or ''}]"
                )
                last_move_log = now
            if not ok:
                if broker_motion_blocked(merr):
                    print(f"broker blocked motion; follow stopped ({merr})")
                    break
                if merr == "goto timeout":
                    print("move timeout; continue")
            time.sleep(args.settle_s)
        else:
            ok, merr = send_joint_target(
                qt, speed=args.speed, fast=args.servo_fast
            )
            moves += 1
            if ok:
                last_sent = list(qt)
            if now - last_move_log >= args.log_s or not ok:
                print(
                    f"servo #{moves}: err=({err[0]:+.0f},{err[1]:+.0f}) -> "
                    f"J6 {q0[5]:.2f}->{qt[5]:.2f} J4 {q0[3]:.2f}->{qt[3]:.2f}"
                    f"{j2_text} "
                    f"[{ok} {merr or ''}]"
                )
                last_move_log = now
            if not ok:
                if broker_motion_blocked(merr):
                    print(f"broker blocked motion; follow stopped ({merr})")
                    break
                # A transient command-slot conflict: wait for the next tick.
                print(f"servo rejected; continue ({merr})")
            time.sleep(args.loop_s)
    if sam is not None:
        sam.stop()
    if args.window:
        cv2.destroyAllWindows()
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "command",
        choices=[
            "preview",
            "aim",
            "follow",
            "guide",
            "explore",
            "home",
            "assess",
        ],
    )
    ap.add_argument("--host", default=config.camera_host())
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument(
        "--target",
        choices=("green", "white", "silver", "sam"),
        default="green",
        help="green = green drink can; white = bright white box; silver = metallic object; "
        "sam = seeded object with SAM anchor (both need --seed-box)",
    )
    ap.add_argument(
        "--seed-box",
        default="",
        help="initial x,y,w,h in the current frame (required for silver)",
    )
    ap.add_argument(
        "--sam",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="run a background SAM 2.1 anchor (target=sam enables it too)",
    )
    ap.add_argument(
        "--sam-model",
        default="sam2.1_t.pt",
        help="Ultralytics-compatible SAM 2.1 checkpoint (relative paths resolve in RA_MODELS_DIR)",
    )
    ap.add_argument(
        "--sam-device", default="cpu", help="cpu (default) or cuda:0"
    )
    ap.add_argument("--sam-imgsz", type=int, default=640)
    ap.add_argument(
        "--sam-every",
        type=float,
        default=2.0,
        help="minimum seconds between SAM anchor requests",
    )
    ap.add_argument(
        "--sam-min-score",
        type=float,
        default=0.70,
        help="minimum SAM mask confidence",
    )
    ap.add_argument(
        "--white-min-score",
        type=float,
        default=0.60,
        help="minimum white-box confidence (fill/aspect/size/lower position)",
    )
    ap.add_argument(
        "--silver-min-score",
        type=float,
        default=0.45,
        help="minimum silver template/edge confidence",
    )
    ap.add_argument(
        "--silver-min-edge",
        type=float,
        default=0.030,
        help="minimum Canny edge density inside a silver box",
    )
    ap.add_argument(
        "--silver-validate",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="validate every silver box against the seed template/edges; "
        "--no-silver-validate trusts CSRT for a short slow run",
    )
    ap.add_argument("--target-u", type=float, default=TARGET_U)
    ap.add_argument("--target-v", type=float, default=TARGET_V)
    ap.add_argument("--out-dir", default=str(config.data_dir() / "captures" / "track"))
    ap.add_argument("--once", default=None, help="preview: write one annotated frame and exit")
    ap.add_argument("--snapshot-every", type=int, default=0)
    ap.add_argument("--execute", action="store_true", help="aim/guide: really move")
    # guide mode: J1 forward-only ratchet with J6/J7 compensation
    ap.add_argument("--yaw-step", type=float, default=5.0)
    ap.add_argument("--yaw-comp", type=float, default=3.0)
    ap.add_argument("--yaw-back", type=float, default=2.0)
    ap.add_argument("--pitch-step", type=float, default=4.0)
    ap.add_argument("--pitch-j2-comp", type=float, default=3.0)
    ap.add_argument(
        "--pitch-j4-comp",
        type=float,
        default=1.0,
        help="J4 reverse compensation magnitude (opposite to J2)",
    )
    ap.add_argument("--pitch-back", type=float, default=1.5)
    ap.add_argument("--guide-speed", type=int, default=5)
    ap.add_argument("--guide-cycles", type=int, default=1)
    ap.add_argument(
        "--guide-yaw-dir",
        type=int,
        default=0,
        choices=(-1, 0, 1),
        help="J6 direction: 0=auto toward centre",
    )
    ap.add_argument("--guide-pitch-dir", type=int, default=1, choices=(-1, 1))
    ap.add_argument("--guide-timeout", type=float, default=10.0)
    # burst exploration: J1 forward only, stop on contact instead of jamming
    ap.add_argument("--explore-joint", type=int, default=1)
    ap.add_argument(
        "--explore-direction",
        type=int,
        default=1,
        choices=(-1, 1),
        help="J1: +1 forward; -1 reverse (needs --allow-j1-reverse)",
    )
    ap.add_argument(
        "--allow-j1-reverse",
        action="store_true",
        help="operator override: permit J1 reverse burst exploration",
    )
    ap.add_argument("--explore-max-deg", type=float, default=150.0)
    ap.add_argument("--explore-step", type=float, default=2.0)
    ap.add_argument("--explore-speed", type=int, default=5)
    ap.add_argument("--explore-timeout", type=float, default=8.0)
    ap.add_argument(
        "--explore-contact-s",
        type=float,
        default=0.45,
        help="stop after J1 fails to move for this long",
    )
    ap.add_argument("--explore-contact-eps", type=float, default=0.05)
    ap.add_argument("--explore-settle-s", type=float, default=0.15)
    ap.add_argument(
        "--explore-save",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="remember the contact as the J1 forward cap",
    )
    ap.add_argument("--speed", type=int, default=10)
    # motion assessment: local J6/J4 image response and remaining travel
    ap.add_argument("--assess-deg", type=float, default=2.0)
    ap.add_argument("--assess-timeout", type=float, default=12.0)
    ap.add_argument("--probe-deg", type=float, default=2.0)
    ap.add_argument("--max-step", type=float, default=6.0)
    ap.add_argument("--iters", type=int, default=4)
    ap.add_argument("--tol-px", type=float, default=8.0)
    ap.add_argument("--yaw-joint", type=int, default=6)
    ap.add_argument("--pitch-joint", type=int, default=4)
    ap.add_argument("--restore-pose", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--out", default=None, help="aim: annotated output png")
    # follow (autonomous continuous servo)
    ap.add_argument("--j6-response", type=lambda s: [float(v) for v in s.split(",")],
                    default="-7.5,-1.0", help="du,dv px per degree of J6")
    ap.add_argument("--j4-response", type=lambda s: [float(v) for v in s.split(",")],
                    default="-1.0,-15.0", help="du,dv px per degree of J4")
    ap.add_argument(
        "--calibrate",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="probe J6/J4 and measure the local image Jacobian before follow",
    )
    ap.add_argument(
        "--calibrate-deg",
        type=float,
        default=2.0,
        help="probe angle for --calibrate (deg)",
    )
    ap.add_argument("--deadband", type=float, default=6.0, help="px")
    ap.add_argument("--gain", type=float, default=0.6, help="P gain for --no-pid")
    ap.add_argument(
        "--pid",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="use the image-space PID closed loop (default)",
    )
    ap.add_argument("--pid-kp", type=float, default=0.6)
    ap.add_argument("--pid-ki", type=float, default=0.15)
    ap.add_argument("--pid-kd", type=float, default=0.05)
    ap.add_argument(
        "--pid-integral-max", type=float, default=200.0, help="integral clamp (px*s)"
    )
    ap.add_argument(
        "--pid-deriv-filter", type=float, default=0.70, help="0..0.98 derivative LPF"
    )
    ap.add_argument(
        "--pid-out-max", type=float, default=250.0, help="PID output clamp (px)"
    )
    ap.add_argument("--min-step", type=float, default=0.12, help="deg")
    ap.add_argument("--idle-s", type=float, default=0.2)
    ap.add_argument("--settle-s", type=float, default=0.8, help="wait mode only")
    ap.add_argument(
        "--lost-grace-s",
        type=float,
        default=6.0,
        help="no-home mode: stop after this long without a target",
    )
    ap.add_argument(
        "--lost-search",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="after a loss, search the image and then sweep J1",
    )
    ap.add_argument(
        "--motion-scan",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="look in the motion direction, then right/down/left/up",
    )
    ap.add_argument(
        "--motion-min-speed",
        type=float,
        default=25.0,
        help="minimum last image speed for a motion-directed look (px/s)",
    )
    ap.add_argument(
        "--motion-scan-steps",
        type=int,
        default=2,
        help="steps per direction in the lost look",
    )
    ap.add_argument(
        "--motion-scan-deg",
        type=float,
        default=5.0,
        help="degrees per lost-look step",
    )
    ap.add_argument(
        "--motion-scan-speed",
        type=int,
        default=10,
        help="speed percent for the lost look",
    )
    ap.add_argument(
        "--motion-scan-timeout",
        type=float,
        default=8.0,
        help="per-step timeout for the lost look (s)",
    )
    ap.add_argument(
        "--home-on-lost",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="after --lost-home-s without a target, move to the horizontal home",
    )
    ap.add_argument(
        "--lost-home-s",
        type=float,
        default=10.0,
        help="time without a target before homing horizontal (s)",
    )
    ap.add_argument(
        "--home-pose",
        default="",
        help="7 comma-separated home angles; empty = the known horizontal pose",
    )
    ap.add_argument(
        "--home-speed", type=int, default=10, help="home move speed percent"
    )
    ap.add_argument(
        "--home-timeout", type=float, default=25.0, help="home move timeout (s)"
    )
    ap.add_argument(
        "--home-preserve-j1",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="home command: hold J1 instead of returning it to the home angle",
    )
    ap.add_argument(
        "--rebound-joints",
        default="6,7",
        help="joints protected by the soft-limit rebound (default 6,7)",
    )
    ap.add_argument(
        "--green-min-ratio",
        type=float,
        default=0.08,
        help="minimum green fraction inside the CSRT box; below this, reseed",
    )
    ap.add_argument(
        "--green-min-score",
        type=float,
        default=0.55,
        help="minimum can-likeness score (tall/filled/size); rejects exit signs",
    )
    ap.add_argument(
        "--green-check-every",
        type=int,
        default=5,
        help="run the periodic green drift check every N frames; 0=off",
    )
    ap.add_argument(
        "--green-iou-min",
        type=float,
        default=0.15,
        help="reseed when the tracker box/green blob IoU is below this",
    )
    ap.add_argument(
        "--image-search-s",
        type=float,
        default=0.6,
        help="image-space re-search time before the physical sweep (s)",
    )
    ap.add_argument(
        "--redetect-score",
        type=float,
        default=0.55,
        help="minimum template score for re-detection",
    )
    ap.add_argument(
        "--template-update-s",
        type=float,
        default=0.5,
        help="refresh the re-detection template interval (s)",
    )
    ap.add_argument(
        "--sweep-joint", type=int, default=1, help="joint used for the lost sweep"
    )
    ap.add_argument(
        "--sweep-sign",
        type=int,
        default=-1,
        choices=(-1, 1),
        help="first sweep direction: -1 clockwise, +1 counter-clockwise",
    )
    ap.add_argument(
        "--sweep-step",
        type=float,
        default=30.0,
        help="max joint step per sweep command (deg, must stay under 60)",
    )
    ap.add_argument(
        "--sweep-speed", type=int, default=100, help="sweep speed percent"
    )
    ap.add_argument(
        "--sweep-pitch-joint",
        type=int,
        default=4,
        help="joint oscillated up/down during the yaw sweep; 0=off",
    )
    ap.add_argument(
        "--sweep-pitch-amplitude",
        type=float,
        default=15.0,
        help="up/down pitch amplitude (deg); 0=no vertical scan",
    )
    ap.add_argument(
        "--sweep-pitch-period",
        type=float,
        default=3.0,
        help="legacy up/down oscillation period (s)",
    )
    # guide-ratchet lost scan (J1 only outward)
    ap.add_argument("--sweep-yaw-step", type=float, default=20.0)
    ap.add_argument("--sweep-yaw-comp", type=float, default=15.0)
    ap.add_argument("--sweep-yaw-back", type=float, default=10.0)
    ap.add_argument("--sweep-pitch-step", type=float, default=10.0)
    ap.add_argument("--sweep-pitch-j2-comp", type=float, default=8.0)
    ap.add_argument("--sweep-pitch-j4-comp", type=float, default=3.0)
    ap.add_argument("--sweep-pitch-back", type=float, default=5.0)
    ap.add_argument("--sweep-guide-speed", type=int, default=20)
    ap.add_argument("--sweep-guide-timeout", type=float, default=10.0)
    ap.add_argument("--sweep-max-cycles", type=int, default=30)
    ap.add_argument(
        "--sweep-yaw-dir", type=int, default=0, choices=(-1, 0, 1)
    )
    ap.add_argument(
        "--sweep-pitch-dir", type=int, default=1, choices=(-1, 1)
    )
    ap.add_argument(
        "--sweep-check-s",
        type=float,
        default=0.25,
        help="frame-check time between sweep commands (s)",
    )
    ap.add_argument(
        "--sweep-full",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="pre-position to the start limit, then sweep clockwise through "
        "the full J1 range",
    )
    ap.add_argument(
        "--sweep-back",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="non-full mode: after one limit, sweep back to the other limit",
    )
    ap.add_argument("--move-timeout", type=float, default=3.0)
    ap.add_argument("--duration", type=float, default=0.0, help="0 = until stopped")
    ap.add_argument(
        "--observe",
        action="store_true",
        help="track and log the sliding-window prediction without moving; "
        "does not require a live broker",
    )
    ap.add_argument(
        "--wait-target",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="wait for the target to appear before starting follow",
    )
    ap.add_argument(
        "--wait-target-timeout",
        type=float,
        default=120.0,
        help="seconds to wait for the target at startup",
    )
    ap.add_argument(
        "--status-json",
        default="",
        help="write live follow status JSON here (for harness orchestration)",
    )
    ap.add_argument(
        "--stop-file",
        default="",
        help="graceful stop when this file appears",
    )
    ap.add_argument(
        "--window",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="show the live tracker window inside the follow process "
        "(one process instead of preview + follow)",
    )
    ap.add_argument(
        "--wait",
        action="store_true",
        help="wait for each move to settle (old stop-and-go mode); "
        "default streams the next target immediately",
    )
    ap.add_argument("--loop-s", type=float, default=0.08, help="servo loop pause (s)")
    ap.add_argument(
        "--servo-fast",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="use the teleop's full goto speed for servo targets",
    )
    ap.add_argument(
        "--predict",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="non-PID only: use the sliding-window velocity lead",
    )
    ap.add_argument(
        "--predict-window", type=float, default=0.20, help="velocity window (s)"
    )
    ap.add_argument(
        "--predict-lead", type=float, default=0.08, help="look-ahead time (s)"
    )
    ap.add_argument(
        "--predict-min-samples", type=int, default=2, help="min samples for velocity"
    )
    ap.add_argument(
        "--predict-max-px", type=float, default=40.0, help="max predicted offset (px)"
    )
    ap.add_argument(
        "--predict-max-speed",
        type=float,
        default=600.0,
        help="reject velocity above this (px/s); 0 = no limit",
    )
    ap.add_argument(
        "--lead-deg",
        type=float,
        default=8.0,
        help="max joint lead over measured q (deg); matches the teleop guard",
    )
    ap.add_argument(
        "--j2-pitch-assist",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="when J4 saturates, move J2 and reverse-compensate J4",
    )
    ap.add_argument(
        "--j2-response",
        type=float,
        default=32.3,
        help="measured dv/dJ2 (px/deg) for the pitch assist",
    )
    ap.add_argument(
        "--j2-j4-ratio",
        type=float,
        default=1.0,
        help="J4 reverse-compensation degrees per J2 degree",
    )
    ap.add_argument(
        "--j2-assist-max-step",
        type=float,
        default=2.0,
        help="max J2 step per follow tick (deg)",
    )
    ap.add_argument(
        "--j4-soft-margin",
        type=float,
        default=8.0,
        help="reserve this many degrees before the J4 hard limit for the assist",
    )
    ap.add_argument(
        "--min-command-deg",
        type=float,
        default=0.05,
        help="skip a streamed target that barely changed (deg)",
    )
    ap.add_argument("--log-s", type=float, default=1.0, help="move log interval (s)")
    args = ap.parse_args()
    global GREEN_MIN_SCORE, WHITE_MIN_SCORE, SILVER_MIN_SCORE
    global SILVER_MIN_EDGE, SILVER_VALIDATE, TARGET_MODE
    GREEN_MIN_SCORE = float(args.green_min_score)
    WHITE_MIN_SCORE = float(args.white_min_score)
    SILVER_MIN_SCORE = float(args.silver_min_score)
    SILVER_MIN_EDGE = float(args.silver_min_edge)
    SILVER_VALIDATE = bool(args.silver_validate)
    TARGET_MODE = str(args.target)
    if args.command == "preview":
        return cmd_preview(args)
    if args.command == "follow":
        return cmd_follow(args)
    if args.command == "guide":
        return cmd_guide(args)
    if args.command == "explore":
        return cmd_explore(args)
    if args.command == "home":
        return cmd_home(args)
    if args.command == "assess":
        return cmd_assess(args)
    return cmd_aim(args)


if __name__ == "__main__":
    raise SystemExit(main())
