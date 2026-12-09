"""Camera + DINO memory + KCF tracking engine for the web demo."""

from __future__ import annotations

import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from .camera import open_camera
from .classical import MaskWorker
from .features import DinoFeatures
from .likelihood import presence_probability
from .memory import ObjectMemory
from .proposals import FastSAMProposer
from .tracker import CsrtTracker, template_redetect
from .trend import AreaTrend


class VisionEngine:
    def __init__(
        self,
        camera_index: int | str = 0,
        model_path: str | Path | None = None,
        memory_dir: str | Path = "memory",
        captures_dir: str | Path = "captures",
        width: int = 1280,
        height: int = 720,
        verify_every: int = 5,
        score_threshold: float = 0.55,
    ) -> None:
        from robot_agent import config

        models = config.models_dir()
        if model_path is None:
            model_path = models / "dinov3-vits16"
        self.captures_dir = Path(captures_dir)
        self.captures_dir.mkdir(parents=True, exist_ok=True)

        self.camera = open_camera(camera_index, width, height)
        self.features = DinoFeatures(str(model_path))
        self.memory = ObjectMemory(memory_dir, self.features)
        self.proposer = FastSAMProposer(
            str(models / "FastSAM-s.pt"),
            device=0 if self.features.device != "cpu" else "cpu",
        )
        self.auto_identify = True
        self._idle_tick = 0

        self._area_trends: dict[str, AreaTrend] = {}
        self.last_trend = "stable"
        self.last_area_growth = 0.0
        self.last_area_ratio = 0.0
        self.too_close_area = 0.40
        self._too_close_tick = 0

        self.mask_worker: MaskWorker | None = None
        self.last_p_present = 0.0
        self.last_mask_area = 0
        self.last_mask_area_raw = 0
        self._area_smooth = 0.0
        self._area_hist: list[int] = []
        self._presence_low = 0

        self.verify_every = max(1, int(verify_every))
        self.score_threshold = float(score_threshold)

        self.lock = threading.RLock()
        self.running = False
        self.thread: threading.Thread | None = None

        self.latest_raw: np.ndarray | None = None
        self.latest_jpeg: bytes | None = None
        self.status = "idle"  # idle | tracking | lost | error
        self.error: str | None = None
        self.fps = 0.0
        self.frame_seq = 0

        self.tracking_id: str | None = None
        self.tracker: CsrtTracker | None = None
        self.track_box: tuple[int, int, int, int] | None = None
        self.last_scores: dict | None = None

        self._verify_tick = 0
        self._low_score = 0
        self._lost_count = 0
        self._lost_search_tick = 0
        self._last_good_box: tuple[int, int, int, int] | None = None

        # Motion proposals make re-detection work when the object reappears
        # at a different scale/pose: MOG2 gives a blob, DINO/ORB verifies it.
        self._bg = cv2.createBackgroundSubtractorMOG2(
            history=200, varThreshold=24, detectShadows=False
        )
        self._motion_mask: np.ndarray | None = None

        # Lost-object search runs in its own thread so the video stream keeps
        # flowing at camera rate even while ORB/template/DINO are scanning.
        self._search_event = threading.Event()
        self._searching = False
        self._search_thread: threading.Thread | None = None
        self._redetect_lock = threading.Lock()

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> bool:
        ok = self.camera.start()
        if not ok:
            self.error = self.camera.error or "camera start failed"
            self.status = "error"
        self.running = True
        self.thread = threading.Thread(target=self._loop, name="vision-engine", daemon=True)
        self.thread.start()
        self._search_thread = threading.Thread(
            target=self._search_loop, name="vision-search", daemon=True
        )
        self._search_thread.start()
        return ok

    def stop(self) -> None:
        self.running = False
        self._search_event.set()
        self._drop_mask_worker()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            self.thread = None
        if self._search_thread is not None:
            self._search_thread.join(timeout=2.0)
            self._search_thread = None
        self.camera.stop()
        self.memory.save()

    def _request_search(self) -> None:
        if not self._searching:
            self._search_event.set()

    def _search_loop(self) -> None:
        while self.running:
            if not self._search_event.wait(timeout=0.1):
                continue
            self._search_event.clear()
            if self._searching:
                continue
            with self.lock:
                frame = None if self.latest_raw is None else self.latest_raw.copy()
                tid = self.tracking_id
                status = self.status
            if frame is None:
                continue

            self._searching = True
            try:
                if status == "idle":
                    if self.auto_identify:
                        self._auto_identify(frame)
                elif status == "lost" and tid:
                    ok = self._redetect_locked(frame, full_frame=True)
                    if not ok and self.auto_identify:
                        self._auto_identify(frame)
            except Exception:
                pass
            finally:
                self._searching = False

    # --------------------------------------------------------------------- loop
    def _loop(self) -> None:
        t_last = time.time()
        frames = 0
        while self.running:
            t0 = time.perf_counter()
            frame = self.camera.read()
            if frame is None:
                time.sleep(0.01)
                continue

            with self.lock:
                # camera.read() already returns a private copy; nothing in the
                # engine mutates the frame in place, so no second copy here.
                self.latest_raw = frame

            if self.tracking_id:
                # MOG2 costs ~30 ms/frame and is only used by the idle and
                # lost-object search paths, not by short-term tracking.
                self._track(frame)
            else:
                try:
                    self._motion_mask = self._bg.apply(frame)
                except Exception:
                    self._motion_mask = None
                if self.auto_identify and self.status == "idle":
                    self._idle_tick += 1
                    motion = False
                    if self._motion_mask is not None:
                        frame_area = float(frame.shape[0] * frame.shape[1])
                        motion = cv2.countNonZero(self._motion_mask) > 0.005 * frame_area
                    # Something just moved into view: scan quickly. Otherwise
                    # keep a slower heartbeat so idle does not burn GPU.
                    interval = 15 if motion else 45
                    if self._idle_tick >= interval:
                        self._idle_tick = 0
                        self._request_search()

            annotated = self._annotate(frame)
            ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ok:
                with self.lock:
                    self.latest_jpeg = buf.tobytes()

            frames += 1
            self.frame_seq += 1
            now = time.time()
            if now - t_last >= 1.0:
                self.fps = frames / (now - t_last)
                frames = 0
                t_last = now

            # Do not spin faster than the camera; 25-30 FPS is plenty.
            elapsed = time.perf_counter() - t0
            if elapsed < 1.0 / 30.0:
                time.sleep(1.0 / 30.0 - elapsed)

    # ----------------------------------------------------------------- tracking
    def _track(self, frame: np.ndarray) -> None:
        if self.tracker is None:
            # Too close was already diagnosed; give the object time to move
            # back before falling through to the global re-identification.
            if self.status == "too_close":
                self._too_close_tick += 1
                if self._too_close_tick >= 40:
                    self._mark_lost()
                    self._request_search()
                return
            if self.tracking_id:
                self._lost_search_tick += 1
                motion = False
                if self._motion_mask is not None:
                    frame_area = float(frame.shape[0] * frame.shape[1])
                    motion = cv2.countNonZero(self._motion_mask) > 0.01 * frame_area
                interval = 4 if motion else 8
                if self._lost_search_tick >= interval:
                    self._lost_search_tick = 0
                    self._request_search()
            return

        box = self.tracker.update(frame)
        if box is None:
            self._lost_count += 1
            if self._lost_count >= 2:
                if self.last_area_ratio >= self.too_close_area * 0.8:
                    if self.status != "too_close":
                        self._mark_too_close()
                    else:
                        self._too_close_tick += 1
                        if self._too_close_tick >= 40:
                            self._mark_lost()
                            self._request_search()
                else:
                    self._mark_lost()
                    self._request_search()
            return

        self._lost_count = 0
        # The box is only a ROI/display hint. Smooth the CSRT output for the
        # overlay; the trend uses the GrabCut mask area, not this box.
        self.track_box = self._smooth_box(box)

        frame_area = float(frame.shape[0] * frame.shape[1])
        mask_result = None
        if self.mask_worker is not None:
            self.mask_worker.submit(frame, box)
            mask_result = self.mask_worker.latest()

        if mask_result is not None:
            raw_area = int(mask_result.area)
            self.last_mask_area_raw = raw_area
            self.last_p_present = presence_probability(
                raw_area,
                self.mask_worker.ref_area,
                frame_area,
                self.last_p_present,
            )
            # Presence uses the raw area (0 collapses immediately), but the
            # trend and too-close checks use a short median so one bad
            # GrabCut frame cannot fake a scale jump.
            if raw_area > 0 and self.last_p_present >= 0.20:
                self._area_hist.append(raw_area)
                self._area_hist = self._area_hist[-3:]
            else:
                self._area_hist = []
            measured = (
                float(np.median(self._area_hist)) if self._area_hist else float(raw_area)
            )
            if measured <= 0 or self._area_smooth <= 0:
                self._area_smooth = measured
            else:
                self._area_smooth = 0.5 * self._area_smooth + 0.5 * measured
            self.last_mask_area = int(round(self._area_smooth))
            area_ratio = self._area_smooth / max(1.0, frame_area)
            trend, growth, _ = self._update_area_trend_area(area_ratio)
        else:
            trend, growth, area_ratio = self._update_area_trend(frame, box)
            self.last_p_present = 1.0 if area_ratio > 0.01 else 0.0
            self.last_mask_area = int(area_ratio * frame.shape[0] * frame.shape[1])
            self.last_mask_area_raw = self.last_mask_area

        if self.status == "too_close":
            h_frame, w_frame = frame.shape[:2]
            box_ratio = (box[2] * box[3]) / max(1.0, frame_area)
            backed_away = (
                area_ratio < self.too_close_area * 0.80
                and box_ratio < 0.45
                and box[2] < 0.85 * w_frame
                and box[3] < 0.85 * h_frame
            )
            if not backed_away:
                self._too_close_tick += 1
                if self._too_close_tick >= 40:
                    self._mark_lost()
                    self._request_search()
                return
            self.status = "tracking"
            self._low_score = 0
            self._too_close_tick = 0
            self._presence_low = 0

        if self.last_p_present < 0.20:
            self._presence_low += 1
            if self._presence_low >= 2:
                box_ratio = (box[2] * box[3]) / max(1.0, frame_area)
                if max(area_ratio, box_ratio) >= self.too_close_area * 0.8:
                    self._mark_too_close()
                else:
                    self._mark_lost()
                    self._request_search()
                return
        else:
            self._presence_low = 0

        if self._is_too_close(box, area_ratio, frame.shape):
            self._mark_too_close()
            self.last_trend = "approaching" if growth >= 0 else "receding"
            return

        self._verify_tick += 1
        if self._verify_tick < self.verify_every:
            return
        self._verify_tick = 0

        scores = self.memory.score(self.tracking_id, frame, box)
        self.last_scores = scores
        if scores["score"] >= self.score_threshold:
            self.status = "tracking"
            self._low_score = 0
            self._last_good_box = box
            return

        self._low_score += 1
        if self._low_score >= 2:
            if area_ratio >= self.too_close_area * 0.8:
                self._mark_too_close()
            else:
                self._mark_lost()
                self._request_search()

    def _update_area_trend_area(self, area_ratio: float):
        if not self.tracking_id:
            return "stable", 0.0, 0.0
        trend = self._area_trends.setdefault(self.tracking_id, AreaTrend())
        state, growth, ratio = trend.update_area(area_ratio)
        self.last_trend = state
        self.last_area_growth = growth
        self.last_area_ratio = ratio
        return state, growth, ratio

    def _update_area_trend(self, frame: np.ndarray, box):
        x, y, w, h = [float(v) for v in box]
        frame_area = float(max(1, frame.shape[0] * frame.shape[1]))
        return self._update_area_trend_area((w * h) / frame_area)

    def _smooth_box(self, new_box, alpha: float = 0.65):
        old = self.track_box
        if old is None:
            return new_box
        return tuple(
            int(round((1.0 - alpha) * float(a) + alpha * float(b)))
            for a, b in zip(old, new_box)
        )

    def _is_too_close(self, box, area_ratio: float, frame_shape) -> bool:
        h_frame, w_frame = frame_shape[:2]
        x, y, w, h = [int(v) for v in box]
        box_ratio = (w * h) / max(1.0, float(w_frame * h_frame))
        if area_ratio >= self.too_close_area or box_ratio >= 0.55:
            return True
        if w >= 0.90 * w_frame or h >= 0.90 * h_frame:
            return True
        if area_ratio >= 0.30 and (
            x <= 2 or y <= 2 or x + w >= w_frame - 2 or y + h >= h_frame - 2
        ):
            return True
        return False

    @staticmethod
    def _zero_scores() -> dict:
        return {
            "score": 0.0,
            "cls": 0.0,
            "patch": 0.0,
            "color": 0.0,
            "geo": 0.0,
            "geo_inliers": 0,
            "geo_matches": 0,
            "geo_ratio": 0.0,
            "geo_available": False,
            "neg": 0.0,
        }

    def _mark_too_close(self) -> None:
        self.status = "too_close"
        self._too_close_tick = 0
        self.last_trend = "approaching"
        self._low_score = 0
        self._lost_count = 0
        self._presence_low = 0

    def _drop_mask_worker(self) -> None:
        worker = self.mask_worker
        self.mask_worker = None
        if worker is not None:
            try:
                worker.stop()
            except Exception:
                pass

    def _mark_lost(self) -> None:
        self.status = "lost"
        self.tracker = None
        self._drop_mask_worker()
        self.last_p_present = 0.0
        self.last_mask_area = 0
        self.last_mask_area_raw = 0
        self._area_smooth = 0.0
        self._area_hist = []
        self._presence_low = 0
        self.last_trend = "stable"
        self.last_area_growth = 0.0
        self.last_area_ratio = 0.0
        self.last_scores = self._zero_scores()
        self._low_score = 0
        self._lost_count = 0
        self._lost_search_tick = 0

    @staticmethod
    def _iou(a, b) -> float:
        ax, ay, aw, ah = a
        bx, by, bw, bh = b
        x0, y0 = max(ax, bx), max(ay, by)
        x1, y1 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
        inter = max(0, x1 - x0) * max(0, y1 - y0)
        return inter / (aw * ah + bw * bh - inter + 1e-9)

    def _motion_candidates(self, frame: np.ndarray, ref_box) -> list:
        """MOG2 foreground blobs -> a few boxes around a moving object."""
        if self._motion_mask is None:
            return []
        h_frame, w_frame = frame.shape[:2]
        frame_area = float(h_frame * w_frame)
        kernel5 = np.ones((5, 5), np.uint8)
        kernel9 = np.ones((9, 9), np.uint8)
        mask = cv2.morphologyEx(self._motion_mask, cv2.MORPH_OPEN, kernel5)
        mask = cv2.dilate(mask, kernel9, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        aspect = max(1, ref_box[2]) / max(1, ref_box[3])
        boxes = []
        for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:4]:
            area = cv2.contourArea(contour)
            # Ignore tiny noise and huge body/jacket blobs; a held object is
            # usually 0.2%-45% of the frame.
            if area < 0.002 * frame_area or area > 0.45 * frame_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if w < 20 or h < 20:
                continue
            boxes.append((x, y, w, h))
            boxes.append(
                (x + int(w * 0.15), y + int(h * 0.15), int(w * 0.70), int(h * 0.70))
            )
            if w / h > aspect:
                fw, fh = int(h * aspect), h
            else:
                fw, fh = w, int(w / aspect)
            cx, cy = x + w // 2, y + h // 2
            boxes.append((cx - fw // 2, cy - fh // 2, fw, fh))
            if len(boxes) >= 6:
                break

        out = []
        for x, y, w, h in boxes:
            x = max(0, min(w_frame - 8, int(x)))
            y = max(0, min(h_frame - 8, int(y)))
            w = max(8, min(w_frame - x, int(w)))
            h = max(8, min(h_frame - y, int(h)))
            if w < 20 or h < 20:
                continue
            if any(self._iou((x, y, w, h), b) > 0.75 for b in out):
                continue
            out.append((x, y, w, h))
        return out[:6]

    def _sliding_boxes(self, frame: np.ndarray, rec) -> list:
        """Coarse multi-scale sliding windows for a stationary re-appearance."""
        fh, fw = frame.shape[:2]
        rw, rh = int(rec.box[2]), int(rec.box[3])
        boxes = []
        for scale in (0.55, 0.75, 1.00, 1.30):
            w, h = int(rw * scale), int(rh * scale)
            if w < 40 or h < 40 or w >= fw or h >= fh:
                continue
            step_x = max(32, int(w * 0.65))
            step_y = max(32, int(h * 0.65))
            for y in range(0, max(1, fh - h + 1), step_y):
                for x in range(0, max(1, fw - w + 1), step_x):
                    boxes.append((x, y, w, h))
        boxes.append(tuple(rec.box))

        if len(boxes) > 12:
            if self._motion_mask is not None:
                ranked = []
                for b in boxes:
                    x, y, w, h = b
                    roi = self._motion_mask[y : y + h, x : x + w]
                    ranked.append((int(cv2.countNonZero(roi)), b))
                ranked.sort(key=lambda item: item[0], reverse=True)
                boxes = [b for _, b in ranked[:12]]
            else:
                idx = np.linspace(0, len(boxes) - 1, 12).astype(int)
                boxes = [boxes[i] for i in idx]
        return boxes

    def _try_lock_box(
        self, obj_id: str, frame, box, scores=None, min_score: float = 0.65
    ) -> bool:
        if not obj_id or self.memory.get(obj_id) is None:
            return False
        if scores is None:
            scores = self.memory.score(obj_id, frame, box)
        if scores["score"] < min_score:
            return False
        if scores.get("geo_available") and (
            scores.get("geo_inliers", 0) < 12 or scores.get("geo_ratio", 0) < 0.25
        ):
            return False

        tracker = CsrtTracker(frame, box)
        if not tracker.ok:
            return False

        self.tracking_id = obj_id
        self.tracker = tracker
        self.track_box = box
        self.last_scores = scores
        self._area_trends[obj_id] = AreaTrend()
        self._drop_mask_worker()
        try:
            self.mask_worker = MaskWorker(frame, box)
        except Exception:
            self.mask_worker = None
        self.last_p_present = 1.0
        self.last_mask_area = 0
        self.last_mask_area_raw = 0
        self._area_smooth = 0.0
        self._area_hist = []
        self._presence_low = 0
        self.last_trend = "stable"
        self.last_area_growth = 0.0
        self.last_area_ratio = 0.0
        self.status = "tracking"
        self._verify_tick = 0
        self._low_score = 0
        self._lost_count = 0
        self._lost_search_tick = 0
        self._idle_tick = 0
        self._too_close_tick = 0
        self._last_good_box = box
        try:
            # Remember the background around the re-appeared object.
            self.memory.add_background_negatives(obj_id, frame, box)
        except Exception:
            pass
        try:
            # Remember the new appearance as a positive view (max 4).
            self.memory.add_view(obj_id, frame, box)
        except Exception:
            pass
        return True

    def _auto_identify(self, frame: np.ndarray) -> bool:
        """Match every FastSAM proposal against ALL memories and lock the best.

        This is what makes 'place any known object and it should track' work:
        the engine is not pinned to the last annotated object.
        """
        if not self.memory.records:
            return False
        try:
            boxes = self.proposer.propose(frame)
        except Exception:
            return False
        if not boxes:
            return False

        matches = self.memory.match_boxes(frame, boxes, top_k=5)
        for fast_score, obj_id, box in matches:
            if fast_score < 0.68:
                continue
            scores = self.memory.score(obj_id, frame, box)
            if self._try_lock_box(
                obj_id, frame, box, scores=scores, min_score=0.75
            ):
                return True
        return False

    def _redetect_locked(
        self,
        frame: np.ndarray,
        search_scale: float = 4.0,
        full_frame: bool = False,
    ) -> bool:
        if not self._redetect_lock.acquire(blocking=False):
            return False
        try:
            return self._redetect_inner(
                frame, search_scale=search_scale, full_frame=full_frame
            )
        finally:
            self._redetect_lock.release()

    def _context_boxes(self, frame: np.ndarray, rec) -> list:
        """Candidate boxes only around the last known position.

        This is the 'context' replacement for full-frame sliding: the object
        must re-appear near where it was last seen. If it doesn't, we hard
        reject instead of locking onto a random background patch.
        """
        base = self._last_good_box or rec.box
        bx, by, bw, bh = [int(v) for v in base]
        cx, cy = bx + bw // 2, by + bh // 2
        # Keep the context size anchored to the enrollment box; a shrunken
        # tracker box must not shrink the search context.
        ctx_w = max(bw, int(rec.box[2]))
        ctx_h = max(bh, int(rec.box[3]))
        roi_w, roi_h = int(ctx_w * 2.4), int(ctx_h * 2.4)
        h_frame, w_frame = frame.shape[:2]

        boxes = []
        for scale in (0.85, 1.00, 1.15):
            w, h = int(ctx_w * scale), int(ctx_h * scale)
            if w < 32 or h < 32 or w >= w_frame or h >= h_frame:
                continue
            for dx in (-0.35, 0.0, 0.35):
                for dy in (-0.35, 0.0, 0.35):
                    x = cx + int(dx * roi_w) - w // 2
                    y = cy + int(dy * roi_h) - h // 2
                    x = max(0, min(w_frame - w, x))
                    y = max(0, min(h_frame - h, y))
                    boxes.append((x, y, w, h))

        # Motion blobs whose centre is inside the context ROI.
        for mb in self._motion_candidates(frame, rec.box):
            mx, my, mw, mh = mb
            if abs((mx + mw // 2) - cx) <= roi_w // 2 and abs((my + mh // 2) - cy) <= roi_h // 2:
                boxes.append(mb)

        out = []
        for box in boxes:
            if any(self._iou(box, kept) > 0.75 for kept in out):
                continue
            out.append(box)
            if len(out) >= 10:
                break
        return out

    def _redetect_inner(
        self,
        frame: np.ndarray,
        search_scale: float = 4.0,
        full_frame: bool = False,
    ) -> bool:
        if not self.tracking_id:
            return False
        rec = self.memory.get(self.tracking_id)
        if rec is None or rec.thumb is None:
            return False

        guess = self._last_good_box or rec.box

        if full_frame:
            # Context-only search: no full-frame sliding window.
            boxes = self._context_boxes(frame, rec)
            if not boxes:
                return False
            fast = self.memory.score_many_fast(
                self.tracking_id, frame, boxes, batch_size=8
            )
            ranked = sorted(
                zip(fast, boxes), key=lambda item: item[0]["score"], reverse=True
            )[:3]

            best_failure = None
            for fast_scores, box in ranked:
                if fast_scores["score"] < 0.60:
                    continue
                scores = self.memory.score(self.tracking_id, frame, box)
                # HARD rejection: stricter than normal tracking, and no
                # fallback to other regions.
                if self._try_lock_box(
                    self.tracking_id, frame, box, scores=scores, min_score=0.72
                ):
                    return True
                if best_failure is None or scores["score"] > best_failure[0]:
                    best_failure = (scores["score"], box, scores)

            if best_failure is not None:
                _, box, scores = best_failure
                if scores["cls"] >= 0.60 and (
                    scores.get("neg", 0.0) >= 0.60
                    or scores.get("geo_inliers", 0) < 10
                ):
                    self.memory.add_negative(self.tracking_id, frame, box)
            return False

        # Non-full-frame fallback: local template match only.
        tpl_score, tpl_box = template_redetect(
            frame,
            rec.thumb,
            guess,
            search_scale=4.0,
            scales=(0.80, 1.00, 1.25),
        )
        if tpl_box is not None and tpl_score >= 0.25:
            scores = self.memory.score(self.tracking_id, frame, tpl_box)
            if self._try_lock_box(
                self.tracking_id, frame, tpl_box, scores=scores, min_score=0.72
            ):
                return True
        return False

    # ------------------------------------------------------------------- public
    def enroll(self, name: str, box_xyxy) -> dict:
        with self.lock:
            frame = None if self.latest_raw is None else self.latest_raw.copy()
        if frame is None:
            raise RuntimeError("摄像头还没有画面")

        x0, y0, x1, y1 = [float(v) for v in box_xyxy]
        x, y = int(round(min(x0, x1))), int(round(min(y0, y1)))
        w, h = int(round(abs(x1 - x0))), int(round(abs(y1 - y0)))
        h_frame, w_frame = frame.shape[:2]
        x = max(0, min(x, w_frame - 1))
        y = max(0, min(y, h_frame - 1))
        w = max(1, min(w, w_frame - x))
        h = max(1, min(h, h_frame - y))
        if w < 16 or h < 16:
            raise ValueError("框太小，请重新框选")

        rec = self.memory.add(frame, (x, y, w, h), name)
        return {
            "id": rec.id,
            "name": rec.name,
            "box": list(rec.box),
            "thumb": f"/api/thumb/{rec.id}",
        }

    def start_tracking(self, obj_id: str) -> dict:
        with self.lock:
            frame = None if self.latest_raw is None else self.latest_raw.copy()
        if frame is None:
            raise RuntimeError("摄像头还没有画面")

        rec = self.memory.get(obj_id)
        if rec is None:
            raise KeyError(obj_id)

        box = rec.box
        # Start with a full-frame search: the object may have moved since
        # enrollment, so the stored box is only a hint.
        located = self.memory.locate(obj_id, frame)
        if located is not None:
            located_scores = self.memory.score(obj_id, frame, located["box"])
            if located_scores["score"] >= self.score_threshold:
                box = located["box"]

        if box == rec.box:
            tpl_score, candidate = template_redetect(
                frame,
                rec.thumb,
                rec.box,
                search_scale=100.0,
                scales=(0.50, 0.65, 0.80, 1.00, 1.25, 1.50),
            )
            if candidate is not None and tpl_score >= 0.25:
                candidate_scores = self.memory.score(obj_id, frame, candidate)
                if candidate_scores["score"] >= self.score_threshold:
                    box = candidate

        tracker = CsrtTracker(frame, box)
        if not tracker.ok:
            raise RuntimeError("跟踪器初始化失败，请重新框选物体")

        initial = self.memory.score(obj_id, frame, box)
        strong = initial["score"] >= 0.65
        if initial.get("geo_available"):
            strong = (
                strong
                and initial.get("geo_inliers", 0) >= 15
                and initial.get("geo_ratio", 0) >= 0.30
            )
        if not strong:
            # Start in "lost" mode and let the automatic full-frame search
            # find the object when it comes back into view.
            self._drop_mask_worker()
            self.tracking_id = obj_id
            self.tracker = None
            self.track_box = box
            self._last_good_box = box
            self._verify_tick = 0
            self._low_score = 0
            self._lost_count = 0
            self._lost_search_tick = 0
            self.last_p_present = 0.0
            self.last_mask_area = 0
            self.last_mask_area_raw = 0
            self._area_smooth = 0.0
            self._area_hist = []
            self._presence_low = 0
            self.last_trend = "stable"
            self.last_area_growth = 0.0
            self.last_area_ratio = 0.0
            self.status = "lost"
            self.last_scores = {
                "score": 0.0,
                "cls": 0.0,
                "patch": 0.0,
                "color": 0.0,
                "geo": 0.0,
                "geo_inliers": 0,
                "geo_matches": 0,
                "geo_ratio": 0.0,
                "geo_available": False,
                "neg": 0.0,
            }
            self._redetect_locked(frame, full_frame=True)
            return self.state()

        self.tracking_id = obj_id
        self.tracker = tracker
        self.track_box = box
        self._last_good_box = box
        self._verify_tick = 0
        self._low_score = 0
        self._lost_count = 0
        self._lost_search_tick = 0
        self._area_trends[obj_id] = AreaTrend()
        self._drop_mask_worker()
        try:
            self.mask_worker = MaskWorker(frame, box)
        except Exception:
            self.mask_worker = None
        self.last_p_present = 1.0
        self.last_mask_area = 0
        self.last_mask_area_raw = 0
        self._area_smooth = 0.0
        self._area_hist = []
        self._presence_low = 0
        self.last_trend = "stable"
        self.last_area_growth = 0.0
        self.last_area_ratio = 0.0
        self._too_close_tick = 0
        self.status = "tracking"
        self.last_scores = initial
        try:
            self.memory.add_background_negatives(obj_id, frame, box)
        except Exception:
            pass
        return self.state()

    def set_auto(self, enabled: bool) -> dict:
        self.auto_identify = bool(enabled)
        if not self.auto_identify:
            self._search_event.clear()
        return self.state()

    def stop_tracking(self) -> dict:
        self.tracking_id = None
        self.tracker = None
        self.track_box = None
        self.last_scores = None
        self._search_event.clear()
        self._low_score = 0
        self._lost_count = 0
        self._lost_search_tick = 0
        self._verify_tick = 0
        self._too_close_tick = 0
        self._last_good_box = None
        self._drop_mask_worker()
        self.last_p_present = 0.0
        self.last_mask_area = 0
        self.last_mask_area_raw = 0
        self._area_smooth = 0.0
        self._area_hist = []
        self._presence_low = 0
        self.last_trend = "stable"
        self.last_area_growth = 0.0
        self.last_area_ratio = 0.0
        self.status = "idle"
        return self.state()

    def redetect(self) -> bool:
        with self.lock:
            frame = None if self.latest_raw is None else self.latest_raw.copy()
        if frame is None or not self.tracking_id:
            return False
        ok = self._redetect_locked(frame, full_frame=True)
        if not ok:
            self._mark_lost()
        return ok

    def clear(self) -> dict:
        self.memory.clear()
        self.stop_tracking()
        return self.state()

    def snapshot(self) -> str:
        with self.lock:
            frame = None if self.latest_raw is None else self.latest_raw.copy()
        if frame is None:
            raise RuntimeError("摄像头还没有画面")
        annotated = self._annotate(frame)
        name = datetime.now().strftime("frontend_%Y%m%d_%H%M%S.jpg")
        path = self.captures_dir / name
        cv2.imwrite(str(path), annotated)
        return str(path)

    # -------------------------------------------------------------------- state
    def state(self) -> dict:
        with self.lock:
            objects = self.memory.list()
            camera = self.camera.info()
            tracking = None
            if self.tracking_id:
                rec = self.memory.get(self.tracking_id)
                if rec is not None:
                    scores = self.last_scores or {
                        "score": 0.0,
                        "cls": 0.0,
                        "patch": 0.0,
                        "color": 0.0,
                        "geo": 0.0,
                        "geo_inliers": 0,
                        "geo_matches": 0,
                        "geo_ratio": 0.0,
                        "geo_available": False,
                        "neg": 0.0,
                    }
                    if self.status == "lost":
                        scores = {
                            "score": 0.0,
                            "cls": 0.0,
                            "patch": 0.0,
                            "color": 0.0,
                            "geo": 0.0,
                            "geo_inliers": 0,
                            "geo_matches": 0,
                            "geo_ratio": 0.0,
                            "geo_available": False,
                            "neg": 0.0,
                        }
                    tracking = {
                        "id": rec.id,
                        "name": rec.name,
                        "box": list(self.track_box or rec.box),
                        "score": scores.get("score", 0.0),
                        "cls": scores.get("cls", 0.0),
                        "patch": scores.get("patch", 0.0),
                        "color": scores.get("color", 0.0),
                        "geo": scores.get("geo", 0.0),
                        "geo_inliers": scores.get("geo_inliers", 0),
                        "geo_matches": scores.get("geo_matches", 0),
                        "geo_ratio": scores.get("geo_ratio", 0.0),
                        "geo_available": scores.get("geo_available", False),
                        "neg": scores.get("neg", 0.0),
                        "trend": self.last_trend,
                        "area_growth": round(float(self.last_area_growth), 4),
                        "area_ratio": round(float(self.last_area_ratio), 4),
                        "p_present": round(float(self.last_p_present), 4),
                        "mask_area": int(self.last_mask_area),
                        "mask_area_raw": int(self.last_mask_area_raw),
                        "too_close": self.status == "too_close",
                        "lost": self.status == "lost",
                    }
            return {
                "ok": self.error is None,
                "status": self.status,
                "error": self.error,
                "fps": round(self.fps, 1),
                "frame_seq": int(self.frame_seq),
                "camera": camera,
                "objects": objects,
                "tracking": tracking,
                "segmenter": "GrabCut",
                "threshold": self.score_threshold,
                "auto_identify": self.auto_identify,
            }

    def get_jpeg(self) -> bytes | None:
        with self.lock:
            return self.latest_jpeg

    # ------------------------------------------------------------------ drawing
    def _annotate(self, frame: np.ndarray) -> np.ndarray:
        out = frame.copy()

        if self.status != "lost" and self.track_box is not None and self.tracking_id:
            rec = self.memory.get(self.tracking_id)
            name = rec.name if rec is not None else "object"
            if not name.isascii():
                name = "object"
            if self.status == "too_close":
                color = (60, 190, 240)
                label = f"{name}  TOO CLOSE"
            else:
                score = (self.last_scores or {}).get("score", 0.0)
                if score >= 0.65:
                    color = (80, 210, 120)
                elif score >= self.score_threshold:
                    color = (60, 190, 240)
                else:
                    color = (60, 60, 230)
                arrow = {"approaching": "^", "receding": "v", "stable": "-"}.get(
                    self.last_trend, "-"
                )
                label = f"{name}  {score:.2f}  {arrow}"

            x, y, w, h = [int(v) for v in self.track_box]
            cv2.rectangle(out, (x, y), (x + w, y + h), color, 2)
            self._label(out, label, (x, max(22, y - 8)), color)

        if self.status == "too_close":
            self._label(out, "TOO CLOSE - move back", (12, 66), (60, 190, 240))
        elif self.status == "lost":
            self._label(out, "LOST - auto-searching...", (12, 66), (60, 60, 230))
        elif self.status == "idle":
            self._label(out, "IDLE - draw a box to enroll", (12, 66), (140, 140, 140))
        elif self.status == "error":
            self._label(out, "CAMERA ERROR", (12, 66), (60, 60, 230))

        self._label(out, f"{self.status.upper()}   {self.fps:.1f} FPS", (12, 28), (30, 30, 30))
        return out

    @staticmethod
    def _label(frame, text: str, org, color) -> None:
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = 0.55
        thickness = 1
        (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
        x, y = int(org[0]), int(org[1])
        cv2.rectangle(frame, (x - 4, y - th - 6), (x + tw + 6, y + 6), color, -1)
        cv2.putText(
            frame,
            text,
            (x, y),
            font,
            scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )
