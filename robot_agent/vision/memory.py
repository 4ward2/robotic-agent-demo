"""Non-parametric object memory persisted as JSON + thumbnail JPEGs.

Each object stores:
  - one positive feature pack (CLS + centre patch + HSV)
  - ORB keypoints/descriptors (cached, recomputed from the thumbnail)
  - a small negative bank of background crops around the object

The negative bank is what stops a familiar wall/desk from being re-detected
as the object when the object is absent.
"""

from __future__ import annotations

import json
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from .features import FeaturePack, orb_features, orb_locate, orb_verify
from .segmenter import segment_box

MAX_NEGATIVES = 12


@dataclass
class ObjectRecord:
    id: str
    name: str
    created: float
    box: tuple[int, int, int, int]
    cls: np.ndarray
    patch: np.ndarray
    color: np.ndarray
    thumb_path: str
    thumb: np.ndarray | None = None
    real_height_m: float = 0.0
    ref_depth_m: float = 0.0
    views: list[FeaturePack] = field(default_factory=list)
    negatives: list[FeaturePack] = field(default_factory=list)

    def to_pack(self) -> FeaturePack:
        return FeaturePack(cls=self.cls, patch=self.patch, color=self.color, thumb=self.thumb)

    def to_dict(self) -> dict:
        return {
            "id": self.id,
            "name": self.name,
            "created": self.created,
            "box": list(self.box),
            "real_height_m": round(float(self.real_height_m), 4),
            "ref_depth_m": round(float(self.ref_depth_m), 4),
            "cls": [round(float(v), 5) for v in self.cls],
            "patch": [round(float(v), 5) for v in self.patch],
            "color": [round(float(v), 5) for v in self.color],
            "views": [
                {
                    "cls": [round(float(v), 5) for v in view.cls],
                    "patch": [round(float(v), 5) for v in view.patch],
                    "color": [round(float(v), 5) for v in view.color],
                }
                for view in self.views
            ],
            "negatives": [
                {
                    "cls": [round(float(v), 5) for v in neg.cls],
                    "patch": [round(float(v), 5) for v in neg.patch],
                    "color": [round(float(v), 5) for v in neg.color],
                }
                for neg in self.negatives
            ],
            "thumb": Path(self.thumb_path).name,
        }


class ObjectMemory:
    def __init__(self, root, features):
        self.root = Path(root)
        self.thumbs = self.root / "thumbs"
        self.index_path = self.root / "objects.json"
        self.features = features
        self.records: dict[str, ObjectRecord] = {}
        self._orb_cache: dict[str, tuple] = {}
        self.root.mkdir(parents=True, exist_ok=True)
        self.thumbs.mkdir(parents=True, exist_ok=True)
        self.load()

    def add(
        self,
        frame: np.ndarray,
        box,
        name: str,
        real_height_m: float = 0.0,
        ref_depth_m: float = 0.0,
    ) -> ObjectRecord:
        box = tuple(int(round(v)) for v in box)
        mask = segment_box(frame, box)
        pack = self.features.extract(frame, box, mask)
        obj_id = uuid.uuid4().hex[:8]
        thumb_path = self.thumbs / f"{obj_id}.jpg"
        if pack.thumb is not None and pack.thumb.size:
            cv2.imwrite(str(thumb_path), pack.thumb)
        rec = ObjectRecord(
            id=obj_id,
            name=(name or "object").strip()[:40],
            created=time.time(),
            box=box,
            cls=pack.cls,
            patch=pack.patch,
            color=pack.color,
            thumb_path=str(thumb_path),
            thumb=pack.thumb,
            real_height_m=max(0.0, float(real_height_m)),
            ref_depth_m=max(0.0, float(ref_depth_m)),
        )
        self.records[obj_id] = rec
        self._orb_cache[obj_id] = orb_features(pack.thumb)
        self.save()
        # Learn the background immediately around the object.
        self.add_background_negatives(obj_id, frame, box)
        return rec

    # ------------------------------------------------------------------ scoring
    @staticmethod
    def _neg_similarity(rec: ObjectRecord, cand: FeaturePack) -> float:
        best = 0.0
        for neg in rec.negatives:
            sim = (
                0.70 * float(np.dot(neg.cls, cand.cls))
                + 0.20 * float(np.dot(neg.patch, cand.patch))
                + 0.10 * float(np.minimum(neg.color, cand.color).sum())
            )
            best = max(best, sim)
        return float(best)

    def _score_pack(self, obj_id: str, rec: ObjectRecord, cand: FeaturePack) -> dict:
        # Max over the original view and any high-confidence re-lock views.
        base = self.features.similarity(rec.to_pack(), cand)
        for view in rec.views:
            trial = self.features.similarity(view, cand)
            if trial["score"] > base["score"]:
                base = trial

        ref_orb = self._orb_cache.get(obj_id)
        if ref_orb is None:
            ref_orb = orb_features(rec.thumb)
            self._orb_cache[obj_id] = ref_orb
        geo = orb_verify(ref_orb[0], ref_orb[1], cand.thumb)

        if geo["available"]:
            score = (
                0.55 * base["cls"]
                + 0.15 * base["patch"]
                + 0.10 * base["color"]
                + 0.20 * geo["score"]
            )
            # Hard gate: the candidate has ORB features but they do not
            # support the same object geometry.
            if geo["inliers"] < 10 or geo["ratio"] < 0.20:
                score = min(score, 0.45)
        else:
            # Textureless object: DINO-only fallback.
            score = 0.65 * base["cls"] + 0.20 * base["patch"] + 0.15 * base["color"]

        # Negative bank: if this crop looks like a previously seen background
        # patch, suppress it. This is what prevents "background box" after the
        # object has left the scene.
        neg = self._neg_similarity(rec, cand)
        if neg > 0:
            if neg >= 0.80 or neg >= base["score"] * 0.95:
                score = min(score, 0.35)
            else:
                score = max(0.0, score - 0.10 * neg)

        base.update(
            {
                "score": round(float(np.clip(score, 0.0, 1.0)), 4),
                "neg": round(neg, 4),
                "geo": geo["score"],
                "geo_inliers": geo["inliers"],
                "geo_matches": geo["matches"],
                "geo_ratio": geo["ratio"],
                "geo_available": bool(geo["available"]),
            }
        )
        return base

    def score(self, obj_id: str, frame: np.ndarray, box) -> dict:
        rec = self.records.get(obj_id)
        if rec is None:
            return self._empty_score()
        cand = self.features.extract(frame, box, None)
        return self._score_pack(obj_id, rec, cand)

    def score_many(self, obj_id: str, frame: np.ndarray, boxes, batch_size: int = 4) -> list[dict]:
        rec = self.records.get(obj_id)
        if rec is None or not boxes:
            return [self._empty_score() for _ in boxes]
        packs: list[FeaturePack] = []
        for i in range(0, len(boxes), batch_size):
            packs.extend(self.features.extract_batch(frame, boxes[i : i + batch_size]))
        return [self._score_pack(obj_id, rec, pack) for pack in packs]

    def _score_pack_fast(self, rec: ObjectRecord, cand: FeaturePack) -> dict:
        """DINO + negative bank only; used to shortlist sliding windows."""
        base = self.features.similarity(rec.to_pack(), cand)
        for view in rec.views:
            trial = self.features.similarity(view, cand)
            if trial["score"] > base["score"]:
                base = trial
        neg = self._neg_similarity(rec, cand)
        score = base["score"]
        if neg > 0:
            if neg >= 0.80 or neg >= base["score"] * 0.95:
                score = min(score, 0.35)
            else:
                score = max(0.0, score - 0.10 * neg)
        base.update({"score": round(float(np.clip(score, 0.0, 1.0)), 4), "neg": round(neg, 4)})
        return base

    def score_many_fast(self, obj_id: str, frame: np.ndarray, boxes, batch_size: int = 8) -> list[dict]:
        """Fast DINO-only scoring for a large sliding-window shortlist."""
        rec = self.records.get(obj_id)
        if rec is None or not boxes:
            return [self._empty_score() for _ in boxes]
        packs: list[FeaturePack] = []
        for i in range(0, len(boxes), batch_size):
            packs.extend(self.features.extract_batch(frame, boxes[i : i + batch_size]))
        return [self._score_pack_fast(rec, pack) for pack in packs]

    def match_boxes(self, frame: np.ndarray, boxes, top_k: int = 5) -> list[tuple[float, str, tuple]]:
        """Compare each proposal against ALL object memories, return best matches.

        DINO features are extracted once per proposal; the comparison against
        N object records is just dot products, so this scales well.
        """
        if not boxes or not self.records:
            return []
        packs: list[FeaturePack] = []
        for i in range(0, len(boxes), 8):
            packs.extend(self.features.extract_batch(frame, boxes[i : i + 8]))

        results = []
        for pack, box in zip(packs, boxes):
            best_score = 0.0
            best_id = None
            for obj_id, rec in self.records.items():
                fast = self._score_pack_fast(rec, pack)
                if fast["score"] > best_score:
                    best_score = fast["score"]
                    best_id = obj_id
            if best_id is not None:
                results.append((float(best_score), best_id, box))
        results.sort(key=lambda item: item[0], reverse=True)
        return results[:top_k]

    @staticmethod
    def _empty_score() -> dict:
        return {
            "score": 0.0,
            "cls": 0.0,
            "patch": 0.0,
            "color": 0.0,
            "neg": 0.0,
            "geo": 0.0,
            "geo_inliers": 0,
            "geo_matches": 0,
            "geo_ratio": 0.0,
            "geo_available": False,
        }

    # ------------------------------------------------------------------ negatives
    def add_view(self, obj_id: str, frame: np.ndarray, box, max_views: int = 4) -> bool:
        """Append a high-confidence re-detection as a new positive view."""
        rec = self.records.get(obj_id)
        if rec is None:
            return False
        pack = self.features.extract(frame, box, None)
        rec.views.append(pack)
        if len(rec.views) > max_views:
            rec.views = rec.views[-max_views:]
        self.save()
        return True

    def add_negative(self, obj_id: str, frame: np.ndarray, box) -> bool:
        rec = self.records.get(obj_id)
        if rec is None:
            return False
        pack = self.features.extract(frame, box, None)
        rec.negatives.append(pack)
        if len(rec.negatives) > MAX_NEGATIVES:
            rec.negatives = rec.negatives[-MAX_NEGATIVES:]
        self.save()
        return True

    def add_background_negatives(self, obj_id: str, frame: np.ndarray, box) -> int:
        """Sample four background strips around the object and store them."""
        rec = self.records.get(obj_id)
        if rec is None:
            return 0
        x, y, w, h = [int(round(v)) for v in box]
        h_frame, w_frame = frame.shape[:2]
        gap = max(6, int(0.08 * min(w, h)))
        candidates = [
            (x - w // 2, y, w // 2 - gap, h),          # left
            (x + w + gap, y, w // 2 - gap, h),         # right
            (x, y - h // 3, w, h // 3 - gap),          # top
            (x, y + h + gap, w, h // 3 - gap),         # bottom
        ]
        boxes = []
        for bx, by, bw, bh in candidates:
            bx = max(0, min(w_frame - 8, bx))
            by = max(0, min(h_frame - 8, by))
            bw = max(0, min(w_frame - bx, bw))
            bh = max(0, min(h_frame - by, bh))
            if bw >= 24 and bh >= 24:
                boxes.append((bx, by, bw, bh))
        if not boxes:
            return 0

        packs = self.features.extract_batch(frame, boxes)
        for pack in packs:
            rec.negatives.append(pack)
        if len(rec.negatives) > MAX_NEGATIVES:
            rec.negatives = rec.negatives[-MAX_NEGATIVES:]
        self.save()
        return len(packs)

    # --------------------------------------------------------------------- basic
    def get(self, obj_id: str) -> ObjectRecord | None:
        return self.records.get(obj_id)

    def locate(self, obj_id: str, frame: np.ndarray) -> dict | None:
        """Full-frame ORB/homography re-detection for a stored object."""
        rec = self.records.get(obj_id)
        if rec is None or rec.thumb is None:
            return None
        ref = self._orb_cache.get(obj_id)
        if ref is None:
            ref = orb_features(rec.thumb)
            self._orb_cache[obj_id] = ref
        return orb_locate(ref[0], ref[1], rec.thumb.shape[:2], frame)

    def list(self) -> list[dict]:
        items = []
        for rec in sorted(self.records.values(), key=lambda r: r.created, reverse=True):
            items.append(
                {
                    "id": rec.id,
                    "name": rec.name,
                    "created": rec.created,
                    "thumb": f"/api/thumb/{rec.id}",
                    "box": list(rec.box),
                    "negatives": len(rec.negatives),
                }
            )
        return items

    def remove(self, obj_id: str) -> bool:
        rec = self.records.pop(obj_id, None)
        if rec is None:
            return False
        self._orb_cache.pop(obj_id, None)
        try:
            Path(rec.thumb_path).unlink(missing_ok=True)
        except OSError:
            pass
        self.save()
        return True

    def clear(self) -> None:
        for rec in self.records.values():
            try:
                Path(rec.thumb_path).unlink(missing_ok=True)
            except OSError:
                pass
        self.records.clear()
        self._orb_cache.clear()
        self.save()

    def load(self) -> None:
        if not self.index_path.exists():
            return
        try:
            data = json.loads(self.index_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return
        for item in data.get("objects", []):
            try:
                thumb_path = self.thumbs / item.get("thumb", "")
                thumb = cv2.imread(str(thumb_path)) if thumb_path.exists() else None
                views = []
                for view in item.get("views", []):
                    views.append(
                        FeaturePack(
                            cls=np.asarray(view["cls"], dtype=np.float32),
                            patch=np.asarray(view["patch"], dtype=np.float32),
                            color=np.asarray(view["color"], dtype=np.float32),
                        )
                    )
                negatives = []
                for neg in item.get("negatives", []):
                    negatives.append(
                        FeaturePack(
                            cls=np.asarray(neg["cls"], dtype=np.float32),
                            patch=np.asarray(neg["patch"], dtype=np.float32),
                            color=np.asarray(neg["color"], dtype=np.float32),
                        )
                    )
                rec = ObjectRecord(
                    id=item["id"],
                    name=item["name"],
                    created=float(item["created"]),
                    box=tuple(int(v) for v in item["box"]),
                    real_height_m=float(item.get("real_height_m", 0.0)),
                    ref_depth_m=float(item.get("ref_depth_m", 0.0)),
                    cls=np.asarray(item["cls"], dtype=np.float32),
                    patch=np.asarray(item["patch"], dtype=np.float32),
                    color=np.asarray(item["color"], dtype=np.float32),
                    thumb_path=str(thumb_path),
                    thumb=thumb,
                    views=views[-4:],
                    negatives=negatives[-MAX_NEGATIVES:],
                )
                self.records[rec.id] = rec
            except (KeyError, TypeError, ValueError):
                continue

    def save(self) -> None:
        data = {"version": 2, "objects": [rec.to_dict() for rec in self.records.values()]}
        tmp = self.index_path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        tmp.replace(self.index_path)
