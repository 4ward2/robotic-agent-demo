"""DINOv3 feature extraction for non-parametric object memory.

The key idea: a reference crop is encoded as
  - CLS token        (global semantics)
  - center patch mean (instance detail)
  - HSV histogram     (cheap colour prior)

Matching is a weighted cosine / histogram-intersection score. No training,
no fine-tuning, no classifier head.
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass

import cv2
import numpy as np
import torch
from PIL import Image
from transformers import AutoModel

IMAGENET_MEAN = (0.485, 0.456, 0.406)
IMAGENET_STD = (0.229, 0.224, 0.225)


@dataclass
class FeaturePack:
    cls: np.ndarray
    patch: np.ndarray
    color: np.ndarray
    patches: np.ndarray | None = None
    thumb: np.ndarray | None = None


def crop_with_margin(frame: np.ndarray, box, margin: float = 0.06):
    """Crop (x, y, w, h) with a small margin; returns crop and clamped rect."""
    x, y, w, h = [int(round(v)) for v in box]
    if w <= 0 or h <= 0:
        return frame.copy(), (0, 0, frame.shape[1], frame.shape[0])

    mx = int(round(w * margin))
    my = int(round(h * margin))
    x0 = max(0, x - mx)
    y0 = max(0, y - my)
    x1 = min(frame.shape[1], x + w + mx)
    y1 = min(frame.shape[0], y + h + my)
    if x1 <= x0 or y1 <= y0:
        return frame.copy(), (0, 0, frame.shape[1], frame.shape[0])
    return frame[y0:y1, x0:x1].copy(), (x0, y0, x1, y1)


def color_hist(crop: np.ndarray) -> np.ndarray:
    """HSV 8x8x8 histogram over the central region, L1-normalised."""
    h, w = crop.shape[:2]
    if h < 4 or w < 4:
        return np.zeros(8 * 8 * 8, dtype=np.float32)

    mask = np.zeros((h, w), dtype=np.uint8)
    y0, y1 = int(h * 0.15), int(h * 0.85)
    x0, x1 = int(w * 0.15), int(w * 0.85)
    mask[y0:y1, x0:x1] = 255

    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1, 2], mask, [8, 8, 8], [0, 180, 0, 256, 0, 256])
    hist = hist.astype(np.float32).reshape(-1)
    total = float(hist.sum())
    if total > 0:
        hist /= total
    return hist


def _l2_normalize(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=np.float32)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-9 else v


class DinoFeatures:
    """Frozen DINOv3 ViT-S/16 feature extractor."""

    def __init__(self, model_path: str, device: str | None = None, input_size: int = 448):
        if device is None:
            device = "cuda" if torch.cuda.is_available() else "cpu"
        self.device = device
        self.input_size = input_size
        self.model = AutoModel.from_pretrained(model_path).eval().to(device)
        self.patch_size = int(getattr(self.model.config, "patch_size", 16))
        self.grid = input_size // self.patch_size
        self.num_registers = int(getattr(self.model.config, "num_register_tokens", 4) or 0)
        self.num_special = 1 + self.num_registers

        self._mean = torch.tensor(IMAGENET_MEAN, dtype=torch.float32).view(1, 3, 1, 1).to(device)
        self._std = torch.tensor(IMAGENET_STD, dtype=torch.float32).view(1, 3, 1, 1).to(device)
        self._lock = threading.Lock()

    def _prepare(self, crop: np.ndarray) -> torch.Tensor:
        rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
        pil = Image.fromarray(rgb).resize(
            (self.input_size, self.input_size), Image.BICUBIC
        )
        arr = np.asarray(pil, dtype=np.float32) / 255.0
        return torch.from_numpy(arr).permute(2, 0, 1)

    def _pack_from_tokens(self, tokens: torch.Tensor, crop: np.ndarray) -> FeaturePack:
        patches = tokens[self.num_special :]
        n = int(patches.shape[0])
        grid = int(round(math.sqrt(n)))
        if grid * grid != n:
            raise RuntimeError(f"unexpected patch token count: {n}")
        patches = patches.reshape(grid, grid, -1)

        # Central 80% of the patch grid: less background, stable under box jitter.
        lo = max(0, int(round(grid * 0.10)))
        hi = min(grid, int(round(grid * 0.90)))
        center = patches[lo:hi, lo:hi].mean(dim=(0, 1))

        cls = tokens[0].detach().cpu().numpy()
        patch = center.detach().cpu().numpy()
        return FeaturePack(
            cls=_l2_normalize(cls),
            patch=_l2_normalize(patch),
            color=color_hist(crop),
            patches=patches.detach().cpu().numpy(),
            thumb=crop.copy(),
        )

    def extract(self, frame: np.ndarray, box, mask: np.ndarray | None = None) -> FeaturePack:
        crop, _ = crop_with_margin(frame, box)
        x = self._prepare(crop).unsqueeze(0).to(self.device)
        x = (x - self._mean) / self._std

        with self._lock, torch.inference_mode():
            with torch.autocast(device_type="cuda", dtype=torch.float16, enabled=self.device == "cuda"):
                out = self.model(pixel_values=x)
            tokens = out.last_hidden_state[0].float()
        return self._pack_from_tokens(tokens, crop)

    def extract_batch(self, frame: np.ndarray, boxes) -> list[FeaturePack]:
        """Batch DINO extraction, used by the sliding-window evaluator."""
        crops = [crop_with_margin(frame, box)[0] for box in boxes]
        if not crops:
            return []
        batch = torch.stack([self._prepare(crop) for crop in crops]).to(self.device)
        batch = (batch - self._mean) / self._std
        with self._lock, torch.inference_mode():
            with torch.autocast(device_type="cuda", dtype=torch.float16, enabled=self.device == "cuda"):
                out = self.model(pixel_values=batch)
            tokens = out.last_hidden_state.float()
        return [self._pack_from_tokens(tokens[i], crop) for i, crop in enumerate(crops)]

    @staticmethod
    def similarity(ref: FeaturePack, cand: FeaturePack) -> dict:
        # CLS is the most discriminative signal for instance-level memory.
        # Patch/colour are cheap tie-breakers; colour uses histogram
        # intersection (1.0 for identical histograms), not a dot product.
        s_cls = float(np.dot(ref.cls, cand.cls))
        s_patch = float(np.dot(ref.patch, cand.patch))
        s_color = float(np.minimum(ref.color, cand.color).sum())
        score = 0.70 * s_cls + 0.20 * s_patch + 0.10 * s_color
        return {
            "score": round(float(np.clip(score, 0.0, 1.0)), 4),
            "cls": round(float(np.clip(s_cls, 0.0, 1.0)), 4),
            "patch": round(float(np.clip(s_patch, 0.0, 1.0)), 4),
            "color": round(float(np.clip(s_color, 0.0, 1.0)), 4),
        }


_ORB = cv2.ORB_create(
    nfeatures=300,
    scaleFactor=1.2,
    nlevels=8,
    edgeThreshold=15,
    patchSize=31,
    fastThreshold=8,
)
_ORB_LOCK = threading.Lock()

_ORB_FRAME = cv2.ORB_create(
    nfeatures=1200,
    scaleFactor=1.2,
    nlevels=8,
    edgeThreshold=15,
    patchSize=31,
    fastThreshold=6,
)
_ORB_FRAME_LOCK = threading.Lock()


def orb_features_frame(image: np.ndarray):
    """ORB with more features for a full-frame re-detection."""
    if image is None or image.size == 0:
        return [], None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    with _ORB_FRAME_LOCK:
        return _ORB_FRAME.detectAndCompute(gray, None)


def orb_features(image: np.ndarray):
    """ORB keypoints/descriptors for a BGR crop."""
    if image is None or image.size == 0:
        return [], None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    with _ORB_LOCK:
        return _ORB.detectAndCompute(gray, None)


def orb_verify(ref_kp, ref_desc, cand_image: np.ndarray) -> dict:
    """Geometric consistency between a reference crop and a candidate crop.

    DINO alone confuses similar-looking backgrounds (e.g. a grey wall vs a
    grey dev board). ORB + RANSAC is a cheap hard gate: if the candidate has
    enough ORB features but almost no geometrically consistent matches, it is
    not the same object.
    """
    empty = {
        "available": False,
        "inliers": 0,
        "matches": 0,
        "ratio": 0.0,
        "score": 0.0,
    }
    if ref_desc is None or len(ref_kp) < 8:
        return empty

    cand_kp, cand_desc = orb_features(cand_image)
    if cand_desc is None or len(cand_kp) < 8:
        # Textureless candidate: can't verify geometrically, fall back to DINO.
        return empty

    matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = matcher.match(ref_desc, cand_desc)
    if len(matches) < 8:
        return {
            "available": True,
            "inliers": 0,
            "matches": len(matches),
            "ratio": 0.0,
            "score": 0.0,
        }

    matches = sorted(matches, key=lambda m: m.distance)[:80]
    src = np.float32([ref_kp[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
    dst = np.float32([cand_kp[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
    _, mask = cv2.findHomography(src, dst, cv2.RANSAC, 4.0)
    inliers = int(mask.sum()) if mask is not None else 0
    ratio = inliers / max(1, len(matches))
    return {
        "available": True,
        "inliers": inliers,
        "matches": len(matches),
        "ratio": round(float(ratio), 3),
        "score": round(float(min(1.0, inliers / 20.0)), 3),
    }


def orb_locate(
    ref_kp,
    ref_desc,
    ref_shape,
    frame: np.ndarray,
    min_inliers: int = 10,
):
    """Locate a planar reference crop in a full frame via ORB + homography.

    This is much more robust than template matching for scale/rotation/
    foreshortening changes: the dev board can lie flat on a desk and still
    be re-located from its hole pattern.
    """
    if ref_desc is None or len(ref_kp) < 8 or frame is None:
        return None

    h_frame, w_frame = frame.shape[:2]
    # Full-frame ORB at 1280x720 is expensive on CPU; 960 px is enough for
    # re-acquisition and roughly halves the matching cost.
    scale = min(1.0, 960.0 / float(max(h_frame, w_frame)))
    search = (
        cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if scale < 1.0
        else frame
    )
    cand_kp, cand_desc = orb_features_frame(search)
    if cand_desc is None or len(cand_kp) < 8:
        return None

    matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = matcher.match(ref_desc, cand_desc)
    if len(matches) < min_inliers:
        return None
    matches = sorted(matches, key=lambda m: m.distance)[:120]

    src = np.float32([ref_kp[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
    dst = np.float32([cand_kp[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
    H, mask = cv2.findHomography(src, dst, cv2.RANSAC, 5.0)
    if H is None or mask is None:
        return None
    inliers = int(mask.sum())
    if inliers < min_inliers:
        return None

    h_ref, w_ref = ref_shape[:2]
    corners = np.float32([[0, 0], [w_ref, 0], [w_ref, h_ref], [0, h_ref]]).reshape(-1, 1, 2)
    projected = cv2.perspectiveTransform(corners, H).reshape(-1, 2) / scale
    x0, y0 = projected.min(axis=0)
    x1, y1 = projected.max(axis=0)

    x = max(0, min(w_frame - 1, int(round(x0))))
    y = max(0, min(h_frame - 1, int(round(y0))))
    bw = max(1, min(w_frame - x, int(round(x1 - x0))))
    bh = max(1, min(h_frame - y, int(round(y1 - y0))))
    if bw < 12 or bh < 12:
        return None
    if bw * bh > 0.85 * w_frame * h_frame:
        return None

    return {
        "box": (x, y, bw, bh),
        "inliers": inliers,
        "matches": len(matches),
        "ratio": round(float(inliers / max(1, len(matches))), 3),
    }
