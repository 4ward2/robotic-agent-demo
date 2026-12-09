---
name: object-memory
description: Load when you need training-free long-term object memory (enrol once, re-identify later) with DINOv3 features and background negatives.
---

# Object memory

Non-parametric object memory persisted as JSON + thumbnail JPEGs
(`robot_agent/vision/memory.py`, features from `robot_agent/vision/features.py`).
Box an object once, remember it, find it again — no training.

## What it does

Each object stores one positive feature pack (CLS + centre patch + HSV), ORB
keypoints/descriptors and up to 12 background negatives (four background strips
around the object at enrolment and at confident re-locks, plus rejected
look-alikes). The negative bank is what stops a familiar wall/desk from being
re-detected as the object.

Scoring: `0.70 * cos(CLS) + 0.20 * cos(centre) + 0.10 * hist`, threshold 0.55;
re-detection needs DINO ≥ 0.72 plus ORB verification.

## Inputs / outputs

- Input: BGR frame crop at enrolment; candidate crops at search time.
- Output: `ObjectRecord`s under `$RA_DATA_DIR/vision/memory/`
  (`objects.json`, `thumbs/`), match score per candidate.

## How to run in this repo

```bash
pip install -e ".[vision]"        # torch/transformers/opencv-contrib
# weights: models/README.md -> models/dinov3-vits16
python -m robot_agent.vision.server
```

Drag a box on the live view to enrol; FastSAM proposals + DINO batch matching
re-find it when idle.

## Limits

- Slow on CPU (DINO forward pass per verification).
- Single-view memory: large rotations or the back side lower the score.
- Context search is a hard reject: an object that reappears far from its last
  position is not found automatically.
- Weak texture, transparent and reflective objects score poorly.
