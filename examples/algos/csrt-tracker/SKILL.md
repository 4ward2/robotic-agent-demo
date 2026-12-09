---
name: csrt-tracker
description: Load when you need short-term visual tracking of a boxed object with CSRT plus template re-detection.
---

# CSRT tracker

Short-term tracker with template-based re-detection
(`robot_agent/vision/tracker.py`). The vision demo uses it as the cheap
per-frame tracker: DINO re-verifies only every 5 frames.

## What it does

- `CsrtTracker` locks onto an `(x, y, w, h)` box and follows it frame to frame.
- `template_redetect()` re-finds the object after a short drop, and the score
  decides whether the lock is kept.
- Tracking runs on a downscaled frame (640 px wide) for speed; boxes come back
  in original frame coordinates.

## Inputs / outputs

- Input: BGR frame (`numpy` uint8) + `(x, y, w, h)` box.
- Output: updated box per frame, `ok` flag, re-detection score.

## How to run in this repo

```bash
pip install -e ".[camera]"        # opencv-python
python -m robot_agent.vision.server
```

Box an object on the live view; CSRT tracking starts automatically.

## Limits

- Fast motion or occlusion can lose the object; moving it for ~1 s helps the
  motion candidates find it again.
- CSRT is the main CPU cost (~7–10 FPS while tracking on the reference laptop).
- Not SAM2 memory tracking: it is per-frame tracking plus template matching.
