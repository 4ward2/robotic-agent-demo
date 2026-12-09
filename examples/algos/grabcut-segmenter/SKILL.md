---
name: grabcut-segmenter
description: Load when you need a box-prompted object mask (GrabCut) to measure mask area or isolate an object from the background.
---

# GrabCut segmenter

Box-prompted segmentation with OpenCV GrabCut
(`robot_agent/vision/segmenter.py`). The first version of the pipeline uses it
so the demo has no extra model dependency.

## What it does

- `segment_box(frame, box)` returns a `uint8` mask of the prompt box.
- A background thread re-runs it inside the tracking box (60–100 ms, never
  blocks the main loop) to measure the object's mask area.
- Mask area drives the presence probability and the near/far trend.

## Inputs / outputs

- Input: BGR frame (`numpy` uint8) + `(x, y, w, h)` box.
- Output: `uint8` mask (255 = object), same HxW as the frame.

## How to run in this repo

```bash
pip install -e ".[camera]"        # opencv-python
python -m robot_agent.vision.server
```

Box an object on the live view; GrabCut runs at enrolment and then in the
background.

## Limits

- 0.15–0.2 s per segmentation at enrolment; the mask area is only recomputed
  every few frames afterwards.
- Prompt-quality dependent: a loose box includes background.
- `segment_box` is intentionally a drop-in point for SAM 2 later (see
  `sam2.1-hiera-tiny`); the rest of the pipeline only needs a uint8 mask.
