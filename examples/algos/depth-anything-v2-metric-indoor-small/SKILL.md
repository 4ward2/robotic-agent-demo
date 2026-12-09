---
name: depth-anything-v2-metric-indoor-small
description: Load when you need monocular metric depth from a single RGB frame; kept in the repo but not enabled in the runtime.
---

# Depth Anything V2 Metric Indoor Small (interface only)

Monocular metric depth (meters) from a single RGB frame
(`robot_agent/vision/distance.py`). Tried and removed from the runtime: the
demo only judges relative near/far and never measures metres.

## What it does (when enabled)

- Predicts a metric depth map for the frame.
- Fuses with the pinhole cue `Z = f * real_height / box_height` and smooths.

## Inputs / outputs

- Input: BGR frame (`numpy` uint8).
- Output: metric depth map; box distance in meters after fusion.

## How to run in this repo

Not enabled by default. Stage the weights if you want to experiment:

```bash
# 95 MiB, see models/README.md
huggingface-cli download depth-anything/Depth-Anything-V2-Metric-Indoor-Small \
  --local-dir models/depth-anything-v2-metric-indoor-small
```

Then use `robot_agent/vision/distance.py` directly; the vision engine does not
call it.

## Limits

- **Interface-only** in this demo: the runtime judges relative near/far only.
- Indoor metric weights are not valid outdoors.
- License: see upstream (model card) before use.
