---
name: sam2.1-hiera-tiny
description: Load when you are planning the SAM 2.1 tiny replacement for GrabCut; it defines the mask interface but is not wired into the runtime yet.
---

# SAM 2.1 Hiera Tiny (interface only)

Point/box-prompted segmentation, planned as the future replacement for the
GrabCut segmenter (`robot_agent/vision/segmenter.py` states the drop-in point).
This package is **not wired into the runtime**: nothing imports it today.

## What it does (once connected)

- Box or point prompts in, `uint8` mask out — the exact contract
  `segment_box()` already exposes to the rest of the pipeline.
- Better masks than GrabCut, at the cost of model weights.

## Inputs / outputs

- Input (planned): BGR frame plus a box or point prompt.
- Output (planned): `uint8` mask of the same HxW as the frame.

## How to run in this repo

There is no runner yet. Weights can be staged ahead of the wiring:

```bash
# 149 MiB, see models/README.md
huggingface-cli download facebook/sam2.1-hiera-tiny --local-dir models/sam2.1-hiera-tiny
```

The reference SHA-256 for `sam2.1_hiera_tiny.pt` is in `models/README.md`.

## Limits

- **Interface-only**: no entrypoint, nothing calls it.
- Only useful once `robot_agent/vision/segmenter.py` is extended to prompt it.
- Until then use GrabCut (`grabcut-segmenter`) for mask area measurement.
