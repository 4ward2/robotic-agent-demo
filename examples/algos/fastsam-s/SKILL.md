---
name: fastsam-s
description: Load when you need class-agnostic object proposals (FastSAM-s) to find every remembered object in the frame.
---

# FastSAM-s proposals

A 23 MB class-agnostic proposal generator, used as an adaptive sliding window:
instead of a fixed grid it returns masks/boxes for everything object-like in
the frame. The DINO memory then decides which proposal (if any) is a known
object (`robot_agent/vision/proposals.py`).

## What it does

- Runs FastSAM-s every 1–3 s while the vision demo is idle.
- Emits box proposals; DINO matches all of them against every memory in one
  batch and tracking starts on any match.

## Inputs / outputs

- Input: full BGR frame (`numpy` uint8) plus the `FastSAM-s.pt` weights path.
- Output: list of boxes `(x, y, w, h)` in frame coordinates.

## How to run in this repo

```bash
# weights first (23 MiB), see models/README.md
python -c "from ultralytics import FastSAM; FastSAM('FastSAM-s.pt')"
mv FastSAM-s.pt models/
python -m robot_agent.vision.server   # auto-identify is on by default
```

Weights are read from `$RA_MODELS_DIR/FastSAM-s.pt` (default `./models`).

## Limits

- **AGPL-3.0** — turn auto-identify off in the UI if that is a problem for you.
- Slow without a GPU; the proposals just arrive less often.
- Proposals are class-agnostic: identity comes from the DINO memory, not from
  FastSAM itself.
