---
name: dinov3-vits16
description: Load when you need DINOv3 ViT-S/16 patch features to enrol, match or re-identify objects in the training-free object memory.
---

# DINOv3 ViT-S/16 features

Dense patch features for "remember this object once" matching. No training, no
fine-tuning, no classifier head. This is the feature extractor behind
`robot_agent/vision/features.py`.

## What it does

Encodes an image crop as

- **CLS token** — global semantics,
- **centre patch mean** — instance detail,
- **HSV histogram** — cheap colour prior (added by the repo code).

Matching is a weighted cosine / histogram-intersection score
(0.70 CLS + 0.20 centre + 0.10 colour).

## Inputs / outputs

- Input: BGR frame crop (`numpy` uint8).
- Output: `FeaturePack` (`cls`, `centre`, `hist`) as produced by
  `robot_agent/vision/features.py`.

## How to run in this repo

```bash
# weights first (82 MiB), see models/README.md
huggingface-cli download facebook/dinov3-vits16-pretrain-lvd1689m \
  --local-dir models/dinov3-vits16
python -m robot_agent.vision.server
```

Weights are read from `$RA_MODELS_DIR/dinov3-vits16` (default `./models`).
DINOv3 needs `transformers >= 4.56`. The Hugging Face repo is gated: accept
the DINOv3 license on its page first.

## Limits

- Slow on CPU; turn off "auto-identify" in the UI and use box-select + CSRT +
  GrabCut only.
- Single-view memory: large rotations or the back side lower the score; enrol
  again or add views.
- Weak texture, transparent and reflective objects score poorly.
