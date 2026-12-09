# Vision model weights (not committed)

The object-memory demo (`python -m robot_agent.vision.server`) loads weights
from this folder, or from `RA_MODELS_DIR` if set. Nothing here is versioned:
download the weights yourself and check each model's license before use.

| Path | Source | Size | Needed? | Role | License |
|---|---|---:|---|---|---|
| `dinov3-vits16/` | `facebook/dinov3-vits16-pretrain-lvd1689m` (Hugging Face / ModelScope) | 82 MiB | **required** | object feature memory | DINOv3 License (ships with the weights) |
| `FastSAM-s.pt` | Ultralytics FastSAM-s | 23 MiB | required for auto-identify | class-agnostic box proposals | AGPL-3.0 |
| `sam2.1-hiera-tiny/` | `facebook/sam2.1-hiera-tiny` | 149 MiB | optional, not wired in | future GrabCut replacement | Apache-2.0 |
| `depth-anything-v2-metric-indoor-small/` | `depth-anything/Depth-Anything-V2-Metric-Indoor-Small` | 95 MiB | optional, disabled | monocular metric depth (`vision/distance.py`) | see model card |

Reference SHA-256 values:

| File | SHA-256 |
|---|---|
| `dinov3-vits16/model.safetensors` | `4610AD75EDEF83E75AFDEBF162D148DC628045EA6CBB83D67D4708C709C4F91D` |
| `sam2.1-hiera-tiny/sam2.1_hiera_tiny.pt` | `7402E0D864FA82708A20FBD15BC84245C2F26DFF0EB43A4B5B93452DEB34BE69` |

## Download

```bash
# Hugging Face (the DINOv3 repo is gated: accept the license on its page first)
huggingface-cli download facebook/dinov3-vits16-pretrain-lvd1689m --local-dir models/dinov3-vits16

# or ModelScope
modelscope download facebook/dinov3-vits16-pretrain-lvd1689m --local_dir models/dinov3-vits16

# FastSAM-s: the Ultralytics release asset
python -c "from ultralytics import FastSAM; FastSAM('FastSAM-s.pt')"   # downloads to the CWD, then move it here
```

DINOv3 needs `transformers >= 4.56`. Without an NVIDIA GPU the demo still
runs, but DINOv3/FastSAM are slow; turn off "auto-identify" in the UI and use
box-select + CSRT + GrabCut only.

## Why these

- **DINOv3 ViT-S/16**: 21M parameters; dense patch features work better than DINOv2-S for "remember this object once" matching.
- **FastSAM-s**: a 23 MB class-agnostic proposal generator, used instead of a fixed sliding window when searching for every remembered object.
- **SAM 2.1 tiny**: better masks than GrabCut, but not wired into the runtime yet.
- **Depth Anything V2**: tried and removed from the runtime, because the demo only judges relative near/far and never measures metres.
