# Training-free object memory (vision demo)

Box an object once → remember it with DINOv3 features → track it with CSRT →
measure its mask area with GrabCut. No training, fine-tuning or distillation.
It judges relative near/far only and never measures metres.

Code: `robot_agent/vision/` (engine + FastAPI server + web UI in `web/`).

## Run

```bash
pip install -e ".[vision]"        # torch/transformers/ultralytics; GPU optional
# download the weights first, see models/README.md
python -m robot_agent.vision.server
# open http://127.0.0.1:8000
```

Camera sources (`RA_VISION_CAMERA`):

| Value | Source |
|---|---|
| `0` (default), `1`, ... | webcam through OpenCV |
| `service` | colour stream of the RGB-D camera service: the real Orbbec `capture_service` or the hardware-free `replay_service` |

Data goes to `$RA_DATA_DIR/vision/` (`memory/objects.json`, `memory/thumbs/`,
`captures/`). Weights are read from `$RA_MODELS_DIR` (default `./models`).

Reference environment: Windows 11, Python 3.11, RTX 4070 Laptop 8 GB,
torch 2.6 + CUDA 12.4, transformers 4.57, ultralytics 8.4, opencv 4.12. On CPU
it works but DINO/FastSAM are slow; turn off "auto-identify" and use box-select
+ CSRT + GrabCut only.

## What it does

- Drag a box on the live view → enrol the object (DINOv3 features, colour histogram, ORB keypoints, thumbnail).
- CSRT tracking starts automatically; every 5 frames DINO + ORB re-verify the box and the score is shown.
- A background thread re-runs GrabCut inside the box (60–100 ms, never blocks the main loop) to measure the object's mask area.
- Mask area → presence probability and a near/far trend.
- When the score drops it tries template re-detection; when that fails it reports "lost" and searches.
- Multiple objects, delete one, clear all, save annotated snapshots.

### Scoring

```text
score = 0.70 * cos(CLS) + 0.20 * cos(centre patch) + 0.10 * hist_intersection(HSV)
```

- Threshold 0.55 (`VisionEngine(score_threshold=...)`); two failures in a row → template re-detection.
- Re-detection needs DINO ≥ 0.72, otherwise the object is marked lost.

### Near / far trend (no metric distance)

- At enrolment GrabCut gives the reference mask area `A_ref`.
- While tracking, the current area `A_t` (3-frame median + EMA) relative to the
  frame goes into an 8-frame window; the median of the second half against the
  first half gives the trend: `> +5 %` approaching, `< −5 %` receding,
  otherwise stable.
- Area is computed only by GrabCut/contours: no depth model, no FastSAM, no focal length.

### Presence likelihood (zero-inflated)

```text
absent:  A ~ Exponential(noise_floor)
present: A ~ LogNormal(log A_ref, sigma)
```

The log-likelihood ratio plus the previous frame's prior gives `P(present)`;
`P < 0.20` for two frames → lost / too close.

### Two kinds of "lost"

- **too_close**: mask > 40 % of the frame, box > 55 % of the frame, box
  width/height > 90 %, or large border contact. The box stays, DINO checks
  pause, area is still measured, and tracking resumes when the object backs
  off. About 40 frames of too_close turns into lost.
- **lost**: low presence probability, or features/geometry fail. The old box
  is hidden and automatic re-identification starts.

## Auto-identify any remembered object (FastSAM)

On by default: when idle, FastSAM-s proposes class-agnostic boxes every 1–3 s,
DINO matches all of them against every memory in one batch, and tracking
starts on any match. If the current object is lost it switches to another
known object in view. FastSAM is **AGPL-3.0**; turn the option off if that is
a problem for you.

## Context search, hard reject, background memory

After a loss it searches only a context region 2.4× around the last position
(3×3 positions × 3 scales plus MOG2 motion candidates), keeps the DINO top 3
and verifies with ORB. It re-locks only if `score ≥ 0.72`, `ORB inliers ≥ 12`
and `ORB ratio ≥ 0.25` (for textured objects); otherwise it reports "not
found" instead of drawing a wrong box.

Each object keeps up to 12 background negatives (four background strips around
it at enrolment and at confident re-locks, plus rejected look-alikes) and up
to 4 positive views. A candidate that looks more like the background
(`≥ 0.80`, or `≥ 0.95 ×` the object similarity) is pushed down to 0.35.

## Known limits

- GrabCut segmentation (0.15–0.2 s at enrolment). SAM 2.1 tiny is the planned replacement (`vision/segmenter.py`); its weights are listed in `models/README.md` but not wired in.
- Single-view memory: large rotations or the back side lower the score; enrol again or add views.
- Context search is a hard reject: an object that reappears far from its last position is not found automatically.
- Weak texture, transparent and reflective objects score poorly.
- Tracking is CSRT + ORB/template re-detection, not SAM2 memory; fast motion or occlusion can lose it. Moving the object for ~1 s helps the motion candidates find it again.
- About 7–10 FPS while tracking and 11–15 FPS idle on the reference laptop; CSRT is the main cost.

## Next steps

- Replace GrabCut with SAM 2.1 tiny (point/box prompts).
- "Add view" to keep 3–5 features per object.
- Use the RGB-D camera's aligned depth: mask centroid + depth → 3D point, handed to the arm agent.
- DINO patch heat-map for local re-detection instead of template matching only.
