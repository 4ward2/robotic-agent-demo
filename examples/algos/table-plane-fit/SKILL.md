---
name: table-plane-fit
description: Load when you need the table plane fitted from the depth camera (RANSAC) or a live bubble-level readout of the work surface.
---

# Table plane fit

Fits the table plane from depth with RANSAC and draws a bubble level
(`tools/plane_check.py`). The fitted plane is the reference for vertical
descent, grasp height and the workspace map.

## What it does

- Grabs a depth frame from the camera service, fits `z = ax + by + c` (RANSAC).
- Draws the residual as a bubble level on the colour view.
- Writes `table_plane.json` used by the other rig tools.

## Inputs / outputs

- Input: colour + depth frames from the camera service
  (`RA_CAMERA_HOST:RA_CAMERA_PORT`).
- Output: `$RA_DATA_DIR/calibration/table_plane.json`; optional annotated
  captures.

## How to run in this repo

```bash
pip install -e ".[camera]"
python tools/plane_check.py --no-save
```

Run the real `robot_agent.camera.capture_service` or the hardware-free
`robot_agent.camera.replay_service` first.

## Limits

- Needs a depth stream; a flat, texture-free table is fine but reflective
  surfaces corrupt depth.
- The fit is only as good as the visible table area in the frame.
- Offline-only: it never moves the arm.
