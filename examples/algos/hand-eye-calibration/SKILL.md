---
name: hand-eye-calibration
description: Load when you need eye-in-hand calibration of a wrist camera against an ArUco target, or pixel+depth to base-frame mapping.
---

# Hand-eye calibration

Eye-in-hand calibration for a wrist-mounted Orbbec camera on a NERO arm
(`tools/camera_gripper_calibrate.py`). It drives `cv2.calibrateHandEye` over a
set of poses looking at a printed ArUco target.

## What it does

- Moves through the taught calibration poses (needs the camera service and the
  arm broker; `--execute` to actually move).
- Detects the ArUco board per pose and solves `camera_gripper.json`.
- Maps pixel + depth to the base frame afterwards.

## Inputs / outputs

- Input: colour + depth frames from the camera service
  (`RA_CAMERA_HOST:RA_CAMERA_PORT`), arm pose from the broker, the printed
  target `examples/calibration/aruco_4x4_50_id0_80mm.pdf` (100 % scale).
- Output: `$RA_DATA_DIR/calibration/camera_gripper.json`, annotated captures.

## How to run in this repo

```bash
pip install -e ".[camera]"
python tools/camera_gripper_calibrate.py --help
```

Results go to `$RA_DATA_DIR/calibration` and `$RA_DATA_DIR/captures`.
Anything that moves the arm needs `--execute` and still passes the broker's
safety clamps.

## Limits

- Needs a real arm + camera; nothing here opens CAN directly.
- Calibration quality depends on pose spread: cover the full tilt range.
- Re-run after any change to the camera mount.
