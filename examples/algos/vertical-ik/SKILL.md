---
name: vertical-ik
description: Load when you need the planar J2/J4/J7 inverse kinematics that keeps the gripper vertical during top-down grasps.
---

# Vertical IK

Planar inverse kinematics over J2/J4/J7 that keeps the gripper vertical
(`tools/vertical_ik.py`). It is the core solver of the verified
vertical-grasp workspace map.

## What it does

- `solve`: given a reachable point, return the joint targets that hold the
  gripper vertical.
- `path`: interpolate a straight vertical descent in joint space.
- `jacobian`: local conditioning check near the target.

## Inputs / outputs

- Input: target pose / point in the base frame, current joint vector
  (degrees).
- Output: joint vector (degrees) plus a path of waypoints; offline JSON for
  `workspace_map.py` / `grasp_map.py`.

## How to run in this repo

```bash
python tools/vertical_ik.py --q 0,30,0,60,0,0,0 solve
python tools/vertical_ik.py --help
```

Fully offline: no camera, no arm connection. When a path is executed, it goes
through the broker like every other job and passes the safety clamps.

## Limits

- Planar solver: it assumes the classic top-down grasp posture (J2/J4/J7).
- Unreachable targets fail loudly rather than returning an approximate pose.
- Joint limits and real link lengths come from the taught poses in
  `tools/rig.py`; re-verify after any mechanical change.
