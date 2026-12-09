# Rig tools: calibration, mapping and grasp helpers

Scripts for a NERO arm with a wrist-mounted Orbbec depth camera. Run them from
the repo root after `pip install -e ".[camera]"`:

```bash
python tools/plane_check.py --no-save
```

- Camera frames come from the camera service at `RA_CAMERA_HOST:RA_CAMERA_PORT`
  (default `127.0.0.1:7777`). Run the real `robot_agent.camera.capture_service`
  or the hardware-free `robot_agent.camera.replay_service`.
- Arm state and motion go through the arm broker at `RA_BROKER_HOST:RA_BROKER_PORT`
  (default `127.0.0.1:7789`). Nothing here opens CAN. Anything that moves the
  arm needs `--execute` (or an explicit `move` command) and still passes the
  broker's safety clamps.
- Results go to `$RA_DATA_DIR/calibration` and `$RA_DATA_DIR/captures`
  (default `~/.robot_agent/...`).
- `rig.py` holds the shared helpers (`grab`, `current_q`, `move_joints`,
  `move_pose_stepped`, ...) and the example taught poses.

| Script | Needs | Purpose |
|---|---|---|
| `plane_check.py` | camera | Fit the table plane from depth (RANSAC) and draw a bubble level; writes `table_plane.json`. |
| `rectified_view.py` | camera + `depth_map.json` | Live undistorted colour view with the world vertical axis drawn. |
| `record_camera.py` | camera | Record the colour stream to MP4 until a stop file appears. |
| `camera_gripper_calibrate.py` | camera + arm + ArUco target | Eye-in-hand calibration (`cv2.calibrateHandEye`) → `camera_gripper.json`; maps pixel + depth to the base frame. Print `examples/calibration/aruco_4x4_50_id0_80mm.pdf` at 100 % scale. |
| `depth_map.py` | camera + arm pose | Camera → base mapping from one pose: table plane gives pitch/roll, gripper axis gives yaw. Subcommands `calibrate`, `pixel`, `validate`. |
| `workspace_map.py` | — (offline) | Build the verified vertical-grasp workspace map (JSON + PNG) from kinematics and the taught poses. |
| `grasp_map.py` | map (+ arm for `move`/`probe`) | Resolve named or Cartesian grasp points to joint targets; `list` and `resolve` are dry; `move`/`probe` drive the arm. |
| `depth_probe.py` | camera + arm | Depth-guarded vertical descent: walk the pre-grasp → grasp path and stop before the camera gets too close to the table. |
| `vertical_ik.py` | — (offline) | J2/J4/J7 planar IK that keeps the gripper vertical: `solve`, `path`, `jacobian`. |
| `gripper_base_reach.py` | — (offline) | How close the gripper can get to its own base given joint limits and real link lengths. |

Offline examples (no hardware at all):

```bash
python tools/vertical_ik.py --q 0,30,0,60,0,0,0 solve
python tools/workspace_map.py --no-plot --json /tmp/workspace_map.json
python tools/gripper_base_reach.py --quick
```

With the synthetic camera:

```bash
python -m robot_agent.camera.replay_service &
python tools/plane_check.py
```

## Rig-specific values

These scripts were written for one rig, so a few defaults are measured values
from it. Change them for yours:

- `plane_check.py` / `rectified_view.py`: default colour intrinsics (`FX`, `FY`,
  `CX`, `CY`). Your camera reports its own in the service metadata
  (`python -m robot_agent.camera.client_example` prints them).
- `rig.py`: taught joint poses and the jaw-gap pixel.
- `depth_map.py` / `vertical_ik.py`: table height (`--table-z`) and TCP pixel.
- `gripper_base_reach.py`: gripper meshes are optional. Set
  `RA_GRIPPER_MESH_DIR` to the `meshes` folder of AgileX's `agx_arm_urdf`
  (MIT) for mesh clearances; otherwise measured bounding boxes are used.
