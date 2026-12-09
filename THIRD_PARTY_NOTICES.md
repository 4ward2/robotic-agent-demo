# Third-party notices

This repository's own code is MIT-licensed (see `LICENSE`). It interoperates
with, but does not redistribute, the following third-party software.

## Vendored

| Component | Path | License |
|---|---|---|
| Orbbec SDK v1.10.x public C/C++ headers | `third_party/OrbbecSDK/` | MIT, Copyright (c) 2023 OrbbecDeveloper — see `third_party/OrbbecSDK/LICENSE.txt` |
| Blockly 13.5.1 | `integrations/ui/vendor/blockly/` (copied into `robot_agent/console/web/vendor/blockly/`) | Apache-2.0, Copyright Google LLC — see `integrations/ui/vendor/blockly/LICENSE` |
| three.js 0.187.0 | `integrations/ui/vendor/three/` (copied into `robot_agent/console/web/vendor/three/`) | MIT, Copyright (c) 2010-2026 Three.js Authors — see `integrations/ui/vendor/three/LICENSE` |
| AgileX NERO / Piper arm meshes (decimated, UV-unwrapped, procedurally textured) | `integrations/ui/assets/arms/` | MIT — Meshes derived from agilexrobotics/agx_arm_urdf, MIT |

The Orbbec SDK **binary** (`OrbbecSDK.dll` / `libOrbbecSDK.so`) is distributed by
Orbbec under its own proprietary license (use with Orbbec products only; no
modification, decompilation or reverse engineering). It is **not** included
here. Install Orbbec SDK / OrbbecViewer v1.10.x yourself and set
`ORBBEC_SDK_DIR`. SDK v2 does not support the DaBai DC1.

## Runtime dependencies (installed by you, not shipped)

| Component | Used by | License |
|---|---|---|
| [pyAgxArm](https://github.com/agilexrobotics) (AgileX Robotics) | `robot_agent/arm/nero_can.py`, `piper_can.py`, teleop apps | see upstream |
| python-can | CAN transport for pyAgxArm | LGPL-3.0 |
| NumPy, SciPy | kinematics, camera | BSD-3-Clause |
| OpenCV | camera tools, vision demo | Apache-2.0 |
| MCP Python SDK | `robot_agent/mcp/` | MIT |
| FastAPI, Uvicorn | vision demo server | MIT / BSD-3-Clause |
| PyTorch, Transformers | vision demo (DINOv3 features) | BSD-3-Clause / Apache-2.0 |
| Ultralytics (FastSAM) | vision demo proposals (optional) | **AGPL-3.0** — check before commercial use |
| Bevy and crates | `apps/bevy_teleop` | MIT / Apache-2.0 (see `Cargo.lock`) |

## Model weights (downloaded by you, never committed)

See `models/README.md`. DINOv3 weights are under Meta's DINOv3 License;
FastSAM-s is AGPL-3.0.

## Robot descriptions

NERO / Piper kinematic parameters in `robot_agent/arm/kinematics.py` were
transcribed from AgileX's public URDF (`agilexrobotics/agx_arm_urdf`, MIT).
For the full ROS 2 stack use upstream
[`agx_arm_ros`](https://github.com/agilexrobotics) directly.

## Trademarks

AgileX, NERO, Piper, Orbbec and DaBai are trademarks of their respective
owners. This project is independent and not affiliated with or endorsed by
them.
