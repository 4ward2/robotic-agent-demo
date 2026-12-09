# Bevy teleop (desktop camera + arm client)

A native [Bevy](https://bevyengine.org/) 0.18 desktop app. It shows the Orbbec
colour and IR/depth feeds side by side over a 3D tool ghost, jogs the arm in
Cartesian space, records and replays trajectories with key-photo triggers, and
accepts overlays and motion plans from a local vision/planning program over a
JSON-lines port.

It is a **client** of two services from this repository:

| Service | Start with | Address |
|---|---|---|
| Camera (NRC1 frames) | `python -m robot_agent.camera.capture_service` (or `replay_service` without hardware) | `RA_CAMERA_HOST:RA_CAMERA_PORT`, default `127.0.0.1:7777` |
| Arm broker (JSON lines) | `python -m robot_agent.broker.armd --backend sim` (or `nero --execute`) | `RA_BROKER_HOST:RA_BROKER_PORT`, default `127.0.0.1:7789` |

The arm link (`src/nero.rs`) reads the broker's `state` lines, computes the
`link7` pose with forward kinematics (`src/kin.rs`, a port of
`robot_agent/arm/kinematics.py`) and turns each Cartesian jog/playback step into
a `joint_target` via a small damped-least-squares IK that keeps the measured
orientation and refuses joint jumps larger than ~8.6°. Every target still
passes the broker owner's clamps (soft limits, lead cap, TTL).

## Quick start

```bash
# terminal 1: arm simulator (no hardware)
python -m robot_agent.broker.armd --backend sim
# terminal 2: camera (real Orbbec) or the replay camera
python -m robot_agent.camera.replay_service
# terminal 3
cd apps/bevy_teleop
cargo run --release              # optional first arg: camera HOST:PORT
```

Camera only, no arm link at all: set `NERO_VIDEO_ONLY=1` (and `NERO_PAD=off`
to leave the gamepad free for a teleop script).

## Controls

| Action | Pad | Keyboard |
|---|---|---|
| Jog tool | left stick X/Y, right stick Y (Z) | W/S = +X/-X, A/D = +Y/-Y, Q/E = -Z/+Z |
| Yaw / pitch (ghost only) | right stick X | J/L, I/K |
| Speed level | `+` / `-` | `.` / `,` |
| Allow arm commands | – | F1 |
| Stop sending + broker `stop` | Capture | F2 |
| View / pane / refresh video | – | Tab / F8 / F9 |
| Record / key photo / play / stop / skip | – | F3 / F4 / F5 / F6 / F7 |
| Select / delete trajectory | – | `[` `]` / Del twice |
| Accept / decline plan | – | Enter / Backspace |
| Screenshot / exit | – | F12 / Esc |

F1 never enables motors. It is refused until the broker reports an armed,
enabled owner, a fresh joint state exists and jog input is released. F2 and
Capture are software stops, not a hardware e-stop.

## Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `RA_BROKER_HOST` / `RA_BROKER_PORT` | `127.0.0.1` / `7789` | Arm broker |
| `RA_CAMERA_HOST` / `RA_CAMERA_PORT` | `127.0.0.1` / `7777` | Camera service (a positional `HOST:PORT` argument wins) |
| `NERO_SPEED` | `5` | `speed_percent` sent with every joint target (1–100) |
| `NERO_JOG_MM` | `1.0` | Step per tick at the 35 % level (0.2–10) |
| `NERO_TICK_MS` | `100` | Arm control period (50–500) |
| `NERO_PLAY_MAX_MM` | `25` | Playback is cut above this distance from the measured pose (5–25) |
| `NERO_VIDEO_ONLY` | off | Start no arm thread at all |
| `NERO_PAD` | on | `off` does not open the HID pad |
| `NERO_VIEW` / `NERO_SIDE` | `video` / `depth` | Initial view and right pane |
| `NERO_TRAJ_DIR` | `<exe folder>/trajectories` | Trajectory library |
| `NERO_ALGO_PORT` / `NERO_ALGO_PLAN` | `7790` / `off` | Algorithm port; `ghost` previews plans, `drive` may move the arm |
| `NERO_ALGO_MAX_MM_S` / `NERO_ALGO_MAX_TRAVEL_MM` | `30` / `300` | Plan speed and travel caps |
| `NERO_GRASP_*` | see `src/grasp.rs` | Depth-based grasp gate ROI and thresholds |
| `NERO_CAM_RETRY_S` / `NERO_CAM_HOLDERS` | `6` / empty | Video reconnect policy |

## Algorithm interface

`scripts/algo_demo.py` exercises the JSON-lines port (`ping`, `overlay-demo`,
`propose`, `detect`, `--selftest`); see the protocol notes in `src/algo.rs`.

## Build and test

```bash
cargo test
cargo build --release
```

The debug profile keeps Bevy at `opt-level 0` and optimises only this crate and
the JPEG path; `.cargo/config.toml` limits rustc to two jobs to bound memory.

## Known limits

- The broker link and IK were rewritten for this release and have **not been
  compiled or run in this repository's CI yet**; treat the arm path as
  experimental and test against `armd --backend sim` first.
- Grasp detection uses a fixed image ROI and assumes a wrist-mounted camera.
- Algorithm plans in `drive` mode have never moved a real arm.
