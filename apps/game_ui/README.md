# VECTOR-7 game-style arm console (browser)

A build-free browser UI that drives a 7-DoF arm with a gamepad, keyboard,
mouse or an on-screen virtual pad. Plain ES modules, no bundler, no npm
dependencies.

| Mode | Start | Notes |
|---|---|---|
| **SIM** | `python -m http.server 8098 --bind 127.0.0.1` in this folder, open `http://127.0.0.1:8098/` | Drives only the built-in visual model; no backend at all |
| **Broker link (monitor)** | `python apps/game_ui/bridge/broker_bridge.py`, open `http://127.0.0.1:8090/` | Shows live joints from the arm broker; never sends motion |
| **Broker link (execute)** | `python apps/game_ui/bridge/broker_bridge.py --execute` | Deadman-held intent becomes `joint_target` commands |

The bridge talks to the arm **broker** (`robot_agent.broker`), never to CAN.
Start a broker first:

```bash
python -m robot_agent.broker.armd --backend sim             # laptop, no hardware
python -m robot_agent.broker.armd --backend nero --execute  # real NERO over CAN
```

Use Chrome or Edge; press any gamepad button once so the browser exposes the
device. Without a gamepad the keyboard/mouse tutorial path is used.

## Features

- **Four input devices**: Gamepad API (Xbox / PlayStation / Switch Pro /
  generic), keyboard (any `KeyboardEvent.code`), mouse axes and buttons, and a
  dual-stick virtual pad that mirrors the physical one.
- **Device handshake + auto-planned bindings**: the controller family and
  capabilities are read on connect and a safety-first default mapping is
  generated (left shoulder = deadman, right shoulder = precision, sticks =
  J1–J4, triggers = J5, D-pad = J6/J7). Every binding can be re-captured on
  the mapping screen; conflicts are detected.
- **Interactive tutorial** (15 steps with a pad, 7 without) that teaches by
  doing.
- **HUD**: joint gauges with limits, target vs measured, link status, event
  log, software stop and e-stop.

## Bridge API (same origin)

| Method | Path | Meaning |
|---|---|---|
| GET | `/api/health` | `{bridge: "nero-broker", execute, connected, enabled, status, ...}` — the UI activates the link when `bridge` starts with `nero` |
| GET | `/api/state` | Snapshot: `jointsDeg`, `targetsDeg`, `armed`, `enabled`, `faults`, `status`, `estop`, ... |
| GET | `/api/events` | Server-sent events, the snapshot at 10 Hz |
| POST | `/api/intent` | `{deadman: bool, jointsDeg: [7], precision?, source?}` at ~20 Hz |
| POST | `/api/estop` | Forwards broker `estop`, latches in the bridge |
| POST | `/api/clear-estop` | Clears only the bridge latch; controller faults are never auto-cleared |
| POST | `/api/enable` | Forwarded only if the broker client supports it; otherwise enabling belongs to the arm owner (`armd --execute`) |

When `/api/health` is missing (plain static server) the UI stays in SIM.

## Safety model

| Layer | Responsibility |
|---|---|
| UI | Expresses intent, shows state, software stop / e-stop buttons |
| Bridge | Intent freshness (< 0.35 s), deadman, target lead cap (8° over feedback), J7 held at its measured angle, e-stop latch, 0.5 s command TTL |
| Broker owner | Single CAN owner; 60° step guard, soft limits (3° margin), lead cap, ramp, runtime fault stop, client priority (gamepad > web > MCP > CLI) |
| Controller | Physical limits, driver faults, collision detection, hardware e-stop |

Keep the physical e-stop within reach whenever a real arm is connected.

## Tests

```bash
node --test apps/game_ui/tests/*.test.mjs
```

## Limits

- The 3D view uses a schematic forward kinematics, not the NERO URDF.
- The UI commands J1–J6 only; J7 is held; the gripper is shown but not sent.
