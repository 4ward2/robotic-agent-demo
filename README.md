# robotic-agent-demo

[中文说明](README.zh-CN.md)

This repository lets an LLM agent drive a 7-DoF AgileX NERO arm or a 6-DoF Piper arm plus an Orbbec depth camera through MCP tools. Natural-language instructions, block programs, gamepad teleop, a browser console and a camera service all talk to one arm broker that owns the hardware. A simulator and a replay camera speak the same wire protocols, so the whole stack runs on a laptop before any arm is connected.

## Architecture

```text
  LLM agent (MCP client)
        │ MCP (stdio)                 │ MCP (stdio)
 ┌──────▼───────┐              ┌──────▼────────┐
 │ ra-mcp-arm   │              │ra-mcp-camera  │
 │ arm_* tools  │              │ camera_* tools│
 └──────┬───────┘              └──────┬────────┘
        │ agent.say / agent.blocks    │ spawns / reads
 console ─┐                          │
 game UI ─┼─ broker JSON lines ─┐    │
 CLI ─────┘   127.0.0.1:7789    │    │
 playback ──────────────────────┤    │
                       ┌────────▼────▼─┐   ┌── NRC1 frames :7777 ──┐
                       │ ra-armd       │   │ ra-camera (Orbbec)    │
                       │ one CAN owner │   │ ra-camera-replay      │
                       │ safety clamps │   └───────────────────────┘
                       └────────┬──────┘
                                │ ArmBackend
                 sim | nero_can (pyAgxArm) | piper_can (pyAgxArm)
```

More detail: [docs/architecture.md](docs/architecture.md), [docs/broker-protocol.md](docs/broker-protocol.md), [docs/camera-protocol.md](docs/camera-protocol.md).

## Quick start without hardware

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate
# POSIX:  . .venv/bin/activate
pip install -e ".[mcp,camera,dev]"
```

Three terminals:

```bash
# terminal 1 — simulated arm owner
ra-armd --backend sim

# terminal 2 — synthetic depth camera
ra-camera-replay

# terminal 3 — agent console
ra-console
```

Open <http://127.0.0.1:8080>.

## Talk to it

```bash
ra-agent say "up 2 cm"                 # preview only
ra-agent say "up 2 cm" --execute       # move and verify
ra-agent motions                       # list pre-recorded motions
ra-agent play nero-pick-demo-smooth --speed 0.5 --execute
```

Without `--execute`, `say` and `play` only plan. Motion library details: [docs/motions.md](docs/motions.md).

## Use it from an LLM agent

Copy [examples/mcp.json](examples/mcp.json) into your MCP client config (for Claude Code: `.mcp.json`). The config starts two stdio servers:

| Server | Module | Tools |
|---|---|---|
| `robot-arm` | `ra-mcp-arm` (`robot_agent.mcp.arm_server`) | `arm_state`, `arm_points`, `arm_predict`, `arm_move_joints`, `arm_say`, `arm_run_blocks`, `arm_motions`, `arm_play_motion`, `arm_home`, `arm_gripper`, `arm_stop`, `arm_resume`, `arm_estop` |
| `robot-camera` | `ra-mcp-camera` (`robot_agent.mcp.camera_server`) | `camera_list_devices`, `camera_start`, `camera_stop`, `camera_status`, `camera_meta`, `camera_snapshot` |

Motion tools preview by default; pass `execute=true` to move. Start the arm owner first (`ra-armd --backend sim`). More: [docs/mcp.md](docs/mcp.md).

## Real hardware

Arms use `pyAgxArm` over CAN. Set `RA_CAN_INTERFACE` / `RA_CAN_CHANNEL` (defaults `agx_cando` / `0`), install `pip install -e ".[hardware]"`, then:

```bash
ra-armd --backend nero --execute    # or --backend piper
ra-armd --backend nero              # dry run: read-only
```

The Orbbec camera needs Orbbec SDK v1 (`ORBBEC_SDK_DIR` pointing at the folder that contains `OrbbecSDK.dll` or `libOrbbecSDK.so`). Setup: [docs/orbbec-setup.md](docs/orbbec-setup.md). Then `ra-camera`.

Safety summary (full text: [docs/safety.md](docs/safety.md)):

- dry run by default; real backends reject motion until `--execute`
- one CAN owner per arm (`ra-armd` or the gamepad teleop)
- soft limits (model limits minus a 3° margin), 60° step guard, 8° lead cap, TTL
- `stop` / `estop` always act; `estop` latches until a human restarts the owner

## Apps

| App | Path | Notes |
|---|---|---|
| Agent console | `ra-console` | browser UI for say / motions / blocks / taught points — [docs/console.md](docs/console.md) |
| VECTOR-7 teleop UI | `apps/game_ui` | gamepad / keyboard / mouse arm UI and broker bridge |
| Gamepad teleop | `apps/teleop` | NERO and Piper teleop, trajectory recording — [docs/teleop.md](docs/teleop.md) |
| Bevy desktop app | `apps/bevy_teleop` | camera + jog + teach & replay; not compiled in CI yet |
| Object tracking | `apps/object_track` | CSRT tracker and visual servoing |
| Vision memory demo | `robot_agent/vision` | training-free object memory on port 8000 — [docs/vision.md](docs/vision.md) |

## DSH and Codex plugins

One UI core (`integrations/ui`) renders the arm panel, the arm-skill list and the tool cards. It picks its look from the host it runs in:

| Host | Package | How the UI appears |
|---|---|---|
| DSH (DeepSeek Harness) | `integrations/dsh/dsh-robot-agent` | Right-sidebar tab plus tool cards, styled with the DSH theme |
| Codex desktop | `integrations/codex` | MCP App (`ui://robot-agent/panel`), styled with the variables Codex passes to the app |
| Browser | `ra-console` | Same panel; `?skin=codex` or `?skin=dsh` previews either look |

Install:

```bash
dsh plugin --profile web add ./integrations/dsh/dsh-robot-agent
codex plugin marketplace add ./integrations/codex
codex plugin add robot-agent@robot-agent-local
```

Any tool that can move the arm asks for approval in both hosts. Stop and e-stop never ask. See each package's README.

## Workbench

The page `ra-console` serves is a VS Code-style workbench: an activity bar with side bar views for Arms, Algorithms, Programs and Settings, two editor groups where the camera stream and Scratch-style block programs sit side by side, a Log/Output bottom panel, the DeepSeek assistant chat in the secondary side bar, and a status bar with the arm state, the running job and a one-click E-stop.

Open it with the same three terminals as the quick start:

```bash
ra-armd --backend sim      # simulated arm owner
ra-camera-replay           # synthetic depth camera
ra-console                 # workbench server
```

then browse to <http://127.0.0.1:8080>.

DeepSeek chat: export `DEEPSEEK_API_KEY`, or paste a key into the Settings view — it is stored in `$RA_DATA_DIR/settings.json` and never returned by the API. Without a key the chat falls back to the offline rule parser. Motion actions never run from the model: each one becomes a confirmation card and moves only after you press Run.

Layout, keyboard shortcuts, the Scratch blocks ↔ blocks JSON table, query options (`?mock=1`, `?theme=`, `?view=`) and safety notes: [docs/workbench.md](docs/workbench.md). Chat transport and model ids: [docs/chat.md](docs/chat.md).

## Arm skills

Each arm type is a skill package in `examples/arms/<id>/`: `arm.json` (vendor, joint count, limits) and `SKILL.md` (the operating guide). Built-in packages are AgileX NERO (7-DoF) and AgileX Piper (6-DoF). You choose which arms are active in the skill list (multi-select, import .zip, select all, deselect, invert). The agent loads an arm's guide on demand with `arm_load_skill`; nothing about an arm is added to the context globally. To use your own icon locally, put `$RA_DATA_DIR/arm-icons/<id>.png` (64 KB max). See [docs/arm-skills.md](docs/arm-skills.md).

## Repository layout

```text
robotic-agent-demo/
├── apps/
│   ├── bevy_teleop/
│   ├── camera_client_csharp/
│   ├── game_ui/
│   ├── object_track/
│   └── teleop/
├── docs/
├── examples/
│   ├── blocks/
│   ├── calibration/
│   ├── motions/
│   └── mcp.json
├── models/
├── robot_agent/
│   ├── agent/
│   ├── arm/
│   ├── broker/
│   ├── camera/
│   ├── console/
│   ├── mcp/
│   ├── vision/
│   └── config.py
├── tests/
├── third_party/
├── tools/
├── LICENSE
├── THIRD_PARTY_NOTICES.md
├── pyproject.toml
├── README.md
└── README.zh-CN.md
```

## Environment variables

Addresses and paths come from [robot_agent/config.py](robot_agent/config.py) and the modules that read `RA_*` under `robot_agent/`.

| Variable | Default | Used for |
|---|---|---|
| `RA_BROKER_HOST` | `127.0.0.1` | arm broker host |
| `RA_BROKER_PORT` | `7789` | arm broker port |
| `RA_BROKER_STATUS` | `<RA_DATA_DIR>/arm-broker.json` | broker status file |
| `RA_CAMERA_HOST` | `127.0.0.1` | camera service host |
| `RA_CAMERA_PORT` | `7777` | camera service port |
| `RA_CAN_INTERFACE` | `agx_cando` | python-can interface for pyAgxArm |
| `RA_CAN_CHANNEL` | `0` | CAN channel |
| `RA_CAN_BITRATE` | `1000000` | CAN bitrate |
| `ORBBEC_SDK_DIR` | *(unset)* | folder with Orbbec SDK v1 shared library |
| `RA_DATA_DIR` | `~/.robot_agent` | logs, taught points, recordings, object memory |
| `RA_MODELS_DIR` | `./models` | optional vision model weights |
| `RA_CONSOLE_PORT` | `8080` | agent console HTTP port |
| `RA_TELEOP_URL` | `http://127.0.0.1:8090/` | console suite link to the teleop UI |
| `RA_VISION_URL` | `http://127.0.0.1:8000/` | console suite link to the vision demo |
| `RA_WAYPOINTS` | `<RA_DATA_DIR>/waypoints.sqlite3` | taught-point database path |
| `RA_CAMERA_REPLAY` | off | camera MCP defaults to the replay service |
| `RA_CAMERA_REPLAY_DIR` | *(unset)* | capture folder to loop in replay mode |
| `RA_CAMERA_MCP_STATE` | `<RA_DATA_DIR>/camera_mcp/state.json` | camera MCP child-process state |
| `RA_VISION_CAMERA` | `0` | vision demo camera source (`0`, `1`, or `service`) |

## Tests

```bash
PYTHONPATH=. python -m pytest -q
```

## License

MIT — see [LICENSE](LICENSE). Third-party components, vendored headers and model-weight licenses: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). AgileX, NERO, Piper, Orbbec and DaBai are trademarks of their respective owners. This project is independent and not affiliated with or endorsed by them.
