# Architecture

```text
            LLM agent (Claude Code / OpenCode / any MCP client)
                 │ MCP (stdio)                    │ MCP (stdio)
        ┌────────▼─────────┐             ┌────────▼──────────┐
        │ mcp/arm_server   │             │ mcp/camera_server │
        │ arm_* tools      │             │ camera_* tools    │
        └────────┬─────────┘             └────────┬──────────┘
                 │ agent.say / agent.blocks       │ spawns / reads
                 │ (IK + closed-loop checks)      │
   game UI ──┐   │                                │
   gamepad ──┼── broker JSON lines ──┐   ┌─ NRC1 frames over TCP :7777 ──┐
   bevy app ─┘   127.0.0.1:7789      │   │                               │
                            ┌────────▼───┴──┐                    ┌───────▼──────────┐
                            │ broker/armd   │                    │ camera/          │
                            │ one CAN owner │                    │ capture_service  │ (Orbbec SDK v1)
                            │ safety clamps │                    │ replay_service   │ (no hardware)
                            └────────┬──────┘                    └──────────────────┘
                                     │ ArmBackend
                    ┌────────────────┼──────────────────┐
                 arm/sim.py     arm/nero_can.py     arm/piper_can.py
                 (default)      pyAgxArm, CAN       pyAgxArm, CAN
```

## Design rules

1. **One owner per arm.** Only `broker/armd.py` (or the gamepad teleop app,
   which embeds the same broker) opens the CAN adapter. Every other program
   — MCP tools, the game UI, the Bevy app, scripts — talks JSON lines to
   `RA_BROKER_HOST:RA_BROKER_PORT` (default `127.0.0.1:7789`).
2. **Simulator first.** `armd --backend sim` and `camera.replay_service`
   provide the same wire protocols with no hardware, so every demo and test
   runs on a laptop.
3. **Dry run by default.** Anything that moves a real arm needs an explicit
   `--execute`. Real backends start disarmed.
4. **No secrets, no hardcoded hosts.** All addresses come from
   `robot_agent/config.py` (environment variables).
5. **Official SDKs only.** Arms are driven through AgileX `pyAgxArm`; the
   camera through the public C API of Orbbec SDK v1. No vendor web APIs, no
   sniffed frames.

## Module contract

| Module | Public API |
|---|---|
| `robot_agent.config` | `broker_host()`, `broker_port()`, `camera_host()`, `camera_port()`, `orbbec_sdk_dir()`, `can_interface()`, `can_channel()`, `can_bitrate()`, `data_dir()`, `models_dir()` |
| `robot_agent.arm.base` | `ArmBackend` protocol, `ArmModel` dataclass (name, joint count, joint limits deg, home pose deg), `NERO`, `PIPER` model constants |
| `robot_agent.arm.sim` | `SimArm(model)` — first-order joint tracking, gripper, estop latch |
| `robot_agent.arm.nero_can` | `NeroArm(args)`, `MockNeroArm(args)` and constants (`JOINTS`, `FRESH_HZ`, ...) extracted from the original teleop |
| `robot_agent.arm.piper_can` | `PiperArm` backend |
| `robot_agent.arm.safety` | `Integrator6` (soft limits, lead cap, ramp), `step_guard()` |
| `robot_agent.arm.kinematics` | NERO forward kinematics (pure Python), same API as the original `nero_kin` |
| `robot_agent.broker.server` | `NeroBroker` — generic JSON-lines server (`start`, `poll`, `ack`, `publish`, `close`) |
| `robot_agent.broker.client` | `BrokerClient(host=None, port=None, client_id="cli", client_kind="cli")` with `state()`, `move_joints(joints_deg, speed_percent=10, ttl_s=0.5, fast=False)`, `home()`, `gripper(width_m, force_n=1.0)`, `hold()`, `stop()`, `estop()`, `heartbeat()`, `wait_until(predicate, timeout)`; `main()` CLI |
| `robot_agent.broker.armd` | `main()` — `--backend sim\|nero\|piper`, `--execute`, `--port` |
| `robot_agent.agent` | `semantic` (`say`), `blocks` (programs), `simulate` (virtual scenes), `transport.BrokerTransport`, `cli.main()` |
| `robot_agent.camera` | `protocol`, `orbbec_api`, `capture_service.main()`, `replay_service.main()`, `client.grab(host=None, port=None)` |
| `robot_agent.mcp` | `arm_server.main()`, `camera_server.main()` |

Wire protocols are documented in [broker-protocol.md](broker-protocol.md)
and [camera-protocol.md](camera-protocol.md).
