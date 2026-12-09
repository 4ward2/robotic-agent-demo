# MCP servers

Two stdio [MCP](https://modelcontextprotocol.io) servers expose the robot to
an LLM agent (Claude Code, OpenCode or any MCP client):

| Server | Module | Talks to |
|---|---|---|
| `robot-arm` | `robot_agent.mcp.arm_server` | arm broker, `RA_BROKER_HOST:RA_BROKER_PORT` (default `127.0.0.1:7789`) |
| `robot-camera` | `robot_agent.mcp.camera_server` | camera service, `RA_CAMERA_HOST:RA_CAMERA_PORT` (default `127.0.0.1:7777`) |

Install with `pip install -e ".[mcp]"` (requires `mcp>=2.0`).

## Register

`examples/mcp.json` is a generic client config:

```json
{
  "mcpServers": {
    "robot-arm":    {"command": "python", "args": ["-m", "robot_agent.mcp.arm_server"]},
    "robot-camera": {"command": "python", "args": ["-m", "robot_agent.mcp.camera_server"]}
  }
}
```

With Claude Code you can also run, from the repository root:

```bash
claude mcp add robot-arm -- python -m robot_agent.mcp.arm_server
claude mcp add robot-camera -- python -m robot_agent.mcp.camera_server
```

Use the Python interpreter of the environment where the package is
installed. Start the arm owner first, for example
`python -m robot_agent.broker.armd --backend sim`.

## Arm tools

| Tool | Moves? | Description |
|---|---|---|
| `arm_state()` | no | Joints, link7 XYZ / RPY, enabled / armed / fault, backend |
| `arm_points()` | no | Names of the taught points for this arm |
| `arm_predict(joints_deg)` | no | FK for link7, flange and finger frames |
| `arm_say(instruction, execute=false, speed_percent=10)` | preview | One instruction in Chinese or English (see [agent.md](agent.md)); `remember` / `update` store the current pose |
| `arm_move_joints(joints_deg, execute=false, speed_percent=10)` | preview | 7 absolute joint angles, segmented and verified |
| `arm_run_blocks(program, mode="validate", scene=null, observations_path=null)` | `execute` mode only | `validate`, `simulate` (offline scene) or `execute` a [block program](blocks.md) |
| `arm_home(execute=false)` | preview | Broker home pose |
| `arm_gripper(width_m, force_n=1.0, execute=false)` | preview | Gripper opening in metres |
| `arm_stop()` | **acts** | Stop and hold now; the arm stays enabled |
| `arm_resume()` | **acts** | Re-arm after stop / hold |
| `arm_estop()` | **acts** | Emergency stop; latches until a human restarts the arm owner |

Every tool returns a JSON object with `ok`. Errors, including refusals from
the safety checks, come back as `{"ok": false, "error": "..."}` so the agent
can explain or recover instead of crashing. Executed motions report
`joint_error_deg`, `position_error_mm` and `orientation_error_deg`.

### Suggested agent loop

1. `arm_state` (and a camera snapshot).
2. Plan small steps. Call the motion tool with `execute=false` and show the
   preview to the user.
3. After confirmation, call it again with `execute=true` and check `ok` and
   the reported errors.
4. For multi-step tasks, write a block program and run `mode="validate"`, then
   `"simulate"`, then `"execute"`.

The server only connects to the broker, which keeps a single owner on the
CAN bus and applies its own clamps (soft limits, 60° step guard, lead cap,
TTL). Higher-priority clients such as the gamepad or a safety stop always
pre-empt MCP commands.

## Camera tools

See [camera-protocol.md](camera-protocol.md) and [orbbec-setup.md](orbbec-setup.md) for the `camera_*` tools, the camera service and the frame protocol.
