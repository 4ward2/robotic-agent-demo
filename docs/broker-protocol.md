# Arm broker protocol

## Why a broker

A CAN adapter such as `agx_cando` can be opened by one process only, and two
processes streaming joint targets would fight each other. So exactly **one
owner** opens the arm, and every other program talks to that owner over
local TCP:

```text
gamepad teleop ─┐
game UI ────────┤
MCP tools ──────┼── 127.0.0.1:7789 ── owner (armd or teleop) ── CAN ── arm
playback ───────┤      JSON lines          50 Hz loop
CLI ────────────┘
```

The owner is either `ra-armd` (headless; `robot_agent/broker/armd.py`) or the
gamepad teleop app, which embeds the same `NeroBroker` server. Clients never
import the vendor SDK.

## Endpoints

| Item | Default | Override |
|---|---|---|
| Broker TCP | `127.0.0.1:7789` | `RA_BROKER_HOST`, `RA_BROKER_PORT`, `--host/--port` |
| Status file | `<RA_DATA_DIR>/arm-broker.json` (`~/.robot_agent/`) | `RA_BROKER_STATUS`, `--status-file` |

State is broadcast to connected clients at about 12.5 Hz, and the status file
is rewritten atomically at about 4 Hz. Its `running`, `updated_at` and `pid`
fields let a UI decide whether the owner is alive.

## Wire format

One JSON object per line (UTF-8, `\n`-terminated). Commands:

```json
{"type":"joint_target","client_id":"web","seq":12,"ttl_s":0.5,
 "client_kind":"web","joints_deg":[0,30,-20,10,0,0,0],"speed_percent":10}
{"type":"home","client_id":"mcp","seq":13,"ttl_s":1.0,"client_kind":"mcp"}
{"type":"gripper","client_id":"mcp","seq":14,"ttl_s":1.0,
 "client_kind":"mcp","width_m":0.06,"force_n":1.0}
{"type":"sweep","client_id":"vision","seq":15,"ttl_s":2.0,
 "joint":1,"direction":-1,"speed_percent":100,
 "pitch_joint":4,"pitch_amplitude":15,"pitch_period":3.0}
{"type":"mode","client_id":"web","seq":16,"ttl_s":1.0,"mode":"hold"}
{"type":"resume","client_id":"web","seq":17,"ttl_s":1.0}
{"type":"stop","client_id":"web","seq":18,"ttl_s":1.0}
{"type":"estop","client_id":"web","seq":19,"ttl_s":1.0}
{"type":"heartbeat","client_id":"web","seq":20,"ttl_s":1.0}
```

Field rules:

- `client_id` (required) names the endpoint.
- `seq` must increase on each connection. A duplicate or older `seq` is
  dropped without an ack.
- `ttl_s` is clamped to 0.05–10 s. A command that expires before the control
  loop reaches it is acked `accepted:false, error:"command expired..."` and
  is **never executed late**.
- A connection that sends nothing for 10 s loses its lease and is closed.
  Commands still queued from it are rejected.
- `client_kind` selects the priority class: `web`, `mcp`, `cli` or
  `playback`. An explicit `priority` integer overrides it.
- `joints_deg` must contain exactly one value per joint: 7 for NERO, 6 for
  Piper.
- `fast:true` ramps at full speed instead of 35% of the maximum joint
  velocity. It still passes every clamp.
- `home` moves to the model's home pose. On NERO, J7 (wrist roll) stays at
  its measured angle.
- `sweep` is a continuous scan: it drives `joint` towards its soft limit in
  `direction` (`-1` or `+1`). It is the only command that skips the 60° step
  guard; soft limits and velocity limits still apply. The optional
  `pitch_joint`, `pitch_amplitude` (deg) and `pitch_period` (s) oscillate a
  second joint to make a cone scan. To end a sweep, send `joint_target` at
  the current pose, or send `stop`.
- `mode` accepts only `"hold"` at runtime. It locks motion and disarms.
- `resume` re-arms after `stop`/`hold`. It is an extension added by `armd`;
  in the gamepad teleop, re-arming is done on the pad. `estop` cannot be
  resumed: restart the owner after inspecting the arm.
- `hello`/`heartbeat` are answered immediately with an ack that carries the
  latest `state`.

Replies:

```json
{"type":"ack","client_id":"web","seq":12,"accepted":true,"error":null}
{"type":"state","q_deg":[...],"target_deg":[...],"status":{...},
 "armed":true,"enabled":true,"enabled_joints":[true,...],"gripper":{...},
 "active_client":"web","goto_active":false,"playback":false,
 "gripper_external":false,"last_command":{...},"model":"nero","joints":7,
 "soft_limits_deg":[[-152,152],...],"backend":"sim","execute":true,
 "dry_run":false,"estopped":false,"fault":null,
 "clients":["web","mcp"],"pid":1234,"port":7789,"updated_at":1760000000.0,
 "running":true}
```

The `ack` is the authoritative accepted/rejected signal. `state` frames are
feedback for UIs and for reconnecting. Wait for `goto_active:false` together
with `q_deg` close to the target before you treat a move as finished.

## Arbitration

| Priority | Source | Behaviour |
|---:|---|---|
| 100 | `estop` / `stop` | Preempts everything in the same tick. `stop` disarms and holds; `estop` sends the controller's electronic stop and latches. |
| 90 | gamepad (teleop owner only) | Any manual input cancels a broker goto. Broker targets are rejected while the sticks are active. |
| 50 | `web` | |
| 40 | `mcp` | |
| 30 | `cli` | |
| 20 | `playback` | Web, MCP and CLI targets preempt it and hold it off for 0.75 s. |

The owner applies only **one** command per control tick. Lower-priority
commands that arrive in the same tick are acked `superseded`; they are not
queued. Within one class, the oldest command wins. Every accepted target
then goes through the safety clamps described in [safety.md](safety.md).

## Client

`robot_agent.broker.client.BrokerClient` uses only the standard library:

```python
from robot_agent.broker.client import BrokerClient

with BrokerClient(client_id="demo", client_kind="mcp") as arm:
    q = arm.state()["q_deg"]
    ack = arm.move_joints([0, 30, -20, 10, 0, 0, 0], ttl_s=0.5)
    if ack["accepted"]:
        arm.wait_reached([0, 30, -20, 10, 0, 0, 0], tol_deg=0.5, timeout=15)
```

The CLI keeps the flags of the original tool:

```bash
ra-arm --state
ra-arm --joints 0 30 -20 10 0 0 0 --ttl 0.5 --wait
ra-arm --home
ra-arm --gripper 0.06 --force 1.0
ra-arm --hold | --resume | --stop | --estop
```

A streaming client should keep one socket open, send something at least
every 10 s, use a TTL of 0.5 s for motion, and stop sending when it wants the
owner to hold the last target.
