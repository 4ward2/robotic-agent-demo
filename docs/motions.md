# Pre-recorded motion library

A motion is a time-stamped joint path recorded on a real arm (gamepad teleop
or a scripted demo). Playback goes through the arm broker like every other
client, so soft limits, the step guard, the lead cap and the ramp still apply.

Library folders, in override order:

1. `examples/motions/` — shipped with the repository
2. `$RA_DATA_DIR/motions/` — your own recordings (default `~/.robot_agent/motions`)

A file in `$RA_DATA_DIR/motions/` with the same `name` as a shipped file wins.

## Format `robot-agent-motion/1`

```json
{"format": "robot-agent-motion/1", "name": "nero-pick-demo",
 "robot": "nero", "joint_count": 7, "units": "deg",
 "duration_s": 49.8, "description": "...",
 "samples": [{"t": 0.0, "q": [..7..]}, ...],
 "gripper": [{"t": 0.0, "width_m": 0.0}, ...]}
```

- `samples` hold joint angles in degrees at times `t` in seconds.
- `gripper` is optional: opening width in metres over time.
- `rate_hz` is optional metadata; sparse keyframes (~4 Hz) are fine — players
  interpolate linearly between samples.

The legacy recorder formats (`{"kind": "nero_trajectory", "samples": ...}`
and `{"robot": "piper", "points": ...}`) load as well.

## Shipped motions

| File | Robot | Duration | Description |
|---|---|---:|---|
| `nero-pick-demo.json` | nero, 7 joints | 102.348 s | 比赛演示：从搜索位姿移动到目标物体上方的抓取轨迹（原始录制，含停顿） |
| `nero-pick-demo-smooth.json` | nero, 7 joints | 49.817 s | 比赛演示精修版：同一抓取路径，去掉停顿与抖动 |
| `piper-short-3s.json` | piper, 6 joints | 3.235 s | Piper 短动作，约 3 秒 |
| `piper-short-6s.json` | piper, 6 joints | 6.422 s | Piper 短动作，约 6 秒 |
| `piper-short-8s.json` | piper, 6 joints | 8.469 s | Piper 短动作，约 8 秒 |
| `piper-teleop-36s-a.json` | piper, 6 joints | 36.75 s | Piper 手柄遥操作录制，约 37 秒 |
| `piper-teleop-37s-b.json` | piper, 6 joints | 36.984 s | Piper 手柄遥操作录制，约 37 秒 |
| `piper-teleop-89s.json` | piper, 6 joints | 89.266 s | Piper 手柄遥操作录制，约 89 秒（最长一段） |

Descriptions are the `description` fields stored in the JSON headers.

The NERO demo paths graze J7 at about 90°. The broker soft limit for J7 is
87° (model limit ±90° minus the 3° margin). Playback clips those samples to
87° and reports a warning; an excursion larger than 5° past the soft limit
blocks playback instead.

## How playback works

1. **Check** the motion against the live arm: joint count, soft limits,
   distance from the current pose to the start pose.
2. **Approach** the start pose in segments below 45° (the broker step guard
   is 60°) and wait until the arm settles there.
3. **Stream** the interpolated path at 25 Hz with a time scale `speed`
   (`0.5` = half speed, max `1.5`). Gripper samples are sent when the motion
   has them and the opening changes by at least 2 mm.
4. **Settle** on the final pose and report the end error.

Soft-limit clipping: each sample is clamped to the soft limits. An excursion
up to 5° past a limit is clipped with a warning. A larger excursion is a
problem and blocks playback.

A `threading.Event` passed as `stop_event` aborts between samples and sends
`hold`. The CLI and the console stop button use this path.

Playback connects as `client_kind="playback"`, the lowest broker priority
(20). Console / web (50), MCP (40) and CLI (30) targets preempt it and hold
it off for 0.75 s. `stop` / `estop` always win.

## CLI

```bash
ra-agent motions
ra-agent play nero-pick-demo-smooth --speed 0.5          # preview
ra-agent play nero-pick-demo-smooth --speed 0.5 --execute
ra-agent play /path/to/my-recording.json --execute
```

`play` accepts a library name or a JSON path. Without `--execute` it only
prints the preview report (play time, approach distance, limit warnings).

## MCP

| Tool | Moves? | Notes |
|---|---|---|
| `arm_motions()` | no | name, robot, duration, joint count, description |
| `arm_play_motion(name, speed=0.5, execute=false)` | `execute=true` | same player as the CLI |

## Console

Open the 动作库 tab in [the agent console](console.md). Selecting a motion
shows a preview card (duration, approach segments, peak speed, limit
warnings) and a play button that runs through `/api/play`.

## Adding your own recordings

1. Capture a joint path (for example `apps/teleop` trajectory export, or any
   recorder that can emit `robot-agent-motion/1`).
2. Save it as `$RA_DATA_DIR/motions/<name>.json`.
3. `ra-agent motions` and the console list it with `source: "user"`.

To replace a shipped demo, use the same `name` in your folder. The user
folder is checked first.

Minimal skeleton:

```json
{
  "format": "robot-agent-motion/1",
  "name": "my-move",
  "robot": "nero",
  "joint_count": 7,
  "units": "deg",
  "duration_s": 4.0,
  "description": "short pick sketch",
  "samples": [
    {"t": 0.0, "q": [0, 0, 0, 0, 0, 0, 0]},
    {"t": 4.0, "q": [0, 30, 0, 60, 0, 0, 0]}
  ]
}
```
