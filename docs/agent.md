# Agent layer: `say` and the closed motion loop

`robot_agent.agent` turns one instruction — typed by a person or chosen by an
LLM — into **one checked, verified motion**. It never opens the CAN bus; it
talks to the arm broker (`robot_agent.broker.armd`), which owns the arm or the
simulator. The grammar and kinematics target the 7-DoF AgileX NERO.

```bash
python -m robot_agent.broker.armd --backend sim &          # simulated arm on 127.0.0.1:7789
python -m robot_agent.agent.cli state
python -m robot_agent.agent.cli say "向上 2 厘米"            # preview: plan only, nothing moves
python -m robot_agent.agent.cli say "up 2 cm" --execute     # move and verify
python -m robot_agent.agent.cli predict --joints 50 30 32 59 0 0 0
```

All output is JSON. Exit code 0 = verified (or preview), 3 = the arm rejected
the command, 6 = the arm ended up outside tolerance, 1 = refused before motion.

## Grammar

One instruction maps to exactly one intent; anything else is rejected with
`ValueError` instead of being guessed. Chinese is the primary grammar, and
English covers the same intents.

| Intent | Chinese | English |
|---|---|---|
| Translate (base frame, keeps link7 orientation) | `向上移动 5 毫米`, `抬高半厘米`, `往左移两厘米`, `下降十二毫米`, `向后平移0.5cm`, `按基座向右平移 1 mm` | `up 5 mm`, `move left 2 cm`, `back 0.5 cm`, `lower 12mm`, `move forward by 3 millimeters` |
| Turn the base (J1, relative) | `左转九十度`, `底座向右转 3 度` | `turn left 90 deg`, `rotate right 0.5 degrees` |
| Upright posture (J2/J4/J6/J7 → 0) | `垂直朝上展平` | `upright` |
| Teach / update / recall a point | `记住取料位`, `更新点位 取料位`, `回到取料位` | `remember pick`, `update pick`, `go to pick` |
| List points / status | `点位列表`, `状态` | `list points`, `status` |

The base frame is fixed to the installation: forward/back = ±X,
left/right = ±Y (looking along +X with J1 at zero), up/down = ±Z. It does not
rotate with J1. Numbers can be Arabic or Chinese (`两`, `十二`, `半`).
Instructions that chain actions (`然后`, `接着`) are refused. For sequences, use
[block programs](blocks.md).

Taught points are stored as 7 joint angles in SQLite at
`$RA_DATA_DIR/waypoints.sqlite3` (override with `RA_WAYPOINTS`). They are
scoped per broker address, so points taught on one arm are never replayed on
another.

## The closed loop (`executor.ArmAgent.run_motion`)

1. **Settled feedback.** Read the joints and require an *encoder window*: every
   joint must stay within 0.04° for at least 0.25 s. A single quiet frame does
   not count.
2. **Refuse on bad state.** Refuse if any of these hold: a fault or latched
   e-stop, non-finite joints, joints outside the limits, or (when executing)
   an arm that is disabled, not armed, or running read-only. The limits are
   the owner's soft limits when it reports them, otherwise conservative NERO
   defaults.
3. **Plan.** Cartesian moves use bounded least-squares IK that keeps the link7
   orientation and prefers the nearest solution. The solution must land within
   0.15 mm and 0.15°, otherwise it is refused (e.g. when the goal is outside the
   reachable workspace). The target must be inside the limits.
4. **Preview by default.** Without `--execute` / `execute=true` the result
   (start, target, goal link7 XYZ) is returned and nothing is sent.
5. **Re-check before dispatch.** Re-read settled feedback and abort if the arm
   moved more than 0.15° since planning, or if the limits changed. An optional
   `before_dispatch` hook (used by `approach`) re-validates sensor data last.
6. **Dispatch.** Send the joint target to the broker. Moves larger than 45° on
   any joint are split into segments, below the broker's 60° single-command
   step guard. The speed is capped at 30% (default 10%).
7. **Verify.** Wait for a still arm, re-read it and compare against the
   target. The arm must be within 0.3° per joint, and within 0.25 × distance
   (≤ 1 mm) for translations or 3 mm for other moves. Orientation must be
   within 2°, or a quarter of the turn angle for turns. If the feedback stream
   drops, the original target is verified from a fresh still reading; the
   relative move is never re-sent.

The broker applies its own clamps independently: soft limits, lead cap, ramp,
command TTL and runtime fault checks. See [safety.md](safety.md) and
[broker-protocol.md](broker-protocol.md).

## What is *not* checked

- Clearance of links other than link7 along the path. Only the end point is
  planned, and joint-space interpolation is used between points.
- Contact or force. The CAN backends report joint feedback, not a calibrated
  wrist force.
- The original controller-side pose cross-check (FK vs. controller pose). The
  CAN feedback has no independent pose, so FK is the only pose source.
