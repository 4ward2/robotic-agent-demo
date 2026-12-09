---
name: nero-arm
description: Load when the connected robot is the AgileX NERO 7-DoF arm and you need its limits, tools or safe workflow.
---

# AgileX NERO arm (7-DoF)

Collaborative 7-DoF arm with a parallel gripper (max width 0.10 m). This skill
is loaded on demand while the nero-arm skill is enabled; none of it is injected
into the agent's global context.

## Joints and units

Seven revolute joints, J1 (base yaw) to J7 (wrist roll). All angles are
**degrees**. Home pose is every joint at 0. Velocity caps (deg/s):
J1-J4 20, J5-J6 30, J7 20.

## Limits (deg)

| Joint | Hard limit | Soft limit (hard ±3°) | Home |
|-------|------------|----------------------|------|
| J1    | -155 .. 155 | -152 .. 152 | 0 |
| J2    | -150 .. 100 | -147 .. 97  | 0 |
| J3    | -158 .. 158 | -155 .. 155 | 0 |
| J4    | -58 .. 123  | -55 .. 120  | 0 |
| J5    | -158 .. 158 | -155 .. 155 | 0 |
| J6    | -42 .. 55   | -39 .. 52   | 0 |
| J7    | -90 .. 90   | -87 .. 87   | 0 |

The broker enforces the soft limits and clips targets to them. Angles outside
the hard limits are never accepted.

## Safe workflow

1. `arm_state` first: joints, enable state and faults before anything else.
2. Preview every motion tool without `execute` (the default) and show the
   result (start, target, checks) to the human operator.
3. Only after explicit human approval, repeat the call with `execute=true`.
4. `arm_estop` never needs approval — call it the moment anything looks
   dangerous. It latches and cannot be resumed; restart the broker only after
   the arm has been inspected. `arm_stop` holds position immediately and
   `arm_resume` re-arms afterwards.

Real arms start in dry run: motion commands are rejected until `ra-armd` is
restarted with `--execute`. Never disable J1-J5 — they hold the arm's weight
(see docs/safety.md).

## Tools that apply

| Tool | On NERO |
|------|---------|
| `arm_state` | always first |
| `arm_say` | yes — Cartesian translate/turn, teach and recall points |
| `arm_move_joints` | absolute 7-joint targets in degrees |
| `arm_motions` / `arm_play_motion` | the demo motions listed below |
| `arm_run_blocks` | block programs (validate / simulate / execute) |
| `arm_home` / `arm_gripper` | home pose; gripper width in metres |
| `arm_points` / `arm_predict` | taught points; 7-joint forward kinematics |
| `arm_stop` / `arm_resume` / `arm_estop` | hold, re-arm, emergency stop |

Cartesian `arm_say` is supported (this arm has IK): e.g. "up 2 cm",
"go to pick", "向左移 1 厘米".

## Motions (examples/motions)

- `nero-pick-demo` — recorded pick trajectory (~102 s)
- `nero-pick-demo-smooth` — smoothed pick trajectory

## Caveats

- The demo motions graze J7 = 90° (the hard limit) and are clipped to the 87°
  soft limit. Expected, not a fault.
- Single commands moving any joint more than 60° from feedback are rejected by
  the broker; the agent splits large moves into 45° segments.
- Piper skills describe a 6-DoF arm without Cartesian `arm_say`. Never mix
  their limits or motions with this arm.
