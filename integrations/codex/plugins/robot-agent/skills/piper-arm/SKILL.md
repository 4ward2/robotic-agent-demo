---
name: piper-arm
description: Load when the connected robot is the AgileX Piper 6-DoF arm and you need its limits, tools or safe workflow.
---

# AgileX Piper arm (6-DoF)

Lightweight 6-DoF arm with a parallel gripper (max width 0.07 m). Home is the
folded rest pose (every joint at 0). This skill is loaded on demand while the
piper-arm skill is enabled; none of it is injected into the agent's global
context.

## Joints and units

Six revolute joints, J1 (base yaw) to J6 (flange roll). All angles are
**degrees**. Velocity caps (deg/s): J1-J3 45, J4-J6 60.

## Limits (deg)

| Joint | Hard limit | Soft limit (hard ±3°) | Home |
|-------|------------|----------------------|------|
| J1    | -150 .. 150 | -147 .. 147 | 0 |
| J2    | 0 .. 180    | 3 .. 177    | 0 |
| J3    | -170 .. 0   | -167 .. -3  | 0 |
| J4    | -100 .. 100 | -97 .. 97   | 0 |
| J5    | -70 .. 70   | -67 .. 67   | 0 |
| J6    | -170 .. 170 | -167 .. 167 | 0 |

The broker enforces the soft limits and clips targets to them. The J2/J3 soft
margin keeps those joints off their mechanical stops. Piper has 6 joints:
always send exactly 6 angles, never 7.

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
restarted with `--execute` (see docs/safety.md).

## Tools that apply

| Tool | On Piper |
|------|----------|
| `arm_state` | always first |
| `arm_move_joints` | absolute 6-joint targets in degrees |
| `arm_motions` / `arm_play_motion` | the demo motions listed below |
| `arm_run_blocks` | block programs (validate / simulate / execute) |
| `arm_home` / `arm_gripper` | home pose; gripper width in metres |
| `arm_points` | taught points |
| `arm_stop` / `arm_resume` / `arm_estop` | hold, re-arm, emergency stop |

## Motions (examples/motions)

- `piper-short-3s`, `piper-short-6s`, `piper-short-8s` — short demos
- `piper-teleop-36s-a`, `piper-teleop-37s-b`, `piper-teleop-89s` — teleop recordings

## Caveats

- **No Cartesian `arm_say` and no `arm_predict`:** this arm has no IK support
  in the agent. Command joint targets (`arm_move_joints`) or play a recorded
  motion / block program instead of natural-language Cartesian steps.
- 6 joints, not 7 — NERO limits, motions and 7-angle calls do not apply here.
- Single commands moving any joint more than 60° from feedback are rejected by
  the broker; the agent splits large moves into 45° segments.
