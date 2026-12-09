---
name: robot-agent
description: Load before touching the robot arm: the ordered workflow from state check to a verified motion, and the e-stop rules.
---

# Robot Agent workflow

Use this skill whenever the task involves the connected robot arm. The arm
guide itself is a separate skill (`nero-arm` or `piper-arm`) and is loaded on
demand, only after it is enabled.

## Order of operations

1. `arm_state` — confirm the broker is connected, read the joints, enable/fault
   state and the soft limits. Never move before this call.
2. `arm_skills` — list the arm skill packages and which ids are enabled.
3. `arm_load_skill(id)` — load the guide for the connected arm (`nero` or
   `piper`). The guide is the only source of limits, caveats and the safe
   workflow for that model; do not guess them.
4. Preview — call the motion tool without `execute` (`arm_say`,
   `arm_play_motion`, `arm_move_joints`, `arm_run_blocks`, `arm_home`,
   `arm_gripper`). Show the start/target, the maximum joint change and every
   warning or problem to the operator.
5. Execute — only after explicit approval, repeat the same call with
   `execute=true` and report the measured joint, position and orientation
   error.

If `arm_skills` does not list the connected arm, ask the operator to enable it
with `arm_select_skills` (or the arm-skill sidebar) before moving.

## Safety rules

- `arm_estop` needs no approval: call it immediately if anything looks wrong.
  It latches; a human clears it at the arm or by restarting the broker.
- `arm_stop` holds position now; `arm_resume` re-arms after a normal stop. An
  emergency stop cannot be resumed.
- Refuse to move while the state reports `fault`, `estopped` or dry-run.
- Motions from another arm model (for example a Piper recording on a NERO) are
  refused by the preview: report the problem instead of forcing it.
- Real arms start in dry run; motion commands are rejected until `ra-armd` is
  restarted with `--execute`. Never bypass that.
- Keep Cartesian steps small (millimetres / a few degrees) and prefer the
  recorded motions listed by the enabled arm skill.
