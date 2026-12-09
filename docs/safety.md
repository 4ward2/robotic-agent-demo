# Safety

This project moves real robot arms. The software layers below reduce risk,
but they do **not** replace a physical emergency stop, a clear workspace, and
an operator who is watching.

## Defaults

- **The simulator is the default.** `ra-armd` without arguments runs
  `--backend sim`.
- **Real arms start in dry run.** `ra-armd --backend nero|piper` only reads
  state; every motion command is rejected with `dry run` until you restart
  it with `--execute`.
- **One owner per arm.** Only the broker owner opens the CAN adapter, and on
  Windows the broker binds its port exclusively, so a second owner fails at
  startup.
- **Stopping never drops the arm.** Exiting `armd` (Ctrl+C), `stop`, `hold`
  and every fault path leave the controller holding its last position. No
  code path disables the shoulder or elbow joints.

## The clamp chain

Every joint target from any client passes through these checks, in order:

| Step | Limit | Where |
|---|---|---|
| TTL | A command older than its `ttl_s` (at most 10 s) is rejected, never executed late | `broker/server.py` |
| Arbitration | One command per 50 Hz tick; `stop`/`estop` preempt everything | `broker/armd.py` |
| Shape | Exactly one finite value per joint (7 for NERO, 6 for Piper) | `armd.py` |
| Step guard | A single command may not move any joint more than **60°** from measured feedback (`sweep` is the only exception) | `arm/safety.py::step_guard` |
| Soft limits | Model joint limits minus a **3°** margin | `arm/safety.py::Integrator6` |
| Ramp | Broker targets ramp at **35%** of each joint's maximum velocity (`fast` = 100%), with an acceleration limit | `Integrator6` |
| Lead cap | The streamed target never leads measured feedback by more than **8°**, so a blocked joint cannot wind up a large jump | `arm/safety.py::lead_cap` |
| Runtime guard | A feedback jump of more than **15°** in one cycle, a non-`NORMAL` arm status, a driver fault (collision, stall, over-current, driver error), or any of NERO J1–J5 reported disabled: the loop stops, holds and disarms | `armd.py` |

After a runtime stop the daemon stays disarmed, and the snapshot reports the
cause in `fault`. Inspect the arm, clear the cause, then send `resume`. A
`resume` re-reads the status and refuses to arm if the fault is still
present.

`estop` sends the controller's electronic emergency stop and latches. It
cannot be resumed over the broker: restart `armd` after you have inspected
the arm.

## NERO strict rule: J1–J5 are never disabled

J2 and J4 carry the arm's weight. If they lose holding torque, the arm
drops. This rule is enforced in code
(`robot_agent/arm/nero_can.py`):

- `NeroArm._raw_disable()` raises for every joint index except 6 and 7, and
  for the global index 8.
- `NeroArm.disable_all_ordered()` always raises.
- `NeroArm.reset()` (an SDK global reset or disable) raises unless an
  explicit operator recovery tool passes `allow_global_disable=True`, and even
  then it goes through `disable_all_ordered()`, which refuses.
- `armd` treats any of J1–J5 reported as disabled as a fault, and stops.

Only the wrist joints J6/J7 may be disabled, one at a time, and only when
someone is supporting the wrist by hand or with a fixture:

1. Support the wrist and end effector. Check the J6/J7 and gripper cables.
2. Keep the physical e-stop in your hand and clear the workspace.
3. Stop the broker owner gracefully.
4. Disable J6, then J7, and check after each step that J1–J5 are still
   enabled. Clear only the J6/J7 errors, re-enable J6/J7, then check that all
   seven joints are enabled.

## Faults are not auto-reset

Collision, over-current, stall and driver errors are never cleared
automatically. A lost-target "home" is a pose move, not a fault reset and
not a disable.

## Before you run `--execute`

- [ ] The arm is bolted down. Nobody is inside its reach.
- [ ] The physical e-stop is within reach.
- [ ] `ra-armd --backend <arm>` (dry run) shows plausible `q_deg`,
      `arm_status: NORMAL` and no driver faults.
- [ ] Your first commands are small (a few degrees), and you watch
      `target_deg` and `q_deg` converge.
- [ ] The controller speed is low (`--speed 20` is the default).
