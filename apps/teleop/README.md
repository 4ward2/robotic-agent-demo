# Gamepad teleop (NERO / Piper)

| File | Purpose |
|---|---|
| `nero_teleop.py` | NERO 7-axis gamepad teleop over CAN; serves the arm broker in `--execute` mode |
| `piper_teleop.py` | Piper 6-axis gamepad teleop over CAN, teaching episodes, `preflight` / `dataset` / `trajectory` subcommands |
| `dual_arm_teleop.py` + `profiles.json` | One launcher for both arms with a D-pad ←+→ hand-over |
| `gamepad.py`, `gamepad_rest.py` | NERO gamepad reader (pygame / SDL) and rest-baseline store |
| `piper_gamepad.py`, `input_profile.py`, `piper_gripper.py` | Piper gamepad reader, input profile overrides, gripper control |
| `piper_trajectory.py`, `piper_dataset.py`, `piper_preflight.py` | Trajectory list/export/play, training-set export, read-only CAN check |
| `record_hook.py` | File-based recording control for the NERO teleop (`--record-selftest`) |
| `trajectories/sample-piper-ep.json` | A short recorded Piper episode for dry-run playback |

Start with `--mock` (fake arm) or `--dry-run` (read-only CAN) before
`--execute`. Mapping tables, safety rules and data locations are in
[docs/teleop.md](../../docs/teleop.md).
