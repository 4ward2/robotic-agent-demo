# Teleoperation and host apps

Four operator front ends ship with the demo. All of them respect the
single-owner rule from [architecture.md](architecture.md): exactly one
process opens the CAN adapter, everything else is a broker client.

| App | Folder | Owns CAN? | Talks to | Hardware-free mode |
|---|---|---|---|---|
| NERO gamepad teleop | `apps/teleop/nero_teleop.py` | yes (and serves the broker in `--execute`) | pyAgxArm | `--mock` (needs a gamepad) |
| Piper gamepad teleop | `apps/teleop/piper_teleop.py` | yes | pyAgxArm | `--mock` (needs a gamepad) |
| Dual-arm launcher | `apps/teleop/dual_arm_teleop.py` | via the child app | – | `--mock` |
| Browser console (VECTOR-7) | `apps/game_ui/` | no | broker | SIM page or `armd --backend sim` |
| Bevy desktop app | `apps/bevy_teleop/` | no | broker + camera | `armd --backend sim` + replay camera |

Install the extras you need from the repository root:

```bash
pip install -e ".[teleop]"            # pygame for the gamepad apps
pip install -e ".[teleop,hardware]"   # + pyAgxArm / python-can for real arms
```

Runtime data (logs, recordings, gamepad rest baselines, Piper trajectories)
goes to `RA_DATA_DIR` (default `~/.robot_agent`). The CAN adapter defaults to
`RA_CAN_INTERFACE` / `RA_CAN_CHANNEL` / `RA_CAN_BITRATE`
(`agx_cando`, `0`, `1000000`); `gs_usb` and `socketcan` work as well.

## Recommended first run

```bash
python apps/teleop/nero_teleop.py --list          # is the pad visible?
python apps/teleop/nero_teleop.py --monitor 5     # every axis must read +0.00 at rest
python apps/teleop/nero_teleop.py --mock --yes    # fake arm, real gamepad
python apps/teleop/nero_teleop.py --dry-run --yes # real CAN, read-only
python apps/teleop/nero_teleop.py --execute --yes # motion
```

The same sequence works for `piper_teleop.py`.

## NERO gamepad mapping (Switch Pro layout)

| Input | Action |
|---|---|
| Left stick X / Y | J1 left/right / J2 forward/back |
| Right stick X / Y | J3 / J4 |
| D-pad ← / → | J1 fine |
| D-pad ↑ / ↓ | J7 − / + (rate limited, real J7 limit checked at start) |
| Y / A | J4 − / + fine |
| X / B | J6 − / + fine |
| ZL / ZR | J5 − / + (analog) |
| L / R | J6 − / + |
| R3 | long press = open gripper, double-click = fast release |
| L3 | long press = close gripper, double-click = level J2/J4 then grasp at full force |
| Capture | electronic e-stop, then exit |
| + / − | speed level (20 / 35 / 50 / 75 / 100 %, default 35 %) |
| Home | J1..J6 → 0° (J7 unchanged); override with `--home` |
| D-pad ← + → held 1 s | hand over to the other arm (exit code 42) |

`--execute` auto-enables only after the sticks and triggers have been neutral
for 0.5 s and the status checks pass; there is no separate arm latch on NERO.
Gripper from the command line: `python apps/teleop/nero_teleop.py gripper --open|--close|--value 0.06`.

## Piper gamepad mapping

| Input | Action |
|---|---|
| Left stick X / Y | J1 left/right / J2 forward/back |
| Right stick X / Y | J3 / J4 |
| D-pad ← / → | J1 fine |
| D-pad ↑ / ↓ | reserved (no J7) |
| Y / A | J4 − / + fine |
| X / B | J6 − / + fine |
| R3 | arm / disarm latch and episode boundary (starts DISARMED) |
| L3 | soft stop: zero velocity, hold target |
| Capture | electronic e-stop, then exit |
| L / R | gripper close / open (armed only) |
| ZL / ZR | label the current episode success / failure |
| + / − | speed level |
| Home | upright home `[J1, 75, -160, 0, 0, J6]` (armed only) |
| D-pad ← + → held 1 s | hand over to the other arm |

The arm / soft-stop / e-stop buttons can be remapped with `--arm-button`,
`--softstop-button` and `--estop-button`; `--monitor N` prints the names.

### Teaching data and trajectories

Every armed Piper episode is written to
`<RA_DATA_DIR>/piper/trajectories/piper-<time>-ep<id>.json`
(`t`, `q[6]`, `target[6]`, gripper, success label). The JSONL session logs in
`<RA_DATA_DIR>/piper/data/teleop` can be exported to a training set:

```bash
python apps/teleop/piper_teleop.py dataset              # -> obs/action/reward/done npz
python apps/teleop/piper_teleop.py trajectory list
python apps/teleop/piper_teleop.py trajectory play apps/teleop/trajectories/sample-piper-ep.json --dry-run
python apps/teleop/piper_teleop.py trajectory play <file> --execute --yes --speed-scale 0.5
python apps/teleop/piper_teleop.py preflight            # read-only CAN telemetry check
```

Playback is dry-run by default, checks limits and slowly aligns a far start
pose unless `--no-align`. Ctrl+C holds the last target.

## Dual-arm launcher

```bash
python apps/teleop/dual_arm_teleop.py --arm nero  --execute --yes
python apps/teleop/dual_arm_teleop.py --arm piper --execute --yes
python apps/teleop/dual_arm_teleop.py --arm auto  --execute --yes   # last working arm
```

The two drivers stay separate (different enable sequences, firmware profiles
and limit tables); the launcher shares one gamepad mapping, injects per-arm
defaults from `apps/teleop/profiles.json` (explicit flags win), and restarts
the other arm when a child exits with code 42. If the new arm is not on the
bus it falls back to the previous one.

## Sharing the arm with the agent

In `--execute` mode `nero_teleop.py` also serves the broker on
`RA_BROKER_PORT`. MCP tools, the browser console and the Bevy app can then send
commands while the gamepad stays in charge: any stick or button activity
preempts broker targets (priority gamepad 90 > web 50 > MCP 40 > CLI 30 >
playback 20). For a headless setup run `python -m robot_agent.broker.armd`
instead.

## Gamepad safety summary

- Dry-run by default; motion only with `--execute`. Startup target = measured
  joints, so nothing jumps.
- Input conditioning lives in the control loop (low-pass, adaptive centre,
  dead zones, debounce); the left stick has a heavier anti-drift path.
  `--learn-rest` stores a per-controller rest baseline and refuses to start
  when the pad differs materially.
- Soft limits with a 3° margin, 8° target lead cap, soft-limit rebound,
  tracking anti-windup.
- Runtime guard: any non-NORMAL status, driver fault, disabled joint or a
  feedback jump > 15° stops motion, keeps holding and exits. Nothing is reset
  or re-enabled automatically.
- Stick-rail runaway and J2 backward-lean guards latch a stop.
- **J1–J5 are never disabled by software** (J2 and J4 carry the arm). Exit
  does not disable; lower the arm before power-off.
- Graceful stop: create `<RA_DATA_DIR>/STOP` (or `--stop-file <path>`).

## Browser console and Bevy app

See [apps/game_ui/README.md](../apps/game_ui/README.md) and
[apps/bevy_teleop/README.md](../apps/bevy_teleop/README.md). Both are broker
clients: start `python -m robot_agent.broker.armd --backend sim` to try them
without hardware.
