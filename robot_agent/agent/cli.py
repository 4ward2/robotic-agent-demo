"""Command line for the agent layer.

    python -m robot_agent.agent.cli state
    python -m robot_agent.agent.cli say "向上 2 厘米"            # preview only
    python -m robot_agent.agent.cli say "up 2 cm" --execute
    python -m robot_agent.agent.cli blocks examples/blocks/turn-and-return.json             # validate
    python -m robot_agent.agent.cli blocks examples/blocks/blind-distance.json \\
        --simulate examples/blocks/blind-distance-scene.json                                # offline
    python -m robot_agent.agent.cli blocks task.json --execute [--observations obs.json]
    python -m robot_agent.agent.cli predict --joints 0 30 0 60 0 0 0
    python -m robot_agent.agent.cli points
    python -m robot_agent.agent.cli motions                                  # list recorded motions
    python -m robot_agent.agent.cli play nero-pick-demo-smooth --speed 0.5   # preview
    python -m robot_agent.agent.cli play nero-pick-demo-smooth --execute

Everything except ``predict`` and ``blocks --simulate``/validation talks to
the arm broker (``RA_BROKER_HOST``/``RA_BROKER_PORT`` or ``--host/--port``).
Output is one JSON object (or JSON lines for program events).
"""

from __future__ import annotations

import argparse
import json
import math
import sys

from robot_agent.arm import kinematics
from robot_agent.agent.executor import DEFAULT_SPEED, ArmAgent, load_json


def _print(obj) -> None:
    print(json.dumps(obj, ensure_ascii=False), flush=True)


def _agent(args, emit=None) -> ArmAgent:
    from robot_agent.agent.transport import BrokerTransport

    return ArmAgent(BrokerTransport(host=args.host, port=args.port, client_id="agent-cli", client_kind="cli"), emit)


def predicted_frames(q_deg):
    q = [math.radians(v) for v in q_deg]
    out = {}
    for frame in ("link7", "flange", "finger"):
        p = kinematics.pose(q, frame)
        out[frame] = {"xyz_mm": [round(p[k], 3) for k in ("X_mm", "Y_mm", "Z_mm")],
                      "rpy_deg": [round(p[k], 3) for k in ("RX_deg", "RY_deg", "RZ_deg")]}
    return out


def cmd_state(args) -> int:
    _print(_agent(args).state())
    return 0


def cmd_say(args) -> int:
    result = _agent(args).say(args.instruction, execute=args.execute, speed=args.speed)
    _print(result)
    return int(result.get("code", 0))


def cmd_points(args) -> int:
    _print({"points": _agent(args).points()})
    return 0


def cmd_predict(args) -> int:
    if args.joints:
        q = args.joints
    else:
        q = _agent(args).state()["joints_deg"]
    if len(q) != 7:
        raise ValueError("--joints needs 7 values in degrees")
    _print({"joints_deg": q, "frames": predicted_frames(q)})
    return 0


def cmd_blocks(args) -> int:
    plan = load_json(args.program)
    if args.simulate:
        agent = ArmAgent(transport=None, emit=_print)
        agent.run_blocks(plan, mode="simulate", scene=load_json(args.simulate), observations=args.observations)
        return 0
    if not args.execute:
        agent = ArmAgent(transport=None)
        result = agent.run_blocks(plan, mode="validate")
        _print(result)
        return 0
    agent = _agent(args, emit=_print)
    agent.run_blocks(plan, mode="execute", observations=args.observations, speed=args.speed)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="ra-agent", description="Natural-language and block-program arm agent")
    parser.add_argument("--host", default=None, help="broker host (default RA_BROKER_HOST or 127.0.0.1)")
    parser.add_argument("--port", type=int, default=None, help="broker port (default RA_BROKER_PORT or 7789)")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("state", help="joints, link7 pose and owner status")
    p.set_defaults(func=cmd_state)

    p = sub.add_parser("say", help="interpret one instruction (Chinese or English)")
    p.add_argument("instruction", help="e.g. 抬高一厘米 / 记住取料位 / up 1 cm / go to pick")
    p.add_argument("--execute", action="store_true", help="send the planned motion and verify it")
    p.add_argument("--speed", type=float, default=DEFAULT_SPEED, help="speed percent (1..30)")
    p.set_defaults(func=cmd_say)

    p = sub.add_parser("points", help="list taught points for this broker")
    p.set_defaults(func=cmd_points)

    p = sub.add_parser("predict", help="forward kinematics for a joint vector (no motion)")
    p.add_argument("--joints", type=float, nargs=7, metavar="DEG", help="7 joint angles; default: current")
    p.set_defaults(func=cmd_predict)

    p = sub.add_parser("blocks", help="validate, simulate or execute a block program")
    p.add_argument("program", help="UTF-8 program JSON")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="run on the arm with per-step verification")
    mode.add_argument("--simulate", metavar="SCENE.json", help="run offline in a kinematic scene")
    p.add_argument("--speed", type=float, default=DEFAULT_SPEED)
    p.add_argument("--observations", help="observation JSON written by a local perception process")
    p.set_defaults(func=cmd_blocks)

    p = sub.add_parser("motions", help="list pre-recorded motions (examples/motions + RA_DATA_DIR/motions)")
    p.set_defaults(func=cmd_motions)

    p = sub.add_parser("play", help="preview or play a pre-recorded motion through the broker")
    p.add_argument("motion", help="motion name (see `motions`) or path to a motion JSON")
    p.add_argument("--speed", type=float, default=0.5, help="time scale, 0.5 = half speed (max 1.5)")
    p.add_argument("--execute", action="store_true", help="actually move (default: preview)")
    p.set_defaults(func=cmd_play)
    return parser


def cmd_motions(args) -> int:
    from robot_agent.agent import motions

    _print({"motions": motions.list_motions()})
    return 0


def cmd_play(args) -> int:
    from robot_agent.agent import motions
    from robot_agent.agent.transport import BrokerTransport

    motion = motions.load_motion(args.motion)
    transport = BrokerTransport(host=args.host, port=args.port, client_id="agent-play", client_kind="playback")
    player = motions.MotionPlayer(transport, emit=_print if args.execute else None)
    try:
        result = player.play(motion, speed=args.speed, execute=args.execute)
    except KeyboardInterrupt:
        transport.hold()
        result = {"executed": False, "message": "interrupted; arm holding"}
    _print(result)
    ok = result.get("ok", True) and (result.get("executed") or not args.execute)
    return 0 if ok else 2


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return int(args.func(args))
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130
    except Exception as exc:  # noqa: BLE001 - CLI boundary
        _print({"error": f"{type(exc).__name__}: {exc}"})
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
