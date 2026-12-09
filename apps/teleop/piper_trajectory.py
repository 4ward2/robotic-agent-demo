#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Piper 6-axis trajectory tools: list, export from JSONL, and playback.

Trajectory JSON format (version 1):
  {
    "version": 1,
    "robot": "piper",
    "joint_count": 6,
    "units": "deg",
    "episode_id": 3,
    "success": true,
    "duration": 12.34,
    "points": [
      {"t": 0.0, "q": [..6], "target": [..6], "gripper": 0.0},
      ...
    ]
  }

Commands:
  python piper_trajectory.py list
  python piper_trajectory.py export --log data/teleop --episode 2
  python piper_trajectory.py play trajectories/xxx.json --dry-run
  python piper_trajectory.py play trajectories/xxx.json --execute --yes
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import _paths  # noqa: F401  (repo root on sys.path)
from _paths import data_dir
from robot_agent import config

JOINT_COUNT = 6
DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi
PIPER_LIMITS_DEG = (
    (-150.0, 150.0),
    (0.0, 180.0),
    (-170.0, 0.0),
    (-100.0, 100.0),
    (-70.0, 70.0),
    (-170.0, 170.0),
)
LIMIT_TOLERANCE_DEG = 6.0


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def app_dir() -> Path:
    """Writable Piper data folder: <RA_DATA_DIR>/piper."""
    path = data_dir() / "piper"
    path.mkdir(parents=True, exist_ok=True)
    return path


def default_traj_dir() -> Path:
    return app_dir() / "trajectories"


def default_log_dir() -> Path:
    return app_dir() / "data" / "teleop"


# ---------------------------------------------------------------------------
# trajectory file I/O
# ---------------------------------------------------------------------------


def load_trajectory(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    points = data.get("points")
    if not isinstance(points, list) or not points:
        raise ValueError("轨迹没有 points")
    clean = []
    for index, point in enumerate(points):
        t = float(point.get("t", index / 50.0))
        q = point.get("q")
        target = point.get("target")
        values = target if target is not None else q
        if values is None:
            raise ValueError(f"点 {index} 没有 target/q")
        if len(values) != JOINT_COUNT:
            raise ValueError(f"点 {index} 不是 6 轴")
        qv = [float(x) for x in q] if q is not None else None
        tv = [float(x) for x in target] if target is not None else None
        clean.append(
            {
                "t": t,
                "q": qv,
                "target": tv,
                "gripper": point.get("gripper"),
            }
        )
    clean.sort(key=lambda p: p["t"])
    t0 = clean[0]["t"]
    for point in clean:
        point["t"] = round(point["t"] - t0, 6)
    data["points"] = clean
    data["joint_count"] = JOINT_COUNT
    data["units"] = "deg"
    data["duration"] = clean[-1]["t"]
    return data


def values_for(point: dict, source: str) -> list[float]:
    if source == "q" and point.get("q") is not None:
        return point["q"]
    if point.get("target") is not None:
        return point["target"]
    return point["q"]


def check_limits(points: list[dict], source: str) -> list[str]:
    warnings = []
    for index, point in enumerate(points):
        values = values_for(point, source)
        for joint, (value, (lo, hi)) in enumerate(zip(values, PIPER_LIMITS_DEG), start=1):
            if value < lo - LIMIT_TOLERANCE_DEG or value > hi + LIMIT_TOLERANCE_DEG:
                warnings.append(
                    f"点 {index} J{joint}={value:.2f}° 超出 [{lo},{hi}] 的 ±{LIMIT_TOLERANCE_DEG}°"
                )
                break
    return warnings


def write_csv(path: Path, points: list[dict]) -> None:
    lines = ["t,q1,q2,q3,q4,q5,q6,target1,target2,target3,target4,target5,target6,gripper"]
    for point in points:
        q = point.get("q") or [""] * JOINT_COUNT
        target = point.get("target") or [""] * JOINT_COUNT
        row = [f"{point['t']:.4f}"]
        row += [f"{x:.3f}" for x in q]
        row += [f"{x:.3f}" for x in target]
        row.append("" if point.get("gripper") is None else f"{point['gripper']:.6f}")
        lines.append(",".join(row))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ---------------------------------------------------------------------------
# JSONL log -> trajectory export
# ---------------------------------------------------------------------------


def load_events(path: Path) -> list[dict]:
    events = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return events


def group_episodes(events: list[dict]) -> list[dict]:
    episodes = []
    current = None
    for event in events:
        kind = event.get("event")
        if kind == "episode_start":
            current = {
                "episode_id": int(event.get("episode_id") or 0),
                "start": event,
                "steps": [],
                "success": None,
                "end": None,
            }
            episodes.append(current)
        elif kind == "state":
            eid = int(event.get("episode_id") or 0)
            if current is not None and eid == current["episode_id"]:
                current["steps"].append(event)
        elif kind == "label":
            eid = int(event.get("episode_id") or 0)
            for episode in episodes:
                if episode["episode_id"] == eid:
                    episode["success"] = bool(event.get("success"))
        elif kind == "episode_end":
            eid = int(event.get("episode_id") or 0)
            for episode in episodes:
                if episode["episode_id"] == eid:
                    episode["end"] = event
                    if event.get("success") is not None:
                        episode["success"] = bool(event.get("success"))
            current = None

    if not episodes:
        # Old logs before episode_start existed: treat all state records as one episode.
        steps = [e for e in events if e.get("event") == "state" and e.get("q_deg") and e.get("target_deg")]
        if steps:
            episodes.append(
                {
                    "episode_id": 0,
                    "start": None,
                    "steps": steps,
                    "success": None,
                    "end": None,
                }
            )
    return episodes


def episode_to_trajectory(episode: dict, source_log: Path) -> dict:
    steps = [e for e in episode["steps"] if e.get("q_deg") and e.get("target_deg")]
    if not steps:
        raise ValueError("episode 没有状态点")
    t0 = float(steps[0].get("ts") or 0.0)
    points = []
    for step in steps:
        status = step.get("status") or {}
        gripper = status.get("gripper") or {}
        points.append(
            {
                "t": round(float(step.get("ts") or t0) - t0, 4),
                "q": [round(float(x), 3) for x in step["q_deg"]],
                "target": [round(float(x), 3) for x in step["target_deg"]],
                "gripper": gripper.get("value"),
            }
        )
    return {
        "version": 1,
        "robot": "piper",
        "joint_count": JOINT_COUNT,
        "units": "deg",
        "created": time.time(),
        "source_log": str(source_log),
        "episode_id": episode.get("episode_id", 0),
        "success": episode.get("success"),
        "duration": points[-1]["t"] if points else 0.0,
        "points": points,
    }


# ---------------------------------------------------------------------------
# playback arm
# ---------------------------------------------------------------------------


class PlaybackArm:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.arm = None
        self.connected = False

    def connect(self) -> None:
        from pyAgxArm import AgxArmFactory, create_agx_arm_config
        from pyAgxArm.protocols.can_protocol.msgs.piper.default.transmit.arm_motor_enable_disable import (
            ArmMsgMotorEnableDisableConfig,
        )

        self._enable_msg_cls = ArmMsgMotorEnableDisableConfig
        cfg = create_agx_arm_config(
            robot="piper",
            comm="can",
            firmeware_version=str(self.args.firmware),
            channel=str(self.args.channel),
            interface=self.args.interface,
            bitrate=int(self.args.bitrate),
        )
        self.arm = AgxArmFactory.create_arm(cfg)
        self.arm.connect()
        self.connected = True

    def close(self) -> None:
        if self.connected and self.arm is not None:
            try:
                self.arm.disconnect()
            except Exception:
                pass
        self.connected = False

    def read_joints_deg(self, timeout: float = 2.0) -> list[float]:
        deadline = time.monotonic() + max(0.2, timeout)
        values = None
        while time.monotonic() < deadline:
            msg = self.arm.get_joint_angles()
            values = getattr(msg, "msg", msg)
            if values and len(values) == JOINT_COUNT:
                return [float(math.degrees(x)) for x in values]
            time.sleep(0.05)
        raise RuntimeError(f"需要 6 个关节角，读到 {values!r}")

    def enable_status(self) -> list[bool]:
        try:
            return [bool(x) for x in self.arm.get_joints_enable_status_list()][:JOINT_COUNT]
        except Exception:
            return []

    def _raw_all_enable(self) -> None:
        try:
            msg = self._enable_msg_cls(joint_index=7, enable_flag=2)
            msg.joint_index = 0xFF
            self.arm._send_msg(msg)
        except Exception:
            pass

    def enable_all(self) -> bool:
        status = self.enable_status()
        if all(status) and len(status) >= JOINT_COUNT:
            return True
        for _ in range(6):
            try:
                self.arm.enable(255)
            except Exception:
                pass
            self._raw_all_enable()
            time.sleep(0.35)
            status = self.enable_status()
            if not (len(status) >= JOINT_COUNT and all(status)):
                for i in range(1, JOINT_COUNT + 1):
                    try:
                        self.arm.enable(i)
                    except Exception:
                        pass
                    time.sleep(0.08)
                time.sleep(0.4)
                status = self.enable_status()
            if len(status) >= JOINT_COUNT and all(status):
                try:
                    self.arm.enable(255)
                except Exception:
                    pass
                self._raw_all_enable()
                time.sleep(0.6)
                return True
        return False

    def read_status(self) -> dict:
        result = {"arm_status": "?", "ctrl_mode": "?", "errors": []}
        try:
            msg = getattr(self.arm.get_arm_status(), "msg", None)
            if msg is not None:
                result["arm_status"] = getattr(getattr(msg, "arm_status", "?"), "name", str(getattr(msg, "arm_status", "?")))
                result["ctrl_mode"] = getattr(getattr(msg, "ctrl_mode", "?"), "name", str(getattr(msg, "ctrl_mode", "?")))
                es = getattr(msg, "err_status", None)
                if es is not None:
                    try:
                        items = vars(es).items()
                    except TypeError:
                        items = ((name, getattr(es, name)) for name in dir(es) if not name.startswith("_"))
                    for name, value in items:
                        if isinstance(value, bool) and value:
                            result["errors"].append(name)
        except Exception as exc:  # noqa: BLE001
            result["errors"].append(f"status_read: {exc}")
        return result

    def set_speed(self, percent: int) -> None:
        self.arm.set_speed_percent(int(percent))

    def set_servo_mode(self) -> None:
        self.arm.set_motion_mode("js")

    def set_move_j_mode(self) -> None:
        self.arm.set_motion_mode("j")

    def move_js(self, values_deg: list[float]) -> None:
        self.arm.move_js([x * DEG2RAD for x in values_deg])

    def move_j(self, values_deg: list[float]) -> None:
        self.arm.move_j([x * DEG2RAD for x in values_deg])

    def estop(self) -> None:
        self.arm.electronic_emergency_stop()

    def limits_enabled(self) -> bool | None:
        try:
            return bool(self.arm.get_joint_limits_enabled())
        except Exception:
            return None


# ---------------------------------------------------------------------------
# commands
# ---------------------------------------------------------------------------


def cmd_list(args: argparse.Namespace) -> int:
    traj_dir = Path(args.traj_dir)
    files = sorted(traj_dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True)
    if not files:
        print(f"没有轨迹：{traj_dir}")
        return 0
    print(f"轨迹目录: {traj_dir}")
    for path in files:
        try:
            data = load_trajectory(path)
            print(
                f"{path.name}  points={len(data['points']):5d}  "
                f"duration={data.get('duration', 0):7.2f}s  "
                f"success={data.get('success')}  episode={data.get('episode_id')}"
            )
        except Exception as exc:  # noqa: BLE001
            print(f"{path.name}  <invalid: {exc}>")
    return 0


def cmd_export(args: argparse.Namespace) -> int:
    log_path = Path(args.log)
    if log_path.is_dir():
        logs = sorted(log_path.glob("*.jsonl"), key=lambda p: p.stat().st_mtime)
        if not logs:
            print(f"没有日志：{log_path}")
            return 2
        log_path = logs[-1]
    events = load_events(log_path)
    episodes = group_episodes(events)
    with_points = [e for e in episodes if any(s.get("q_deg") and s.get("target_deg") for s in e["steps"])]
    if not with_points:
        print(f"日志里没有可用 episode：{log_path}")
        return 2
    if args.episode is None:
        episode = with_points[-1]
    else:
        matches = [e for e in with_points if int(e["episode_id"]) == int(args.episode)]
        if not matches:
            print(f"找不到 episode {args.episode}；可选: {[e['episode_id'] for e in with_points]}")
            return 2
        episode = matches[0]
    data = episode_to_trajectory(episode, log_path)
    out = Path(args.out) if args.out else default_traj_dir() / f"traj-{log_path.stem}-ep{data['episode_id']}.json"
    if args.format == "csv":
        out = out.with_suffix(".csv")
        write_csv(out, data["points"])
    else:
        out = out.with_suffix(".json")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"导出: {out}  points={len(data['points'])} duration={data['duration']:.2f}s "
          f"success={data.get('success')} episode={data['episode_id']}")
    return 0


def cmd_play(args: argparse.Namespace) -> int:
    path = Path(args.file)
    data = load_trajectory(path)
    points = data["points"]
    source = args.source
    first = values_for(points[0], source)
    last = values_for(points[-1], source)
    duration = data.get("duration", points[-1]["t"])
    print(f"轨迹: {path}")
    print(f"points={len(points)} duration={duration:.2f}s speed_scale={args.speed_scale:.2f} "
          f"effective={duration / args.speed_scale:.2f}s source={source} loop={args.loop}")
    print(f"start: {[round(x, 2) for x in first]}")
    print(f"end  : {[round(x, 2) for x in last]}")
    warnings = check_limits(points, source)
    for warning in warnings[:10]:
        print("警告:", warning)
    if warnings:
        print("轨迹含超限点；默认拒绝回放。确认安全后可加 --force。")
        if not args.force:
            return 2
    if args.dry_run:
        print("DRY-RUN：只校验，不连接 CAN。加 --execute 才回放。")
        return 0
    if not args.execute:
        print("默认只预览。加 --execute 回放。")
        return 0
    if not args.yes:
        print("\n即将使能并回放轨迹。清空工作区，手放在物理急停上，然后按 Enter。")
        try:
            input()
        except EOFError:
            return 2

    arm = PlaybackArm(args)
    try:
        arm.connect()
        q0 = arm.read_joints_deg()
        status = arm.read_status()
        print("当前关节:", [round(x, 2) for x in q0])
        print("状态:", status)
        if not arm.enable_all():
            print("使能失败，退出。")
            return 2
        status = arm.read_status()
        if status["arm_status"] != "NORMAL":
            print(f"臂状态不是 NORMAL（{status['arm_status']}），拒绝回放。")
            return 2
        if status["ctrl_mode"] != "CAN_CTRL":
            print(f"控制器不在 CAN_CTRL（{status['ctrl_mode']}），拒绝回放。")
            return 2
        if status["errors"]:
            print(f"驱动器错误 {status['errors']}，拒绝回放。")
            return 2
        arm.set_speed(30)
        if args.planned:
            arm.set_move_j_mode()
        else:
            arm.set_servo_mode()

        start_target = first
        diff = max(abs(start_target[i] - q0[i]) for i in range(JOINT_COUNT))
        print(f"起始点偏差: {diff:.2f}°")
        if diff > args.tolerance:
            if args.no_align:
                print(f"当前姿态与轨迹起点相差 {diff:.2f}° > {args.tolerance}°，--no-align 拒绝。")
                return 2
            print(f"慢速对齐到轨迹起点（容差 {args.tolerance}°）...")
            arm.set_speed(10)
            arm.move_j(start_target)
            deadline = time.monotonic() + args.align_timeout
            while time.monotonic() < deadline:
                time.sleep(0.1)
                q = arm.read_joints_deg()
                if max(abs(start_target[i] - q[i]) for i in range(JOINT_COUNT)) <= args.tolerance:
                    break
            else:
                print("对齐超时，停止。")
                try:
                    arm.estop()
                except Exception:
                    pass
                return 1
            arm.set_speed(30)
            print("对齐完成。")

        print("开始回放。Ctrl+C 停止并保持最后目标。")
        playback_start = time.monotonic()
        last_report = 0.0
        last_status = 0.0
        for loop in range(args.loop):
            loop_offset = loop * duration / args.speed_scale
            for point in points:
                target_time = loop_offset + point["t"] / args.speed_scale
                while True:
                    now = time.monotonic()
                    remaining = playback_start + target_time - now
                    if remaining <= 0:
                        break
                    time.sleep(min(0.005, remaining))
                values = values_for(point, source)
                if args.planned:
                    arm.move_j(values)
                else:
                    arm.move_js(values)
                now = time.monotonic()
                if now - last_status >= 0.5:
                    status = arm.read_status()
                    last_status = now
                    if status["arm_status"] != "NORMAL":
                        print(f"\n状态异常 {status['arm_status']}，停止。")
                        try:
                            arm.estop()
                        except Exception:
                            pass
                        return 1
                if now - last_report >= 1.0:
                    last_report = now
                    print(f"  {min(now - playback_start, loop_offset + duration / args.speed_scale):.1f}s / "
                          f"{args.loop * duration / args.speed_scale:.1f}s", flush=True)
        print("回放完成。")
        return 0
    except KeyboardInterrupt:
        print("\n回放中断；停止发送新目标，手臂保持最后目标。")
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f"回放失败: {type(exc).__name__}: {exc}")
        try:
            arm.estop()
        except Exception:
            pass
        return 1
    finally:
        arm.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Piper 6 轴轨迹记录/导出/回放")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("list", help="列出轨迹目录")
    p.add_argument("--traj-dir", default=str(default_traj_dir()))
    p.set_defaults(func=cmd_list)

    p = sub.add_parser("export", help="从 JSONL 日志导出一条 episode")
    p.add_argument("--log", default=str(default_log_dir()), help="JSONL 文件或目录（取最新）")
    p.add_argument("--episode", type=int, default=None, help="episode id；默认最新")
    p.add_argument("--out", default=None, help="输出路径")
    p.add_argument("--format", choices=("json", "csv"), default="json")
    p.set_defaults(func=cmd_export)

    p = sub.add_parser("play", help="校验或回放轨迹")
    p.add_argument("file", help="轨迹 JSON")
    p.add_argument("--source", choices=("target", "q"), default="target", help="回放目标或实测")
    p.add_argument("--speed-scale", type=float, default=0.5, help="回放倍速，默认 0.5")
    p.add_argument("--loop", type=int, default=1, help="循环次数")
    p.add_argument("--tolerance", type=float, default=3.0, help="起始对齐容差（度）")
    p.add_argument("--align-timeout", type=float, default=20.0)
    p.add_argument("--no-align", action="store_true", help="当前姿态偏差大时拒绝，不自动对齐")
    p.add_argument("--planned", action="store_true", help="用 move_j 而不是 move_js")
    p.add_argument("--force", action="store_true", help="允许含超限点的轨迹")
    p.add_argument("--dry-run", action="store_true", help="只校验，不连接 CAN")
    p.add_argument("--execute", action="store_true", help="真正回放")
    p.add_argument("--yes", action="store_true", help="跳过 Enter 确认")
    p.add_argument("--interface", default=config.can_interface())
    p.add_argument("--channel", default=config.can_channel())
    p.add_argument("--bitrate", type=int, default=config.can_bitrate())
    p.add_argument("--firmware", default="v183")
    p.set_defaults(func=cmd_play)
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    try:
        return int(args.func(args))
    except KeyboardInterrupt:
        print("interrupted")
        return 130
    except Exception as exc:  # noqa: BLE001
        print(f"ERROR: {exc}")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
