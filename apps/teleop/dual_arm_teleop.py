#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""One entry point for the NERO 7-axis and Piper 6-axis teleop apps.

The two CAN drivers stay separate on purpose. Each arm has its own enable
sequence, firmware quirks, limit table and Gripper behaviour; merging them into
one control loop would put those working paths at risk. This launcher owns the
parts that should be shared:

  * one gamepad and one physical button mapping for both arms,
  * a per-arm argument profile (profiles.json),
  * a hand-over loop: hold D-pad Left + Right for 1 s, the active app exits with
    code 42 and the other arm starts.

The arm holds its last target while the CAN session is reopened. Piper comes up
DISARMED (press R3); NERO auto-enables after the gamepad is neutral.

Usage:
  python dual_arm_teleop.py --arm nero  --execute --yes
  python dual_arm_teleop.py --arm piper --execute --yes
  python dual_arm_teleop.py --arm auto  --execute --yes
  python dual_arm_teleop.py --arm nero  --mock --yes --duration 3
  python dual_arm_teleop.py --list
  python dual_arm_teleop.py --monitor 5

Child apps run with the same Python interpreter as this launcher (override
with RA_TELEOP_PYTHON).  The last working arm is kept in <RA_DATA_DIR>/last_arm.
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from _paths import data_dir  # noqa: E402

APPS = {
    "nero": HERE / "nero_teleop.py",
    "piper": HERE / "piper_teleop.py",
}
PYTHON = Path(os.environ.get("RA_TELEOP_PYTHON", "").strip() or sys.executable)

PROFILES_PATH = HERE / "profiles.json"
LAST_ARM_PATH = data_dir() / "last_arm"
SWITCH_CODE = 42


def load_profiles() -> dict:
    return json.loads(PROFILES_PATH.read_text(encoding="utf-8"))


def other_arm(arm: str) -> str:
    return "piper" if arm == "nero" else "nero"


def split_arm(argv: list[str]) -> tuple[str, list[str]]:
    """Take --arm out of argv and leave every other flag untouched."""
    arm = "auto"
    rest: list[str] = []
    i = 0
    while i < len(argv):
        token = argv[i]
        if token == "--arm":
            if i + 1 >= len(argv):
                raise SystemExit("--arm 需要一个值: nero | piper | auto")
            arm = argv[i + 1]
            i += 2
        elif token.startswith("--arm="):
            arm = token.split("=", 1)[1]
            i += 1
        else:
            rest.append(token)
            i += 1
    if arm not in ("nero", "piper", "auto"):
        raise SystemExit(f"未知 --arm={arm}；可选 nero | piper | auto")
    return arm, rest


def has_flag(rest: list[str], name: str) -> bool:
    return any(token == f"--{name}" or token.startswith(f"--{name}=") for token in rest)


def with_profile(arm: str, rest: list[str], profiles: dict) -> list[str]:
    """Inject the arm's defaults where the user did not pass the flag."""
    profile = profiles.get(arm) or {}
    args = list(rest)
    for key, value in profile.items():
        if key in ("notes", "default") or value is None or has_flag(args, key):
            continue
        if isinstance(value, bool):
            if value:
                args.append(f"--{key}")
        else:
            # Use --key=value so values such as "-1,1,-1,..." are not mistaken
            # for another option by argparse.
            args.append(f"--{key}={value}")
    return args


def read_last_arm(profiles: dict) -> str:
    try:
        arm = LAST_ARM_PATH.read_text(encoding="utf-8").strip()
        if arm in APPS:
            return arm
    except Exception:  # noqa: BLE001
        pass
    return str(profiles.get("default") or "nero")


def write_last_arm(arm: str) -> None:
    try:
        LAST_ARM_PATH.write_text(arm + "\n", encoding="utf-8")
    except Exception:  # noqa: BLE001
        pass


def run_app(arm: str, rest: list[str], profiles: dict) -> int:
    script = APPS[arm]
    if not script.exists():
        print(f"找不到 {arm} 程序: {script}")
        return 2
    args = with_profile(arm, rest, profiles)
    cmd = [str(PYTHON), str(script), *args]
    print(f"\n=== dual_arm: {arm} ===")
    print("工作目录:", script.parent)
    print("命令:", " ".join(cmd))
    print("切换机械臂: 按住 D-pad ← + → 1 秒（当前程序会退出，自动启动另一台）\n")
    try:
        proc = subprocess.run(cmd, cwd=str(script.parent), check=False)
        return int(proc.returncode)
    except KeyboardInterrupt:
        return 130


def usage() -> None:
    print(
        """dual_arm — NERO / Piper 单入口遥操

  --arm nero|piper|auto   选择机械臂（auto 使用上次成功的一台）
  --execute --yes         真机运行（传给对应程序）
  --mock --yes            假臂验证手柄/映射
  --dry-run --yes         只读连接
  --list                  列出手柄
  --monitor N             打印手柄轴/键 N 秒
  --duration N            运行 N 秒后退出

运行时切换：按住 D-pad ← + → 1 秒。
每台臂的默认参数在 profiles.json；用户显式传入的参数优先。
"""
    )


def main() -> int:
    try:
        arm, rest = split_arm(sys.argv[1:])
    except SystemExit as exc:
        print(exc)
        return 2
    if any(token in ("-h", "--help") for token in rest):
        usage()
        return 0

    profiles = load_profiles()

    # Gamepad-only commands never touch CAN; any arm's gamepad module works.
    if "--list" in rest or any(
        token == "--monitor" or token.startswith("--monitor=") for token in rest
    ):
        return run_app("nero", rest, profiles)

    requested = arm
    arm = read_last_arm(profiles) if arm == "auto" else arm
    first = arm
    tried: set[str] = set()
    mock = "--mock" in rest or "--dry-run" in rest
    handover_from: str | None = None

    while True:
        started = time.monotonic()
        rc = run_app(arm, rest, profiles)
        elapsed = time.monotonic() - started

        if rc == SWITCH_CODE:
            handover_from = arm
            next_arm = other_arm(arm)
            print(f"\n=== 切换: {arm} -> {next_arm} ===")
            arm = next_arm
            continue

        # If the newly selected arm is not on the bus, return to the arm that
        # was working instead of leaving the operator with a dead session.
        if (
            handover_from is not None
            and arm != handover_from
            and rc == 2
            and elapsed < 25.0
        ):
            print(f"\n=== {arm} 未连接，退回 {handover_from} ===")
            arm, handover_from = handover_from, None
            continue

        # With --arm auto, a quick connect failure usually means the other arm
        # is the one on the CAN adapter. Try it once; real user errors (gamepad,
        # confirmation) still surface on the second run.
        if (
            requested == "auto"
            and not mock
            and rc == 2
            and arm == first
            and first not in tried
            and elapsed < 20.0
        ):
            tried.add(first)
            next_arm = other_arm(arm)
            print(f"\n=== {arm} 连接失败，尝试 {next_arm} ===")
            arm = next_arm
            continue

        if rc == 0:
            handover_from = None
            if not mock:
                write_last_arm(arm)
        return rc


if __name__ == "__main__":
    raise SystemExit(main())
