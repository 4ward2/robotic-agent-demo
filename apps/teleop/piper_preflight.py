#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Read-only CAN preflight for the Piper 6-axis arm.

Exit codes:
  0  Piper telemetry is present (0x2A1 + at least six 0x25x joint frames)
  1  CAN opened but no Piper telemetry (bus occupied / wrong bus / arm off)
  2  CAN adapter could not be opened
"""

from __future__ import annotations

import argparse
import time
from collections import Counter

import can

import _paths  # noqa: F401  (repo root on sys.path)
from robot_agent import config


def main() -> int:
    parser = argparse.ArgumentParser(description="Piper CAN preflight (read-only)")
    parser.add_argument("--interface", default=config.can_interface())
    parser.add_argument("--channel", default=config.can_channel())
    parser.add_argument("--bitrate", type=int, default=config.can_bitrate())
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()

    try:
        bus = can.Bus(
            interface=args.interface,
            channel=str(args.channel),
            bitrate=int(args.bitrate),
            receive_own_messages=False,
        )
    except Exception as exc:  # noqa: BLE001
        print(f"CAN 打开失败：{type(exc).__name__}: {exc}")
        print("检查 USB-CAN 是否插好，并确认没有别的程序占用适配器。")
        return 2

    counts: Counter[int] = Counter()
    try:
        deadline = time.monotonic() + max(0.5, args.seconds)
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.2)
            if msg is not None:
                counts[msg.arbitration_id] += 1
    finally:
        bus.shutdown()

    joint_frames = sum(1 for i in range(0x251, 0x258) if counts.get(i, 0) > 0)
    has_status = counts.get(0x2A1, 0) > 0
    total = sum(counts.values())
    if has_status and joint_frames >= 6:
        print(
            f"Piper 在线：{total} 帧/{args.seconds:.1f}s，"
            f"状态 0x2A1={counts[0x2A1]}，关节帧 {joint_frames}/7"
        )
        return 0

    print(f"没有检测到 Piper 遥测：{total} 帧/{args.seconds:.1f}s，关节帧 {joint_frames}/7")
    if counts:
        top = ", ".join(f"0x{cid:X}:{n}" for cid, n in counts.most_common(8))
        print(f"当前总线 ID: {top}")
        print("可能另一边正在编程/占用 CAN，或适配器接到了另一段总线，或机械臂未上电。")
    else:
        print("总线上没有帧：检查 24V、CAN H/L、终端电阻和适配器。")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
