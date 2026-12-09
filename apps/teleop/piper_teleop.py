#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Piper 6-axis arm: local gamepad teleoperation over CAN (AgileX pyAgxArm).

Close any other program that holds the CAN adapter before starting.

Usage:
  python piper_teleop.py --list
  python piper_teleop.py --monitor 5
  python piper_teleop.py --mock --yes          # no CAN, no motion
  python piper_teleop.py --dry-run --yes       # read-only CAN
  python piper_teleop.py --execute --yes
  python piper_teleop.py preflight | dataset | trajectory ...

Mapping (Switch Pro via SDL; see docs/teleop.md):
  Left stick X/Y    J1 left/right / J2 forward/back
  Right stick X/Y   J4 left/right / J3 forward/back
  D-pad left/right  fine J1
  D-pad up/down     fine J2
  X / B             fine J3 forward/back
  Y / A             fine J4 left/right
  R3                arm/disarm latch + episode start/end (starts DISARMED)
  L3                soft stop (hold current target)
  Capture           electronic e-stop and exit
  L / R             gripper close/open (armed only; tap = full, hold = gradual)
  ZL / ZR           mark episode success / failure
  + / -             speed level
  Home              upright home pose (arm with R3 first)

Safety:
  - DRY-RUN by default; motion only with --execute.
  - Idle target follows measured joints; nothing jumps at startup.
  - Software joint limits with a 3 deg margin.
  - R3 disarm re-sends the hold target briefly; L3 holds while pressed.
  - E-stop exits and never clears faults automatically.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import _paths  # noqa: F401  (repo root on sys.path)
from robot_agent import config
from _paths import data_dir
from input_profile import load as _load_input_profile, number as _profile_number, section as _profile_section
from piper_gripper import (
    GRIPPER_HOLD_DELAY_S,
    GRIPPER_TAP_S,
    GripperHold,
    clamp_target,
    firmware_warning,
    hold_direction,
)

JOINT_COUNT = 6
DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi

# AgileX Piper nominal limits (deg). The controller's own limits may be disabled, so enforce them here.
PIPER_LIMITS_DEG = (
    (-150.0, 150.0),   # J1
    (0.0, 180.0),      # J2
    (-170.0, 0.0),     # J3
    (-100.0, 100.0),   # J4
    (-70.0, 70.0),     # J5
    (-170.0, 170.0),   # J6
)
SOFT_MARGIN_DEG = 3.0
MAX_VEL_DEG_S = (45.0, 45.0, 45.0, 60.0, 60.0, 60.0)
SPEED_LEVELS = (0.20, 0.35, 0.50, 0.75, 1.00)
DPAD_FINE_SCALE = 0.25
BUTTON_FINE_SCALE = 0.25
ACCEL_SCALE = 4.0
GOTO_SCALE = 0.35
_PROFILE = _load_input_profile()
_LEFT = _profile_section(_PROFILE, "left_stick")
_RIGHT = _profile_section(_PROFILE, "right_stick")

DEADZONE = _profile_number(_RIGHT, "deadzone", 0.10)
EXPO = _profile_number(_RIGHT, "expo", 0.30)
# Left stick (J1/J2) gets the softer curve; the reader itself also applies a
# median-of-3 + heavier low-pass + wide rest band for this bench's drift.
LEFT_DEADZONE = _profile_number(_LEFT, "deadzone", 0.18)
LEFT_EXPO = _profile_number(_LEFT, "expo", 0.45)
LEFT_GAIN = _profile_number(_LEFT, "gain", 0.60)
# Right stick (J3/J4) gets the same spike/rest conditioning but a gentler
# curve so it still feels direct.
RIGHT_DEADZONE = _profile_number(_RIGHT, "deadzone", 0.14)
RIGHT_EXPO = _profile_number(_RIGHT, "expo", 0.35)
RIGHT_GAIN = _profile_number(_RIGHT, "gain", 0.85)
MAX_LEAD_DEG = 8.0


def app_dir() -> Path:
    """Writable Piper data folder: <RA_DATA_DIR>/piper."""
    path = data_dir() / "piper"
    path.mkdir(parents=True, exist_ok=True)
    return path


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def apply_axis(value: float, deadzone: float = DEADZONE, expo: float = EXPO) -> float:
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    scaled = min(1.0, (magnitude - deadzone) / max(1e-6, 1.0 - deadzone))
    shaped = scaled ** (1.0 + expo)
    return shaped if value > 0 else -shaped


def apply_left_axis(value: float) -> float:
    """Apply the extra-soft left-stick curve used for J1/J2."""
    return apply_axis(value, LEFT_DEADZONE, LEFT_EXPO) * LEFT_GAIN


def apply_right_axis(value: float) -> float:
    """Apply the debounced right-stick curve used for J3/J4."""
    return apply_axis(value, RIGHT_DEADZONE, RIGHT_EXPO) * RIGHT_GAIN


def fmt_deg(values: list[float] | None) -> str:
    if values is None:
        return "?"
    return " ".join(f"J{i+1}={v:7.2f}" for i, v in enumerate(values))


class Jsonl:
    def __init__(self, log_dir: str):
        self.dir = Path(log_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / f"piper-{time.strftime('%Y%m%d-%H%M%S')}.jsonl"
        self.fh = self.path.open("a", encoding="utf-8")

    def log(self, event: str, **data) -> None:
        rec = {"ts": time.time(), "event": event}
        rec.update(data)
        try:
            self.fh.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
            self.fh.flush()
        except Exception:
            pass

    def close(self) -> None:
        try:
            self.fh.close()
        except Exception:
            pass


class PiperArm:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.arm = None
        self.connected = False
        self.gripper = None
        self.firmware_info: dict | None = None
        self.firmware_profile = args.firmware

    def _make_arm(self, firmware: str):
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        cfg = create_agx_arm_config(
            robot=self.args.robot,
            comm="can",
            firmeware_version=firmware,
            channel=str(self.args.channel),
            interface=self.args.interface,
            bitrate=int(self.args.bitrate),
        )
        return AgxArmFactory.create_arm(cfg)

    def _read_firmware(self, timeout: float = 3.0) -> dict | None:
        # get_firmware() clears its accumulation buffer on every call; do not poll it with a short timeout,
        # or the 88-byte firmware packet never completes. Give it one generous timeout.
        try:
            info = self.arm.get_firmware(timeout=max(1.0, timeout), min_interval=0.0)
        except Exception:  # noqa: BLE001 - firmware query is best-effort
            return None
        if info and info.get("software_version"):
            return info
        return None

    def _wait_fresh(self, timeout: float = 2.0) -> bool:
        deadline = time.monotonic() + max(0.2, timeout)
        while time.monotonic() < deadline:
            try:
                msg = self.arm.get_joint_angles()
            except Exception:  # noqa: BLE001
                msg = None
            if msg is not None and float(getattr(msg, "hz", 0.0)) > 0.0:
                return True
            time.sleep(0.1)
        return False

    def _detect_firmware_profile(self) -> str:
        from pyAgxArm import resolve_firmware_profile

        self.arm = self._make_arm("default")
        self.arm.connect()
        try:
            self._wait_fresh(2.0)
            time.sleep(0.3)
            info = self._read_firmware(3.0)
        finally:
            self.arm.disconnect()
            time.sleep(0.2)
        if info is None:
            print("警告: 未读到固件版本，回退到 default 驱动。")
            return "default"
        self.firmware_info = info
        software = str(info.get("software_version", ""))
        profile = resolve_firmware_profile(self.args.robot, software)
        print(
            f"固件: {software}  硬件: {info.get('hardware_version', '?')}  "
            f"生产: {info.get('production_date', '?')} -> 驱动 {profile}"
        )
        return profile

    def connect(self) -> None:
        if str(self.args.firmware).lower() == "auto":
            self.firmware_profile = self._detect_firmware_profile()
        else:
            self.firmware_profile = str(self.args.firmware)
        self.arm = self._make_arm(self.firmware_profile)
        self.arm.connect()
        self.connected = True
        time.sleep(0.4)
        if self.firmware_info is None:
            self._wait_fresh(2.0)
            self.firmware_info = self._read_firmware(2.5)
        try:
            self.gripper = self.arm.init_effector("agx_gripper")
            time.sleep(0.2)
        except Exception as exc:  # noqa: BLE001 - arm-only use is still valid
            print(f"夹爪初始化失败（可继续只用臂）: {type(exc).__name__}: {exc}")
            self.gripper = None

    def prime_gripper_feedback(self) -> None:
        """Read the first feedback frame without sending a command.

        Older code re-sent the measured width with force 0.  On an un-homed
        gripper that measured value can be negative (e.g. -1.2 mm), which is an
        invalid/closed command.  Priming is read-only now.
        """
        try:
            gs = self.gripper_status()
            if gs is not None:
                mode = str(getattr(gs, "mode", "width"))
                self.gripper_last_target = clamp_target(
                    float(getattr(gs, "value", 0.0)),
                    mode,
                    max_width=float(self.args.gripper_max),
                    max_angle=float(self.args.gripper_max_deg),
                )
                self.emit(
                    "夹爪反馈就绪: "
                    f"{self.gripper_last_target * 1000:.1f} mm, "
                    f"enabled={bool(getattr(getattr(gs, 'foc_status', None), 'driver_enable_status', False))}, "
                    f"homing={bool(getattr(getattr(gs, 'foc_status', None), 'homing_status', False))}"
                )
        except Exception:
            pass

    def close(self) -> None:
        if not self.connected:
            return
        try:
            self.arm.disconnect()
        except Exception:
            pass
        self.connected = False

    def read_joints_rad(self, timeout: float = 2.0) -> list[float]:
        deadline = time.monotonic() + max(0.1, timeout)
        values = None
        while time.monotonic() < deadline:
            msg = self.arm.get_joint_angles()
            values = getattr(msg, "msg", msg)
            if values and len(values) == JOINT_COUNT and float(getattr(msg, "hz", 0.0)) > 0:
                joints = [float(x) for x in values]
                if all(math.isfinite(x) for x in joints):
                    return joints
            time.sleep(0.05)
        raise RuntimeError(f"期望 {JOINT_COUNT} 个关节角，读到 {values!r}")

    def read_joints_deg(self) -> list[float]:
        return [math.degrees(x) for x in self.read_joints_rad()]

    def enable_status(self) -> list[bool]:
        try:
            values = self.arm.get_joints_enable_status_list()
            return [bool(x) for x in values][:JOINT_COUNT]
        except Exception:
            return []

    def _send_all_enable_raw(self) -> None:
        """Send the SDK enable message addressed to all motors (joint_index=0xFF).

        The published Piper CAN protocol uses 0xFF for "all motors", while the
        SDK's enable(255) addresses index 7; both are sent so either firmware
        interpretation of "all" is covered.  Uses pyAgxArm's own message class.
        """
        try:
            from pyAgxArm.protocols.can_protocol.msgs.piper.default.transmit.arm_motor_enable_disable import (
                ArmMsgMotorEnableDisableConfig,
            )

            msg = ArmMsgMotorEnableDisableConfig(joint_index=7, enable_flag=2)
            msg.joint_index = 0xFF
            self.arm._send_msg(msg)
        except Exception:
            pass

    def enable_all(self) -> bool:
        # Piper's enable(255) sends joint_index=7; the protocol document uses 0xFF for all motors.
        # After reset() all six joints are disabled, so the order is: enable(255) + 0xFF message -> per-joint enable
        # -> enable(255) + 0xFF message again.
        errors: list[str] = []
        for attempt in range(6):
            try:
                self.arm.enable(255)
            except Exception as exc:  # noqa: BLE001
                errors.append(f"all: {exc}")
            self._send_all_enable_raw()
            time.sleep(0.35)
            status = self.enable_status()
            if not (len(status) >= JOINT_COUNT and all(status[:JOINT_COUNT])):
                for i in range(1, JOINT_COUNT + 1):
                    try:
                        self.arm.enable(i)
                    except Exception as exc:  # noqa: BLE001
                        errors.append(f"J{i}: {exc}")
                    time.sleep(0.08)
                time.sleep(0.35)
                status = self.enable_status()
            if len(status) >= JOINT_COUNT and all(status[:JOINT_COUNT]):
                # After per-joint enable, send "all motors" once more so the controller releases the brakes.
                try:
                    self.arm.enable(255)
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"all-final: {exc}")
                self._send_all_enable_raw()
                time.sleep(0.6)
                return True
        print(f"使能失败: 状态 {status} {' | '.join(errors[-3:])}")
        return False

    def read_status(self) -> dict:
        result = {
            "arm_status": "?",
            "ctrl_mode": "?",
            "mode": "?",
            "errors": [],
            "enabled": self.enable_status(),
        }
        try:
            msg = getattr(self.arm.get_arm_status(), "msg", None)
            if msg is not None:
                result["arm_status"] = getattr(getattr(msg, "arm_status", "?"), "name", str(getattr(msg, "arm_status", "?")))
                result["ctrl_mode"] = getattr(getattr(msg, "ctrl_mode", "?"), "name", str(getattr(msg, "ctrl_mode", "?")))
                result["mode"] = getattr(getattr(msg, "mode_feedback", "?"), "name", str(getattr(msg, "mode_feedback", "?")))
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
        try:
            gs = self.gripper.get_gripper_status() if self.gripper is not None else None
            if gs is not None:
                msg = gs.msg
                foc = getattr(msg, "foc_status", None)
                result["gripper"] = {
                    "value": float(getattr(msg, "value", 0.0)),
                    "force": float(getattr(msg, "force", 0.0)),
                    "mode": str(getattr(msg, "mode", "width")),
                    "enabled": bool(getattr(foc, "driver_enable_status", False)),
                    "homing": bool(getattr(foc, "homing_status", False)),
                    "error": bool(getattr(foc, "driver_error_status", False)),
                    "hz": float(getattr(gs, "hz", 0.0)),
                }
        except Exception as exc:  # noqa: BLE001
            result["gripper_error"] = str(exc)
        result["gripper_driver"] = "agx_gripper"
        return result

    def set_speed(self, percent: int) -> None:
        self.arm.set_speed_percent(int(percent))

    def set_move_j_mode(self) -> None:
        try:
            self.arm.set_motion_mode(self.arm.OPTIONS.MOTION_MODE.J)
        except Exception:
            pass

    def set_servo_mode(self) -> None:
        try:
            self.arm.set_motion_mode("js")
        except Exception:
            pass

    def limits_enabled(self) -> bool | None:
        try:
            return bool(self.arm.get_joint_limits_enabled())
        except Exception:
            return None

    def move_j(self, radians: list[float]) -> None:
        self.arm.move_j(list(radians))

    def move_js(self, radians: list[float]) -> None:
        self.arm.move_js(list(radians))

    def gripper_status(self):
        if self.gripper is None:
            return None
        gs = self.gripper.get_gripper_status()
        return gs.msg if gs is not None else None

    def move_gripper(self, value: float, force: float, mode: str = "width") -> None:
        if self.gripper is None:
            raise RuntimeError("夹爪未初始化")
        if "angle" in str(mode).lower():
            self.gripper.move_gripper_deg(value=float(value), force=float(force))
        else:
            self.gripper.move_gripper_m(value=float(value), force=float(force))

    def reset_gripper(self) -> None:
        if self.gripper is not None:
            try:
                self.gripper.reset_gripper()
            except Exception:
                pass

    def hold_gripper(self) -> None:
        """Lock the gripper target at the current width so exit never stops mid-motion."""
        if self.gripper is None:
            return
        try:
            gs = self.gripper.get_gripper_status()
            if gs is None:
                return
            if not bool(getattr(getattr(gs.msg, "foc_status", None), "driver_enable_status", False)):
                return
            current = clamp_target(
                float(getattr(gs.msg, "value", 0.0)),
                str(getattr(gs.msg, "mode", "width")),
                max_width=float(self.args.gripper_max),
                max_angle=float(self.args.gripper_max_deg),
            )
            mode = "angle" if "angle" in str(getattr(gs.msg, "mode", "width")).lower() else "width"
            if mode == "angle":
                self.gripper.move_gripper_deg(value=current, force=1.0)
            else:
                self.gripper.move_gripper_m(value=current, force=1.0)
        except Exception:
            pass

    def estop(self) -> None:
        self.arm.electronic_emergency_stop()


class MockArm:
    """Fake arm for checking gamepad, integrator and HUD without CAN."""

    def __init__(self, q_deg: list[float] | None = None):
        self.q = list(q_deg or [104.67, 85.66, -156.22, -11.37, 23.93, -111.79])
        self.target = list(self.q)
        self.connected = True
        self.speed = 0
        self.gripper_value = 0.0

    def connect(self) -> None:
        self.connected = True

    def close(self) -> None:
        self.connected = False

    def read_joints_rad(self) -> list[float]:
        return [math.radians(x) for x in self.q]

    def read_joints_deg(self) -> list[float]:
        return list(self.q)

    def enable_status(self) -> list[bool]:
        return [True] * JOINT_COUNT

    def enable_all(self) -> bool:
        return True

    def read_status(self) -> dict:
        return {
            "arm_status": "MOCK",
            "ctrl_mode": "MOCK",
            "mode": "MOVE_J",
            "errors": [],
            "enabled": [True] * JOINT_COUNT,
        }

    def set_speed(self, percent: int) -> None:
        self.speed = int(percent)

    def move_j(self, radians: list[float]) -> None:
        self.target = [math.degrees(x) for x in radians]
        self.q = list(self.target)

    def move_js(self, radians: list[float]) -> None:
        self.move_j(radians)

    def gripper_status(self):
        return SimpleNamespace(
            value=self.gripper_value,
            mode="width",
            foc_status=SimpleNamespace(driver_enable_status=True),
        )

    def move_gripper(self, value: float, force: float, mode: str = "width") -> None:
        self.gripper_value = value

    def estop(self) -> None:
        pass


class Integrator:
    """Velocity integration + soft limits + acceleration ramp."""

    def __init__(self) -> None:
        self.limits = [(lo + SOFT_MARGIN_DEG, hi - SOFT_MARGIN_DEG) for lo, hi in PIPER_LIMITS_DEG]
        self.max_vel = list(MAX_VEL_DEG_S)
        self.accel = [v * ACCEL_SCALE for v in self.max_vel]
        self.target: list[float] | None = None
        self.velocity = [0.0] * JOINT_COUNT
        self.goto: list[float] | None = None

    def reset(self, joints_deg: list[float]) -> None:
        self.target = []
        for i, (value, (lo, hi)) in enumerate(zip(joints_deg, self.limits)):
            # If a joint already sits outside the soft limit (moved by hand / nominal limit too tight),
            # widen that side to the current value: the target does not jump, but cannot go further out.
            if value < lo:
                self.limits[i] = (float(value), hi)
            elif value > hi:
                self.limits[i] = (lo, float(value))
            self.target.append(clamp(float(value), *self.limits[i]))
        self.velocity = [0.0] * JOINT_COUNT
        self.goto = None

    def hold(self) -> None:
        self.velocity = [0.0] * JOINT_COUNT
        self.goto = None

    def set_goto(self, goal_deg: list[float]) -> None:
        self.goto = [clamp(v, lo, hi) for v, (lo, hi) in zip(goal_deg, self.limits)]

    def step(self, command_deg_s: list[float], dt: float) -> list[float]:
        if self.target is None:
            raise RuntimeError("Integrator.reset() 必须先调用")
        dt = clamp(float(dt), 0.0, 0.1)
        if self.goto is not None:
            for i in range(JOINT_COUNT):
                step = self.max_vel[i] * GOTO_SCALE * dt
                delta = self.goto[i] - self.target[i]
                if abs(delta) <= step:
                    self.target[i] = self.goto[i]
                    self.velocity[i] = 0.0
                else:
                    self.target[i] += step if delta > 0 else -step
                    self.velocity[i] = step / dt if dt > 0 else 0.0
            if self.target == self.goto:
                self.goto = None
            return list(self.target)

        for i in range(JOINT_COUNT):
            cmd = clamp(float(command_deg_s[i]), -self.max_vel[i], self.max_vel[i])
            delta = cmd - self.velocity[i]
            max_delta = self.accel[i] * dt
            self.velocity[i] += clamp(delta, -max_delta, max_delta)
            self.target[i] = clamp(self.target[i] + self.velocity[i] * dt, *self.limits[i])
            at_limit = self.target[i] in (self.limits[i][0], self.limits[i][1])
            if at_limit and (self.velocity[i] > 0) == (self.target[i] == self.limits[i][1]):
                self.velocity[i] = 0.0
        return list(self.target)


class VelocityWindow:
    """Sliding window: weighted average of the velocity commands of the last window_ms.

    权重向新样本倾斜，窗口平均的等效延迟约 window_ms/2。
    停止/换向不会突跳，代价是约 60 ms 的跟随延迟。
    """

    def __init__(self, window_ms: float):
        self.window_s = max(0.0, float(window_ms) / 1000.0)
        self.samples: deque[tuple[float, tuple[float, ...]]] = deque()

    def push(self, now: float, velocity: list[float]) -> None:
        self.samples.append((now, tuple(velocity)))
        cutoff = now - self.window_s
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()

    def clear(self) -> None:
        self.samples.clear()

    def average(self) -> list[float]:
        if not self.samples:
            return [0.0] * JOINT_COUNT
        count = len(self.samples)
        total = 0.0
        acc = [0.0] * JOINT_COUNT
        for index, (_t, velocity) in enumerate(self.samples):
            # weights 0.5 .. 1.5, newer samples weigh more
            weight = 0.5 + (index / max(1, count - 1))
            total += weight
            for i in range(JOINT_COUNT):
                acc[i] += velocity[i] * weight
        return [value / total for value in acc]

    @property
    def delay_ms(self) -> float:
        return self.window_s * 1000.0 / 2.0


class App:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.log = Jsonl(args.log_dir)
        self.arm: PiperArm | None = None
        self.gamepad = None
        self.integrator = Integrator()
        self.window = VelocityWindow(args.window_ms)
        self.stop_ramp_until = 0.0
        self.speed_level = int(clamp(args.speed_level, 0, len(SPEED_LEVELS) - 1))
        self.armed = False
        self.motion_ready = False
        self.episode_id = 0
        self.episode_active = False
        self.last_episode_id = 0
        self.step_index = 0
        self.episode_success: bool | None = None
        self.prev_axis: dict[str, bool] = {}
        self.traj_dir = Path(self.args.traj_dir)
        self.traj_points: list[dict] = []
        self.traj_started = 0.0
        self.traj_episode = 0
        self.prev: dict[str, bool] = {}
        self.running = True
        self.switch_since: float | None = None
        self.switch_requested = False
        self.tty = sys.stdout.isatty()
        self.last_log = 0.0
        self.last_tick = 0.0
        self.last_console = 0.0
        self.gripper_warned = False
        self.signs = [float(x) for x in args.signs.split(",")]
        if len(self.signs) != JOINT_COUNT:
            raise ValueError("--signs 需要 6 个逗号分隔的 +1/-1")
        self.gamepad_state = None
        self.home_fixed: list[float] | None = None
        if args.home != "upright":
            values = [float(x) for x in args.home.split(",")]
            if len(values) != JOINT_COUNT:
                raise ValueError("--home 需要 upright 或 6 个逗号分隔角度")
            self.home_fixed = values
        self.gripper_forces = sorted({max(0.1, float(args.gripper_force)), 1.0, 2.0, 3.0})
        self.gripper_force_index = 0
        self.gripper_hold: GripperHold | None = None
        self.gripper_last_target: float | None = None
        self.gripper_last_action: str | None = None
        self.gripper_last_error: str | None = None
        self.gripper_last_send = 0.0
        self.gripper_pending: dict | None = None
        self.recenter_since: float | None = None
        self.center_ok = True

    # -- output ---------------------------------------------------------
    def emit(self, text: str) -> None:
        if self.tty:
            sys.stdout.write("\r\x1b[2K" + text + "\n")
        else:
            print(text, flush=True)
        self.log.log("message", text=text)

    def hud(self, q_deg: list[float] | None, target: list[float] | None, status: dict | None) -> None:
        arm = "on" if self.armed else "off"
        mode = "MOCK" if self.args.mock else ("EXEC" if self.args.execute else "DRY")
        mode += " SERVO" if self.args.servo else " PLAN"
        line = (
            f"{mode} spd={SPEED_LEVELS[self.speed_level]*100:3.0f}% arm={arm} "
            f"win={self.args.window_ms:.0f}ms {fmt_deg(q_deg)}  target: {fmt_deg(target)}"
        )
        if status:
            line += f"  {status.get('arm_status')} {status.get('ctrl_mode')} {status.get('mode')}"
            if status.get("errors"):
                line += " ERR=" + ",".join(status["errors"][:4])
            gripper = status.get("gripper")
            if gripper:
                enabled = "on" if gripper.get("enabled") else "off"
                homing = "H" if gripper.get("homing") else "NH"
                if "angle" in str(gripper.get("mode", "")).lower():
                    line += f" grip={gripper.get('value', 0.0):.1f}°({enabled},{homing})"
                else:
                    line += f" grip={gripper.get('value', 0.0) * 1000:.1f}mm({enabled},{homing})"
                if self.gripper_last_target is not None:
                    if "angle" in str(gripper.get("mode", "")).lower():
                        line += f" gt={self.gripper_last_target:.1f}°"
                    else:
                        line += f" gt={self.gripper_last_target * 1000:.1f}mm"
                if self.gripper_hold is not None:
                    line += " HOLD=" + ("close" if self.gripper_hold.direction < 0 else "open")
        if not self.tty:
            now = time.monotonic()
            if now - self.last_console < 1.0:
                return
            self.last_console = now
            print(line, flush=True)
            return
        sys.stdout.write("\r\x1b[2K" + line[:220])
        sys.stdout.flush()

    def _write_trajectory(self, success, reason: str) -> None:
        if self.args.no_traj or not self.traj_points:
            return
        try:
            self.traj_dir.mkdir(parents=True, exist_ok=True)
            path = self.traj_dir / (
                f"piper-{time.strftime('%Y%m%d-%H%M%S')}-ep{self.traj_episode}.json"
            )
            payload = {
                "version": 1,
                "robot": "piper",
                "joint_count": JOINT_COUNT,
                "units": "deg",
                "created": time.time(),
                "episode_id": self.traj_episode,
                "success": success,
                "reason": reason,
                "duration": self.traj_points[-1]["t"],
                "points": self.traj_points,
            }
            path.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
            self.emit(
                f"轨迹已保存: {path}  {len(self.traj_points)} 点  "
                f"{self.traj_points[-1]['t']:.1f}s"
            )
            self.log.log(
                "trajectory_saved",
                path=str(path),
                points=len(self.traj_points),
                duration=self.traj_points[-1]["t"],
                success=success,
                reason=reason,
            )
        except Exception as exc:  # noqa: BLE001
            self.emit(f"轨迹保存失败: {type(exc).__name__}: {exc}")
        finally:
            self.traj_points = []

    # -- gamepad helpers ------------------------------------------------
    def edge(self, state, name: str) -> bool:
        now = state.pressed(name)
        was = self.prev.get(name, False)
        self.prev[name] = now
        return now and not was

    def axis_edge(self, state, name: str, threshold: float = 0.5) -> bool:
        now = float(state.axis(name)) > threshold
        was = self.prev_axis.get(name, False)
        self.prev_axis[name] = now
        return now and not was

    @staticmethod
    def _gripper_mode(gs) -> str:
        return "angle" if "angle" in str(getattr(gs, "mode", "width")).lower() else "width"

    def _gripper_max(self, mode: str) -> float:
        return float(self.args.gripper_max_deg) if mode == "angle" else float(self.args.gripper_max)

    def _gripper_command(
        self,
        target: float,
        action: str,
        *,
        force: float | None = None,
        announce: bool = True,
    ) -> bool:
        if self.arm is None:
            self.emit("机械臂未连接")
            return False
        if not (self.args.execute or self.args.mock):
            self.emit(f"DRY-RUN：夹爪 {action}")
            return False
        gs = self.arm.gripper_status()
        if gs is None:
            self.emit("夹爪无反馈：确认夹子供电/接线，或型号不是 AGX gripper")
            self.log.log("gripper_error", reason="no_feedback")
            return False
        mode = self._gripper_mode(gs)
        target = clamp_target(
            target,
            mode,
            max_width=float(self.args.gripper_max),
            max_angle=float(self.args.gripper_max_deg),
        )
        command_force = self.gripper_forces[self.gripper_force_index] if force is None else float(force)
        enabled = bool(getattr(getattr(gs, "foc_status", None), "driver_enable_status", False))
        homing = bool(getattr(getattr(gs, "foc_status", None), "homing_status", False))
        before = float(getattr(gs, "value", 0.0))
        try:
            self.arm.move_gripper(target, command_force, mode=mode)
            if announce and abs(target - before) >= 1e-4:
                self.gripper_pending = {
                    "target": target,
                    "before": before,
                    "started": time.monotonic(),
                    "action": action,
                }
            self.gripper_last_target = target
            self.gripper_last_action = action
            self.gripper_last_send = time.monotonic()
            if not enabled:
                if announce:
                    self.emit(
                        f"夹爪 {action} 命令已发，但驱动未使能；"
                        "检查夹爪 24V/排线、节点 ID、固件版本"
                    )
                self.log.log(
                    "gripper_disabled",
                    action=action,
                    target=target,
                    mode=mode,
                    force=command_force,
                    value=float(getattr(gs, "value", 0.0)),
                    hz=float(getattr(gs, "hz", 0.0)),
                )
            elif announce:
                if mode == "angle":
                    self.emit(f"夹爪 {action}: {target:.1f}°，力 {command_force:.1f} N")
                else:
                    self.emit(f"夹爪 {action}: {target * 1000:.1f} mm，力 {command_force:.1f} N")
            if not homing and announce:
                self.emit("提示：夹爪尚未回零（homing=false）；先闭合再标定/校准")
            self.log.log(
                "gripper",
                action=action,
                target=target,
                mode=mode,
                force=command_force,
                enabled=enabled,
                homing=homing,
            )
            return True
        except Exception as exc:  # noqa: BLE001
            self.gripper_last_error = f"{type(exc).__name__}: {exc}"
            self.emit(f"夹爪命令失败: {self.gripper_last_error}")
            self.log.log("gripper_error", error=self.gripper_last_error)
            return False

    def _start_gripper_hold(self, direction: int, gs) -> None:
        mode = self._gripper_mode(gs)
        maxv = self._gripper_max(mode)
        current = clamp_target(
            float(getattr(gs, "value", 0.0)),
            mode,
            max_width=float(self.args.gripper_max),
            max_angle=float(self.args.gripper_max_deg),
        )
        if (direction < 0 and current <= 0.0) or (direction > 0 and current >= maxv):
            self.emit(f"夹爪已到{'全闭' if direction < 0 else '全开'}位")
            self.gripper_hold = None
            return
        now = time.monotonic()
        hold = GripperHold(direction=direction, started=now, target=current)
        hold.prime(now)
        self.gripper_hold = hold
        self.emit(
            f"夹爪长按{'闭合' if direction < 0 else '打开'}："
            f"短按到{'0 mm' if direction < 0 else f'{maxv * 1000:.0f} mm'}，"
            "250 ms 后平滑渐进，松开保持当前位置"
        )

    def _tick_gripper_hold(self, now: float, soft_stop: bool) -> None:
        hold = self.gripper_hold
        if hold is None:
            return
        if not self.armed or soft_stop:
            self.gripper_hold = None
            self.emit("夹爪长按已取消（未使能/软停）")
            return
        gs = self.arm.gripper_status() if self.arm is not None else None
        if gs is None:
            self.gripper_hold = None
            return
        mode = self._gripper_mode(gs)
        target = hold.tick(
            now,
            mode=mode,
            max_width=float(self.args.gripper_max),
            max_angle=float(self.args.gripper_max_deg),
            hold_delay_s=GRIPPER_HOLD_DELAY_S,
        )
        if target is not None:
            if self.gripper_pending is None:
                self.gripper_pending = {
                    "target": target,
                    "before": float(getattr(gs, "value", 0.0)),
                    "started": now,
                    "action": "夹/合" if hold.direction < 0 else "松/开",
                }
            self._gripper_command(
                target,
                "夹/合" if hold.direction < 0 else "松/开",
                announce=False,
            )

    def _finish_gripper_hold(self, now: float) -> None:
        hold = self.gripper_hold
        if hold is None:
            return
        gs = self.arm.gripper_status() if self.arm is not None else None
        if gs is None:
            self.gripper_hold = None
            return
        mode = self._gripper_mode(gs)
        full = 0.0 if hold.direction < 0 else self._gripper_max(mode)
        kind, target = hold.release(now, full_target=full, tap_s=GRIPPER_TAP_S)
        if kind == "tap":
            self._gripper_command(target, "夹/合" if hold.direction < 0 else "松/开")
        else:
            # Keep the last streamed target; do not continue after release.
            self._gripper_command(
                hold.target,
                "保持",
                announce=False,
            )
            if mode == "angle":
                self.emit(f"夹爪松开：保持 {hold.target:.1f}°")
            else:
                self.emit(f"夹爪松开：保持 {hold.target * 1000:.1f} mm")
        self.gripper_hold = None

    def _check_gripper_response(self, now: float) -> None:
        pending = self.gripper_pending
        if pending is None or self.arm is None:
            return
        if now - float(pending.get("started", now)) < 0.8:
            return
        gs = self.arm.gripper_status()
        self.gripper_pending = None
        if gs is None:
            return
        value = float(getattr(gs, "value", 0.0))
        before = float(pending.get("before", value))
        target = float(pending.get("target", value))
        if abs(target - before) >= 0.001 and abs(value - before) < 0.0005:
            self.emit(
                "夹爪命令已发但无位移：检查夹爪节点 ID/供电/排线，"
                "或先闭合后执行 --gripper-calibrate"
            )
            self.log.log(
                "gripper_no_motion",
                before=before,
                target=target,
                value=value,
                action=pending.get("action"),
            )

    def gripper_open(self) -> None:
        self.gripper_hold = None
        gs = self.arm.gripper_status() if self.arm is not None else None
        if gs is None:
            self._gripper_command(float(self.args.gripper_max), "松/开")
            return
        mode = self._gripper_mode(gs)
        target = self._gripper_max(mode)
        self._gripper_command(target, "松/开")

    def gripper_close(self) -> None:
        self.gripper_hold = None
        self._gripper_command(0.0, "夹/合")

    def gripper_toggle(self) -> None:
        self.gripper_hold = None
        gs = self.arm.gripper_status() if self.arm is not None else None
        if gs is None:
            self._gripper_command(0.0, "夹/合")
            return
        mode = self._gripper_mode(gs)
        maxv = self._gripper_max(mode)
        value = clamp_target(
            float(getattr(gs, "value", 0.0)),
            mode,
            max_width=float(self.args.gripper_max),
            max_angle=float(self.args.gripper_max_deg),
        )
        if value < maxv * 0.25:
            self.gripper_open()
        else:
            self.gripper_close()

    def cycle_gripper_force(self) -> None:
        self.gripper_force_index = (self.gripper_force_index + 1) % len(self.gripper_forces)
        self.emit(f"夹爪力 -> {self.gripper_forces[self.gripper_force_index]:.1f} N")

    # -- lifecycle ------------------------------------------------------
    def open_gamepad(self):
        from piper_gamepad import Gamepad, GamepadError, SWITCH_PRO

        try:
            gamepad = Gamepad(0, SWITCH_PRO)
            name = gamepad.open()
        except GamepadError as exc:
            print(f"手柄错误: {exc}")
            print("确认手柄已连接、按一下唤醒；pygame-ce 已安装在 nero_arm venv。")
            return None
        print(f"手柄: {name}")
        for warning in gamepad.center_warnings():
            print(f"摇杆中位: {warning} (已自动校正；启动时不要碰摇杆)")
        # Bluetooth/USB re-enumeration can move the resting centre after the
        # first 0.6 s sample.  Let the pad settle, then re-learn once more —
        # but never learn a centre while a stick is visibly held.
        try:
            time.sleep(0.6)
            probe = gamepad.poll()
            offsets = {
                name: abs(float(probe.axis(name)))
                for name in ("left_x", "left_y", "right_x", "right_y")
            }
            if max(offsets.values()) > 0.2:
                self.center_ok = False
                print(
                    "摇杆未回中 "
                    + ", ".join(f"{name}={value:.2f}" for name, value in offsets.items())
                    + "；跳过启动重学。松开摇杆后按 D-pad ↑+↓ 1 秒。"
                )
            else:
                settled = gamepad.recenter(1.0)
                self.center_ok = True
                if settled:
                    print(f"摇杆中位(重连后): {settled}")
        except Exception as exc:  # noqa: BLE001
            self.center_ok = False
            print(f"摇杆中位重学失败: {exc}")
        self.gamepad = gamepad
        return gamepad

    def connect_arm(self) -> bool:
        if self.args.mock:
            self.arm = MockArm()
            q = self.arm.read_joints_deg()
            print("MOCK 假臂: 不连接 CAN，只验证手柄/积分/HUD")
            print("当前关节:", [round(x, 2) for x in q])
            self.integrator.reset(q)
            return True
        arm = PiperArm(self.args)
        self.arm = arm
        try:
            arm.connect()
            q = arm.read_joints_deg()
            status = arm.read_status()
        except Exception as exc:  # noqa: BLE001
            print(f"连接 Piper 失败: {type(exc).__name__}: {exc}")
            print("确认没有其他程序占用 CAN 适配器、机械臂 24V 已上电。")
            return False
        print(f"Piper 已连接: {self.args.interface}:{self.args.channel}  {self.args.robot}")
        print("当前关节:", [round(x, 2) for x in q])
        print("状态:", status)
        if getattr(arm, "firmware_info", None):
            info = arm.firmware_info
            print(
                "固件:",
                info.get("software_version"),
                "驱动:",
                getattr(arm, "firmware_profile", self.args.firmware),
            )
        software = (arm.firmware_info or {}).get("software_version")
        grip = status.get("gripper")
        print("夹爪驱动: agx_gripper (0x159/0x2A8, ID7/ID10 protocol)")
        if grip is None:
            print("夹爪: 无反馈（检查夹爪排线/供电，或末端不是 AGX gripper）")
        else:
            enabled = bool(grip.get("enabled"))
            homing = bool(grip.get("homing"))
            print(
                "夹爪: "
                f"{'已使能' if enabled else '未使能'} "
                f"(开度 {grip.get('value', 0.0) * 1000:.1f} mm, "
                f"回零 {homing}, 错误 {grip.get('error')}, "
                f"{grip.get('hz', 0.0):.0f} Hz, 模式 {grip.get('mode')})"
            )
            warning = firmware_warning(software, enabled=enabled, homing=homing)
            if warning:
                print(f"       {warning}")
            if not enabled:
                print(f"       {self.args.arm_button} 解锁后 L/R 可发命令。")
            if getattr(self.args, "gripper_calibrate", False) and not homing and arm.gripper is not None:
                print("夹爪标定：请确认夹爪已经完全闭合；正在设置当前点为零点...")
                try:
                    ok = bool(arm.gripper.calibrate_gripper(timeout=2.0))
                    time.sleep(0.4)
                    status = arm.read_status()
                    grip = status.get("gripper") or grip
                    print(
                        f"夹爪标定结果: {ok}; 当前开度 "
                        f"{float(grip.get('value', 0.0)) * 1000:.1f} mm, "
                        f"homing={grip.get('homing')}, enabled={grip.get('enabled')}"
                    )
                    if ok:
                        print("       标定后驱动可能处于未使能状态；下一次 L/R 命令会重新使能。")
                except Exception as exc:  # noqa: BLE001
                    print(f"夹爪标定失败: {type(exc).__name__}: {exc}")

        self.integrator.reset(q)
        return True

    def prepare_motion(self) -> bool:
        arm = self.arm
        q = arm.read_joints_deg()
        status = arm.read_status()
        if status["errors"] or status["arm_status"] not in ("NORMAL", "JOINT_BRAKE_NOT_RELEASED"):
            self.emit(f"状态不允许使能：{status}")
            return False
        for i, (value, (lo, hi)) in enumerate(zip(q, PIPER_LIMITS_DEG), start=1):
            if not (lo - 6.0 <= value <= hi + 6.0):
                self.emit(f"J{i}={value:.2f}° 超出 Piper 限位 [{lo},{hi}] 的 ±6° 容差。")
                return False

        if status["ctrl_mode"] != "CAN_CTRL":
            if self.args.servo:
                arm.set_servo_mode()
            else:
                arm.set_move_j_mode()
            time.sleep(0.4)

        self.emit("使能全部电机并释放抱闸 ...")
        if not arm.enable_all():
            return False
        status = arm.read_status()

        if (
            status["arm_status"] == "JOINT_BRAKE_NOT_RELEASED"
            and len(status["enabled"]) == JOINT_COUNT and all(status["enabled"])
            and not status["errors"]
        ):
            self.emit("抱闸未释放，发送当前姿态保持帧。")
            q_now = arm.read_joints_rad()
            arm.set_speed(10)
            arm.set_servo_mode()
            for _ in range(5):
                arm.move_js(q_now)
                time.sleep(0.1)
            time.sleep(1.0)
            status = arm.read_status()

        if (
            status["arm_status"] != "NORMAL" or status["ctrl_mode"] != "CAN_CTRL"
            or status["errors"] or len(status["enabled"]) != JOINT_COUNT or not all(status["enabled"])
        ):
            self.emit(f"使能后状态不允许运动：{status}")
            return False

        arm.set_speed(30)
        if self.args.servo:
            arm.set_servo_mode()
        else:
            arm.set_move_j_mode()
        self.integrator.reset(arm.read_joints_deg())
        arm.prime_gripper_feedback()
        return True

    # -- main loop ------------------------------------------------------
    def run(self) -> int:
        from gamepad import GamepadError

        if self.gamepad is None:
            return 2
        if self.arm is None:
            return 2
        if self.args.execute and not self.args.yes:
            print(f"\n首次按 {self.args.arm_button} 将使能电机。清空工作区，手放在物理急停上，然后按 Enter。")
            try:
                input()
            except EOFError:
                print("没有确认输入，退出。")
                self.shutdown()
                return 2

        print("\n=== Piper 6 轴手柄遥操 ===")
        print("左摇杆 J1(左右)/J2(前后)，右摇杆 X=J3 / Y=J4")
        print("十字键 ←/→ 微调 J1；↑/↓ 保留；Y/A 微调 J3，X/B 微调 J4")
        print("摇杆漂移：先 R3 失能、松开摇杆，再按住十字键 ↑+↓ 1 秒重学中位")
        names = {"capture": "Capture（Home 左边方键）", "rstick": "R3", "lstick": "L3"}
        print(f"{names.get(self.args.arm_button, self.args.arm_button)} = 使能/失能锁存（默认 DISARM）；"
              f"{names.get(self.args.softstop_button, self.args.softstop_button)} = 软停；"
              f"{names.get(self.args.estop_button, self.args.estop_button)} = 急停并退出")
        print("L/R = 夹爪夹/松（需 arm=on；短按全闭/全开，长按渐进，松开保持）")
        print("ZL/ZR = 教学成功/失败；J5/J6 无手动输入")
        print("+/- 调速；Home = 竖直归位（需先使能）")
        print("Ctrl+C 退出；退出不会 disable，手臂保持最后目标。\n")
        self.log.log("start", execute=self.args.execute, speed_level=self.speed_level,
                     signs=self.signs, home=self.args.home)
        self.log.log(
            "meta",
            version=1,
            created=time.time(),
            robot="piper",
            record=bool(self.args.record),
            obs_schema=[
                "j1..j6_deg",
                "qd1..qd6_deg_s",
                "gripper_width_m",
                "gripper_force_n",
                "prev_target_j1..j6_deg",
                "speed_level",
            ],
            action_schema=["target_j1..j6_deg"],
            success_trigger=self.args.success_trigger,
            failure_trigger=self.args.failure_trigger,
        )

        rate = max(2.0, float(self.args.rate))
        dt_nominal = 1.0 / rate
        next_tick = time.monotonic()
        last = time.monotonic()
        started = last
        try:
            self.prev[self.args.arm_button] = self.gamepad.poll().pressed(self.args.arm_button)
            while self.running:
                now = time.monotonic()
                if self.args.duration and now - started >= self.args.duration:
                    break
                if now < next_tick:
                    time.sleep(min(next_tick - now, 0.002))
                    continue
                dt = clamp(now - last, 1e-4, 0.1)
                last = now
                next_tick += dt_nominal
                if next_tick < now - dt_nominal:
                    next_tick = now + dt_nominal

                state = self.gamepad.poll()
                self.gamepad_state = state

                # Manual recenter: hold D-pad up+down for 1 s with the arm
                # disarmed and the sticks physically released. This is the
                # escape hatch when a USB/Bluetooth re-enumeration leaves a
                # large resting offset that the automatic rest band cannot
                # absorb.
                recenter_held = state.pressed("up") and state.pressed("down")
                if recenter_held and not self.armed:
                    if self.recenter_since is None:
                        self.recenter_since = now
                    elif now - self.recenter_since >= 1.0:
                        centers = self.gamepad.recenter(1.0)
                        self.recenter_since = None
                        self.center_ok = True
                        self.emit(f"摇杆中位已重学: {centers}")
                        self.log.log("recenter", centers=centers)
                else:
                    self.recenter_since = None

                if self.edge(state, self.args.estop_button):
                    self.running = False
                    self.armed = False
                    try:
                        if self.args.execute or self.args.mock:
                            self.arm.estop()
                    except Exception as exc:  # noqa: BLE001
                        self.emit(f"E-STOP 调用失败: {exc}")
                    self.emit("E-STOP：退出手柄直控")
                    self.log.log("estop")
                    if self.episode_active:
                        self._write_trajectory(False, "estop")
                        self.log.log(
                            "episode_end",
                            episode_id=self.episode_id,
                            t=now,
                            success=False,
                            reason="estop",
                        )
                        self.episode_active = False
                    break

                # D-pad Left + Right held for 1 s: hand over to the other arm.
                # The two directions cancel, so this combo does not jog J1.
                switch_now = state.pressed("left") and state.pressed("right")
                if switch_now:
                    if self.switch_since is None:
                        self.switch_since = now
                        self.emit("D-pad ←+→：按住 1 秒切换机械臂")
                    elif now - self.switch_since >= 1.0 and not self.switch_requested:
                        self.switch_requested = True
                        self.emit("切换机械臂：退出 Piper，交给 dual_arm 启动另一台")
                        self.log.log("switch_requested", arm="piper")
                        self.running = False
                        break
                else:
                    self.switch_since = None

                soft_stop = state.pressed(self.args.softstop_button)
                if self.edge(state, self.args.softstop_button):
                    self.window.clear()
                    self.stop_ramp_until = 0.0
                    self.integrator.hold()
                    self.emit("软停：速度清零，保持当前目标")

                if self.edge(state, self.args.arm_button):
                    first_enable = self.args.execute and not self.motion_ready
                    if first_enable:
                        try:
                            self.motion_ready = self.prepare_motion()
                        except Exception as exc:  # noqa: BLE001
                            self.emit(f"使能失败: {type(exc).__name__}: {exc}")
                        if not self.motion_ready:
                            self.emit("DISARMED：使能检查未通过")
                            last = next_tick = time.monotonic()
                            continue
                        now = time.monotonic()
                    if not self.armed:
                        if not self.center_ok:
                            self.emit(
                                "DISARMED：摇杆中位未确认，先松开摇杆并按 D-pad ↑+↓ 1 秒"
                            )
                            last = next_tick = time.monotonic()
                            continue
                        stick_offsets = {
                            name: abs(float(state.axis(name)))
                            for name in ("left_x", "left_y", "right_x", "right_y")
                        }
                        if max(stick_offsets.values()) > 0.15:
                            detail = " ".join(
                                f"{name}={value:.2f}"
                                for name, value in stick_offsets.items()
                            )
                            self.emit(
                                f"DISARMED：摇杆未回中（{detail}）；"
                                "先松开摇杆并按 D-pad ↑+↓ 1 秒重学中位"
                            )
                            self.log.log(
                                "arm_refused_stick_offset", axes=stick_offsets
                            )
                            last = next_tick = time.monotonic()
                            continue
                    self.armed = not self.armed
                    if self.armed:
                        self.stop_ramp_until = 0.0
                        self.window.clear()
                        self.episode_id += 1
                        self.last_episode_id = self.episode_id
                        self.episode_active = True
                        self.step_index = 0
                        self.episode_success = None
                        self.traj_points = []
                        self.traj_started = now
                        self.traj_episode = self.episode_id
                        self.log.log(
                            "episode_start",
                            episode_id=self.episode_id,
                            t=now,
                            reason="arm",
                        )
                        self.emit(f"ARMED：教学 episode {self.episode_id} 开始")
                    else:
                        self.window.clear()
                        self.integrator.hold()
                        self.stop_ramp_until = now + max(0.0, float(self.args.stop_ramp_ms)) / 1000.0
                        if self.episode_active:
                            self._write_trajectory(self.episode_success, "disarm")
                            self.log.log(
                                "episode_end",
                                episode_id=self.episode_id,
                                t=now,
                                success=self.episode_success,
                                reason="disarm",
                            )
                        self.episode_active = False
                        self.emit("DISARMED：运动已锁存，手臂保持当前目标")
                    self.log.log("armed", armed=self.armed)
                    if first_enable:
                        last = next_tick = now
                        continue

                # speed +/- (Switch Pro Start/Back)
                if self.edge(state, "start"):
                    self.speed_level = min(len(SPEED_LEVELS) - 1, self.speed_level + 1)
                    self.emit(f"速度档 -> {SPEED_LEVELS[self.speed_level]*100:.0f}%")
                if self.edge(state, "back"):
                    self.speed_level = max(0, self.speed_level - 1)
                    self.emit(f"速度档 -> {SPEED_LEVELS[self.speed_level]*100:.0f}%")

                # Home = upright homing (arm first)
                if self.edge(state, "guide"):
                    if self.armed and not soft_stop:
                        if self.home_fixed is not None:
                            home = list(self.home_fixed)
                        else:
                            q = self.arm.read_joints_deg()
                            home = [q[0], 75.0, -160.0, 0.0, 0.0, q[5]]
                        self.window.clear()
                        self.integrator.set_goto(home)
                        self.emit(f"Home 竖直归位: 流式目标 {[round(x,1) for x in home]}")
                        self.log.log("home", home=home)
                    elif not self.armed:
                        self.emit(f"先按 {self.args.arm_button} 使能，再按 Home")

                # L/R shoulders = gripper close/open.
                # Short press = full close/open; hold = stream a bounded width
                # target and stop on release.  Edges are never consumed while
                # arm=off, so a button already held when R3 arms starts a hold.
                l_pressed = state.pressed("l")
                r_pressed = state.pressed("r")
                l_edge = self.edge(state, "l")
                r_edge = self.edge(state, "r")
                if self.gripper_hold is not None:
                    held = l_pressed if self.gripper_hold.direction < 0 else r_pressed
                    if not self.armed or soft_stop or (l_pressed and r_pressed):
                        self.gripper_hold = None
                        self.emit("夹爪长按已取消（未使能/软停/双键）")
                    elif not held:
                        self._finish_gripper_hold(now)
                    else:
                        self._tick_gripper_hold(now, soft_stop)
                direction = hold_direction(
                    l_pressed=l_pressed,
                    r_pressed=r_pressed,
                    armed=self.armed,
                    soft_stop=soft_stop,
                    hold_active=self.gripper_hold is not None,
                )
                if direction is not None:
                    gs = self.arm.gripper_status() if self.arm is not None else None
                    if gs is not None:
                        self._start_gripper_hold(direction, gs)
                elif (l_edge or r_edge) and not self.armed:
                    self.emit(f"夹爪未使能：先按 {self.args.arm_button} 使能")
                elif (l_edge or r_edge) and soft_stop:
                    self.emit("夹爪软停中：先松开 L3")

                # ZL/ZR triggers = episode success/failure label
                if self.axis_edge(state, self.args.success_trigger):
                    eid = self.episode_id if self.episode_active else self.last_episode_id
                    if eid:
                        self.episode_success = True
                        self.log.log("label", episode_id=eid, success=True, t=now)
                        self.emit(f"标记成功：episode {eid}")
                if self.axis_edge(state, self.args.failure_trigger):
                    eid = self.episode_id if self.episode_active else self.last_episode_id
                    if eid:
                        self.episode_success = False
                        self.log.log("label", episode_id=eid, success=False, t=now)
                        self.emit(f"标记失败：episode {eid}")

                # raw velocity command
                command = [0.0] * JOINT_COUNT
                if self.armed and not soft_stop and self.integrator.goto is None:
                    level = SPEED_LEVELS[self.speed_level]
                    left_x = apply_left_axis(float(state.axis("left_x")))
                    left_y = apply_left_axis(float(state.axis("left_y")))
                    right_x = apply_right_axis(float(state.axis("right_x")))
                    right_y = apply_right_axis(float(state.axis("right_y")))
                    dpad_x = float(state.pressed("right")) - float(state.pressed("left"))
                    # D-pad Up/Down is reserved for NERO J7; no J2 fine here.
                    # J3 = right stick X; J4 = right stick Y + Y/A; J6 = X/B.
                    j4_fine = float(state.pressed("a")) - float(state.pressed("y"))
                    j6_fine = float(state.pressed("b")) - float(state.pressed("x"))
                    axes = [
                        clamp(left_x + dpad_x * DPAD_FINE_SCALE, -1.0, 1.0),
                        clamp(left_y, -1.0, 1.0),
                        clamp(right_x, -1.0, 1.0),
                        clamp(right_y + j4_fine * BUTTON_FINE_SCALE, -1.0, 1.0),
                        0.0,
                        clamp(j6_fine * BUTTON_FINE_SCALE, -1.0, 1.0),
                    ]
                    for i in range(JOINT_COUNT):
                        command[i] = axes[i] * self.signs[i] * MAX_VEL_DEG_S[i] * level

                # sliding window smooths manual jog only; Home goto bypasses it
                if self.integrator.goto is None:
                    if self.armed:
                        self.window.push(now, command)
                        smooth = self.window.average()
                    else:
                        self.window.clear()
                        smooth = [0.0] * JOINT_COUNT
                else:
                    self.window.clear()
                    smooth = [0.0] * JOINT_COUNT

                active_output = self.armed or now < self.stop_ramp_until
                if self.armed and not soft_stop:
                    target = self.integrator.step(smooth, dt)
                else:
                    self.integrator.hold()
                    target = list(self.integrator.target) if self.integrator.target is not None else [0.0] * JOINT_COUNT
                q_deg = None
                status = None
                try:
                    q_deg = self.arm.read_joints_deg()
                    # cap the target lead over feedback at MAX_LEAD_DEG so it cannot wind up when the arm stalls or lags
                    for i in range(JOINT_COUNT):
                        lead = target[i] - q_deg[i]
                        if abs(lead) > MAX_LEAD_DEG:
                            target[i] = q_deg[i] + math.copysign(MAX_LEAD_DEG, lead)
                    self.integrator.target = list(target)
                    if now - self.last_log >= 0.5:
                        status = self.arm.read_status()
                        self.last_log = now
                except Exception as exc:  # noqa: BLE001
                    self.emit(f"读反馈失败: {exc}")
                    self.running = False
                    break
                target_rad = [math.radians(x) for x in target]

                if self.episode_active and q_deg:
                    grip_value = None
                    if status:
                        grip = status.get("gripper") or {}
                        grip_value = grip.get("value")
                    self.traj_points.append(
                        {
                            "t": round(now - self.traj_started, 4),
                            "q": [round(x, 3) for x in q_deg],
                            "target": [round(x, 3) for x in target],
                            "gripper": grip_value,
                        }
                    )

                if self.args.execute and active_output:
                    try:
                        if self.args.servo:
                            self.arm.move_js(target_rad)
                        else:
                            self.arm.move_j(target_rad)
                    except Exception as exc:  # noqa: BLE001
                        if self.args.servo:
                            self.emit(f"move_js 失败，切换 move_j: {type(exc).__name__}: {exc}")
                            self.args.servo = False
                            try:
                                self.arm.set_move_j_mode()
                                self.arm.set_speed(20)
                            except Exception:
                                pass
                            rate = 20.0
                            dt_nominal = 1.0 / rate
                        else:
                            self.emit(f"运动下发失败: {type(exc).__name__}: {exc}")
                            self.log.log("move_error", error=str(exc))
                            self.running = False
                            break

                self.log.log(
                    "state",
                    episode_id=self.episode_id if self.episode_active else 0,
                    step=self.step_index,
                    success=self.episode_success,
                    q_deg=[round(x, 3) for x in q_deg] if q_deg else None,
                    target_deg=[round(x, 3) for x in target],
                    command=command,
                    smoothed=smooth,
                    armed=self.armed,
                    speed=SPEED_LEVELS[self.speed_level],
                    window_ms=self.args.window_ms,
                    stop_ramp=now < self.stop_ramp_until,
                    gamepad=state.to_dict(),
                    status=status,
                )
                if self.episode_active:
                    self.step_index += 1
                self._check_gripper_response(now)
                self.hud(q_deg, target, status)
        except KeyboardInterrupt:
            self.emit("Ctrl+C 退出")
        except GamepadError as exc:
            self.emit(f"手柄断开: {exc}")
            return 2
        finally:
            self.shutdown()
        return 42 if self.switch_requested else 0

    def shutdown(self) -> None:
        self.running = False
        if self.gamepad is not None:
            try:
                self.gamepad.close()
            except Exception:
                pass
            self.gamepad = None
        if self.arm is not None:
            if self.args.execute and self.armed:
                self.arm.hold_gripper()
            try:
                self.arm.close()
            except Exception:
                pass
            self.arm = None
        if self.episode_active:
            self._write_trajectory(self.episode_success, "shutdown")
            self.log.log(
                "episode_end",
                episode_id=self.episode_id,
                t=time.time(),
                success=self.episode_success,
                reason="shutdown",
            )
            self.episode_active = False
        self.log.log("stop")
        self.log.close()
        print("\n已退出 Piper 手柄直控。")


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Piper 6 轴本地手柄遥操（CAN）",
        epilog="subcommands: preflight (read-only CAN check) | dataset (export training data) | trajectory (list/export/play)",
    )
    p.add_argument("--list", action="store_true", help="列出手柄后退出")
    p.add_argument("--monitor", type=float, default=None, help="只打印手柄轴/键 N 秒")
    p.add_argument("--dry-run", action="store_true", help="只读/只算目标，不发运动（默认）")
    p.add_argument("--execute", action="store_true", help="真实下发 move_j / move_js")
    p.add_argument("--mock", action="store_true", help="假臂模式：不连 CAN，只验证手柄/积分/HUD")
    p.add_argument("--yes", action="store_true", help="跳过 Enter 确认")
    p.add_argument("--duration", type=float, default=None, help="运行 N 秒后退出")
    p.add_argument("--rate", type=float, default=50.0, help="控制频率；servo 默认 50 Hz，planned 建议 10–20")
    p.add_argument("--servo", dest="servo", action="store_true", default=True, help="用 move_js 高帧率伺服（默认）")
    p.add_argument("--planned", dest="servo", action="store_false", help="用 move_j 规划模式（较低频、较稳）")
    p.add_argument("--window-ms", type=float, default=120.0, help="速度滑动窗口毫秒；0=不平滑")
    p.add_argument("--stop-ramp-ms", type=float, default=180.0, help="锁存失能后重发保持目标的时间（毫秒）")
    p.add_argument("--speed-level", type=int, default=1, help="速度档索引 0..4")
    p.add_argument("--arm-button", default="rstick", help="使能/失能锁存按键名，默认 rstick")
    p.add_argument("--estop-button", default="capture", help="急停按键名，默认 capture")
    p.add_argument("--softstop-button", default="lstick", help="软停按键名，默认 lstick")
    p.add_argument("--record", action="store_true", help="标记本次为教学数据采集（日志照常写入 log-dir）")
    p.add_argument("--traj-dir", default=str(app_dir() / "trajectories"), help="episode 轨迹 JSON 输出目录")
    p.add_argument("--no-traj", action="store_true", help="不自动保存 episode 轨迹")
    p.add_argument("--success-trigger", default="zl", help="成功标记扳机名，默认 zl")
    p.add_argument("--failure-trigger", default="zr", help="失败标记扳机名，默认 zr")
    p.add_argument("--signs", default="-1,-1,-1,1,-1,1", help="J1..J6 方向，逗号分隔 +1/-1")
    p.add_argument("--home", default="upright", help="Home 姿态：upright 或 6 个逗号分隔角度")
    p.add_argument("--gripper-max", type=float, default=0.07, help="AGX 夹爪最大开口（米），默认 0.07")
    p.add_argument("--gripper-force", type=float, default=1.0, help="夹爪默认力（N）")
    p.add_argument(
        "--gripper-calibrate",
        action="store_true",
        help="启动时做一次夹爪零点标定（必须先让夹爪完全闭合）",
    )
    p.add_argument("--gripper-max-deg", type=float, default=90.0, help="角度模式夹爪最大角度")
    p.add_argument("--robot", default="piper", help="piper | piper_h | piper_l | piper_x")
    p.add_argument("--interface", default=config.can_interface(), help="python-can interface (RA_CAN_INTERFACE): agx_cando | gs_usb | socketcan")
    p.add_argument("--channel", default=config.can_channel())
    p.add_argument("--bitrate", type=int, default=config.can_bitrate())
    p.add_argument("--firmware", default="v183", help="v183（S-V1.8-3~7，本机默认）| default | v188 | v189 | auto")
    p.add_argument("--log-dir", default=str(app_dir() / "data" / "teleop"))
    return p.parse_args()


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] in {"preflight", "dataset", "trajectory"}:
        command = sys.argv.pop(1)
        if command == "preflight":
            import piper_preflight

            return piper_preflight.main()
        if command == "dataset":
            import piper_dataset

            return piper_dataset.main()
        if command == "trajectory":
            import piper_trajectory

            return piper_trajectory.main()

    args = parse_args()
    if len({args.arm_button, args.estop_button, args.softstop_button}) != 3:
        print("使能、软停与急停必须使用不同按键。")
        return 2
    if args.execute and args.dry_run:
        print("--execute 与 --dry-run 不能同时使用")
        return 2
    if args.execute and args.mock:
        print("--execute 与 --mock 不能同时使用")
        return 2
    if not args.servo and args.rate > 30.0:
        args.rate = 20.0

    if args.list:
        from gamepad import GamepadError, list_controllers

        try:
            controllers = list_controllers()
        except GamepadError as exc:
            print(f"手柄错误: {exc}")
            return 2
        if not controllers:
            print("没有找到手柄")
            return 0
        for item in controllers:
            print(f"[{item['index']}] {item['name']} axes={item['axes']} buttons={item['buttons']} hats={item['hats']}")
        return 0

    app = App(args)
    print(f"日志: {app.log.path}")
    gamepad = app.open_gamepad()
    if gamepad is None:
        return 2
    if args.monitor is not None:
        try:
            gamepad.monitor(args.monitor)
        finally:
            gamepad.close()
        return 0
    if not app.connect_arm():
        app.shutdown()
        return 2
    return app.run()


if __name__ == "__main__":
    raise SystemExit(main())
