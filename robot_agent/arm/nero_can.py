"""AgileX NERO 7-DoF arm over CAN, through the official ``pyAgxArm`` SDK.

``NeroArm`` and ``MockNeroArm`` keep the constructor and method names of the
original gamepad teleop so the teleop app can use them directly; the broker
daemon wraps them with ``robot_agent.arm.base.LegacyArmAdapter``.

``pyAgxArm`` is imported lazily inside methods, so importing this module (or
using ``MockNeroArm``) works without the SDK installed.

STRICT safety rule (see docs/safety.md): J1-J5 are never disabled.  There is
no global or ordered disable path; only the wrist J6/J7 may be disabled.
"""

from __future__ import annotations

import argparse
import math
import time

from .. import config
from .base import NERO
from .safety import (  # re-exported for the teleop app
    ACCEL_SCALE,
    CTRL,
    GOTO_SCALE,
    MAX_LEAD_DEG,
    MAX_LOOP_JUMP_DEG,
    MAX_STEP_DEG,
    MAX_VEL_DEG_S,
    NERO_LIMITS_DEG,
    REBOUND_INSET_DEG,
    REBOUND_ZONE_DEG,
    SOFT_MARGIN_DEG,
    Integrator6,
    clamp,
)

JOINTS = 7
DEG2RAD = math.pi / 180.0
RAD2DEG = 180.0 / math.pi
J7_MAX_VEL_DEG_S = 20.0
J7_ACCEL_SCALE = 4.0
J7_REBOUND_ZONE_DEG = 5.0
J7_REBOUND_INSET_DEG = 3.0
SPEED_LEVELS = (0.20, 0.35, 0.50, 0.75, 1.00)
TRACK_STALL_S = 0.6         # target pinned at lead cap while q does not move
TRACK_EPS_DEG = 0.05        # q movement per loop that counts as tracking
AUTO_RECOVER_MAX = 3        # attempts per session
FRESH_HZ = 50.0             # real joint feedback is ~200-300 Hz; the SDK's first zero frame is 10 Hz
MAX_READ_JUMP_DEG = 5.0     # max difference between two consecutive reads
FIRMWARE_PROFILES = ("v121", "v120", "v112", "v111", "default")

__all__ = [
    "ACCEL_SCALE", "AUTO_RECOVER_MAX", "CTRL", "DEG2RAD", "FIRMWARE_PROFILES",
    "FRESH_HZ", "GOTO_SCALE", "Integrator6", "J7_ACCEL_SCALE", "J7_MAX_VEL_DEG_S",
    "J7_REBOUND_INSET_DEG", "J7_REBOUND_ZONE_DEG", "JOINTS", "MAX_LEAD_DEG",
    "MAX_LOOP_JUMP_DEG", "MAX_READ_JUMP_DEG", "MAX_STEP_DEG", "MAX_VEL_DEG_S",
    "MockNeroArm", "NERO", "NERO_LIMITS_DEG", "NeroArm", "RAD2DEG",
    "REBOUND_INSET_DEG", "REBOUND_ZONE_DEG", "SOFT_MARGIN_DEG", "SPEED_LEVELS",
    "TRACK_EPS_DEG", "TRACK_STALL_S", "clamp", "default_args",
]


def default_args(**overrides) -> argparse.Namespace:
    """CAN settings for ``NeroArm`` from ``robot_agent.config`` (env vars)."""
    values = {
        "interface": config.can_interface(),
        "channel": config.can_channel(),
        "bitrate": config.can_bitrate(),
        "firmware": "auto",
        "gripper_max": NERO.gripper_max_m,
    }
    values.update(overrides)
    return argparse.Namespace(**values)


class NeroArm:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.arm = None
        self.connected = False
        self.profile = None
        self.gripper = None

    def _make(self, profile: str):
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        cfg = create_agx_arm_config(
            robot="nero",
            comm="can",
            firmeware_version=str(profile),
            channel=str(self.args.channel),
            interface=self.args.interface,
            bitrate=int(self.args.bitrate),
        )
        return AgxArmFactory.create_arm(cfg)

    def _read_msg(self, msg):
        values = getattr(msg, "msg", msg)
        hz = float(getattr(msg, "hz", 0.0) or 0.0)
        if not values or len(values) < JOINTS:
            return None, hz
        return [float(x) for x in values[:JOINTS]], hz

    def _wait_joints(self, timeout: float = 3.0) -> bool:
        # Right after connect() the SDK returns one zero-filled frame at hz=10
        # (J1/J2/J7=0). Wait for real feedback (~200-300 Hz) and two consistent
        # frames, otherwise 0 deg would be taken as the target.
        deadline = time.monotonic() + max(1.0, timeout)
        prev = None
        while time.monotonic() < deadline:
            try:
                msg = self.arm.get_joint_angles()
            except Exception:  # noqa: BLE001
                msg = None
            cur, hz = self._read_msg(msg)
            if cur is not None and hz >= FRESH_HZ:
                if prev is not None and all(
                    abs(a - b) <= math.radians(MAX_READ_JUMP_DEG)
                    for a, b in zip(cur, prev)
                ):
                    return True
                prev = cur
            time.sleep(0.02)
        return False

    def connect(self) -> None:
        requested = str(self.args.firmware).lower()
        profiles = (
            list(FIRMWARE_PROFILES)
            if requested == "auto"
            else [str(self.args.firmware)]
        )
        last_error = None
        for profile in profiles:
            arm = None
            try:
                arm = self._make(profile)
                arm.connect()
                self.arm = arm
                self.connected = True
                if self._wait_joints(2.0):
                    self.profile = profile
                    print(f"NERO CAN profile: {profile}")
                    return
                last_error = RuntimeError(f"profile {profile}: no 7-joint feedback")
                arm.disconnect()
                self.arm = None
                self.connected = False
            except Exception as exc:  # noqa: BLE001
                last_error = exc
                if arm is not None:
                    try:
                        arm.disconnect()
                    except Exception:
                        pass
                self.arm = None
                self.connected = False
        raise RuntimeError(f"no usable NERO CAN firmware profile: {last_error}")

    def close(self) -> None:
        if self.connected and self.arm is not None:
            try:
                self.arm.disconnect()
            except Exception:
                pass
        self.connected = False

    def read_joints_rad(self, timeout: float = 3.0, stable: bool = False) -> list[float]:
        deadline = time.monotonic() + max(0.5, timeout)
        prev = None
        values = None
        while time.monotonic() < deadline:
            msg = self.arm.get_joint_angles()
            cur, hz = self._read_msg(msg)
            if cur is None or hz < FRESH_HZ:
                time.sleep(0.01)
                continue
            values = cur
            if not stable:
                return cur
            if prev is not None and all(
                abs(a - b) <= math.radians(MAX_READ_JUMP_DEG)
                for a, b in zip(cur, prev)
            ):
                return cur
            prev = cur
            time.sleep(0.01)
        raise RuntimeError(f"expected {JOINTS} fresh NERO joint angles, got {values!r}")

    def read_joints_deg(self, stable: bool = False) -> list[float]:
        return [math.degrees(x) for x in self.read_joints_rad(stable=stable)]

    def enable_status(self) -> list[bool]:
        try:
            return [bool(x) for x in self.arm.get_joints_enable_status_list()][:JOINTS]
        except Exception:
            return []

    def _raw_enable(self, joint_index: int) -> None:
        from pyAgxArm.protocols.can_protocol.msgs.nero.default.transmit.arm_motor_enable_disable import (
            ArmMsgMotorEnableDisableConfig,
        )

        self.arm._send_msg(
            ArmMsgMotorEnableDisableConfig(joint_index=joint_index, enable_flag=2)
        )

    def enable_all(self) -> bool:
        """Global enable first, then per-joint only for still-disabled joints.

        Global *enable* is safe and preferred: it does not remove holding
        torque.  Never use a global disable frame; the ordered disable helper
        is for explicit operator recovery only.
        """
        errors: list[str] = []
        status = self.enable_status()
        if len(status) >= JOINTS and all(status[:JOINTS]):
            return True
        try:
            self._raw_enable(8)
        except Exception as exc:  # noqa: BLE001
            errors.append(f"all: {exc}")
        time.sleep(0.5)
        status = self.enable_status()
        for _attempt in range(4):
            if len(status) >= JOINTS and all(status[:JOINTS]):
                return True
            for i in range(1, JOINTS + 1):
                enabled = status[i - 1] if i - 1 < len(status) else False
                if enabled:
                    continue
                try:
                    self._raw_enable(i)
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"J{i}: {exc}")
                time.sleep(0.08)
            time.sleep(0.4)
            status = self.enable_status()
        if len(status) >= JOINTS and all(status[:JOINTS]):
            return True
        print(f"enable failed: {status} {' | '.join(errors[-3:])}")
        return False

    def _raw_disable(self, joint_index: int) -> None:
        """STRICT: only wrist J6/J7 may ever be disabled.

        J1-J5 (especially J2 and J4, which carry the arm) must never lose
        holding torque.  The global joint_index=8 disable is also forbidden.
        """
        index = int(joint_index)
        if index == 8:
            raise RuntimeError(
                "STRICT: global NERO disable (joint_index=8) is forbidden"
            )
        if index not in (6, 7):
            raise RuntimeError(
                "STRICT: only wrist J6/J7 may be disabled; J1-J5 "
                "(especially J2/J4) must never be disabled"
            )
        from pyAgxArm.protocols.can_protocol.msgs.nero.default.transmit.arm_motor_enable_disable import (
            ArmMsgMotorEnableDisableConfig,
        )

        self.arm._send_msg(
            ArmMsgMotorEnableDisableConfig(joint_index=index, enable_flag=1)
        )

    def disable_all_ordered(self, *, confirm: bool = False, log=None) -> bool:
        """STRICT: forbidden.  Only wrist J6/J7 may be disabled.

        J1-J5, especially J2 and J4, must never be disabled.  Use
        the supervised wrist-only J6/J7 procedure in docs/safety.md.
        """
        raise RuntimeError(
            "STRICT: full/ordered disable is forbidden; only wrist J6/J7 "
            "may be disabled, with mechanical support, see docs/safety.md"
        )
        if confirm is not True:
            raise RuntimeError(
                "ordered disable requires confirm=True after mechanical support "
                "is in place"
            )
        order = (
            (1, "J1"),
            (3, "J3"),
            (5, "J5"),
            (6, "J6"),
            (7, "J7"),
            (4, "J4"),
            (2, "J2"),
        )
        emit = log or (
            lambda event, **fields: print(
                event + ": " + ", ".join(f"{k}={v}" for k, v in fields.items())
            )
        )
        status = self.enable_status()
        if len(status) < JOINTS:
            emit("joint_disable_failed", reason="no 7-joint enable status")
            return False
        for position, (joint, name) in enumerate(order, start=1):
            if status[joint - 1]:
                try:
                    self._raw_disable(joint)
                except Exception as exc:  # noqa: BLE001
                    emit(
                        "joint_disable_failed",
                        index=joint,
                        joint=name,
                        order=position,
                        error=f"{type(exc).__name__}: {exc}",
                    )
                    return False
                time.sleep(0.25)
                status = self.enable_status()
            if len(status) < JOINTS:
                emit(
                    "joint_disable_failed",
                    index=joint,
                    joint=name,
                    order=position,
                    reason="status unreadable after disable",
                )
                return False
            if status[joint - 1]:
                emit(
                    "joint_disable_failed",
                    index=joint,
                    joint=name,
                    order=position,
                    reason="joint still enabled",
                )
                return False
            processed = [index for index, _label in order[:position]]
            if any(status[index - 1] for index in processed):
                emit(
                    "joint_disable_failed",
                    index=joint,
                    joint=name,
                    order=position,
                    reason="a previously disabled joint re-enabled; stopping",
                )
                return False
            remaining = [index for index, _label in order[position:]]
            if any(not status[index - 1] for index in remaining):
                emit(
                    "joint_disable_failed",
                    index=joint,
                    joint=name,
                    order=position,
                    reason="another joint disabled unexpectedly; stopping",
                )
                return False
            emit(
                "joint_disable",
                index=joint,
                joint=name,
                order=position,
                enabled_after=status[joint - 1],
            )
        return all(not value for value in status[:JOINTS])

    def driver_faults(self) -> list[str]:
        faults: list[str] = []
        for i in range(1, JOINTS + 1):
            try:
                ds = self.arm.get_driver_states(i)
            except Exception:
                continue
            if ds is None:
                continue
            f = getattr(ds.msg, "foc_status", None)
            if f is None:
                continue
            flags = []
            if getattr(f, "driver_error_status", False):
                flags.append("error")
            if getattr(f, "stall_status", False):
                flags.append("stall")
            if getattr(f, "collision_status", False):
                flags.append("collision")
            if getattr(f, "driver_overcurrent", False):
                flags.append("overcurrent")
            if flags:
                faults.append(f"J{i}:" + ",".join(flags))
        return faults

    def read_status(self) -> dict:
        result = {
            "arm_status": "?",
            "ctrl_mode": "?",
            "mode": "?",
            "errors": [],
            "enabled": self.enable_status(),
            "driver_faults": [],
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
        result["driver_faults"] = self.driver_faults()
        return result

    def set_speed(self, percent: int) -> None:
        self.arm.set_speed_percent(int(percent))

    def set_move_j_mode(self) -> None:
        self.arm.set_motion_mode("j")

    def set_servo_mode(self) -> None:
        self.arm.set_motion_mode("js")

    def move_j(self, radians: list[float]) -> None:
        self.arm.move_j(list(radians))

    def move_js(self, radians: list[float]) -> None:
        self.arm.move_js(list(radians))

    def init_gripper(self) -> bool:
        try:
            self.gripper = self.arm.init_effector("agx_gripper")
            time.sleep(0.3)
            return True
        except Exception:  # noqa: BLE001
            self.gripper = None
            return False

    def read_gripper(self) -> dict | None:
        if self.gripper is None:
            return None
        try:
            status = self.gripper.get_gripper_status()
            if status is None:
                return None
            msg = status.msg
            foc = msg.foc_status
            return {
                "value": float(msg.value),
                "force": float(msg.force),
                "enabled": bool(foc.driver_enable_status),
                "error": bool(foc.driver_error_status),
                "hz": float(status.hz),
            }
        except Exception:  # noqa: BLE001
            return None

    def move_gripper(self, width_m: float, force_n: float) -> None:
        if self.gripper is None:
            raise RuntimeError("gripper not initialized")
        self.gripper.move_gripper_m(float(width_m), float(force_n))

    def estop(self) -> None:
        self.arm.electronic_emergency_stop()

    def reset(self, *, allow_global_disable: bool = False, log=None) -> None:
        """Forbidden by default: explicit recovery uses ordered disable only.

        The gamepad/teleop auto path must never call this.  With the explicit
        flag, disable one joint at a time in the approved gravity-safe order,
        then clear latched joint errors; no SDK global reset is used.
        """
        if not allow_global_disable:
            raise RuntimeError(
                "NERO global reset/disable is forbidden: it drops the arm; "
                "use per-joint enable (allow_global_disable=True only for "
                "an explicit operator recovery tool)"
            )
        if not self.disable_all_ordered(confirm=True, log=log):
            raise RuntimeError(
                "ordered disable did not complete; no global reset was sent"
            )
        clear = getattr(self.arm, "clear_joint_error", None)
        if callable(clear):
            time.sleep(0.2)
            try:
                # Explicit recovery only; 255 clears all latched joint flags.
                clear(255)
            except Exception:  # noqa: BLE001 - older firmware may not expose it
                pass

    def limits_enabled(self) -> bool | None:
        try:
            return bool(self.arm.get_joint_limits_enabled())
        except Exception:
            return None

    def joint_limit_deg(self, index: int) -> tuple[float, float] | None:
        """Ask the controller for the real angle limits of one joint."""
        try:
            msg = self.arm.get_joint_angle_vel_limits(index, timeout=1.0)
            body = getattr(msg, "msg", msg)
            lo = float(getattr(body, "min_angle_limit"))
            hi = float(getattr(body, "max_angle_limit"))
            lo_deg, hi_deg = math.degrees(lo), math.degrees(hi)
            if not (math.isfinite(lo_deg) and math.isfinite(hi_deg)):
                return None
            if hi_deg - lo_deg < 1.0:
                return None
            return lo_deg, hi_deg
        except Exception:
            return None



class MockNeroArm:
    """In-memory stand-in for ``NeroArm`` (moves instantly, never faults).

    ``args`` is optional and ignored; it is accepted so both classes can be
    constructed the same way.
    """

    def __init__(self, args: argparse.Namespace | None = None):
        self.args = args
        self.q = [0.0, 30.0, -20.0, 10.0, 0.0, 0.0, 0.0]
        self.target = list(self.q)
        self.gripper_value = 0.06

    def connect(self) -> None:
        pass

    def close(self) -> None:
        pass

    def read_joints_deg(self, stable: bool = False) -> list[float]:
        return list(self.q)

    def enable_status(self) -> list[bool]:
        return [True] * JOINTS

    def read_status(self) -> dict:
        return {
            "arm_status": "NORMAL",
            "ctrl_mode": "CAN_CTRL",
            "mode": "MOVE_J",
            "errors": [],
            "enabled": [True] * JOINTS,
            "driver_faults": [],
        }

    def enable_all(self) -> bool:
        return True

    def set_speed(self, percent: int) -> None:
        pass

    def set_move_j_mode(self) -> None:
        pass

    def set_servo_mode(self) -> None:
        pass

    def move_j(self, radians: list[float]) -> None:
        self.q = [math.degrees(x) for x in radians]
        self.target = list(self.q)

    def move_js(self, radians: list[float]) -> None:
        self.q = [math.degrees(x) for x in radians]
        self.target = list(self.q)

    def init_gripper(self) -> bool:
        self.gripper_value = 0.06
        return True

    def read_gripper(self) -> dict:
        return {
            "value": self.gripper_value,
            "force": 0.0,
            "enabled": True,
            "error": False,
            "hz": 200.0,
        }

    def move_gripper(self, width_m: float, force_n: float) -> None:
        self.gripper_value = float(width_m)

    def estop(self) -> None:
        pass

    def limits_enabled(self) -> bool | None:
        return None

    def joint_limit_deg(self, index: int) -> tuple[float, float] | None:
        return None
