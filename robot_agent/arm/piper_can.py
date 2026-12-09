"""AgileX Piper 6-DoF arm over CAN, through the official ``pyAgxArm`` SDK.

Same method surface as ``NeroArm`` (``read_joints_deg``, ``enable_all``,
``move_js`` in radians, ``read_status``, gripper helpers, ``estop``), so the
broker daemon can wrap it with ``LegacyArmAdapter``.

The Piper controller's own joint limits are often disabled, so the daemon's
soft limits (``robot_agent.arm.base.PIPER``) are the real safety net.
"""

from __future__ import annotations

import argparse
import math
import time

from .. import config
from .base import PIPER

JOINT_COUNT = 6
PIPER_LIMITS_DEG = tuple(PIPER.limits_deg)
SOFT_MARGIN_DEG = PIPER.soft_margin_deg
MAX_VEL_DEG_S = tuple(PIPER.max_vel_deg_s)


def default_args(**overrides) -> argparse.Namespace:
    """CAN settings for ``PiperArm`` from ``robot_agent.config`` (env vars)."""
    values = {
        "robot": "piper",
        "interface": config.can_interface(),
        "channel": config.can_channel(),
        "bitrate": config.can_bitrate(),
        "firmware": "auto",
        "gripper_max": PIPER.gripper_max_m,
    }
    values.update(overrides)
    return argparse.Namespace(**values)


class PiperArm:
    def __init__(self, args: argparse.Namespace | None = None):
        self.args = args or default_args()
        self.arm = None
        self.connected = False
        self.gripper = None
        self.firmware_info: dict | None = None
        self.firmware_profile = str(getattr(self.args, "firmware", "auto"))

    # -- connection ----------------------------------------------------------
    def _make_arm(self, firmware: str):
        from pyAgxArm import AgxArmFactory, create_agx_arm_config

        cfg = create_agx_arm_config(
            robot=str(getattr(self.args, "robot", "piper")),
            comm="can",
            firmeware_version=firmware,  # (sic) keyword name used by pyAgxArm
            channel=str(self.args.channel),
            interface=self.args.interface,
            bitrate=int(self.args.bitrate),
        )
        return AgxArmFactory.create_arm(cfg)

    def _read_firmware(self, timeout: float = 3.0) -> dict | None:
        # get_firmware() clears its reassembly buffer on every call; use one
        # long timeout instead of many short ones.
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
            print("warning: firmware version not readable, using the default driver profile")
            return "default"
        self.firmware_info = info
        software = str(info.get("software_version", ""))
        profile = resolve_firmware_profile(str(getattr(self.args, "robot", "piper")), software)
        print(f"Piper firmware {software} -> driver profile {profile}")
        return profile

    def connect(self) -> None:
        if self.firmware_profile.lower() == "auto":
            self.firmware_profile = self._detect_firmware_profile()
        self.arm = self._make_arm(self.firmware_profile)
        self.arm.connect()
        self.connected = True
        time.sleep(0.4)
        self._wait_fresh(2.0)

    def close(self) -> None:
        if not self.connected:
            return
        try:
            self.arm.disconnect()
        except Exception:
            pass
        self.connected = False

    # -- feedback --------------------------------------------------------------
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
        raise RuntimeError(f"expected {JOINT_COUNT} Piper joint angles, got {values!r}")

    def read_joints_deg(self, stable: bool = False) -> list[float]:
        return [math.degrees(x) for x in self.read_joints_rad()]

    def enable_status(self) -> list[bool]:
        try:
            values = self.arm.get_joints_enable_status_list()
            return [bool(x) for x in values][:JOINT_COUNT]
        except Exception:
            return []

    def enable_all(self) -> bool:
        """Enable all joints with the SDK: enable(255), then per joint, then all again."""
        errors: list[str] = []
        status: list[bool] = []
        for _attempt in range(6):
            try:
                self.arm.enable(255)
            except Exception as exc:  # noqa: BLE001
                errors.append(f"all: {exc}")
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
                # One more "all motors" enable lets the controller release brakes.
                try:
                    self.arm.enable(255)
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"all-final: {exc}")
                time.sleep(0.6)
                return True
        print(f"enable failed: status {status} {' | '.join(errors[-3:])}")
        return False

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
                for key, attr in (
                    ("arm_status", "arm_status"),
                    ("ctrl_mode", "ctrl_mode"),
                    ("mode", "mode_feedback"),
                ):
                    value = getattr(msg, attr, "?")
                    result[key] = getattr(value, "name", str(value))
                es = getattr(msg, "err_status", None)
                if es is not None:
                    try:
                        items = vars(es).items()
                    except TypeError:
                        items = ((n, getattr(es, n)) for n in dir(es) if not n.startswith("_"))
                    for name, value in items:
                        if isinstance(value, bool) and value:
                            result["errors"].append(name)
        except Exception as exc:  # noqa: BLE001
            result["errors"].append(f"status_read: {exc}")
        return result

    # -- commands --------------------------------------------------------------
    def set_speed(self, percent: int) -> None:
        self.arm.set_speed_percent(int(percent))

    def set_move_j_mode(self) -> None:
        try:
            self.arm.set_motion_mode("j")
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

    # -- gripper ---------------------------------------------------------------
    def init_gripper(self) -> bool:
        try:
            self.gripper = self.arm.init_effector("agx_gripper")
            time.sleep(0.2)
            return True
        except Exception as exc:  # noqa: BLE001 - arm-only use is still valid
            print(f"gripper init failed (arm still usable): {type(exc).__name__}: {exc}")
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
            foc = getattr(msg, "foc_status", None)
            return {
                "value": float(getattr(msg, "value", 0.0)),
                "force": float(getattr(msg, "force", 0.0)),
                "enabled": bool(getattr(foc, "driver_enable_status", False)),
                "error": bool(getattr(foc, "driver_error_status", False)),
                "hz": float(getattr(status, "hz", 0.0)),
            }
        except Exception:  # noqa: BLE001
            return None

    def move_gripper(self, width_m: float, force_n: float) -> None:
        if self.gripper is None:
            raise RuntimeError("gripper not initialized")
        width = min(max(0.0, float(width_m)), float(getattr(self.args, "gripper_max", PIPER.gripper_max_m)))
        self.gripper.move_gripper_m(value=width, force=float(force_n))

    def estop(self) -> None:
        self.arm.electronic_emergency_stop()
