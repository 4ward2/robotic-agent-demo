"""Arm models and the backend protocol used by the broker daemon."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable


@dataclass(frozen=True)
class ArmModel:
    """Static description of one arm type."""

    name: str
    joints: int
    limits_deg: tuple[tuple[float, float], ...]
    home_deg: tuple[float, ...]
    max_vel_deg_s: tuple[float, ...]
    gripper_max_m: float = 0.10
    soft_margin_deg: float = 3.0

    def __post_init__(self) -> None:
        for name in ("limits_deg", "home_deg", "max_vel_deg_s"):
            if len(getattr(self, name)) != self.joints:
                raise ValueError(f"{self.name}: {name} must have {self.joints} entries")

    def soft_limits(self) -> list[tuple[float, float]]:
        m = self.soft_margin_deg
        return [(lo + m, hi - m) for lo, hi in self.limits_deg]


# AgileX NERO 7-DoF.  Conservative joint limits (deg); the controller may
# report tighter live limits, which a real backend can query.
NERO = ArmModel(
    name="nero",
    joints=7,
    limits_deg=(
        (-155.0, 155.0),
        (-150.0, 100.0),
        (-158.0, 158.0),
        (-58.0, 123.0),
        (-158.0, 158.0),
        (-42.0, 55.0),
        (-90.0, 90.0),
    ),
    home_deg=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    max_vel_deg_s=(20.0, 20.0, 20.0, 20.0, 30.0, 30.0, 20.0),
    gripper_max_m=0.10,
)

# AgileX Piper 6-DoF.  Standard joint limits (deg).  Home is the folded rest
# pose; the soft margin keeps J2/J3 slightly off their mechanical stops.
PIPER = ArmModel(
    name="piper",
    joints=6,
    limits_deg=(
        (-150.0, 150.0),
        (0.0, 180.0),
        (-170.0, 0.0),
        (-100.0, 100.0),
        (-70.0, 70.0),
        (-170.0, 170.0),
    ),
    home_deg=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    max_vel_deg_s=(45.0, 45.0, 45.0, 60.0, 60.0, 60.0),
    gripper_max_m=0.07,
)

MODELS = {"nero": NERO, "piper": PIPER}


@runtime_checkable
class ArmBackend(Protocol):
    """What the broker daemon needs from an arm.

    Angles are degrees.  ``command_joints_deg`` is a streaming servo target
    (called at the control rate); the daemon has already clamped it.
    """

    model: ArmModel

    def connect(self) -> None: ...

    def close(self) -> None: ...

    def read_joints_deg(self) -> list[float]: ...

    def read_status(self) -> dict[str, Any]: ...

    def enable_all(self) -> bool: ...

    def set_speed(self, percent: int) -> None: ...

    def command_joints_deg(self, joints_deg: list[float]) -> None: ...

    def move_gripper(self, width_m: float, force_n: float) -> None: ...

    def read_gripper(self) -> dict[str, Any] | None: ...

    def estop(self) -> None: ...


class LegacyArmAdapter:
    """Wrap a ``NeroArm``/``PiperArm``-style object into an ``ArmBackend``.

    Those classes keep the method names of the original teleop programs
    (``move_js`` in radians, ``set_servo_mode``, ``init_gripper``...), which
    the gamepad apps still use directly.  The daemon goes through this adapter.
    """

    def __init__(self, arm: Any, model: ArmModel):
        self.arm = arm
        self.model = model
        self._servo = False

    def connect(self) -> None:
        self.arm.connect()
        init = getattr(self.arm, "init_gripper", None)
        if callable(init):
            try:
                init()
            except Exception:  # noqa: BLE001 - arm-only use stays valid
                pass

    def close(self) -> None:
        self.arm.close()

    def read_joints_deg(self) -> list[float]:
        return [float(x) for x in self.arm.read_joints_deg()][: self.model.joints]

    def read_status(self) -> dict[str, Any]:
        status = dict(self.arm.read_status())
        gripper = self.read_gripper()
        if gripper is not None:
            status["gripper"] = gripper
        return status

    def enable_all(self) -> bool:
        return bool(self.arm.enable_all())

    def set_speed(self, percent: int) -> None:
        self.arm.set_speed(int(percent))

    def command_joints_deg(self, joints_deg: list[float]) -> None:
        if not self._servo:
            self.arm.set_servo_mode()
            self._servo = True
        self.arm.move_js([math.radians(v) for v in joints_deg[: self.model.joints]])

    def move_gripper(self, width_m: float, force_n: float) -> None:
        self.arm.move_gripper(float(width_m), float(force_n))

    def read_gripper(self) -> dict[str, Any] | None:
        reader = getattr(self.arm, "read_gripper", None)
        if not callable(reader):
            return None
        try:
            return reader()
        except Exception:  # noqa: BLE001
            return None

    def estop(self) -> None:
        self.arm.estop()
