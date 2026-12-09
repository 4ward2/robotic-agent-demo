"""Deterministic arm simulator (no hardware, no third-party dependencies).

Each joint follows its commanded target with a first-order lag plus a
velocity cap, which is close enough to a position-servoed arm for testing
the broker, the agent and the UIs.  Time only advances through ``tick(dt)``
(called by the daemon every control cycle), so tests are reproducible.
"""

from __future__ import annotations

import math
from typing import Any

from .base import NERO, ArmModel


class SimArm:
    def __init__(
        self,
        model: ArmModel = NERO,
        start_deg: list[float] | None = None,
        tau_s: float = 0.05,
        vel_scale: float = 3.0,
    ) -> None:
        self.model = model
        start = list(start_deg) if start_deg is not None else self._default_start(model)
        if len(start) != model.joints:
            raise ValueError(f"start pose needs {model.joints} values")
        self.q = [float(v) for v in start]
        self.target = list(self.q)
        self.tau_s = float(tau_s)
        # The simulator may move faster than the daemon's ramp so it never
        # becomes the bottleneck; it still has a hard cap for realism.
        self.max_vel = [v * vel_scale for v in model.max_vel_deg_s]
        self.connected = False
        self.enabled = [False] * model.joints
        self.speed_percent = 20
        self.gripper_width = model.gripper_max_m * 0.6
        self.gripper_target = self.gripper_width
        self.gripper_force = 0.0
        self.estopped = False
        self.faults: list[str] = []
        self.commands = 0

    @staticmethod
    def _default_start(model: ArmModel) -> list[float]:
        if model.name == "nero":
            # Elbow bent (J4=60) so Cartesian "up/down/forward" moves are
            # reachable right after startup; a straight elbow sits at the
            # edge of the workspace and IK correctly refuses.
            return [0.0, 30.0, 0.0, 60.0, 0.0, 0.0, 0.0]
        soft = model.soft_limits()
        return [min(max(0.0, lo), hi) for lo, hi in soft]

    # -- ArmBackend --------------------------------------------------------
    def connect(self) -> None:
        self.connected = True

    def close(self) -> None:
        self.connected = False

    def read_joints_deg(self) -> list[float]:
        return list(self.q)

    def read_status(self) -> dict[str, Any]:
        return {
            "arm_status": "EMERGENCY_STOP" if self.estopped else "NORMAL",
            "ctrl_mode": "SIM",
            "mode": "MOVE_JS",
            "errors": list(self.faults),
            "enabled": list(self.enabled),
            "driver_faults": list(self.faults),
            "gripper": self.read_gripper(),
        }

    def enable_all(self) -> bool:
        if self.estopped:
            return False
        self.enabled = [True] * self.model.joints
        return True

    def set_speed(self, percent: int) -> None:
        self.speed_percent = max(1, min(100, int(percent)))

    def command_joints_deg(self, joints_deg: list[float]) -> None:
        if self.estopped:
            return
        if len(joints_deg) != self.model.joints:
            raise ValueError(f"expected {self.model.joints} joints")
        self.target = [float(v) for v in joints_deg]
        self.commands += 1

    def move_gripper(self, width_m: float, force_n: float) -> None:
        if self.estopped:
            return
        self.gripper_target = min(max(0.0, float(width_m)), self.model.gripper_max_m)
        self.gripper_force = float(force_n)

    def read_gripper(self) -> dict[str, Any]:
        return {
            "value": round(self.gripper_width, 5),
            "force": self.gripper_force,
            "enabled": all(self.enabled),
            "error": False,
            "hz": 200.0,
        }

    def estop(self) -> None:
        self.estopped = True
        self.target = list(self.q)

    # -- simulation --------------------------------------------------------
    def tick(self, dt: float) -> None:
        dt = max(0.0, min(float(dt), 0.2))
        if dt <= 0.0 or self.estopped:
            return
        alpha = 1.0 - math.exp(-dt / self.tau_s) if self.tau_s > 0 else 1.0
        for i in range(self.model.joints):
            delta = (self.target[i] - self.q[i]) * alpha
            cap = self.max_vel[i] * dt
            self.q[i] += max(-cap, min(cap, delta))
        g_delta = (self.gripper_target - self.gripper_width) * alpha
        self.gripper_width += max(-0.1 * dt, min(0.1 * dt, g_delta))

    def inject_fault(self, name: str = "collision") -> None:
        """Test hook: make the next status read report a driver fault."""
        self.faults.append(name)
