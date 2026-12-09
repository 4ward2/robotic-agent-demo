"""Motion safety clamps shared by the broker daemon and the teleop apps.

Every joint target that reaches a real arm passes through, in order:

1. ``step_guard``    a single command may not jump more than 60 deg from feedback;
2. ``Integrator6``   soft limits (3 deg margin), velocity/acceleration ramp,
                     near-limit rebound;
3. ``lead_cap``      the streamed target may not lead measured feedback by more
                     than 8 deg, so a stalled joint cannot wind up a big jump;
4. the runtime guard in the daemon/teleop: a non-NORMAL status, a driver fault
   or a >15 deg one-cycle feedback jump stops and holds the whole loop.

``Integrator6`` keeps the class name and API of the original NERO teleop
(6 controlled joints by default) and is generalised to any joint count by
passing ``limits_deg`` / ``max_vel_deg_s``.
"""

from __future__ import annotations

import math
from typing import Sequence

from .base import NERO

# Shared tuning (values validated on the NERO bench).
NERO_LIMITS_DEG = [tuple(v) for v in NERO.limits_deg]
SOFT_MARGIN_DEG = 3.0
MAX_VEL_DEG_S = [20.0, 20.0, 20.0, 20.0, 30.0, 30.0]
ACCEL_SCALE = 4.0
GOTO_SCALE = 0.35           # broker/goto targets ramp at 35% of max velocity
MAX_LEAD_DEG = 8.0          # streamed target may lead feedback by at most this
REBOUND_ZONE_DEG = 6.0      # start backing off this far before a soft limit
REBOUND_INSET_DEG = 4.0     # kick back this far inside the trigger point
MAX_STEP_DEG = 60.0         # largest single broker command vs. feedback
MAX_LOOP_JUMP_DEG = 15.0    # feedback jump per cycle that stops the loop
CTRL = 6                    # NERO teleop controls J1..J6 through the integrator


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def step_guard(
    target_deg: Sequence[float],
    current_deg: Sequence[float] | None,
    max_step_deg: float = MAX_STEP_DEG,
) -> str | None:
    """Return an error string if ``target`` is not a safe single step, else None."""
    if any(not math.isfinite(float(v)) for v in target_deg):
        return "joints_deg must be finite"
    if current_deg is None:
        return None
    worst = max(abs(float(a) - float(b)) for a, b in zip(target_deg, current_deg))
    if worst > max_step_deg:
        return f"joint target step exceeds {max_step_deg:g} deg"
    return None


def lead_cap(
    target_deg: Sequence[float],
    measured_deg: Sequence[float],
    max_lead_deg: float = MAX_LEAD_DEG,
) -> list[float]:
    """Clamp each target to ``measured +/- max_lead_deg``."""
    out = []
    for t, q in zip(target_deg, measured_deg):
        lead = float(t) - float(q)
        if abs(lead) > max_lead_deg:
            out.append(float(q) + math.copysign(max_lead_deg, lead))
        else:
            out.append(float(t))
    return out


def feedback_jump(prev_deg: Sequence[float] | None, q_deg: Sequence[float]) -> float:
    if prev_deg is None:
        return 0.0
    return max(abs(float(a) - float(b)) for a, b in zip(prev_deg, q_deg))


class Integrator6:
    """Velocity integrator + goto ramp with soft limits and limit rebound.

    ``step(command_deg_s, dt)`` integrates a velocity command (gamepad), or,
    when a goto goal is set via ``set_goto``, ramps towards it at
    ``GOTO_SCALE`` (or full speed with ``fast=True``).
    """

    def __init__(
        self,
        limits_deg: Sequence[tuple[float, float]] | None = None,
        max_vel_deg_s: Sequence[float] | None = None,
        soft_margin_deg: float = SOFT_MARGIN_DEG,
    ):
        raw_limits = list(limits_deg) if limits_deg is not None else NERO_LIMITS_DEG[:CTRL]
        self.n = len(raw_limits)
        self.limits = [
            (float(lo) + soft_margin_deg, float(hi) - soft_margin_deg)
            for lo, hi in raw_limits
        ]
        self.max_vel = [float(v) for v in (max_vel_deg_s or MAX_VEL_DEG_S[: self.n])]
        if len(self.max_vel) != self.n:
            raise ValueError("max_vel_deg_s must match limits_deg")
        self.accel = [v * ACCEL_SCALE for v in self.max_vel]
        self.target: list[float] | None = None
        self.velocity = [0.0] * self.n
        self.rebound_latched = [0] * self.n   # +1 high side, -1 low side, 0 clear
        self.rebound_events: list[tuple[int, int]] = []
        self.goto: list[float] | None = None
        self.goto_fast = False

    def reset(self, joints_deg: list[float]) -> None:
        self.target = []
        for i, (value, (lo, hi)) in enumerate(zip(joints_deg[: self.n], self.limits)):
            # Starting outside a soft limit widens that limit to the measured
            # value, so the first command never yanks the joint back.
            if value < lo:
                self.limits[i] = (float(value), hi)
            elif value > hi:
                self.limits[i] = (lo, float(value))
            self.target.append(clamp(float(value), *self.limits[i]))
        self.velocity = [0.0] * self.n
        self.rebound_latched = [0] * self.n
        self.rebound_events = []
        self.goto = None
        self.goto_fast = False

    def hold(self) -> None:
        self.velocity = [0.0] * self.n
        self.rebound_latched = [0] * self.n
        self.goto = None
        self.goto_fast = False

    def set_goto(self, goal_deg: list[float], fast: bool = False) -> None:
        self.goto = [clamp(float(v), lo, hi) for v, (lo, hi) in zip(goal_deg[: self.n], self.limits)]
        self.goto_fast = bool(fast)

    def step(self, command_deg_s: list[float], dt: float, scale: float = 1.0) -> list[float]:
        if self.target is None:
            raise RuntimeError("Integrator6.reset() first")
        dt = clamp(float(dt), 0.0, 0.1)
        self.rebound_events = []
        if self.goto is not None:
            goto_scale = (1.0 if self.goto_fast else GOTO_SCALE) * clamp(float(scale), 0.01, 1.0)
            for i in range(self.n):
                step = self.max_vel[i] * goto_scale * dt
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

        for i in range(self.n):
            cmd = clamp(float(command_deg_s[i]), -self.max_vel[i], self.max_vel[i])
            if self.rebound_latched[i] > 0:
                if cmd > 0:
                    cmd = 0.0
                else:
                    self.rebound_latched[i] = 0
            elif self.rebound_latched[i] < 0:
                if cmd < 0:
                    cmd = 0.0
                else:
                    self.rebound_latched[i] = 0

            delta = cmd - self.velocity[i]
            max_delta = self.accel[i] * dt
            self.velocity[i] += clamp(delta, -max_delta, max_delta)
            self.target[i] = clamp(self.target[i] + self.velocity[i] * dt, *self.limits[i])
            lo, hi = self.limits[i]

            if cmd > 0 and self.target[i] >= hi - REBOUND_ZONE_DEG:
                self.target[i] = hi - REBOUND_ZONE_DEG - REBOUND_INSET_DEG
                self.velocity[i] = 0.0
                self.rebound_latched[i] = 1
                self.rebound_events.append((i, 1))
            elif cmd < 0 and self.target[i] <= lo + REBOUND_ZONE_DEG:
                self.target[i] = lo + REBOUND_ZONE_DEG + REBOUND_INSET_DEG
                self.velocity[i] = 0.0
                self.rebound_latched[i] = -1
                self.rebound_events.append((i, -1))
            else:
                at_limit = self.target[i] in (lo, hi)
                if at_limit and (self.velocity[i] > 0) == (self.target[i] == hi):
                    self.velocity[i] = 0.0
        return list(self.target)
