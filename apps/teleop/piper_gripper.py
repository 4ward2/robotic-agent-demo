"""Pure gripper helpers for the Piper teleop.

Kept separate from ``piper_teleop.py`` so the long-press state machine, width
clamping and firmware gates can be tested without pygame, CAN, or an arm.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import re

from input_profile import load as _load_input_profile, number as _profile_number, section as _profile_section

_PROFILE = _load_input_profile()
_GRIPPER = _profile_section(_PROFILE, "gripper")

GRIPPER_TAP_S = _profile_number(_GRIPPER, "tap_s", 0.18)
GRIPPER_HOLD_DELAY_S = _profile_number(_GRIPPER, "hold_delay_s", 0.25)
GRIPPER_STREAM_INTERVAL_S = _profile_number(_GRIPPER, "stream_interval_s", 0.02)
GRIPPER_STREAM_STEP_M = _profile_number(_GRIPPER, "stream_step_m", 0.0005)
GRIPPER_STREAM_STEP_DEG = _profile_number(_GRIPPER, "stream_step_deg", 0.5)
GRIPPER_STREAM_MAX_SPEED_M = _profile_number(_GRIPPER, "stream_max_speed_m_s", 0.025)
GRIPPER_STREAM_ACCEL_M = _profile_number(_GRIPPER, "stream_accel_m_s2", 0.12)
GRIPPER_STREAM_MAX_SPEED_DEG = _profile_number(_GRIPPER, "stream_max_speed_deg_s", 30.0)
GRIPPER_STREAM_ACCEL_DEG = _profile_number(_GRIPPER, "stream_accel_deg_s2", 150.0)
GRIPPER_MIN_M = 0.0
GRIPPER_MAX_M = 0.07
GRIPPER_MAX_DEG = 90.0


def clamp_width(value: float, max_width: float = GRIPPER_MAX_M) -> float:
    """Clamp a width command into the physical 0..max range."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        number = 0.0
    return max(GRIPPER_MIN_M, min(max(0.0, float(max_width)), number))


def clamp_angle(value: float, max_angle: float = GRIPPER_MAX_DEG) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        number = 0.0
    return max(0.0, min(max(0.0, float(max_angle)), number))


def clamp_target(
    value: float,
    mode: str,
    *,
    max_width: float = GRIPPER_MAX_M,
    max_angle: float = GRIPPER_MAX_DEG,
) -> float:
    return clamp_angle(value, max_angle) if "angle" in str(mode).lower() else clamp_width(value, max_width)


def next_stream_target(
    current: float,
    direction: int,
    *,
    mode: str,
    max_width: float = GRIPPER_MAX_M,
    max_angle: float = GRIPPER_MAX_DEG,
) -> float:
    step = GRIPPER_STREAM_STEP_DEG if "angle" in str(mode).lower() else GRIPPER_STREAM_STEP_M
    return clamp_target(
        float(current) + (1 if direction > 0 else -1) * step,
        mode,
        max_width=max_width,
        max_angle=max_angle,
    )


def hold_direction(
    *,
    l_pressed: bool,
    r_pressed: bool,
    armed: bool,
    soft_stop: bool,
    hold_active: bool,
) -> int | None:
    """L/R intent from current held state, not a consumed edge.

    This is why a button held while ``arm=off`` still starts a hold once R3
    arms the arm: the edge may be long gone, but the pressed state remains.
    """
    if hold_active or not armed or soft_stop:
        return None
    if l_pressed and not r_pressed:
        return -1
    if r_pressed and not l_pressed:
        return 1
    return None


def parse_sw_version(software: str | None) -> tuple[int, int, int] | None:
    """Parse ``S-V1.9-1`` / ``S-V1.8-9`` into (1, 9, 1)."""
    if not software:
        return None
    match = re.search(r"S-V(\d+)\.(\d+)-(\d+)", str(software), re.IGNORECASE)
    if not match:
        match = re.search(r"(\d+)\.(\d+)-(\d+)", str(software))
    if not match:
        return None
    return tuple(int(part) for part in match.groups())  # type: ignore[return-value]


def supports_id10(software: str | None) -> bool | None:
    """ID10 grippers need controller firmware >= S-V1.8-8."""
    version = parse_sw_version(software)
    if version is None:
        return None
    return version >= (1, 8, 8)


def firmware_warning(
    software: str | None,
    *,
    enabled: bool | None,
    homing: bool | None,
) -> str | None:
    """Return the one warning that best explains a non-responsive gripper."""
    if enabled is False:
        if supports_id10(software) is False:
            return (
                "Piper 控制器只支持旧 ID7 夹爪；ID10 夹爪需要控制器 "
                ">= S-V1.8-8（当前 {}）".format(software or "未知")
            )
        if supports_id10(software) is True:
            return (
                "夹爪驱动未使能；当前控制器固件已支持 ID10，"
                "请检查夹爪 24V/排线/节点 ID"
            )
        return "夹爪驱动未使能；请检查夹爪供电、排线、节点 ID 和固件"
    if homing is False:
        return (
            "夹爪尚未回零（homing=false）：请先让夹爪完全闭合，"
            "再执行 calibrate_gripper() 或启动时加 --gripper-calibrate"
        )
    return None


@dataclass
class GripperHold:
    """One L/R hold gesture: a time-based, accelerated width ramp.

    The old gesture advanced a fixed 1.5 mm every 160 ms (6.25 Hz), which is
    visible as a staircase.  This class updates at 50 Hz with a velocity ramp
    bounded by acceleration and distance to the end stop.  It does not command
    anything before ``hold_delay_s``; a short tap is handled by ``release``.
    """

    direction: int
    started: float
    target: float
    last_tick: float | None = None
    last_send: float = 0.0
    velocity: float = 0.0
    sent_any: bool = False

    def prime(self, now: float | None = None) -> None:
        self.last_tick = self.started if now is None else now
        self.last_send = self.started
        self.velocity = 0.0
        self.sent_any = False

    def tick(
        self,
        now: float,
        *,
        mode: str,
        max_width: float,
        max_angle: float,
        interval: float = GRIPPER_STREAM_INTERVAL_S,
        hold_delay_s: float = 0.0,
        max_speed: float | None = None,
        accel: float | None = None,
    ) -> float | None:
        if now - self.started < hold_delay_s:
            self.last_tick = now
            return None
        if self.last_tick is None:
            self.last_tick = now
        dt = max(0.0, min(now - self.last_tick, 0.05))
        self.last_tick = now
        if dt <= 0.0:
            return None
        angle = "angle" in str(mode).lower()
        limit = max_angle if angle else max_width
        default_speed = GRIPPER_STREAM_MAX_SPEED_DEG if angle else GRIPPER_STREAM_MAX_SPEED_M
        default_accel = GRIPPER_STREAM_ACCEL_DEG if angle else GRIPPER_STREAM_ACCEL_M
        top_speed = float(default_speed if max_speed is None else max_speed)
        acceleration = max(1e-6, float(default_accel if accel is None else accel))
        distance = (limit - self.target) if self.direction > 0 else self.target
        # Decelerate into the end stop; accelerate from rest.
        desired = min(top_speed, math.sqrt(max(0.0, 2.0 * acceleration * max(0.0, distance))))
        dv = acceleration * dt
        self.velocity = min(max(desired, self.velocity - dv), self.velocity + dv)
        if self.velocity <= 1e-9:
            return None
        candidate = self.target + self.direction * self.velocity * dt
        candidate = clamp_target(
            candidate,
            mode,
            max_width=max_width,
            max_angle=max_angle,
        )
        if abs(candidate - self.target) < 1e-9:
            self.velocity = 0.0
            return None
        if now - self.last_send < interval:
            return None
        self.target = candidate
        self.last_send = now
        self.sent_any = True
        return self.target

    def release(self, now: float, *, full_target: float, tap_s: float = GRIPPER_TAP_S) -> tuple[str, float | None]:
        """Return ("tap", full target) or ("hold", None to keep last target)."""
        if not self.sent_any or now - self.started < tap_s:
            return "tap", full_target
        return "hold", None
