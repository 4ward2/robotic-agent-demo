"""Controller reading (SDL via pygame-ce).

The Switch Pro mapping below was read from SDL on the target Windows PC:

    axes   a0 leftx  a1 lefty  a2 rightx  a3 righty  a4 ZL  a5 ZR
    buttons b0 A  b1 B  b2 X  b3 Y  b4 Back  b5 Guide  b6 Start
            b7 LStick  b8 RStick  b9 L  b10 R
            b11 DUp  b12 DDown  b13 DLeft  b14 DRight  b15 Capture

Everything is behind a profile so another pad only needs a different index map.
"""

from __future__ import annotations

import json
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from input_profile import load as _load_input_profile, number as _profile_number, section as _profile_section


class GamepadError(RuntimeError):
    pass


@dataclass(frozen=True)
class GamepadProfile:
    name: str
    axes: dict[str, int]
    buttons: dict[str, int]
    trigger_axes: tuple[str, ...] = ("zl", "zr")

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "axes": dict(self.axes),
            "buttons": dict(self.buttons),
            "trigger_axes": list(self.trigger_axes),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "GamepadProfile":
        return cls(
            name=str(data.get("name") or "custom"),
            axes={str(k): int(v) for k, v in (data.get("axes") or {}).items()},
            buttons={str(k): int(v) for k, v in (data.get("buttons") or {}).items()},
            trigger_axes=tuple(data.get("trigger_axes") or ("zl", "zr")),
        )

    @classmethod
    def load(cls, path: str | Path) -> "GamepadProfile":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls.from_dict(data)


SWITCH_PRO = GamepadProfile(
    name="Nintendo Switch Pro Controller",
    axes={
        "left_x": 0,
        "left_y": 1,
        "right_x": 2,
        "right_y": 3,
        "zl": 4,
        "zr": 5,
    },
    buttons={
        "a": 0,
        "b": 1,
        "x": 2,
        "y": 3,
        "back": 4,
        "guide": 5,
        "start": 6,
        "lstick": 7,
        "rstick": 8,
        "l": 9,
        "r": 10,
        "up": 11,
        "down": 12,
        "left": 13,
        "right": 14,
        "capture": 15,
    },
)

PROFILES: dict[str, GamepadProfile] = {"switch_pro": SWITCH_PRO}

STICK_AXES = ("left_x", "left_y", "right_x", "right_y")

# Analog input conditioning. The Switch Pro sticks on this bench rest far off
# centre and keep drifting; raw values make the arm creep. These constants are
# deliberately conservative: filter noise, adapt the centre only while the
# stick is inside the rest band, and never let a resting stick command motion.
_PROFILE = _load_input_profile()
_LEFT = _profile_section(_PROFILE, "left_stick")
_RIGHT = _profile_section(_PROFILE, "right_stick")
_STARTUP = _profile_section(_PROFILE, "startup_recenter")

FILTER_TAU_S = _profile_number(_RIGHT, "filter_tau_s", 0.05)       # low-pass for the base/right path
CENTER_TAU_S = _profile_number(_RIGHT, "center_tau_s", 2.0)        # slow re-learn of the base centre
CENTER_BAND = _profile_number(_RIGHT, "center_band", 0.15)         # snap band for the base/right path
TRIGGER_DEADZONE = _profile_number(_PROFILE, "trigger_deadzone", 0.05)
BUTTON_DEBOUNCE_S = _profile_number(_PROFILE, "button_debounce_s", 0.03)
CALIBRATION_SECONDS = _profile_number(_STARTUP, "calibration_seconds", 0.6)

# The left stick on this bench drifts and produces spikes. It gets its own,
# deliberately less sensitive path: median-of-3 + heavier low-pass, a wider
# rest band with a fast re-centre, and a lower command gain (applied by the
# teleop). Right stick, triggers and buttons keep the normal conditioning.
# Every value can be overridden by the highest-priority input profile.
LEFT_STICK_AXES = ("left_x", "left_y")
LEFT_FILTER_TAU_S = _profile_number(_LEFT, "filter_tau_s", 0.08)
LEFT_CENTER_TAU_S = _profile_number(_LEFT, "center_tau_s", 0.60)
LEFT_CENTER_BAND = _profile_number(_LEFT, "center_band", 0.22)
LEFT_REST_SNAP_S = _profile_number(_LEFT, "rest_snap_s", 0.35)

# The right stick also creeps on this bench, but it drives J3/J4 and should
# stay more responsive than the left: median-of-3 + a moderate low-pass and
# rest band, without the left stick's heavier gain cut.
RIGHT_STICK_AXES = ("right_x", "right_y")
RIGHT_FILTER_TAU_S = _profile_number(_RIGHT, "filter_tau_s", 0.07)
RIGHT_CENTER_TAU_S = _profile_number(_RIGHT, "center_tau_s", 0.8)
RIGHT_CENTER_BAND = _profile_number(_RIGHT, "center_band", 0.18)
RIGHT_REST_SNAP_S = _profile_number(_RIGHT, "rest_snap_s", 0.35)


def center_axis(value: float, center: float) -> float:
    """Remove a resting offset and rescale the remaining travel to [-1, 1].

    The cheap Switch pads drift: a stick can rest at -0.3 instead of 0. Without
    this the arm would creep as soon as the client starts.
    """
    span = max(1e-3, 1.0 - abs(center))
    return max(-1.0, min(1.0, (value - center) / span))


def resolve_profile(name: str | None) -> GamepadProfile:
    if not name:
        return SWITCH_PRO
    if name in PROFILES:
        return PROFILES[name]
    path = Path(name)
    if path.is_file():
        return GamepadProfile.load(path)
    raise GamepadError(
        f"unknown gamepad profile '{name}' (known: {', '.join(PROFILES)} or a JSON path)"
    )


@dataclass
class GamepadState:
    axes: dict[str, float] = field(default_factory=dict)
    buttons: dict[str, bool] = field(default_factory=dict)
    connected: bool = True
    name: str = ""

    def pressed(self, name: str) -> bool:
        return bool(self.buttons.get(name, False))

    def axis(self, name: str) -> float:
        return float(self.axes.get(name, 0.0))

    def to_dict(self) -> dict[str, Any]:
        return {
            "axes": {k: round(v, 4) for k, v in self.axes.items()},
            "buttons": {k: v for k, v in self.buttons.items() if v},
            "name": self.name,
        }


def _init_pygame() -> Any:
    # No window: the teleop client runs in a console. SDL still delivers joystick
    # events as long as the window (none) is not required to be focused.
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
    try:
        import pygame  # noqa: PLC0415 - optional dependency
    except ImportError as exc:  # pragma: no cover - depends on the host
        raise GamepadError(
            'pygame is not installed; run: pip install "nero-arm-mcp[teleop]"'
        ) from exc
    pygame.init()
    pygame.joystick.init()
    pygame.event.pump()
    return pygame


class Gamepad:
    def __init__(self, device_index: int = 0, profile: GamepadProfile | None = None) -> None:
        self.device_index = int(device_index)
        self.profile = profile or SWITCH_PRO
        self._pygame: Any = None
        self._joy: Any = None
        self._trigger_signed: dict[str, bool] = {}
        self.centers: dict[str, float] = {}
        self.trigger_rest: dict[str, float] = {}
        self._filtered: dict[str, float] = {}
        self._left_history: dict[str, deque[float]] = {
            name: deque(maxlen=3) for name in LEFT_STICK_AXES
        }
        self._left_rest_since: dict[str, float | None] = {
            name: None for name in LEFT_STICK_AXES
        }
        self._right_history: dict[str, deque[float]] = {
            name: deque(maxlen=3) for name in RIGHT_STICK_AXES
        }
        self._right_rest_since: dict[str, float | None] = {
            name: None for name in RIGHT_STICK_AXES
        }
        self._last_poll: float | None = None
        self._button_state: dict[str, bool] = {}
        self._button_since: dict[str, float] = {}
        self.name = ""

    # -- lifecycle -------------------------------------------------------
    def open(self) -> str:
        pygame = _init_pygame()
        count = pygame.joystick.get_count()
        if count == 0:
            raise GamepadError("no controller found; connect the pad and press a button")
        index = self.device_index if 0 <= self.device_index < count else 0
        joy = pygame.joystick.Joystick(index)
        joy.init()
        self._pygame = pygame
        self._joy = joy
        self.name = joy.get_name()
        self._detect_triggers()
        self._calibrate_centers()
        return self.name

    def _calibrate_centers(self, duration: float = CALIBRATION_SECONDS) -> None:
        """Sample sticks and triggers at rest and remember their offsets."""
        names = list(STICK_AXES) + [
            name for name in self.profile.trigger_axes if name in self.profile.axes
        ]
        samples: dict[str, list[float]] = {name: [] for name in names}
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            try:
                self._pygame.event.pump()
            except Exception:  # noqa: BLE001
                break
            for name in names:
                index = self.profile.axes.get(name)
                if index is not None:
                    samples[name].append(float(self._joy.get_axis(index)))
            time.sleep(0.01)
        self.centers = {}
        self.trigger_rest = {}
        self._filtered = {}
        for name in LEFT_STICK_AXES:
            self._left_history[name].clear()
            self._left_rest_since[name] = None
        for name in RIGHT_STICK_AXES:
            self._right_history[name].clear()
            self._right_rest_since[name] = None
        for name, values in samples.items():
            if not values:
                continue
            values.sort()
            median = values[len(values) // 2]
            if name in STICK_AXES:
                median = max(-0.45, min(0.45, median))
                self.centers[name] = median
                self._filtered[name] = median
            else:
                self.trigger_rest[name] = max(-1.0, min(1.0, median))
                self._filtered[name] = self.trigger_rest[name]

    def center_warnings(self, threshold: float = 0.12) -> list[str]:
        warnings = [
            f"{name} rests at {value:+.2f}"
            for name, value in self.centers.items()
            if abs(value) > threshold
        ]
        for name, value in self.trigger_rest.items():
            expected = -1.0 if self._trigger_signed.get(name) else 0.0
            if abs(value - expected) > 0.15:
                warnings.append(f"{name} rests at {value:+.2f} (expect {expected:+.2f})")
        return warnings

    def recenter(self, duration: float = 0.5) -> dict[str, float]:
        """Re-sample the stick centres at runtime; use with the sticks at rest."""
        if self._joy is None:
            return {}
        samples: dict[str, list[float]] = {name: [] for name in STICK_AXES}
        deadline = time.monotonic() + max(0.1, duration)
        while time.monotonic() < deadline:
            try:
                self._pygame.event.pump()
            except Exception:  # noqa: BLE001
                break
            for name in STICK_AXES:
                index = self.profile.axes.get(name)
                if index is not None:
                    samples[name].append(float(self._joy.get_axis(index)))
            time.sleep(0.01)
        for name, values in samples.items():
            if not values:
                continue
            values.sort()
            median = max(-0.45, min(0.45, values[len(values) // 2]))
            self.centers[name] = median
            self._filtered[name] = median
            if name in LEFT_STICK_AXES:
                self._left_history[name].clear()
                self._left_rest_since[name] = None
            if name in RIGHT_STICK_AXES:
                self._right_history[name].clear()
                self._right_rest_since[name] = None
        self._last_poll = None
        return dict(self.centers)

    def _detect_triggers(self) -> None:
        self._trigger_signed = {}
        for name in self.profile.trigger_axes:
            index = self.profile.axes.get(name)
            if index is None:
                continue
            resting = float(self._joy.get_axis(index))
            self._trigger_signed[name] = resting < -0.5

    def close(self) -> None:
        if self._pygame is not None:
            try:
                self._pygame.joystick.quit()
                self._pygame.quit()
            except Exception:  # noqa: BLE001 - shutdown must not raise
                pass
        self._pygame = None
        self._joy = None

    # -- reading ---------------------------------------------------------
    def poll(self) -> GamepadState:
        if self._joy is None:
            raise GamepadError("controller is not open")
        try:
            self._pygame.event.pump()
            now = time.monotonic()
            dt = (
                1.0 / 50.0
                if self._last_poll is None
                else max(0.001, min(0.2, now - self._last_poll))
            )
            self._last_poll = now
            alpha = 1.0 - math.exp(-dt / FILTER_TAU_S)

            axes: dict[str, float] = {}
            for name, index in self.profile.axes.items():
                raw = float(self._joy.get_axis(index))
                if name in LEFT_STICK_AXES:
                    # Left stick only: median-of-3 rejects single-sample
                    # spikes, a heavier low-pass smooths the noisy centre,
                    # and a wide rest band re-learns quickly and snaps to
                    # zero. The teleop applies the lower gain curve.
                    history = self._left_history[name]
                    history.append(raw)
                    ordered = sorted(history)
                    sample = ordered[len(ordered) // 2]
                    left_alpha = 1.0 - math.exp(-dt / LEFT_FILTER_TAU_S)
                    prev = self._filtered.get(name, sample)
                    filtered = prev + left_alpha * (sample - prev)
                    self._filtered[name] = filtered
                    center = self.centers.get(name, 0.0)
                    value = center_axis(filtered, center)
                    if abs(value) < LEFT_CENTER_BAND:
                        center_alpha = 1.0 - math.exp(-dt / LEFT_CENTER_TAU_S)
                        center += (filtered - center) * center_alpha
                        self.centers[name] = max(-0.45, min(0.45, center))
                        rest_since = self._left_rest_since.get(name)
                        if rest_since is None:
                            self._left_rest_since[name] = now
                        elif now - rest_since >= LEFT_REST_SNAP_S:
                            self.centers[name] = max(
                                -0.45, min(0.45, filtered)
                            )
                        value = 0.0
                    else:
                        self._left_rest_since[name] = None
                    axes[name] = value
                elif name in RIGHT_STICK_AXES:
                    # Right stick: same spike rejection and rest snap, but a
                    # faster centre and a smaller band so J3/J4 stay responsive.
                    history = self._right_history[name]
                    history.append(raw)
                    ordered = sorted(history)
                    sample = ordered[len(ordered) // 2]
                    right_alpha = 1.0 - math.exp(-dt / RIGHT_FILTER_TAU_S)
                    prev = self._filtered.get(name, sample)
                    filtered = prev + right_alpha * (sample - prev)
                    self._filtered[name] = filtered
                    center = self.centers.get(name, 0.0)
                    value = center_axis(filtered, center)
                    if abs(value) < RIGHT_CENTER_BAND:
                        center_alpha = 1.0 - math.exp(-dt / RIGHT_CENTER_TAU_S)
                        center += (filtered - center) * center_alpha
                        self.centers[name] = max(-0.45, min(0.45, center))
                        rest_since = self._right_rest_since.get(name)
                        if rest_since is None:
                            self._right_rest_since[name] = now
                        elif now - rest_since >= RIGHT_REST_SNAP_S:
                            self.centers[name] = max(
                                -0.45, min(0.45, filtered)
                            )
                        value = 0.0
                    else:
                        self._right_rest_since[name] = None
                    axes[name] = value
                elif name in STICK_AXES:
                    # 1) low-pass the raw axis, 2) remove the calibrated centre,
                    # 3) while inside the rest band, slowly re-learn the centre
                    #    and snap the command to zero. This kills both steady
                    #    offset drift and high-frequency stick noise.
                    prev = self._filtered.get(name, raw)
                    filtered = prev + alpha * (raw - prev)
                    self._filtered[name] = filtered
                    center = self.centers.get(name, 0.0)
                    value = center_axis(filtered, center)
                    if abs(value) < CENTER_BAND:
                        center_alpha = 1.0 - math.exp(-dt / CENTER_TAU_S)
                        center += (filtered - center) * center_alpha
                        self.centers[name] = max(-0.45, min(0.45, center))
                        value = 0.0
                    axes[name] = value
                elif name in self.profile.trigger_axes:
                    prev = self._filtered.get(name, raw)
                    filtered = prev + alpha * (raw - prev)
                    self._filtered[name] = filtered
                    rest = self.trigger_rest.get(
                        name, -1.0 if self._trigger_signed.get(name) else 0.0
                    )
                    value = (filtered - rest) / max(1e-3, 1.0 - rest)
                    value = min(1.0, max(0.0, value))
                    axes[name] = 0.0 if value < TRIGGER_DEADZONE else value
                else:
                    axes[name] = min(1.0, max(-1.0, raw))

            raw_buttons = {
                name: bool(self._joy.get_button(index))
                for name, index in self.profile.buttons.items()
                if 0 <= index < self._joy.get_numbuttons()
            }
            buttons: dict[str, bool] = {}
            for name, raw in raw_buttons.items():
                prev = self._button_state.get(name, raw)
                if raw == prev:
                    self._button_since.pop(name, None)
                    buttons[name] = prev
                    continue
                since = self._button_since.setdefault(name, now)
                if now - since >= BUTTON_DEBOUNCE_S:
                    self._button_state[name] = raw
                    self._button_since.pop(name, None)
                    buttons[name] = raw
                else:
                    buttons[name] = prev
        except Exception as exc:  # noqa: BLE001 - SDL errors mean the pad is gone
            raise GamepadError(f"controller read failed: {exc}") from exc
        return GamepadState(axes=axes, buttons=buttons, connected=True, name=self.name)

    # -- diagnostics -----------------------------------------------------
    def monitor(self, seconds: float = 15.0, interval: float = 0.1) -> None:
        """Print raw values so the mapping can be verified on the real pad."""
        deadline = time.monotonic() + seconds
        centers = " ".join(f"{k}c={v:+.2f}" for k, v in self.centers.items())
        print(f"monitoring '{self.name}' for {seconds:g}s (Ctrl+C to stop)")
        if centers:
            print(f"centers: {centers}")
        while time.monotonic() < deadline:
            state = self.poll()
            axes = " ".join(f"{k}={v:+.2f}" for k, v in state.axes.items())
            pressed = ",".join(k for k, v in state.buttons.items() if v) or "-"
            print(f"\r{axes}  [{pressed}]".ljust(140), end="", flush=True)
            time.sleep(interval)
        print()


def list_controllers() -> list[dict[str, Any]]:
    pygame = _init_pygame()
    found: list[dict[str, Any]] = []
    for index in range(pygame.joystick.get_count()):
        joy = pygame.joystick.Joystick(index)
        joy.init()
        found.append(
            {
                "index": index,
                "name": joy.get_name(),
                "guid": joy.get_guid(),
                "axes": joy.get_numaxes(),
                "buttons": joy.get_numbuttons(),
                "hats": joy.get_numhats(),
            }
        )
    return found
