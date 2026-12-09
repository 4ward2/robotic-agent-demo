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
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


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
FILTER_TAU_S = 0.05       # low-pass time constant for sticks/triggers (~20 Hz)
CENTER_TAU_S = 2.0        # how slowly the resting centre is re-learned
CENTER_BAND = 0.15        # snap to zero and re-centre inside this band
TRIGGER_DEADZONE = 0.05   # ignore trigger rest noise
BUTTON_DEBOUNCE_S = 0.03  # 1-2 control frames at 50 Hz
CALIBRATION_SECONDS = 0.6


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
    # The SDL HIDAPI Switch driver fails on this bench with "Couldn't load
    # stick calibration"; the classic path plus the SDL game-controller
    # mapping exposes the same standard axes/buttons.
    os.environ.setdefault("SDL_JOYSTICK_HIDAPI", "0")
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


class _SdlControllerJoystick:
    """Expose ``pygame._sdl2.controller.Controller`` as a pygame joystick.

    SDL's game-controller mapping normalises the pad to the standard layout
    (A/B/X/Y = 0..3, back 4, guide 5, start 6, sticks 7/8, shoulders 9/10,
    D-pad 11..14, left/right axes 0..3, triggers 4/5), which is exactly the
    ``SWITCH_PRO`` profile.  This keeps the teleop unchanged while bypassing
    the broken HIDAPI Switch calibration read.
    """

    def __init__(self, controller: Any) -> None:
        self._c = controller

    def init(self) -> None:
        self._c.init()

    def get_name(self) -> str:
        return str(self._c.name)

    def get_guid(self) -> str:
        try:
            mapping = self._c.get_mapping()
        except Exception:  # noqa: BLE001 - old pygame-ce
            return "sdl-controller"
        import hashlib  # noqa: PLC0415

        return "sdl-" + hashlib.sha1(
            json.dumps(mapping, sort_keys=True).encode("utf-8")
        ).hexdigest()[:16]

    def get_numaxes(self) -> int:
        return 6

    def get_numbuttons(self) -> int:
        return 16

    def get_numhats(self) -> int:
        return 0

    def get_axis(self, index: int) -> float:
        if 0 <= int(index) < 6:
            try:
                return float(self._c.get_axis(int(index)))
            except Exception:  # noqa: BLE001 - invalid logical axis
                return 0.0
        return 0.0

    def get_button(self, index: int) -> bool:
        if 0 <= int(index) < 16:
            try:
                return bool(self._c.get_button(int(index)))
            except Exception:  # noqa: BLE001 - invalid logical button
                return False
        return False

    def get_hat(self, index: int) -> tuple[int, int]:
        return (0, 0)


def _open_controller(index: int) -> Any:
    """Open the SDL game-controller backend, falling back to pygame.joystick."""
    try:
        from pygame._sdl2 import controller as sdl_controller  # noqa: PLC0415

        sdl_controller.init()
        ctrl = sdl_controller.Controller(int(index))
        ctrl.init()
        return _SdlControllerJoystick(ctrl), sdl_controller
    except Exception:  # noqa: BLE001 - old pygame without _sdl2
        pygame = _init_pygame()
        joy = pygame.joystick.Joystick(int(index))
        joy.init()
        return joy, None


def _controller_count() -> tuple[int, Any]:
    try:
        from pygame._sdl2 import controller as sdl_controller  # noqa: PLC0415

        sdl_controller.init()
        return int(sdl_controller.get_count()), sdl_controller
    except Exception:  # noqa: BLE001
        pygame = _init_pygame()
        return int(pygame.joystick.get_count()), None


class Gamepad:
    def __init__(self, device_index: int = 0, profile: GamepadProfile | None = None) -> None:
        self.device_index = int(device_index)
        self.profile = profile or SWITCH_PRO
        self._pygame: Any = None
        self._joy: Any = None
        self.name: str = ""
        self.guid: str = ""
        self._trigger_signed: dict[str, bool] = {}
        self.centers: dict[str, float] = {}
        self.trigger_rest: dict[str, float] = {}
        self._filtered: dict[str, float] = {}
        self._last_poll: float | None = None
        self._button_state: dict[str, bool] = {}
        self._button_since: dict[str, float] = {}
        self.name = ""

    # -- lifecycle -------------------------------------------------------
    def open(self) -> str:
        pygame = _init_pygame()
        count, _backend = _controller_count()
        if count == 0:
            raise GamepadError("no controller found; connect the pad and press a button")
        index = self.device_index if 0 <= self.device_index < count else 0
        joy, _backend = _open_controller(index)
        self._pygame = pygame
        self._joy = joy
        self.name = joy.get_name()
        try:
            self.guid = str(joy.get_guid())
        except Exception:  # noqa: BLE001 - older pygame has no GUID
            self.guid = ""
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

    def raw_stick_axes(self) -> dict[str, float]:
        """Current raw stick values, before centre subtraction/deadzone."""
        if self._joy is None:
            return {}
        values: dict[str, float] = {}
        for name in STICK_AXES:
            index = self.profile.axes.get(name)
            if index is not None:
                values[name] = float(self._joy.get_axis(index))
        return values

    def sample_rest(self, duration: float = 2.5) -> dict[str, Any]:
        """Sample raw stick/trigger medians and stability over a rest window.

        Uses raw ``get_axis`` values, not the reader's clamped command centres,
        so a persistent hardware offset is preserved for the learned baseline.
        """
        if self._joy is None:
            raise GamepadError("controller is not open")
        names = list(STICK_AXES) + [
            name for name in self.profile.trigger_axes if name in self.profile.axes
        ]
        samples: dict[str, list[float]] = {name: [] for name in names}
        buttons: set[str] = set()
        deadline = time.monotonic() + max(0.5, float(duration))
        while time.monotonic() < deadline:
            try:
                self._pygame.event.pump()
            except Exception:  # noqa: BLE001
                break
            for name in names:
                index = self.profile.axes.get(name)
                if index is not None:
                    samples[name].append(float(self._joy.get_axis(index)))
            for name, index in self.profile.buttons.items():
                if 0 <= index < self._joy.get_numbuttons() and self._joy.get_button(index):
                    buttons.add(name)
            time.sleep(0.01)
        centers: dict[str, float] = {}
        triggers: dict[str, float] = {}
        spread: dict[str, float] = {}
        for name, values in samples.items():
            if not values:
                continue
            ordered = sorted(values)
            median = ordered[len(ordered) // 2]
            if name in STICK_AXES:
                centers[name] = median
            else:
                triggers[name] = median
            spread[name] = max(abs(value - median) for value in values)
        return {
            "centers": centers,
            "triggers": triggers,
            "spread": spread,
            "buttons": sorted(buttons),
            "samples": len(next(iter(samples.values()), [])),
            "duration": max(0.0, float(duration)),
        }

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
                if name in STICK_AXES:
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
    count, _backend = _controller_count()
    for index in range(count):
        joy, _backend = _open_controller(index)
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
