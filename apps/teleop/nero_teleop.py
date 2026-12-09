#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NERO 7-axis arm: gamepad teleoperation over CAN (J1..J6, J7 held).

  - controls J1..J6 over CAN with a velocity integrator (soft limits, lead cap)
  - holds J7 at its measured angle unless the D-pad J7 goto is used
  - reads the gamepad through gamepad.py (pygame / SDL)

Mapping (Switch Pro layout; see docs/teleop.md):
  Left stick X/Y    J1 left/right / J2 forward/back
  Right stick Y/X   J3 forward/back / J4 left/right
  D-pad             fine J1/J2
  X/B               fine J3 forward/back
  Y/A               fine J4 left/right
  ZL/ZR             J5 -/+
  L/R               J6 -/+
  Capture           enable/disable latch (execute mode auto-enables after checks)
  L3                soft stop
  +/-               speed level
  Home              J2/J4/J6 to zero, keep J1/J3/J5, J7 untouched

Run ``python nero_teleop.py --mock --dry-run`` first: no CAN, no motion.

Hardware access goes through ``robot_agent.arm.nero_can`` (AgileX pyAgxArm
over CAN).  In --execute mode this process is the single CAN owner and also
serves the arm broker (JSON lines on RA_BROKER_HOST:RA_BROKER_PORT), so MCP
tools, the browser UI and scripts can share the bus with the gamepad.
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
from typing import Any

try:
    import msvcrt
except ImportError:  # non-Windows fallback
    msvcrt = None

sys.path.insert(0, str(Path(__file__).resolve().parent))
import _paths  # noqa: E402,F401  (puts the repo root on sys.path)
from gamepad import Gamepad, GamepadError, SWITCH_PRO, GamepadState  # noqa: E402
import gamepad_rest  # noqa: E402
from record_hook import RecordController  # noqa: E402
from robot_agent import config  # noqa: E402
from robot_agent.arm.nero_can import NeroArm, MockNeroArm  # noqa: E402
from robot_agent.arm.safety import Integrator6  # noqa: E402
from robot_agent.broker.server import NeroBroker  # noqa: E402

GAMEPAD_IGNORE_FLAG = config.data_dir() / "ignore-gamepad"


def gamepad_ignored() -> bool:
    """Disable all gamepad input (drift-safe) when the flag file/env is set."""
    if os.environ.get("NERO_IGNORE_GAMEPAD", "").strip() == "1":
        return True
    try:
        return GAMEPAD_IGNORE_FLAG.is_file()
    except OSError:
        return False

# Joint limits, integrator and speed constants are shared with the driver and
# the headless broker so every owner of the arm applies the same clamps.
from robot_agent.arm.nero_can import (  # noqa: E402
    CTRL,
    GOTO_SCALE,
    J7_ACCEL_SCALE,
    J7_MAX_VEL_DEG_S,
    J7_REBOUND_INSET_DEG,
    J7_REBOUND_ZONE_DEG,
    JOINTS,
    MAX_LEAD_DEG,
    MAX_LOOP_JUMP_DEG,
    MAX_VEL_DEG_S,
    NERO_LIMITS_DEG,
    SPEED_LEVELS,
    TRACK_EPS_DEG,
    TRACK_STALL_S,
)

DEADZONE = 0.12
EXPO = 0.30
DPAD_FINE_SCALE = 0.25
BUTTON_FINE_SCALE = 0.25
# Runaway/lean guards.  Raw stick rail values are used: a re-plugged pad can
# rest/rail at -1.0 even after the reader has learned a new centre.
STICK_RAIL = float(os.environ.get("NERO_STICK_RAIL", "0.88"))
# A deliberate full-stick hold is normal; only a rail that stops producing
# arm motion is a runaway.  The timer resets while q is still moving.
STICK_RAIL_S = float(os.environ.get("NERO_STICK_RAIL_S", "5.0"))
STICK_NEUTRAL_S = float(os.environ.get("NERO_STICK_NEUTRAL_S", "0.5"))
J2_BACKWARD_LIMIT = float(os.environ.get("NERO_J2_BACKWARD_LIMIT", "-8.0"))
J4_LEAN_LIMIT = float(os.environ.get("NERO_J4_LEAN_LIMIT", "10.0"))

# Gamepad input conditioning lives in the control loop, not only in
# gamepad.py. The shared reader has been replaced by older package copies on
# this bench more than once; keeping the filter here guarantees that a stale
# gamepad.py cannot reintroduce stick creep, trigger rest noise or button
# bounce. These constants mirror the validated reader conditioning.
STICK_AXES = ("left_x", "left_y", "right_x", "right_y")
INPUT_FILTER_TAU_S = 0.05       # low-pass time constant for sticks/triggers
INPUT_CENTER_TAU_S = 2.0        # slow re-learn of the residual stick centre
INPUT_CENTER_BAND = 0.15        # snap to zero and re-centre inside this band
INPUT_TRIGGER_DEADZONE = 0.05   # ignore trigger rest noise
INPUT_BUTTON_DEBOUNCE_S = 0.03  # 1-2 control frames at 50 Hz

# The left stick on this bench drifts and produces spikes. It gets its own,
# deliberately less sensitive path: median-of-3 + heavier low-pass, a wider
# rest band with a fast re-centre, and a lower command gain. Right stick,
# triggers and buttons keep the normal conditioning.
LEFT_STICK_AXES = ("left_x", "left_y")
LEFT_FILTER_TAU_S = 0.08
LEFT_CENTER_TAU_S = 0.60
LEFT_CENTER_BAND = 0.30
LEFT_REST_SNAP_S = 0.35
LEFT_DEADZONE = 0.32
LEFT_EXPO = 0.40
LEFT_GAIN = 0.50

# Compact pose for the right-rail fast path.  The teleop is the only writer;
# UIs read the tiny atomic JSON file.  30 Hz keeps the display age low
# while staying well inside the "20-30 Hz" contract.
POSE_INTERVAL_S = 1.0 / 30.0
STATE_LOG_INTERVAL_S = 0.25   # full state rows stay at 4 Hz for recording


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else hi if value > hi else value


def process_alive(pid: int | None) -> bool:
    """Whether a local process is still alive (parent watchdog, no psutil)."""
    if not isinstance(pid, int) or pid <= 0:
        return True
    if os.name == "nt":
        import ctypes
        from ctypes import wintypes

        synchronize = 0x00100000
        wait_object_0 = 0x00000000
        wait_timeout = 0x00000102
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel32.OpenProcess.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.DWORD]
        kernel32.OpenProcess.restype = wintypes.HANDLE
        kernel32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
        kernel32.WaitForSingleObject.restype = wintypes.DWORD
        kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
        kernel32.CloseHandle.restype = wintypes.BOOL
        handle = kernel32.OpenProcess(synchronize, False, int(pid))
        if not handle:
            # Access denied is conservatively "alive"; a gone PID is not.
            return ctypes.get_last_error() not in (87, 1168)
        try:
            result = kernel32.WaitForSingleObject(handle, 0)
            return result == wait_timeout
        finally:
            kernel32.CloseHandle(handle)
    try:
        os.kill(int(pid), 0)
    except OSError:
        return False
    return True


def center_axis(value: float, center: float) -> float:
    """Remove a resting offset and rescale the remaining travel to [-1, 1]."""
    span = max(1e-3, 1.0 - abs(center))
    return max(-1.0, min(1.0, (value - center) / span))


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


def fmt_deg(values: list[float] | None) -> str:
    if not values:
        return "J1=  ?    J2=  ?    J3=  ?    J4=  ?    J5=  ?    J6=  ?    J7=  ?"
    labels = " ".join(f"J{i + 1}={v:7.2f}" for i, v in enumerate(values[:7]))
    return labels


def load_semantic_map(path: str) -> dict | None:
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        print(f"语义映射读取失败: {type(exc).__name__}: {exc}")
        return None
    directions = data.get("directions")
    if not isinstance(directions, dict):
        print("语义映射缺少 directions")
        return None
    clean: dict[str, list[float]] = {}
    for name, entry in directions.items():
        raw = entry.get("joints") if isinstance(entry, dict) else entry
        if not isinstance(raw, list) or len(raw) != CTRL:
            print(f"语义方向 {name} 不是 6 轴")
            continue
        values = [float(x) for x in raw]
        peak = max((abs(x) for x in values), default=0.0)
        if peak <= 1e-6:
            continue
        clean[str(name)] = [x / peak for x in values]
    if not clean:
        print("语义映射没有有效方向")
        return None
    data["directions"] = clean
    return data


def default_pose_path() -> Path:
    raw = os.environ.get("ARM_POSE", "").strip()
    if raw:
        return Path(raw)
    return config.data_dir() / "arm-pose.json"


class PoseFile:
    """Atomic compact pose for the UI, throttled away from the 50 Hz loop.

    Writes are best-effort: a busy or locked destination must never stop the
    control loop.  Readers treat the file as read-only and mark it stale.
    """

    def __init__(self, path: Path):
        self.path = path
        self.seq = 0
        self.last_write = 0.0
        self._tmp = path.with_name(path.name + ".tmp")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
        except OSError:
            pass

    def write(
        self,
        q_deg: list[float],
        *,
        gripper: float | None,
        armed: bool,
        execute: bool,
        mock: bool,
        mode: str,
    ) -> None:
        now = time.monotonic()
        if now - self.last_write < POSE_INTERVAL_S:
            return
        self.last_write = now
        self.seq += 1
        record = {
            "ts": time.time(),
            "seq": self.seq,
            "q_deg": [round(float(value), 3) for value in q_deg[:JOINTS]],
            "gripper": None if gripper is None else round(float(gripper), 4),
            "armed": bool(armed),
            "execute": bool(execute),
            "mock": bool(mock),
            "mode": mode,
        }
        try:
            self._tmp.write_text(
                json.dumps(record, separators=(",", ":")), encoding="utf-8"
            )
            os.replace(self._tmp, self.path)
        except OSError:
            # A single missed frame is invisible at 30 Hz; retry next tick.
            pass


class Jsonl:
    def __init__(self, log_dir: str):
        self.dir = Path(log_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / f"nero-{time.strftime('%Y%m%d-%H%M%S')}.jsonl"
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


class VelocityWindow:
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
            return [0.0] * CTRL
        count = len(self.samples)
        total = 0.0
        acc = [0.0] * CTRL
        for index, (_t, velocity) in enumerate(self.samples):
            weight = 0.5 + (index / max(1, count - 1))
            total += weight
            for i in range(CTRL):
                acc[i] += velocity[i] * weight
        return [value / total for value in acc]


class App:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.log = Jsonl(args.log_dir)
        self.pose = PoseFile(
            Path(args.pose_file) if getattr(args, "pose_file", "") else default_pose_path()
        )
        self.arm = None
        self.gamepad = None
        self.startup_center_warnings: list[str] = []
        self.parent_pid = int(getattr(args, "parent_pid", 0) or 0)
        self.last_parent_check = 0.0
        self.controller_guid = ""
        self.rest_baseline: dict | None = None
        self.probe_centers: dict | None = None
        raw_probe = getattr(args, "probe_centers", "") or ""
        if raw_probe:
            try:
                value = json.loads(raw_probe)
                self.probe_centers = value if isinstance(value, dict) else None
            except Exception:  # noqa: BLE001 - bad optional hint is not fatal
                self.probe_centers = None
        # Input conditioner state. Seeded from the reader's calibrated centres
        # in open_gamepad(), then updated from raw axes in read_gamepad().
        self._input_filtered: dict[str, float] = {}
        self._input_centers: dict[str, float] = {}
        self._input_trigger_rest: dict[str, float] = {}
        self._input_last_poll: float | None = None
        self._input_button_state: dict[str, bool] = {}
        self._input_button_since: dict[str, float] = {}
        self._input_left_centers: dict[str, float] = {}
        self._input_left_history: dict[str, deque[float]] = {
            name: deque(maxlen=3) for name in LEFT_STICK_AXES
        }
        self._input_left_rest_since: dict[str, float | None] = {
            name: None for name in LEFT_STICK_AXES
        }
        self.stick_rail = float(getattr(args, "stick_rail", STICK_RAIL))
        self.stick_rail_s = float(getattr(args, "stick_rail_s", STICK_RAIL_S))
        self.stick_neutral_s = float(
            getattr(args, "stick_neutral_s", STICK_NEUTRAL_S)
        )
        self.j2_backward_limit = float(
            getattr(args, "j2_backward_limit", J2_BACKWARD_LIMIT)
        )
        self.j4_lean_limit = float(getattr(args, "j4_lean_limit", J4_LEAN_LIMIT))
        self.last_raw_axes: dict[str, float] = {}
        self.stick_rail_since: dict[str, float | None] = {
            name: None for name in STICK_AXES
        }
        self.stick_rail_q: dict[str, list[float] | None] = {
            name: None for name in STICK_AXES
        }
        self.neutral_since: float | None = None
        self.last_safe_target: list[float] | None = None
        self.integrator = Integrator6()
        self.window = VelocityWindow(args.window_ms)
        self.stop_ramp_until = 0.0
        self.armed = False
        self.motion_ready = False
        self.gripper_target: float | None = None
        self.gripper_last_log = 0.0
        self.gripper_warned = False
        self.gripper_mode = "idle"          # idle | closing | tightening | opening | holding
        self.gripper_deadline = 0.0
        self.gripper_started = 0.0
        self.gripper_force = 0.0
        self.gripper_last_width: float | None = None
        self.gripper_last_status: dict | None = None
        self.gripper_last_update = 0.0
        self.last_gripper_press = {"lstick": 0.0, "rstick": 0.0}
        self.double_click_s = 0.35
        self.pregrasp_pending = False
        self.pregrasp_deadline = 0.0
        self.track_ref: list[float | None] = [None] * CTRL
        self.track_since = [0.0] * CTRL
        self.recover_pending = False
        self.recover_events = 0
        self.speed_level = int(clamp(args.speed_level, 0, len(SPEED_LEVELS) - 1))
        self.signs = [float(x) for x in args.signs.split(",")]
        if len(self.signs) != CTRL:
            raise ValueError("--signs 需要 6 个逗号分隔的 +1/-1")
        self.prev: dict[str, bool] = {}
        self.running = True
        self.switch_since: float | None = None
        self.switch_requested = False
        self.recenter_since: float | None = None
        self.recenter_latched = False
        self.j7_target: float | None = None
        self.j7_velocity = 0.0
        self.j7_goto: float | None = None
        self.j7_goto_fast = False
        self.j7_limit: tuple[float, float] = NERO_LIMITS_DEG[-1]
        self.sweep_pitch_joint = 0
        self.sweep_pitch_amplitude = 0.0
        self.sweep_pitch_period = 3.0
        self.sweep_pitch_base = 0.0
        self.sweep_pitch_t0 = 0.0
        self.sweep_pitch_active = False
        self.j7_sign = float(args.j7_sign)
        self.j7_rebound_latched = 0
        self.semantic = (
            load_semantic_map(args.semantic_map) if args.semantic_map else None
        )
        self.teach_mode = bool(args.teach_semantic)
        self.teach_path = Path(args.teach_semantic) if args.teach_semantic else None
        self.teach_samples: deque[tuple[float, tuple[float, ...]]] = deque(maxlen=200)
        self.teach_map: dict = {"version": 1, "directions": {}}
        if self.teach_path is not None and self.teach_path.exists():
            try:
                existing = json.loads(self.teach_path.read_text(encoding="utf-8"))
                if isinstance(existing.get("directions"), dict):
                    self.teach_map = existing
            except Exception:  # noqa: BLE001
                pass
        self.prev_q: list[float] | None = None
        self.tty = sys.stdout.isatty()
        self.last_log = 0.0
        self.last_console = 0.0
        self.last_state_log = 0.0
        self.last_hud = 0.0
        self.last_cmd_send = 0.0
        self.last_stop_check = 0.0
        # File-based recording hook (control/status JSON under RA_DATA_DIR).  It is always
        # constructed and publishes an idle status, even when the UI never
        # arms it; the hook never opens CAN or the controller.
        mode_label = "mock" if args.mock else ("execute" if args.execute else "dry-run")
        self.mode_label = mode_label
        self.record = RecordController(
            control_path=getattr(args, "record_control", "") or None,
            record_dir=getattr(args, "record_dir", "") or None,
            status_path=getattr(args, "record_status", "") or None,
            execution=mode_label,
        )
        self.last_record_grip = 0.0
        self.broker: NeroBroker | None = None
        self.broker_goto_owner: str | None = None
        self.broker_gripper_until = 0.0
        self.broker_playback_until = 0.0
        self.broker_playback_hold_until = 0.0
        self.broker_last_command: dict | None = None
        self.broker_last_status: dict | None = None
        self.broker_last_q: list[float] | None = None
        self.stop_file = (
            Path(self.args.stop_file)
            if getattr(self.args, "stop_file", None)
            else config.data_dir() / "STOP"
        )
        # None = not tried yet; True = move_js works; False = fell back to move_j
        self.servo_ok: bool | None = None if args.mode != "planned" else False
        self.home = [float(x) for x in args.home.split(",")]
        if len(self.home) != CTRL:
            raise ValueError("--home 需要 6 个逗号分隔的角度")

    def emit(self, text: str) -> None:
        if self.tty:
            sys.stdout.write("\r\x1b[2K" + text + "\n")
        else:
            print(text, flush=True)
        self.log.log("message", text=text)

    def edge(self, state: GamepadState, name: str) -> bool:
        now = state.pressed(name)
        was = self.prev.get(name, False)
        self.prev[name] = now
        return now and not was

    def _record_event(self, event: str | None, now: float) -> None:
        if not event:
            return
        record = self.record
        messages = {
            "record_arm": "录制已就绪：Capture 短按开始/暂停，长按 1 秒停止；L+R 急停",
            "record_disarm": "录制已解除：Capture 恢复电子急停",
            "record_start": "录制开始",
            "record_pause": "录制暂停",
            "record_resume": "录制继续",
            "record_stop": "录制停止并写入原始文件",
        }
        text = messages.get(event, event)
        self.emit(text)
        self.log.log(
            event,
            state=record.state,
            armed=record.recording_armed,
            estop_combo=record.estop_combo,
            sample_count=record.sample_count,
            raw_path=str(record.raw_path) if record.raw_path else None,
            now=round(now, 3),
        )

    def _estop_and_exit(
        self,
        now: float,
        *,
        reason: str,
        button: str | None = None,
        combo: str | None = None,
        state: GamepadState | None = None,
    ) -> None:
        """Finalize any recording, apply the e-stop and leave the loop."""
        self.record.stop_for_estop(now)
        self.running = False
        self.armed = False
        self.log.log(
            "estop_input",
            button=button,
            sdl_button=SWITCH_PRO.buttons.get(button) if button else None,
            combo=combo or self.record.estop_combo,
            gamepad=state.to_dict() if state is not None else None,
            execute=self.args.execute,
            record_state=self.record.state,
        )
        try:
            if self.args.execute or self.args.mock:
                self.arm.estop()
        except Exception as exc:  # noqa: BLE001
            self.emit(f"E-STOP 调用失败: {exc}")
        self.emit(f"E-STOP：{reason}，退出手柄直控")
        self.log.log("estop", reason=reason)

    def motion_inputs_neutral(self, state: GamepadState) -> bool:
        return not any(
            abs(state.axis(axis)) > DEADZONE
            for axis in ("left_x", "left_y", "right_x", "right_y", "zl", "zr")
        ) and not any(
            state.pressed(button)
            for button in ("left", "right", "up", "down", "x", "b", "y", "a",
                           "l", "r", "guide", "rstick", "lstick", "capture")
        )

    def open_gamepad(self):
        try:
            gamepad = Gamepad(profile=SWITCH_PRO)
            name = gamepad.open()
        except GamepadError as exc:
            print(f"手柄错误: {exc}")
            return None
        print(f"手柄: {name}")
        try:
            import gamepad as gp

            self.log.log(
                "gamepad_module",
                path=gp.__file__,
                filter_tau_s=getattr(gp, "FILTER_TAU_S", None),
                center_band=getattr(gp, "CENTER_BAND", None),
                button_debounce_s=getattr(gp, "BUTTON_DEBOUNCE_S", None),
            )
        except Exception:  # noqa: BLE001
            pass
        self.controller_guid = getattr(gamepad, "guid", "") or ""
        # Absolute zero is informational only: this pad legitimately rests at
        # -0.29 on right_y.  Execute safety uses the learned per-controller
        # baseline below, not a wider absolute deadzone.
        absolute_warnings = list(gamepad.center_warnings())
        for warning in absolute_warnings:
            print(f"摇杆中位: {warning} (硬件偏移；以学习基线为准)")
        if self.args.learn_rest:
            sample = gamepad.sample_rest(2.5)
            prior = gamepad_rest.get_baseline(name, self.controller_guid)
            check = gamepad_rest.evaluate_calibration(
                centers=sample["centers"],
                spread=sample["spread"],
                buttons=sample["buttons"],
                prior=prior,
                force=bool(getattr(self.args, "force_rest", False)),
            )
            if not check.get("ok"):
                self._add_center_warning(
                    f"rest calibration refused: {check.get('reason')}"
                )
                self.log.log("rest_calibration_refused", reason=check.get("reason"))
            else:
                saved = gamepad_rest.save_baseline(
                    name=name,
                    guid=self.controller_guid,
                    centers=sample["centers"],
                    triggers=sample["triggers"],
                    spread=sample["spread"],
                    samples=sample["samples"],
                    source="teleop-cli",
                )
                if saved is None:
                    self._add_center_warning(
                        f"rest calibration could not write {gamepad_rest.rest_path()}"
                    )
                else:
                    print(
                        "rest baseline saved: "
                        f"{gamepad_rest.rest_path()} "
                        f"centers={saved.get('centers')}"
                    )
                    self.log.log(
                        "rest_baseline_saved",
                        key=saved.get("key"),
                        centers=saved.get("centers"),
                        source=saved.get("source"),
                    )
        self.rest_baseline = gamepad_rest.get_baseline(
            name, self.controller_guid
        )
        for axis, value in (gamepad.raw_stick_axes() or {}).items():
            if abs(float(value)) >= self.stick_rail:
                self._add_center_warning(
                    f"stick at rail at start: {axis}={float(value):+.3f} "
                    f"(rail {self.stick_rail:.2f}); refusing execute"
                )
        self._append_rest_warnings(
            dict(getattr(gamepad, "centers", {}) or {}),
            dict(getattr(gamepad, "trigger_rest", {}) or {}),
            phase="open",
        )
        self.gamepad = gamepad
        # Seed the inline conditioner from the reader's startup calibration so
        # the first control frame does not jump. If the reader is an older copy
        # without trigger_rest, read_gamepad() learns it on the first frame.
        self._input_centers = dict(getattr(gamepad, "centers", {}) or {})
        self._input_filtered = dict(self._input_centers)
        self._input_trigger_rest = dict(getattr(gamepad, "trigger_rest", {}) or {})
        self._input_last_poll = None
        self._input_button_state.clear()
        self._input_button_since.clear()
        self._input_left_centers = {
            name: self._input_centers.get(name, 0.0) for name in LEFT_STICK_AXES
        }
        for name in LEFT_STICK_AXES:
            self._input_left_history[name].clear()
            self._input_left_rest_since[name] = None
        self.log.log(
            "gamepad_conditioning",
            source="control_loop",
            filter_tau_s=INPUT_FILTER_TAU_S,
            center_tau_s=INPUT_CENTER_TAU_S,
            center_band=INPUT_CENTER_BAND,
            trigger_deadzone=INPUT_TRIGGER_DEADZONE,
            button_debounce_s=INPUT_BUTTON_DEBOUNCE_S,
            left_filter_tau_s=LEFT_FILTER_TAU_S,
            left_center_tau_s=LEFT_CENTER_TAU_S,
            left_center_band=LEFT_CENTER_BAND,
            left_rest_snap_s=LEFT_REST_SNAP_S,
            left_deadzone=LEFT_DEADZONE,
            left_expo=LEFT_EXPO,
            left_gain=LEFT_GAIN,
        )
        # Bluetooth/USB re-enumeration often moves the resting centre after
        # the reader's first 0.6 s sample.  Let the pad settle, then re-learn
        # once more before control starts.  This is the reconnect case where
        # the old centre made the true rest look like a command.
        try:
            before = dict(gamepad.centers)
            time.sleep(0.6)
            settled = gamepad.recenter(1.0)
            if settled:
                self._sync_inline_centers(settled)
                drift = {
                    name: (before.get(name, 0.0), value)
                    for name, value in settled.items()
                    if abs(float(value) - float(before.get(name, 0.0))) > 0.12
                }
                if drift:
                    self.startup_center_warnings.append(
                        "stick moved during startup recenter: "
                        + ", ".join(
                            f"{name} {old:+.2f}->{new:+.2f}"
                            for name, (old, new) in drift.items()
                        )
                    )
                print(f"摇杆中位(重连后): {settled}")
                self.log.log("gamepad_recenter_on_open", centers=settled)
                self._append_rest_warnings(
                    dict(getattr(gamepad, "centers", {}) or {}),
                    dict(getattr(gamepad, "trigger_rest", {}) or {}),
                    phase="recenter",
                )
        except Exception as exc:  # noqa: BLE001
            self.log.log("gamepad_recenter_on_open_failed", error=str(exc))
        return gamepad

    def _add_center_warning(self, text: str) -> None:
        if text not in self.startup_center_warnings:
            self.startup_center_warnings.append(text)

    def _append_rest_warnings(
        self,
        centers: dict[str, float],
        triggers: dict[str, float],
        *,
        phase: str,
    ) -> None:
        """Compare this child's raw centers with the learned baseline/probe.

        ``phase`` distinguishes the initial open calibration from the 1 s
        recenter so the status reason is actionable.  Only execute mode gates;
        a dry-run must remain usable for bench diagnostics.
        """
        if not self.args.execute:
            return
        baseline = self.rest_baseline
        if not isinstance(baseline, dict) or not baseline.get("centers"):
            self._add_center_warning(
                f"rest calibration required for this controller ({phase}); "
                "run arm_gamepad_calibrate_rest or start(learn_rest=true)"
            )
            return
        cmp = gamepad_rest.compare_centers(centers, baseline.get("centers"))
        if not cmp["ok"]:
            self._add_center_warning(
                f"rest baseline is missing stick axes ({phase}): "
                + ",".join(cmp["missing"])
            )
            return
        if float(cmp["max_delta"]) > gamepad_rest.MATCH_TOL:
            self._add_center_warning(
                f"rest mismatch at {phase}: sticks differ from learned rest by "
                f"{cmp['max_delta']:.3f} (limit {gamepad_rest.MATCH_TOL:.3f}); "
                "release the sticks or recalibrate"
            )
        base_triggers = baseline.get("triggers") or {}
        trig_cmp = gamepad_rest.compare_centers(
            triggers, base_triggers, axes=gamepad_rest.TRIGGER_AXES
        )
        if (
            base_triggers
            and trig_cmp["ok"]
            and float(trig_cmp["max_delta"]) > gamepad_rest.TRIGGER_MATCH_TOL
        ):
            self._add_center_warning(
                f"rest mismatch at {phase}: triggers differ from learned rest by "
                f"{trig_cmp['max_delta']:.3f}"
            )
        if self.probe_centers:
            probe_cmp = gamepad_rest.compare_centers(centers, self.probe_centers)
            if probe_cmp["ok"] and float(probe_cmp["max_delta"]) > 0.05:
                self._add_center_warning(
                    f"probe/child mismatch at {phase}: centers differ by "
                    f"{probe_cmp['max_delta']:.3f}; keep the pad untouched and retry"
                )

    def _sync_inline_centers(self, centers: dict[str, float]) -> None:
        """Mirror a reader/gamepad recenter into the control-loop state."""
        for name in STICK_AXES:
            if name not in centers:
                continue
            value = float(centers[name])
            self._input_centers[name] = value
            self._input_filtered[name] = value
            if name in LEFT_STICK_AXES:
                self._input_left_centers[name] = value
                self._input_left_history[name].clear()
                self._input_left_rest_since[name] = None

    def read_gamepad(self) -> GamepadState:
        """Read raw SDL axes/buttons and apply the control-loop conditioner.

        ``gamepad.py`` still owns opening/closing SDL and the controller
        profile. It is deliberately not used for ``poll()`` here: the reader
        has been replaced by older package copies that lack the low-pass,
        centre-band and button-debounce code. Reading the raw joystick keeps
        this behaviour in the control code regardless of which reader copy is
        installed.
        """
        if gamepad_ignored():
            return GamepadState(
                axes={},
                buttons={},
                connected=True,
                name=getattr(self.gamepad, "name", "") or "ignored (drift)",
            )
        pad = self.gamepad
        if pad is None or getattr(pad, "_joy", None) is None:
            raise GamepadError("controller is not open")
        try:
            pad._pygame.event.pump()
            now = time.monotonic()
            dt = (
                1.0 / 50.0
                if self._input_last_poll is None
                else max(0.001, min(0.2, now - self._input_last_poll))
            )
            self._input_last_poll = now
            alpha = 1.0 - math.exp(-dt / INPUT_FILTER_TAU_S)

            axes: dict[str, float] = {}
            raw_sticks: dict[str, float] = {}
            for name, index in pad.profile.axes.items():
                raw = float(pad._joy.get_axis(index))
                if name in STICK_AXES:
                    raw_sticks[name] = raw
                if name in LEFT_STICK_AXES:
                    # Left stick only: median-of-3 rejects single-sample
                    # spikes, a heavier low-pass smooths the noisy centre,
                    # and while the stick is inside the wide rest band the
                    # centre re-learns quickly and snaps to zero.  The final
                    # command uses apply_left_axis() for the lower gain.
                    history = self._input_left_history[name]
                    history.append(raw)
                    ordered = sorted(history)
                    sample = ordered[len(ordered) // 2]
                    left_alpha = 1.0 - math.exp(-dt / LEFT_FILTER_TAU_S)
                    prev = self._input_filtered.get(name, sample)
                    filtered = prev + left_alpha * (sample - prev)
                    self._input_filtered[name] = filtered
                    center = self._input_left_centers.get(
                        name, getattr(pad, "centers", {}).get(name, 0.0)
                    )
                    value = center_axis(filtered, center)
                    if abs(value) < LEFT_CENTER_BAND:
                        center_alpha = 1.0 - math.exp(-dt / LEFT_CENTER_TAU_S)
                        center += (filtered - center) * center_alpha
                        self._input_left_centers[name] = max(-0.45, min(0.45, center))
                        rest_since = self._input_left_rest_since.get(name)
                        if rest_since is None:
                            self._input_left_rest_since[name] = now
                        elif now - rest_since >= LEFT_REST_SNAP_S:
                            self._input_left_centers[name] = max(
                                -0.45, min(0.45, filtered)
                            )
                        value = 0.0
                    else:
                        self._input_left_rest_since[name] = None
                    axes[name] = value
                elif name in STICK_AXES:
                    # 1) low-pass the raw axis, 2) remove the calibrated
                    # centre, 3) re-learn residual drift while inside the rest
                    # band and snap the command to zero.
                    prev = self._input_filtered.get(name, raw)
                    filtered = prev + alpha * (raw - prev)
                    self._input_filtered[name] = filtered
                    center = self._input_centers.get(
                        name, getattr(pad, "centers", {}).get(name, 0.0)
                    )
                    value = center_axis(filtered, center)
                    if abs(value) < INPUT_CENTER_BAND:
                        center_alpha = 1.0 - math.exp(-dt / INPUT_CENTER_TAU_S)
                        center += (filtered - center) * center_alpha
                        self._input_centers[name] = max(-0.45, min(0.45, center))
                        value = 0.0
                    axes[name] = value
                elif name in pad.profile.trigger_axes:
                    prev = self._input_filtered.get(name, raw)
                    filtered = prev + alpha * (raw - prev)
                    self._input_filtered[name] = filtered
                    if name not in self._input_trigger_rest:
                        # Startup requires a neutral pad, so the first trigger
                        # sample is its rest value. Handles both signed (-1)
                        # and unsigned (0) SDL trigger axes.
                        self._input_trigger_rest[name] = filtered
                    rest = self._input_trigger_rest[name]
                    value = (filtered - rest) / max(1e-3, 1.0 - rest)
                    value = min(1.0, max(0.0, value))
                    axes[name] = 0.0 if value < INPUT_TRIGGER_DEADZONE else value
                else:
                    axes[name] = min(1.0, max(-1.0, raw))

            raw_buttons = {
                name: bool(pad._joy.get_button(index))
                for name, index in pad.profile.buttons.items()
                if 0 <= index < pad._joy.get_numbuttons()
            }
            buttons: dict[str, bool] = {}
            for name, raw in raw_buttons.items():
                if name not in self._input_button_state:
                    # First observation is the baseline; only later changes
                    # have to survive the debounce window.
                    self._input_button_state[name] = raw
                    buttons[name] = raw
                    continue
                prev = self._input_button_state[name]
                if raw == prev:
                    self._input_button_since.pop(name, None)
                    buttons[name] = prev
                    continue
                since = self._input_button_since.setdefault(name, now)
                if now - since >= INPUT_BUTTON_DEBOUNCE_S:
                    self._input_button_state[name] = raw
                    self._input_button_since.pop(name, None)
                    buttons[name] = raw
                else:
                    buttons[name] = prev
        except GamepadError:
            raise
        except Exception as exc:  # noqa: BLE001 - SDL errors mean the pad is gone
            raise GamepadError(f"controller read failed: {exc}") from exc
        self.last_raw_axes = raw_sticks
        return GamepadState(
            axes=axes,
            buttons=buttons,
            connected=True,
            name=pad.name,
        )

    def monitor_gamepad(self, seconds: float, interval: float = 0.1) -> None:
        """Print the control-loop conditioned axes/buttons for diagnosis."""
        deadline = time.monotonic() + max(0.1, float(seconds))
        print(
            f"monitoring '{self.gamepad.name}' for {seconds:g}s "
            f"(control-loop conditioning; Ctrl+C to stop)"
        )
        while time.monotonic() < deadline:
            try:
                state = self.read_gamepad()
            except GamepadError as exc:
                print(f"手柄读取失败: {exc}")
                return
            axes = " ".join(f"{k}={v:+.2f}" for k, v in state.axes.items())
            pressed = ",".join(k for k, v in state.buttons.items() if v) or "-"
            print(f"\r{axes}  [{pressed}]".ljust(140), end="", flush=True)
            time.sleep(interval)
        print()

    def connect_arm(self) -> bool:
        if self.args.mock:
            self.arm = MockNeroArm()
            q = self.arm.read_joints_deg()
            self.integrator.reset(q[:CTRL])
            print("MOCK 假臂: 不连接 CAN，只验证手柄/积分/HUD")
            print("当前关节:", [round(x, 2) for x in q])
            return True

        arm = NeroArm(self.args)
        self.arm = arm
        try:
            arm.connect()
            q = arm.read_joints_deg(stable=True)
            status = arm.read_status()
        except Exception as exc:  # noqa: BLE001
            print(f"连接 NERO 失败: {type(exc).__name__}: {exc}")
            print("确认 NERO 控制器在 CAN 上、另一边没有占用适配器、24V 上电。")
            return False

        print(
            f"NERO 已连接: {self.args.interface}:{self.args.channel}  "
            f"profile={getattr(arm, 'profile', self.args.firmware)}"
        )
        print("当前关节:", [round(x, 2) for x in q])
        print("状态:", status)
        self.integrator.reset(q[:CTRL])
        self.j7_target = q[6]
        self.j7_velocity = 0.0
        self.j7_goto = None
        self.prev_q = list(q)
        return True

    def prepare_motion(self) -> bool:
        arm = self.arm
        q = arm.read_joints_deg(stable=True)
        status = arm.read_status()
        if (
            status["driver_faults"] or status["errors"]
            or status["arm_status"] not in ("NORMAL", "JOINT_BRAKE_NOT_RELEASED")
        ):
            self.emit(f"状态不允许使能：{status}")
            return False
        if (
            len(q) >= 4
            and q[1] < self.j2_backward_limit
            and q[3] > self.j4_lean_limit
        ):
            self.log.log(
                "backward_lean",
                reason="startup_pose",
                j2_deg=round(q[1], 3),
                j4_deg=round(q[3], 3),
                q_deg=[round(x, 3) for x in q],
                status=status,
            )
            self._latch_needs_recovery(
                status,
                q,
                reason=(
                    "backward_lean startup pose "
                    f"J2={q[1]:.2f} J4={q[3]:.2f}"
                ),
            )
            return False
        j7_limit = arm.joint_limit_deg(JOINTS)
        if j7_limit is not None:
            self.emit(f"J7 控制器限位: {j7_limit[0]:.1f}..{j7_limit[1]:.1f}°")
        for i, (value, (lo, hi)) in enumerate(zip(q, NERO_LIMITS_DEG), start=1):
            if i == JOINTS and j7_limit is not None:
                lo, hi = j7_limit
            tolerance = 0.0 if i == JOINTS else 6.0
            if not (lo - tolerance <= value <= hi + tolerance):
                self.emit(f"J{i}={value:.2f}° 超出允许范围 [{lo - tolerance:g},{hi + tolerance:g}]。")
                return False

        if not arm.enable_all():
            return False
        q_hold = arm.read_joints_deg(stable=True)
        if not NERO_LIMITS_DEG[-1][0] <= q_hold[-1] <= NERO_LIMITS_DEG[-1][1]:
            self.emit(f"J7={q_hold[-1]:.2f}° 超出限位，拒绝发送保持目标。")
            return False
        delta = max(abs(a - b) for a, b in zip(q_hold, q))
        if delta > 10.0:
            self.emit(f"使能前后反馈相差 {delta:.1f}°，拒绝发送保持目标。")
            return False
        status = arm.read_status()
        if (
            status["driver_faults"] or status["errors"]
            or status["arm_status"] not in ("NORMAL", "JOINT_BRAKE_NOT_RELEASED")
            or len(status["enabled"]) != JOINTS or not all(status["enabled"])
        ):
            self.emit(f"使能后状态不允许发送保持目标：{status}")
            return False

        self.log.log("hold_target", q_deg=[round(x, 3) for x in q_hold])
        self.last_safe_target = list(q_hold[:CTRL])
        arm.set_speed(5)
        arm.set_move_j_mode()
        target_rad = [math.radians(value) for value in q_hold]
        for _ in range(3):
            arm.move_j(target_rad)
            time.sleep(0.1)
        time.sleep(0.8)
        arm.set_speed(30)
        arm.set_move_j_mode()
        time.sleep(0.2)
        status = arm.read_status()
        if (
            status["arm_status"] != "NORMAL" or status["ctrl_mode"] != "CAN_CTRL"
            or status["errors"] or status["driver_faults"]
            or len(status["enabled"]) != JOINTS or not all(status["enabled"])
        ):
            self.emit(f"使能后状态不允许运动：{status}")
            return False

        # 50 Hz move_js servo stream: switch mode explicitly first; in auto mode fall back to 20 Hz move_j on failure.
        if self.args.mode != "planned":
            try:
                arm.set_servo_mode()
                self.servo_ok = True
                self.emit("运动模式: move_js 伺服流")
            except Exception as exc:  # noqa: BLE001
                if self.args.mode == "servo":
                    self.emit(f"无法进入 move_js 伺服模式: {type(exc).__name__}: {exc}")
                    return False
                self.servo_ok = False
                arm.set_move_j_mode()
                self.emit(f"move_js 不可用（{type(exc).__name__}），回退 move_j 20Hz")

        # Gripper: initialise after all joints are NORMAL; a failure does not block arm motion, only R3/L3 stop working.
        try:
            if arm.init_gripper():
                grip = arm.read_gripper()
                if grip and grip.get("enabled"):
                    self.gripper_target = grip["value"]
                    self.gripper_last_status = grip
                    self.emit(f"夹爪就绪: {grip['value']:.3f} m")
                else:
                    self.emit(f"夹爪驱动未使能: {grip}")
            else:
                self.emit("夹爪初始化失败：R3/L3 无效")
        except Exception as exc:  # noqa: BLE001
            self.emit(f"夹爪初始化失败: {type(exc).__name__}: {exc}")

        self.integrator.reset(q_hold[:CTRL])
        self.j7_limit = j7_limit or NERO_LIMITS_DEG[-1]
        self.j7_target = clamp(q_hold[6], *self.j7_limit)
        self.j7_velocity = 0.0
        self.j7_goto = None
        self.j7_rebound_latched = 0
        self.track_ref = [None] * CTRL
        self.track_since = [0.0] * CTRL
        self.prev_q = list(q_hold)
        return True

    def hud(self, q_deg: list[float] | None, target: list[float] | None, status: dict | None) -> None:
        arm = "on" if self.armed else "off"
        mode = "MOCK" if self.args.mock else ("EXEC" if self.args.execute else "DRY")
        link = "SERVO" if (self.args.mode != "planned" and self.servo_ok is not False) else "PLAN"
        j7t = "?" if self.j7_target is None else f"{self.j7_target:.1f}"
        line = (
            f"{mode} {link} spd={SPEED_LEVELS[self.speed_level]*100:3.0f}% arm={arm} "
            f"win={self.args.window_ms:.0f}ms {fmt_deg(q_deg)}  target: {fmt_deg(target)}  J7t={j7t}"
        )
        if status:
            line += f"  {status.get('arm_status')} {status.get('ctrl_mode')} {status.get('mode')}"
            if status.get("errors"):
                line += " ERR=" + ",".join(status["errors"][:4])
        gs = self.gripper_last_status
        if gs:
            width_mm = float(gs.get("value", 0.0)) * 1000.0
            force_n = abs(float(gs.get("force", 0.0)))
            line += f"  grip={width_mm:.1f}mm/{force_n:.2f}N({self.gripper_mode})"
        if self.teach_mode:
            line += "  TEACH [1]fwd [2]back [3]left [4]right [S]save"
        elif self.semantic is not None:
            line += "  SEM"
        if not self.tty:
            now = time.monotonic()
            if now - self.last_console < 1.0:
                return
            self.last_console = now
            print(line, flush=True)
            return
        now = time.monotonic()
        if now - self.last_hud < 0.1:
            return
        self.last_hud = now
        sys.stdout.write("\r\x1b[2K" + line[:240])
        sys.stdout.flush()

    def _send_planned(self, full: list[float], now: float) -> None:
        # move_j is a planned command; streaming it at 50 Hz is pointless, so throttle to 20 Hz.
        if now - self.last_cmd_send < 1.0 / 20.0:
            return
        self.last_cmd_send = now
        self.arm.move_j(full)

    def _send_servo(self, full: list[float], now: float) -> None:
        if self.servo_ok is False:
            self._send_planned(full, now)
            return
        try:
            self.arm.move_js(full)
            if self.servo_ok is None:
                self.servo_ok = True
                self.emit("已进入 move_js 伺服流")
        except Exception as exc:  # noqa: BLE001
            if self.args.mode == "auto":
                self.servo_ok = False
                try:
                    self.arm.set_move_j_mode()
                except Exception:  # noqa: BLE001
                    pass
                self.emit(f"move_js 失败（{type(exc).__name__}），回退 move_j 20Hz")
                self._send_planned(full, now)
            else:
                raise

    # -- gripper -------------------------------------------------------
    def _gripper_feedback(self) -> dict | None:
        if self.arm is None:
            return None
        try:
            gs = self.arm.read_gripper()
        except Exception as exc:  # noqa: BLE001
            self.emit(f"夹爪反馈失败: {type(exc).__name__}: {exc}")
            return None
        self.gripper_last_status = gs
        return gs

    def _on_gripper_press(self, name: str, now: float) -> None:
        if now - self.last_gripper_press.get(name, 0.0) <= self.double_click_s:
            self.last_gripper_press[name] = 0.0
            if name == "lstick":
                self._begin_grasp_sequence()
            else:
                self._start_release()
            return
        self.last_gripper_press[name] = now
        self._start_manual("closing" if name == "lstick" else "opening")

    def _start_manual(self, direction: str) -> None:
        self.pregrasp_pending = False
        self.broker_gripper_until = 0.0
        gs = self._gripper_feedback()
        if gs is None:
            self.emit("夹爪无反馈：确认 24V/排线/节点 ID")
            return
        if not gs.get("enabled"):
            self.emit("夹爪驱动未使能：检查 24V/排线/节点 ID")
            return
        if gs.get("error"):
            self.emit("夹爪驱动报错：先检查夹爪/排线，停止")
            return
        if self.gripper_target is None:
            self.gripper_target = float(gs.get("value", 0.0))
        self.gripper_mode = (
            "manual_closing" if direction == "closing" else "manual_opening"
        )
        if direction == "closing":
            force = self.args.manual_grip_force
        else:
            force = self.args.release_force
        self.gripper_force = float(force)
        self.gripper_started = time.monotonic()
        self.gripper_last_update = self.gripper_started
        self.emit(
            f"夹爪手动{'闭合' if direction == 'closing' else '打开'}："
            f"按住按时间伸缩，松手停止"
        )
        self.log.log("gripper_manual", direction=direction, force=self.gripper_force)

    def _finish_manual(self) -> None:
        if self.gripper_mode in ("manual_closing", "manual_opening"):
            self._hold_gripper("手动停止")

    def _begin_grasp_sequence(self) -> None:
        if self.args.no_pregrasp or self.integrator.target is None:
            self._start_grasp()
            return
        goal = list(self.integrator.target)
        max_delta = max(0.0, float(self.args.pregrasp_max_delta))
        moved: list[tuple[int, float]] = []
        for index, target_abs in (
            (1, float(self.args.pregrasp_j2)),
            (3, float(self.args.pregrasp_j4)),
        ):
            delta = clamp(target_abs - goal[index], -max_delta, max_delta)
            if abs(delta) >= 0.3:
                goal[index] = clamp(
                    goal[index] + delta, *self.integrator.limits[index]
                )
                moved.append((index + 1, goal[index]))
        if not moved:
            self._start_grasp()
            return
        self.integrator.set_goto(goal)
        self.pregrasp_pending = True
        self.pregrasp_deadline = time.monotonic() + max(
            0.5, self.args.pregrasp_timeout_ms / 1000.0
        )
        desc = ", ".join(f"J{joint}={value:.1f}°" for joint, value in moved)
        self.emit(f"抓取前对齐：{desc}，随后夹紧")
        self.log.log(
            "pregrasp",
            goals=[(joint, round(value, 3)) for joint, value in moved],
        )

    def _start_grasp(self) -> None:
        gs = self._gripper_feedback()
        if gs is None:
            self.emit("夹爪无反馈：确认 24V/排线/节点 ID")
            return
        if not gs.get("enabled"):
            self.emit("夹爪驱动未使能：检查 24V/排线/节点 ID")
            return
        if gs.get("error"):
            self.emit("夹爪驱动报错：先检查夹爪/排线，停止抓取")
            return
        self.gripper_mode = "hard_grasp"
        self.gripper_target = 0.0
        self.gripper_force = float(self.args.grasp_force)
        self.gripper_started = time.monotonic()
        self.gripper_deadline = 0.0
        self.gripper_last_width = float(gs.get("value", 0.0))
        self.emit(
            f"夹爪双击抓取：全力闭合到 0，力 {self.gripper_force:.2f} N，"
            "直到 R3 松开"
        )
        self.log.log(
            "grasp_start",
            mode="hard",
            width=self.gripper_last_width,
            force=self.gripper_force,
        )

    def _start_release(self) -> None:
        self.pregrasp_pending = False
        gs = self._gripper_feedback()
        if gs is not None and not gs.get("enabled"):
            self.emit("夹爪驱动未使能：检查 24V/排线/节点 ID")
            return
        if gs is not None and gs.get("error"):
            self.emit("夹爪驱动报错：先检查夹爪/排线，停止")
            return
        self.gripper_mode = "opening"
        self.gripper_target = float(self.args.gripper_max)
        self.gripper_force = float(self.args.release_force)
        self.gripper_started = time.monotonic()
        self.gripper_deadline = self.gripper_started + max(
            0.1, self.args.release_time_ms / 1000.0
        )
        self.emit(f"夹爪松开：开到 {self.gripper_target * 1000:.1f} mm")
        self.log.log(
            "release_start",
            target=self.gripper_target,
            force=self.gripper_force,
        )

    def _hold_gripper(self, reason: str) -> None:
        self.gripper_mode = "holding"
        width = (
            None
            if self.gripper_last_status is None
            else self.gripper_last_status.get("value")
        )
        self.emit(
            f"夹爪{reason}：目标 {self.gripper_target * 1000:.1f} mm"
            + ("" if width is None else f"，实测 {width * 1000:.1f} mm")
        )
        self.log.log(
            "gripper_done",
            reason=reason,
            target=self.gripper_target,
            force=self.gripper_force,
            status=self.gripper_last_status,
        )

    def _update_gripper(self, now: float) -> None:
        if self.arm is None or self.gripper_mode in ("idle", "holding"):
            return
        if self.gripper_mode == "external" and now > self.broker_gripper_until:
            self._hold_gripper("broker lease expired")
            return
        gs = self._gripper_feedback()
        if gs is None:
            self.gripper_mode = "idle"
            return
        if not gs.get("enabled"):
            self.emit("夹爪驱动未使能，停止抓取")
            self.gripper_mode = "idle"
            return
        if gs.get("error"):
            self.emit("夹爪驱动报错，停止抓取")
            self.gripper_mode = "idle"
            return
        width = float(gs.get("value", 0.0))

        if self.gripper_mode in ("manual_closing", "manual_opening"):
            dt = max(1e-4, min(0.2, now - self.gripper_last_update))
            self.gripper_last_update = now
            rate = max(0.0, float(self.args.gripper_rate))
            if self.gripper_mode == "manual_closing":
                self.gripper_target = clamp(
                    self.gripper_target - rate * dt, 0.0, self.args.gripper_max
                )
            else:
                self.gripper_target = clamp(
                    self.gripper_target + rate * dt, 0.0, self.args.gripper_max
                )
        elif self.gripper_mode == "hard_grasp":
            # Keep commanding the bottom stop at full force. If the object
            # pushes the jaws open, the next 50 Hz frame closes them again.
            self.gripper_target = 0.0

        elif self.gripper_mode == "opening":
            reached = width >= float(self.args.gripper_max) - 0.002
            if reached or now >= self.gripper_deadline:
                self._hold_gripper("松开完成")
                return

        try:
            self.arm.move_gripper(self.gripper_target, self.gripper_force)
        except Exception as exc:  # noqa: BLE001
            if not self.gripper_warned:
                self.emit(f"夹爪命令失败: {type(exc).__name__}: {exc}")
                self.gripper_warned = True
            self.log.log("gripper_error", error=str(exc))
            self.gripper_mode = "idle"
            return

        if now - self.gripper_last_log >= 0.5:
            self.gripper_last_log = now
            self.log.log(
                "gripper",
                mode=self.gripper_mode,
                target=round(self.gripper_target, 4),
                force=self.gripper_force,
                status=gs,
            )

    def _try_auto_recover(self, status: dict) -> bool:
        """Refuse automatic recovery: it used to reset/disable the whole arm.

        A NERO ``reset()`` drops holding torque and the arm sags under gravity.
        Runtime non-NORMAL status is now stop + hold + needs_recovery; recovery
        is an explicit operator action, not a gamepad auto-reaction.
        """
        self.emit(
            "运行状态异常：禁止自动 reset/全轴使能；停止并保持，等待人工恢复"
        )
        self.log.log(
            "auto_recover_refused",
            status=status,
            reason="global reset/disable is forbidden in teleop",
        )
        return False

    def _neutral_hold(
        self, state: GamepadState, now: float, seconds: float | None = None
    ) -> bool:
        """Require continuous neutral input for the configured settle time."""
        required = self.stick_neutral_s if seconds is None else float(seconds)
        if not self.motion_inputs_neutral(state):
            self.neutral_since = None
            return False
        if self.neutral_since is None:
            self.neutral_since = now
        return now - self.neutral_since >= required

    def _stick_rail_update(
        self,
        raw_axes: dict[str, float],
        now: float,
        q_deg: list[float] | None = None,
    ) -> dict[str, float | str] | None:
        """Track a rail that stops producing motion; return on timeout.

        A deliberate full-stick hold is normal.  While q is still moving, the
        rail timer is reset, so only a genuinely stuck input (rail but no arm
        response) can latch the runaway guard.  Dangerous backward motion is
        covered separately by the J2/J4 lean guard.
        """
        rail_q = getattr(self, "stick_rail_q", None)
        if rail_q is None:
            rail_q = {name: None for name in STICK_AXES}
            self.stick_rail_q = rail_q
        for axis in STICK_AXES:
            if axis not in raw_axes:
                continue
            value = float(raw_axes[axis])
            if abs(value) < self.stick_rail:
                self.stick_rail_since[axis] = None
                rail_q[axis] = None
                continue
            since = self.stick_rail_since.get(axis)
            if since is None:
                since = now
                self.stick_rail_since[axis] = now
                rail_q[axis] = list(q_deg) if q_deg else None
            else:
                ref = rail_q.get(axis)
                if (
                    q_deg
                    and ref
                    and len(ref) >= len(q_deg)
                    and max(abs(a - b) for a, b in zip(q_deg, ref)) > 0.20
                ):
                    since = now
                    self.stick_rail_since[axis] = now
                    rail_q[axis] = list(q_deg)
            duration = now - since
            if duration >= self.stick_rail_s:
                return {
                    "axis": axis,
                    "value": value,
                    "duration": duration,
                }
        return None

    def _backward_lean_trigger(
        self, q_deg: list[float] | None, target: list[float] | None
    ) -> dict[str, float] | None:
        """Detect current or next-target J2/J4 backward lean."""
        if not q_deg or not target or len(q_deg) < 4 or len(target) < 4:
            return None
        q2, q4 = float(q_deg[1]), float(q_deg[3])
        t2, t4 = float(target[1]), float(target[3])
        # J2 alone is the backward-fall axis.  The old J4>10 condition missed
        # a real runaway at J2=-29 / J4=0 and let the arm keep going.
        current = q2 < self.j2_backward_limit
        predicted = t2 < self.j2_backward_limit
        if not (current or predicted):
            return None
        return {
            "j2": q2,
            "j4": q4,
            "target_j2": t2,
            "target_j4": t4,
            "current": float(current),
            "predicted": float(predicted),
        }

    def _handle_stick_runaway(
        self,
        info: dict,
        q_deg: list[float] | None,
        status: dict | None,
    ) -> None:
        self.log.log(
            "stick_runaway",
            axis=info.get("axis"),
            value=info.get("value"),
            duration=round(float(info.get("duration", 0.0)), 3),
            q_deg=[round(x, 3) for x in q_deg] if q_deg else None,
            status=status,
        )
        self._latch_needs_recovery(
            status,
            q_deg,
            reason=(
                f"stick_runaway {info.get('axis')}="
                f"{float(info.get('value', 0.0)):+.3f} for "
                f"{float(info.get('duration', 0.0)):.2f}s"
            ),
        )

    def _handle_backward_lean(
        self,
        lean: dict,
        q_deg: list[float] | None,
        status: dict | None,
    ) -> None:
        self.log.log(
            "backward_lean",
            j2_deg=round(float(lean.get("j2", 0.0)), 3),
            j4_deg=round(float(lean.get("j4", 0.0)), 3),
            target_j2_deg=round(float(lean.get("target_j2", 0.0)), 3),
            target_j4_deg=round(float(lean.get("target_j4", 0.0)), 3),
            q_deg=[round(x, 3) for x in q_deg] if q_deg else None,
            status=status,
        )
        self._latch_needs_recovery(
            status,
            q_deg,
            reason=(
                "backward_lean "
                f"J2={float(lean.get('j2', 0.0)):.2f} "
                f"J4={float(lean.get('j4', 0.0)):.2f} "
                f"target J2={float(lean.get('target_j2', 0.0)):.2f} "
                f"J4={float(lean.get('target_j4', 0.0)):.2f}"
            ),
            hold_target=self.last_safe_target,
        )

    def _latch_needs_recovery(
        self,
        status: dict | None,
        q_deg: list[float] | None,
        *,
        reason: str,
        hold_target: list[float] | None = None,
    ) -> None:
        """Stop accepting motion, keep enabled joints holding, latch a reason.

        This intentionally performs no arm command: no reset, no disable, no
        e-stop, no enable-all.  The controller keeps the last enabled hold; the
        operator recovers separately.
        """
        self.armed = False
        self.recover_pending = False
        self.running = False
        self.j7_goto = None
        self.sweep_pitch_active = False
        self.integrator.hold()
        if hold_target:
            # Backward-lean: retain the last target that was sent while safe.
            self.integrator.target = list(hold_target[:CTRL])
        elif q_deg:
            # Internal target mirrors the measured pose; no command is sent.
            self.integrator.target = list(q_deg[:CTRL])
        self.window.clear()
        detail = f"motion locked ({reason}); enabled joints holding; operator recovery required"
        self.emit(detail)
        self.log.log(
            "needs_recovery",
            reason=reason,
            error=detail,
            motion_locked=True,
            status=status,
            q_deg=[round(x, 3) for x in q_deg] if q_deg else None,
        )

    # -- semantic direction teaching -----------------------------------
    def _poll_teach_keyboard(self, now: float) -> None:
        if msvcrt is None:
            return
        keymap = {"1": "forward", "2": "back", "3": "left", "4": "right"}
        while msvcrt.kbhit():
            key = msvcrt.getwch()
            if key in keymap:
                self._capture_semantic(now, keymap[key])
            elif key.lower() == "s":
                self._save_semantic()

    def _capture_semantic(self, now: float, name: str) -> None:
        recent = [
            (t, values)
            for t, values in self.teach_samples
            if now - t <= 1.5
        ]
        if not recent:
            self.emit("没有可捕获的运动，先推摇杆")
            return
        _t, best = max(recent, key=lambda item: max(abs(x) for x in item[1]))
        peak = max((abs(x) for x in best), default=0.0)
        if peak < 0.5:
            self.emit("运动太小，推大一点再按 1/2/3/4")
            return
        norm = [round(x / peak, 4) for x in best]
        q = self.arm.read_joints_deg() if self.arm is not None else []
        self.teach_map["directions"][name] = {
            "joints": norm,
            "captured_q_deg": [round(x, 2) for x in q],
            "captured_speed_deg_s": round(peak, 3),
        }
        if "reference_q_deg" not in self.teach_map and q:
            self.teach_map["reference_q_deg"] = [round(x, 2) for x in q]
            self.teach_map["reference_j1_deg"] = round(q[0], 2)
        self.emit(
            f"已捕获 {name}: joints={norm} 峰值={peak:.1f}°/s"
        )
        self.log.log(
            "semantic_capture",
            direction=name,
            joints=norm,
            peak_deg_s=peak,
            q_deg=[round(x, 3) for x in q],
        )

    def _save_semantic(self) -> None:
        if self.teach_path is None:
            return
        self.teach_map["created"] = time.time()
        try:
            self.teach_path.parent.mkdir(parents=True, exist_ok=True)
            self.teach_path.write_text(
                json.dumps(self.teach_map, ensure_ascii=False, indent=2),
                encoding="utf-8",
            )
            self.emit(f"语义映射已保存: {self.teach_path}")
            self.log.log(
                "semantic_saved",
                path=str(self.teach_path),
                directions=sorted(self.teach_map["directions"]),
            )
        except Exception as exc:  # noqa: BLE001
            self.emit(f"语义映射保存失败: {type(exc).__name__}: {exc}")

    def _update_sweep_pitch(self, now: float) -> None:
        """Oscillate the pitch joint while a sweep rotates J1."""
        if not self.sweep_pitch_active or self.integrator.goto is None:
            return
        joint = int(self.sweep_pitch_joint)
        if joint < 1 or joint > CTRL:
            return
        amplitude = float(self.sweep_pitch_amplitude)
        if abs(amplitude) < 1e-6:
            return
        period = max(0.2, float(self.sweep_pitch_period))
        phase = 2.0 * math.pi * (now - self.sweep_pitch_t0) / period
        value = self.sweep_pitch_base + amplitude * math.sin(phase)
        index = joint - 1
        lo, hi = self.integrator.limits[index]
        self.integrator.goto[index] = clamp(value, lo, hi)

    def _broker_tick(self, now: float, wall: float, state: Any) -> bool:
        """Apply at most one broker safety/motion/gripper command this tick."""
        if self.broker is None:
            return False
        # Broker TTLs are wall-clock; the control loop uses monotonic time.
        commands = self.broker.poll(wall)
        if not commands:
            return False
        # Safety/stop wins over every motion source.
        for command in commands:
            kind = command.get("type")
            if kind == "estop":
                self.broker.ack(command, True)
                self.broker_last_command = command
                self._estop_and_exit(now, reason="broker e-stop", combo="broker")
                for other in commands:
                    if other is not command:
                        self.broker.ack(other, False, "preempted by broker e-stop")
                return True
            if kind == "stop":
                self.broker.ack(command, True)
                self.broker_last_command = command
                self.armed = False
                self.integrator.hold()
                self.window.clear()
                self.gripper_mode = "holding"
                self.broker_gripper_until = 0.0
                self.broker_playback_until = 0.0
                self.broker_playback_hold_until = 0.0
                self.broker_goto_owner = None
                self.j7_goto = None
                self.sweep_pitch_active = False
                self.emit("broker stop：运动已锁存，手臂保持")
                for other in commands:
                    if other is not command:
                        self.broker.ack(other, False, "preempted by broker stop")
                return True
        # Priority: safety > gamepad/manual (internal) > web > MCP > CLI >
        # playback.  Within a class, the oldest command wins.  At most one
        # motion command is applied per control tick so two clients cannot add
        # their targets together.
        priority = {"web": 50, "mcp": 40, "cli": 30, "playback": 20}
        commands.sort(
            key=lambda item: (
                -int(item.get("priority") or priority.get(str(item.get("client_kind") or ""), 10)),
                float(item.get("_received_at", 0.0)),
            )
        )
        applied = False
        for command in commands:
            kind = command.get("type")
            client_id = str(command.get("client_id") or "unknown")
            if applied:
                self.broker.ack(command, False, "superseded by a higher-priority command this tick")
                continue
            if kind == "mode":
                mode = str(command.get("mode") or "").strip().lower()
                if mode != "hold":
                    self.broker.ack(
                        command,
                        False,
                        "only mode=hold is supported at runtime; restart teleop "
                        "to change servo/planned mode",
                    )
                    continue
                self.armed = False
                self.integrator.hold()
                self.window.clear()
                self.gripper_mode = "holding"
                self.broker_gripper_until = 0.0
                self.broker_playback_until = 0.0
                self.broker_playback_hold_until = 0.0
                self.broker_goto_owner = None
                self.j7_goto = None
                self.sweep_pitch_active = False
                self.broker_last_command = command
                self.broker.ack(command, True)
                applied = True
                continue
            if not self.armed:
                self.broker.ack(command, False, "teleop is not armed")
                continue
            if kind == "gripper":
                try:
                    width = float(command.get("width_m", 0.0))
                except (TypeError, ValueError):
                    self.broker.ack(command, False, "width_m must be numeric")
                    continue
                try:
                    force = min(3.0, max(0.0, float(command.get("force_n", 1.0))))
                except (TypeError, ValueError):
                    force = 1.0
                self.gripper_target = clamp(width, 0.0, float(self.args.gripper_max))
                self.gripper_force = force
                self.gripper_mode = "external"
                self.gripper_last_update = now
                self.broker_gripper_until = now + float(command.get("ttl_s", 1.0))
                if command.get("client_kind") != "playback":
                    self.broker_playback_until = 0.0
                    self.broker_playback_hold_until = now + 0.75
                self.broker_last_command = command
                self.broker.ack(command, True)
                applied = True
                continue
            if kind not in ("joint_target", "home", "sweep"):
                self.broker.ack(command, False, f"unsupported command {kind!r}")
                continue
            if not self.armed:
                self.broker.ack(command, False, "teleop is not armed")
                continue
            if not self.motion_inputs_neutral(state):
                self.broker.ack(command, False, "gamepad/manual input has priority")
                continue
            if (
                command.get("client_kind") == "playback"
                and self.broker_playback_hold_until > now
            ):
                self.broker.ack(command, False, "operator target has priority")
                continue
            if (
                self.broker_playback_until > now
                and command.get("client_kind") != "playback"
            ):
                # Web/MCP/CLI outrank playback: preempt the trajectory and
                # hold it off briefly so it cannot overwrite this target on
                # the very next tick.
                self.broker_playback_until = 0.0
                self.broker_playback_hold_until = now + 0.75
            if kind == "sweep":
                # Autonomous continuous sweep to one soft limit.  This is the
                # only command that intentionally bypasses the 60 deg step
                # guard; the integrator's soft limits and max velocity still
                # apply, and a gamepad/manual input cancels the goto.
                try:
                    sweep_joint = int(command.get("joint", 1))
                    sweep_direction = (
                        1 if float(command.get("direction", -1)) >= 0 else -1
                    )
                    sweep_speed = int(command.get("speed_percent", 100))
                    pitch_joint = int(command.get("pitch_joint", 0))
                    pitch_amplitude = float(
                        command.get("pitch_amplitude", 0.0)
                    )
                    pitch_period = float(command.get("pitch_period", 3.0))
                except (TypeError, ValueError):
                    self.broker.ack(command, False, "bad sweep fields")
                    continue
                if sweep_joint < 1 or sweep_joint > 7:
                    self.broker.ack(command, False, "sweep joint must be 1..7")
                    continue
                if pitch_joint < 0 or pitch_joint > CTRL:
                    self.broker.ack(
                        command, False, "sweep pitch_joint must be 0..6"
                    )
                    continue
                self.arm.set_speed(max(1, min(100, sweep_speed)))
                current = self.prev_q or self.integrator.target or [0.0] * 7
                target = list(current)
                self.sweep_pitch_joint = pitch_joint
                self.sweep_pitch_amplitude = pitch_amplitude
                self.sweep_pitch_period = pitch_period
                self.sweep_pitch_base = (
                    float(current[pitch_joint - 1]) if pitch_joint else 0.0
                )
                self.sweep_pitch_t0 = now
                self.sweep_pitch_active = (
                    pitch_joint > 0 and abs(pitch_amplitude) > 1e-6
                )
                if sweep_joint == 7:
                    lo, hi = self.j7_limit
                    target[6] = hi if sweep_direction > 0 else lo
                    self.j7_goto = clamp(target[6], *self.j7_limit)
                    self.j7_goto_fast = True
                    self.integrator.set_goto(list(current[:6]), fast=True)
                else:
                    lo, hi = self.integrator.limits[sweep_joint - 1]
                    target[sweep_joint - 1] = hi if sweep_direction > 0 else lo
                    self.integrator.set_goto(target[:6], fast=True)
                    self.j7_goto = None
                self.broker_goto_owner = client_id
                self.broker_playback_until = 0.0
                self.broker_playback_hold_until = now + 0.75
                self.broker_last_command = command
                self.broker.ack(command, True)
                applied = True
                continue
            if kind == "home":
                current = self.prev_q or self.integrator.target or [0.0] * 7
                target = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(current[6])]
            else:
                values = command.get("joints_deg")
                if not isinstance(values, list) or len(values) < 7:
                    self.broker.ack(command, False, "joints_deg must contain 7 values")
                    continue
                try:
                    target = [float(value) for value in values[:7]]
                except (TypeError, ValueError):
                    self.broker.ack(command, False, "joints_deg must be numeric")
                    continue
                if not all(math.isfinite(value) for value in target):
                    self.broker.ack(command, False, "joints_deg must be finite")
                    continue
                current = self.prev_q or self.integrator.target
                if current is not None and max(
                    abs(a - b) for a, b in zip(target, current)
                ) > 60.0:
                    self.broker.ack(command, False, "joint target step exceeds 60 deg")
                    continue
            self.sweep_pitch_active = False
            self.integrator.set_goto(
                target, fast=bool(command.get("fast", False))
            )
            if kind == "joint_target":
                self.j7_goto = clamp(target[6], *self.j7_limit)
                self.j7_goto_fast = bool(command.get("fast", False))
            else:
                self.j7_goto = None
            self.broker_goto_owner = client_id
            if command.get("client_kind") == "playback":
                self.broker_playback_until = now + float(command.get("ttl_s", 1.0))
            else:
                self.broker_playback_until = 0.0
                self.broker_playback_hold_until = now + 0.75
            self.broker_last_command = command
            self.broker.ack(command, True)
            applied = True
        return False

    def _broker_publish(self, q: list[float] | None, status: dict | None) -> None:
        if self.broker is None:
            return
        self.broker_last_q = list(q) if q else None
        if status is not None:
            self.broker_last_status = status
        current = self.broker_last_status
        self.broker.publish(
            {
                "q_deg": self.broker_last_q,
                "status": current,
                "armed": self.armed,
                "enabled": (
                    bool(current.get("enabled"))
                    and all(current.get("enabled") or [])
                    if current
                    else False
                ),
                "enabled_joints": (current or {}).get("enabled"),
                "gripper": (current or {}).get("gripper"),
                "active_client": self.broker_goto_owner,
                "playback": self.broker_playback_until > time.monotonic(),
                "gripper_external": self.broker_gripper_until > time.monotonic(),
                "last_command": {
                    key: value
                    for key, value in (self.broker_last_command or {}).items()
                    if not str(key).startswith("_") and key != "joints_deg"
                },
            }
        )

    def run(self) -> int:
        if self.gamepad is None or self.arm is None:
            return 2
        if self.args.execute and not self.args.yes:
            print("\n通过启动检查后将自动使能 J1..J7。清空工作区，让手柄回中，然后按 Enter。")
            try:
                input()
            except EOFError:
                self.shutdown()
                return 2

        print("\n=== NERO 7 轴 / 基础 6 自由度 CAN 遥操 ===")
        print("左摇杆 J1(左右)/J2(前后)，右摇杆 X=J3 / Y=J4")
        print("十字键 ←/→ 微调 J1；↑/↓ = J7 -/+；Y/A 微调 J3，X/B 微调 J4")
        print("ZL/ZR = J5 -/+；L/R = J6 -/+；J7 = 十字键 ↑/↓")
        names = {"capture": "Capture（Home 左边方键）", "rstick": "R3", "lstick": "L3"}
        print("启动自动使能，随后 J1..J7 直接可动（50Hz move_js 伺服流）")
        print(f"{names.get('lstick', 'L3')} = 长按手动闭合 / 双击全力抓取；"
              f"{names.get('rstick', 'R3')} = 长按手动打开 / 双击快速松开")
        if self.args.estop_button:
            print(f"{names.get(self.args.estop_button, self.args.estop_button)} = 电子急停并退出")
        print("+/- 调速；Home = J1..J6 全回 0°（J7 保持）")
        print(
            "录制: 未 armed 时 Capture=急停；UI armed 后 Capture 短按=开始/暂停/继续，"
            "长按 1s=停止；armed 时 L+R 长按 0.15s=急停"
        )
        print(f"录制控制: {self.record.control_path}")
        print(f"录制状态: {self.record.status_path}")
        print(f"录制原始文件: {self.record.record_dir}")
        if self.teach_mode:
            print("教学模式：摇杆示范；键盘 1=forward 2=back 3=left 4=right，S=保存")
        elif self.semantic is not None:
            print(
                "语义模式：左摇杆前后左右使用映射 "
                f"{sorted(self.semantic['directions'])}"
            )
        print("Ctrl+C 退出；退出不会 disable。\n")
        self.log.log("start", execute=self.args.execute, mock=self.args.mock,
                     firmware=self.args.firmware, signs=self.signs,
                     record_control=str(self.record.control_path),
                     record_status=str(self.record.status_path),
                     record_dir=str(self.record.record_dir),
                     estop_combo=self.record.estop_combo)
        self.log.log("record_estop_combo", combo=self.record.estop_combo,
                     recording_armed=self.record.recording_armed)

        if not getattr(self.args, "no_broker", False) and self.args.execute:
            status_path = (
                Path(self.args.broker_status)
                if getattr(self.args, "broker_status", "")
                else None
            )
            broker_kwargs = {}
            if status_path is not None:
                broker_kwargs["status_file"] = status_path
            self.broker = NeroBroker(
                port=int(getattr(self.args, "broker_port", 7789)),
                log=lambda text: print(text, flush=True),
                **broker_kwargs,
            )
            if not self.broker.start():
                self.broker = None
                self.emit(
                    "broker 端口不可用；execute 模式拒绝在无本地 IPC 的情况下启动"
                )
                self.log.log(
                    "broker_bind_failed",
                    port=int(getattr(self.args, "broker_port", 7789)),
                )
                self.shutdown()
                return 2
        elif not getattr(self.args, "no_broker", False):
            # Dry-run/mock owns CAN read-only but has no armed command path.
            # Do not advertise a broker that would only reject every command.
            print("broker: skipped (execute mode only)", flush=True)
            self.log.log("broker_skipped", reason="dry-run/mock")

        rate = max(2.0, min(100.0, float(self.args.rate)))
        dt_nominal = 1.0 / rate
        next_tick = time.monotonic()
        last = time.monotonic()
        started = last
        auto_enable_pending = self.args.execute
        if auto_enable_pending and getattr(self, "startup_center_warnings", None):
            detail = "; ".join(str(item) for item in self.startup_center_warnings)
            self.emit(f"启动时手柄不在中位，拒绝自动使能: {detail}")
            self.log.log(
                "startup_center_refused",
                warnings=self.startup_center_warnings,
                error=detail,
            )
            self.shutdown()
            return 2
        if auto_enable_pending:
            self.emit("等待手柄回中，随后自动使能。")
        try:
            while self.running:
                now = time.monotonic()
                if now - self.last_stop_check >= 0.2:
                    self.last_stop_check = now
                    if self.stop_file.exists():
                        self.emit(f"检测到 {self.stop_file.name}，优雅退出")
                        self.log.log("stop_file", path=str(self.stop_file))
                        self.running = False
                        break
                    if (
                        self.parent_pid
                        and now - self.last_parent_check >= 1.0
                    ):
                        self.last_parent_check = now
                        if not process_alive(self.parent_pid):
                            self.emit("父进程已退出；遥操子进程随之退出，避免留下孤儿")
                            self.log.log("parent_exit", parent_pid=self.parent_pid)
                            self.running = False
                            break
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

                state = self.read_gamepad()
                wall = time.time()
                self._record_event(self.record.poll(wall), wall)
                if self._broker_tick(now, wall, state) and not self.running:
                    break
                if self.integrator.goto is not None and not self.motion_inputs_neutral(state):
                    self.integrator.goto = None
                    self.broker_goto_owner = None
                    self.broker_playback_until = 0.0
                    self.emit("broker target overridden by gamepad/manual input")
                capture_pressed = state.pressed("capture")

                if self.record.armed:
                    # Recording armed: Capture is the recording control and
                    # L+R is the e-stop.  The legacy Capture e-stop is
                    # deliberately inactive in this mode.
                    event = self.record.capture_tick(capture_pressed, wall)
                    self._record_event(event, wall)
                    self.prev["capture"] = capture_pressed
                    if (
                        self.args.estop_button
                        and self.args.estop_button != "capture"
                        and self.edge(state, self.args.estop_button)
                    ):
                        self._estop_and_exit(
                            wall,
                            reason=f"{self.args.estop_button} e-stop",
                            button=self.args.estop_button,
                            state=state,
                        )
                        break
                    if self.record.estop_combo_tick(
                        state.pressed("l") and state.pressed("r"), wall
                    ):
                        self._estop_and_exit(
                            wall,
                            reason="L+R held",
                            combo="l+r",
                            state=state,
                        )
                        break
                else:
                    self.record.estop_combo_tick(False, wall)
                    if self.args.estop_button and self.edge(
                        state, self.args.estop_button
                    ):
                        self._estop_and_exit(
                            wall,
                            reason=f"{self.args.estop_button} e-stop",
                            button=self.args.estop_button,
                            combo="capture",
                            state=state,
                        )
                        break

                # Hold D-pad Up + Down for 1 s to re-learn the stick centres
                # while the sticks are at rest. Useful if the pad was touched
                # during startup calibration.
                recenter_now = state.pressed("up") and state.pressed("down")
                if recenter_now and not self.recenter_latched:
                    if self.recenter_since is None:
                        self.recenter_since = now
                        self.emit("D-pad ↑+↓：按住 1 秒重新校准摇杆中位")
                    elif now - self.recenter_since >= 1.0:
                        self.recenter_latched = True
                        self.emit("摇杆重新校准：请松开摇杆")
                        centers = self.gamepad.recenter(0.5)
                        # The control loop has its own inline centres; sync
                        # them so the manual D-pad recenter actually affects
                        # the command path instead of only gamepad.py.
                        self._sync_inline_centers(centers)
                        self.emit(f"摇杆中位: {centers}")
                        self.log.log("recenter", centers=centers)
                        self.window.clear()
                elif not recenter_now:
                    self.recenter_since = None
                    self.recenter_latched = False

                # Teach mode: the gamepad is only for jogging. Capture/save
                # come from the keyboard (1/2/3/4, S) so holding a stick does
                # not fight a button press.
                if self.teach_mode:
                    self._poll_teach_keyboard(now)

                # D-pad Left + Right held for 1 s: hand over to the other arm.
                # The two directions cancel, so this combo does not jog J1.
                switch_now = state.pressed("left") and state.pressed("right")
                if switch_now:
                    if self.switch_since is None:
                        self.switch_since = now
                        self.emit("D-pad ←+→：按住 1 秒切换机械臂")
                    elif now - self.switch_since >= 1.0 and not self.switch_requested:
                        self.switch_requested = True
                        self.emit("切换机械臂：退出 NERO，交给 dual_arm 启动另一台")
                        self.log.log("switch_requested", arm="nero")
                        self.running = False
                        break
                else:
                    self.switch_since = None

                if self.recover_pending:
                    self.armed = False
                    if self.motion_inputs_neutral(state):
                        try:
                            q = self.arm.read_joints_deg(stable=True)
                            self.integrator.reset(q[:CTRL])
                            self.j7_target = q[6]
                            self.j7_velocity = 0.0
                            self.j7_rebound_latched = 0
                            self.track_ref = [None] * CTRL
                            self.track_since = [0.0] * CTRL
                            self.armed = True
                            self.recover_pending = False
                            self.emit(
                                f"已恢复并重新使能：J1..J7 保持 "
                                f"{[round(x, 1) for x in q]}"
                            )
                            self.log.log("auto_recover_rearmed", q=q)
                            last = next_tick = time.monotonic()
                            continue
                        except Exception as exc:  # noqa: BLE001
                            self.emit(f"恢复后重新使能失败: {type(exc).__name__}: {exc}")

                if auto_enable_pending and self._neutral_hold(state, now):
                    auto_enable_pending = False
                    try:
                        self.motion_ready = self.prepare_motion()
                    except Exception as exc:  # noqa: BLE001
                        self.emit(f"使能失败: {type(exc).__name__}: {exc}")
                    if not self.motion_ready:
                        self.emit("使能检查未通过，退出。")
                        self.running = False
                        break
                    self.armed = True
                    self.emit(
                        "已自动使能：J1..J7 可动；"
                        "L3=长按闭合/双击抓取，R3=长按打开/双击松开，Capture=急停"
                    )
                    self.log.log("armed", armed=True, source="startup")
                    last = next_tick = time.monotonic()
                    continue

                if self.edge(state, "start"):
                    self.speed_level = min(len(SPEED_LEVELS) - 1, self.speed_level + 1)
                    self.emit(f"速度档 -> {SPEED_LEVELS[self.speed_level]*100:.0f}%")
                if self.edge(state, "back"):
                    self.speed_level = max(0, self.speed_level - 1)
                    self.emit(f"速度档 -> {SPEED_LEVELS[self.speed_level]*100:.0f}%")

                if self.edge(state, "guide"):
                    if self.armed:
                        q = self.arm.read_joints_deg()
                        home = list(self.home)
                        self.window.clear()
                        self.pregrasp_pending = False
                        self.integrator.set_goto(home)
                        j7_hold = self.j7_target if self.j7_target is not None else q[6]
                        self.emit(f"Home: {[round(x, 1) for x in home]}（J7 保持 {j7_hold:.1f}）")
                        self.log.log("home", home=home)
                    else:
                        self.emit("DRY-RUN 不运动；--execute 会自动使能")

                command = [0.0] * CTRL
                j7_cmd = 0.0
                if self.armed and self.integrator.goto is None:
                    level = SPEED_LEVELS[self.speed_level]
                    left_x = apply_left_axis(float(state.axis("left_x")))
                    left_y = apply_left_axis(float(state.axis("left_y")))
                    right_x = apply_axis(float(state.axis("right_x")))
                    right_y = apply_axis(float(state.axis("right_y")))
                    dpad_x = float(state.pressed("right")) - float(state.pressed("left"))
                    dpad_y = float(state.pressed("up")) - float(state.pressed("down"))
                    zl = float(state.axis("zl"))
                    zr = float(state.axis("zr"))
                    j5 = apply_axis(clamp(zr - zl, -1.0, 1.0))
                    j6 = float(state.pressed("r")) - float(state.pressed("l"))
                    j7_cmd = dpad_y * J7_MAX_VEL_DEG_S * level * self.j7_sign
                    j4_fine = float(state.pressed("a")) - float(state.pressed("y"))
                    j6_fine = float(state.pressed("b")) - float(state.pressed("x"))
                    if self.semantic is not None and not self.teach_mode:
                        sem = [0.0] * CTRL
                        for name, weight in (
                            ("forward", max(0.0, left_y)),
                            ("back", max(0.0, -left_y)),
                            ("right", max(0.0, left_x)),
                            ("left", max(0.0, -left_x)),
                        ):
                            vec = self.semantic["directions"].get(name)
                            if vec is None:
                                continue
                            for i in range(CTRL):
                                sem[i] += weight * vec[i]
                        for i in range(CTRL):
                            command[i] = sem[i] * self.args.semantic_speed * level
                        command[2] += (
                            right_x * self.signs[2] * MAX_VEL_DEG_S[2] * level
                        )
                        command[3] += (
                            right_y + j4_fine * BUTTON_FINE_SCALE
                        ) * self.signs[3] * MAX_VEL_DEG_S[3] * level
                        command[4] += (
                            j5 * self.signs[4] * MAX_VEL_DEG_S[4] * level
                        )
                        command[5] += (
                            j6 + j6_fine * BUTTON_FINE_SCALE
                        ) * self.signs[5] * MAX_VEL_DEG_S[5] * level
                        for i in range(CTRL):
                            command[i] = clamp(
                                command[i], -MAX_VEL_DEG_S[i], MAX_VEL_DEG_S[i]
                            )
                    else:
                        axes = [
                            clamp(left_x + dpad_x * DPAD_FINE_SCALE, -1.0, 1.0),
                            clamp(left_y, -1.0, 1.0),
                            clamp(right_x, -1.0, 1.0),
                            clamp(right_y + j4_fine * BUTTON_FINE_SCALE, -1.0, 1.0),
                            clamp(j5, -1.0, 1.0),
                            clamp(j6 + j6_fine * BUTTON_FINE_SCALE, -1.0, 1.0),
                        ]
                        for i in range(CTRL):
                            command[i] = (
                                axes[i] * self.signs[i] * MAX_VEL_DEG_S[i] * level
                            )

                if self.integrator.goto is None:
                    if self.armed:
                        self.window.push(now, command)
                        smooth = self.window.average()
                    else:
                        self.window.clear()
                        smooth = [0.0] * CTRL
                else:
                    self.window.clear()
                    smooth = [0.0] * CTRL

                if self.teach_mode and self.armed:
                    self.teach_samples.append((now, tuple(smooth)))

                active = self.armed or now < self.stop_ramp_until
                if self.armed:
                    self._update_sweep_pitch(now)
                    target = self.integrator.step(smooth, dt)
                else:
                    self.integrator.hold()
                    target = list(self.integrator.target) if self.integrator.target is not None else [0.0] * CTRL

                for idx, side in self.integrator.rebound_events:
                    self.emit(
                        f"J{idx + 1} 边界回弹（{'上限' if side > 0 else '下限'}），"
                        f"目标 {self.integrator.target[idx]:.1f}°"
                    )
                    self.log.log(
                        "rebound",
                        joint=idx + 1,
                        side=side,
                        target=round(self.integrator.target[idx], 3),
                    )

                if self.pregrasp_pending:
                    if self.integrator.goto is None or now >= self.pregrasp_deadline:
                        self.pregrasp_pending = False
                        self.emit("预对齐完成，开始夹紧")
                        self._start_grasp()

                if self.j7_target is None and self.prev_q is not None:
                    self.j7_target = self.prev_q[6]
                if not self.armed or self.integrator.goto is not None:
                    self.j7_velocity = 0.0
                if self.j7_target is not None and self.armed and self.integrator.goto is None:
                    lo, hi = self.j7_limit
                    cmd7 = j7_cmd
                    if self.j7_goto is not None and abs(cmd7) < 1e-6:
                        # Broker J7 goto: move toward the requested angle at a
                        # controlled rate; manual D-pad input cancels it.
                        step = (
                            J7_MAX_VEL_DEG_S
                            * (1.0 if self.j7_goto_fast else GOTO_SCALE)
                            * dt
                        )
                        delta = self.j7_goto - self.j7_target
                        if abs(delta) <= step:
                            self.j7_target = self.j7_goto
                            self.j7_goto = None
                        else:
                            self.j7_target += math.copysign(step, delta)
                        self.j7_target = clamp(self.j7_target, lo, hi)
                        self.j7_velocity = 0.0
                        self.j7_rebound_latched = 0
                        cmd7 = 0.0
                    else:
                        if abs(cmd7) > 1e-6:
                            self.j7_goto = None
                        if self.j7_rebound_latched > 0:
                            if cmd7 > 0:
                                cmd7 = 0.0
                            else:
                                self.j7_rebound_latched = 0
                        elif self.j7_rebound_latched < 0:
                            if cmd7 < 0:
                                cmd7 = 0.0
                            else:
                                self.j7_rebound_latched = 0
                        max_dv = J7_MAX_VEL_DEG_S * J7_ACCEL_SCALE * dt
                        self.j7_velocity += clamp(
                            cmd7 - self.j7_velocity, -max_dv, max_dv
                        )
                        self.j7_target = clamp(
                            self.j7_target + self.j7_velocity * dt, lo, hi
                        )
                    if cmd7 > 0 and self.j7_target >= hi - J7_REBOUND_ZONE_DEG:
                        self.j7_target = (
                            hi - J7_REBOUND_ZONE_DEG - J7_REBOUND_INSET_DEG
                        )
                        self.j7_velocity = 0.0
                        self.j7_rebound_latched = 1
                        self.emit(
                            f"J7 边界回弹（上限），目标 {self.j7_target:.1f}°"
                        )
                        self.log.log(
                            "rebound", joint=7, side=1,
                            target=round(self.j7_target, 3),
                        )
                    elif cmd7 < 0 and self.j7_target <= lo + J7_REBOUND_ZONE_DEG:
                        self.j7_target = (
                            lo + J7_REBOUND_ZONE_DEG + J7_REBOUND_INSET_DEG
                        )
                        self.j7_velocity = 0.0
                        self.j7_rebound_latched = -1
                        self.emit(
                            f"J7 边界回弹（下限），目标 {self.j7_target:.1f}°"
                        )
                        self.log.log(
                            "rebound", joint=7, side=-1,
                            target=round(self.j7_target, 3),
                        )
                    elif (self.j7_target == lo and self.j7_velocity < 0) or (
                        self.j7_target == hi and self.j7_velocity > 0
                    ):
                        self.j7_velocity = 0.0

                q_deg = None
                status = self.broker_last_status
                try:
                    q_deg = self.arm.read_joints_deg()
                    if self.prev_q is not None:
                        jump = max(abs(a - b) for a, b in zip(q_deg, self.prev_q))
                        if jump > MAX_LOOP_JUMP_DEG:
                            self.emit(f"反馈跳变 {jump:.1f}°，停止运动。")
                            self.log.log(
                                "feedback_jump",
                                prev_deg=[round(x, 3) for x in self.prev_q],
                                q_deg=[round(x, 3) for x in q_deg],
                            )
                            self._latch_needs_recovery(
                                None,
                                q_deg,
                                reason=f"feedback jump {jump:.1f} deg",
                            )
                            break
                    self.prev_q = list(q_deg)
                    self._broker_publish(q_deg, status or self.broker_last_status)
                    for i in range(CTRL):
                        lead = target[i] - q_deg[i]
                        if abs(lead) > MAX_LEAD_DEG:
                            target[i] = q_deg[i] + math.copysign(MAX_LEAD_DEG, lead)
                    if self.armed and self.integrator.goto is None:
                        for i in range(CTRL):
                            lead = target[i] - q_deg[i]
                            if abs(lead) >= MAX_LEAD_DEG * 0.95:
                                if self.track_ref[i] is None:
                                    self.track_ref[i] = q_deg[i]
                                    self.track_since[i] = now
                                elif abs(q_deg[i] - self.track_ref[i]) >= TRACK_EPS_DEG:
                                    self.track_ref[i] = q_deg[i]
                                    self.track_since[i] = now
                                elif now - self.track_since[i] >= TRACK_STALL_S:
                                    target[i] = q_deg[i]
                                    self.integrator.target[i] = q_deg[i]
                                    self.integrator.velocity[i] = 0.0
                                    self.track_ref[i] = None
                                    self.track_since[i] = 0.0
                                    self.emit(
                                        f"J{i + 1} 跟踪受阻，目标回拉到实测 "
                                        f"{q_deg[i]:.1f}°"
                                    )
                                    self.log.log(
                                        "tracking_rebound",
                                        joint=i + 1,
                                        q=round(q_deg[i], 3),
                                    )
                            else:
                                self.track_ref[i] = None
                                self.track_since[i] = 0.0
                    else:
                        self.track_ref = [None] * CTRL
                        self.track_since = [0.0] * CTRL
                    self.integrator.target = list(target)
                    if now - self.last_log >= 0.25:
                        status = self.arm.read_status()
                        self.broker_last_status = status
                        self.last_log = now
                        if (
                            status.get("driver_faults")
                            or status.get("errors")
                            or status.get("arm_status") != "NORMAL"
                            or len(status.get("enabled", [])) != JOINTS
                            or not all(status.get("enabled", []))
                        ):
                            self.emit(f"运行时状态异常：{status}")
                            self.log.log(
                                "runtime_fault",
                                status=status,
                                q_deg=[round(x, 3) for x in q_deg],
                                action="stop_hold_needs_recovery",
                            )
                            self._latch_needs_recovery(
                                status,
                                q_deg,
                                reason=(
                                    f"runtime status {status.get('arm_status')}"
                                    if status.get("arm_status") != "NORMAL"
                                    else "driver fault/disabled joint"
                                ),
                            )
                            break
                except Exception as exc:  # noqa: BLE001
                    self.emit(f"读反馈失败: {exc}")
                    self.running = False
                    break

                if self.args.execute and active:
                    rail = self._stick_rail_update(self.last_raw_axes, now, q_deg)
                    if rail is not None:
                        self._handle_stick_runaway(rail, q_deg, status)
                        break
                    lean = self._backward_lean_trigger(q_deg, target)
                    if lean is not None:
                        self._handle_backward_lean(lean, q_deg, status)
                        break
                    j7_hold = self.j7_target if self.j7_target is not None else q_deg[6]
                    full = [math.radians(x) for x in target] + [math.radians(j7_hold)]
                    try:
                        if self.args.mode == "planned":
                            self._send_planned(full, now)
                        else:
                            self._send_servo(full, now)
                        self.last_safe_target = list(target[:CTRL])
                    except Exception as exc:  # noqa: BLE001
                        self.emit(f"运动下发失败: {type(exc).__name__}: {exc}")
                        self.log.log("move_error", error=str(exc))
                        self.running = False
                        break

                # L3: hold = manual close, double-click = feedback grasp.
                # R3: hold = manual open, double-click = fast release.
                if self.args.execute and self.motion_ready and self.armed:
                    if self.edge(state, "lstick"):
                        self._on_gripper_press("lstick", now)
                    if self.edge(state, "rstick"):
                        self._on_gripper_press("rstick", now)
                    if not state.pressed("lstick") and self.gripper_mode == "manual_closing":
                        self._finish_manual()
                    if not state.pressed("rstick") and self.gripper_mode == "manual_opening":
                        self._finish_manual()
                    self._update_gripper(now)

                if self.record.state == "recording" and now - self.last_record_grip >= 0.5:
                    # Reuse the teleop's single CAN link/reader; this only
                    # refreshes the cached gripper width for raw samples.
                    self.last_record_grip = now
                    try:
                        grip = self.arm.read_gripper()
                        if grip is not None:
                            self.gripper_last_status = grip
                    except Exception:  # noqa: BLE001 - recording must not stop motion
                        pass
                self.record.set_pose(
                    q_deg, self.gripper_last_status, teleop_armed=self.armed
                )
                self.record.maybe_sample(wall)
                self.record.write_status(now=wall)

                if q_deg is not None:
                    grip_value = None
                    if isinstance(self.gripper_last_status, dict):
                        value = self.gripper_last_status.get("value")
                        if isinstance(value, (int, float)):
                            grip_value = float(value)
                    self.pose.write(
                        q_deg,
                        gripper=grip_value,
                        armed=self.armed,
                        execute=self.args.execute,
                        mock=self.args.mock,
                        mode=self.mode_label,
                    )

                if now - self.last_state_log >= STATE_LOG_INTERVAL_S:
                    self.last_state_log = now
                    self.log.log(
                        "state",
                        q_deg=[round(x, 3) for x in q_deg] if q_deg else None,
                        target_deg=[round(x, 3) for x in target],
                        j7_target_deg=(
                            round(self.j7_target, 3)
                            if self.j7_target is not None
                            else None
                        ),
                        command=command,
                        smoothed=smooth,
                        armed=self.armed,
                        speed=SPEED_LEVELS[self.speed_level],
                        gamepad=state.to_dict(),
                        status=status,
                        record={
                            "state": self.record.state,
                            "armed": self.record.recording_armed,
                            "samples": self.record.sample_count,
                            "estop_combo": self.record.estop_combo,
                        },
                    )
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
        # Always finalize the raw recording and publish a final status before
        # the CAN link closes.  This never disables the arm (existing policy).
        try:
            self.record.close()
        except Exception:  # noqa: BLE001 - shutdown must not raise
            pass
        if self.broker is not None:
            try:
                self.broker.close()
            except Exception:  # noqa: BLE001 - shutdown must not raise
                pass
            self.broker = None
        if self.gamepad is not None:
            try:
                self.gamepad.close()
            except Exception:
                pass
            self.gamepad = None
        if self.arm is not None:
            try:
                self.arm.close()
            except Exception:
                pass
            self.arm = None
        self.log.log("stop")
        self.log.close()
        print("\n已退出 NERO 手柄直控。")


def gripper_cli() -> int:
    parser = argparse.ArgumentParser(
        description="NERO gripper open/close/status (enables arm + holds current pose first)"
    )
    parser.add_argument("--open", action="store_true", help="开到 0.08 m")
    parser.add_argument("--close", action="store_true", help="关到 0.04 m")
    parser.add_argument("--value", type=float, default=None, help="目标宽度 m，例如 0.06")
    parser.add_argument("--force", type=float, default=1.0, help="夹持力 N，默认 1.0")
    parser.add_argument("--seconds", type=float, default=2.0, help="命令流持续时间")
    parser.add_argument("--interface", default=config.can_interface())
    parser.add_argument("--channel", default=config.can_channel())
    parser.add_argument("--bitrate", type=int, default=config.can_bitrate())
    parser.add_argument("--firmware", default="auto")
    args = parser.parse_args()
    if args.open and args.close:
        print("--open 与 --close 不能同时使用")
        return 2
    value = args.value
    if args.open:
        value = 0.08
    if args.close:
        value = 0.04
    if value is not None:
        value = clamp(float(value), 0.0, 0.1)
    force = clamp(float(args.force), 0.0, 3.0)

    ns = argparse.Namespace(
        firmware=args.firmware,
        interface=args.interface,
        channel=args.channel,
        bitrate=args.bitrate,
    )
    arm = NeroArm(ns)
    try:
        arm.connect()
        q = arm.read_joints_deg(stable=True)
        status = arm.read_status()
        print("joints:", [round(x, 2) for x in q])
        print("arm:", status.get("arm_status"), "enabled:", status.get("enabled"))
        if status.get("driver_faults"):
            print("驱动器故障:", status["driver_faults"])
            if value is not None:
                print("存在驱动器故障，拒绝使能/夹爪运动。先检查 J7/线缆/机械限位并清错。")
                return 2
        if value is not None:
            if not arm.enable_all():
                print("全轴使能失败，夹爪不会动。")
                return 2
            q2 = arm.read_joints_deg(stable=True)
            delta = max(abs(a - b) for a, b in zip(q2, q))
            if delta > 10.0:
                print(f"反馈跳变 {delta:.1f}°，拒绝保持/夹爪运动。")
                return 2
            q_hold = [math.radians(x) for x in q2]
            print("hold:", [round(x, 2) for x in q2])
            arm.set_speed(5)
            arm.set_move_j_mode()
            for _ in range(3):
                arm.move_j(q_hold)
                time.sleep(0.1)
            time.sleep(0.8)
            status = arm.read_status()
            print("arm after enable/hold:", status.get("arm_status"), "enabled:", status.get("enabled"))
        g = arm.arm.init_effector("agx_gripper")
        time.sleep(0.3)

        def show(tag):
            gs = g.get_gripper_status()
            if gs is None:
                print(tag, "None")
                return None
            msg = gs.msg
            fs = msg.foc_status
            print(
                tag,
                f"value={msg.value:.5f}m force={msg.force:.3f}N mode={msg.mode} "
                f"enabled={fs.driver_enable_status} homing={fs.homing_status} "
                f"err={fs.driver_error_status} hz={gs.hz:.0f}",
            )
            return msg.value

        show("start")
        if value is not None:
            count = max(1, int(max(0.2, args.seconds) * 20))
            print(f"stream move_gripper_m({value:.3f}, {force:.2f}) x{count} @20Hz")
            for i in range(count):
                g.move_gripper_m(value, force)
                time.sleep(0.05)
                if i % 10 == 9:
                    show(f"  +{(i + 1) * 0.05:.2f}s")
        show("final")
        return 0
    except Exception as exc:  # noqa: BLE001
        print(f"夹爪测试失败: {type(exc).__name__}: {exc}")
        return 1
    finally:
        arm.close()


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="NERO 7 轴 / 基础 6 自由度 CAN 手柄遥操",
        epilog="子命令: gripper --open/--close/--value（命令行夹爪测试）",
    )
    p.add_argument("--list", action="store_true", help="列出手柄后退出")
    p.add_argument("--monitor", type=float, default=None, help="只打印手柄轴/键 N 秒")
    p.add_argument("--dry-run", action="store_true", help="只读/只算目标，不发运动")
    p.add_argument("--execute", action="store_true", help="真实下发 move_js/move_j")
    p.add_argument("--mock", action="store_true", help="假臂模式：不连 CAN")
    p.add_argument("--yes", action="store_true", help="跳过 Enter 确认")
    p.add_argument("--duration", type=float, default=None, help="运行 N 秒后退出")
    p.add_argument("--rate", type=float, default=50.0, help="控制循环频率，默认 50 Hz（伺服流）")
    p.add_argument(
        "--mode",
        choices=("auto", "servo", "planned"),
        default="auto",
        help="auto=move_js 50Hz，失败回退 move_j 20Hz；servo=强制 move_js；planned=move_j 20Hz",
    )
    p.add_argument("--home", default="0,0,0,0,0,0", help="Home 目标 J1..J6（度），默认全 0")
    p.add_argument("--semantic-map", default="", help="语义方向映射 JSON；左摇杆前后左右使用该映射")
    p.add_argument("--teach-semantic", default="", help="教学模式：输出语义方向映射 JSON")
    p.add_argument("--semantic-speed", type=float, default=20.0, help="语义方向最大关节速度 deg/s（100%% 档）")
    p.add_argument("--window-ms", type=float, default=120.0, help="速度滑动窗口毫秒")
    p.add_argument("--stop-ramp-ms", type=float, default=180.0, help="锁存失能后重发保持目标的时间（毫秒）")
    p.add_argument("--speed-level", type=int, default=1, help="速度档索引 0..4")
    p.add_argument("--stick-rail", type=float, default=STICK_RAIL)
    p.add_argument("--stick-rail-s", type=float, default=STICK_RAIL_S)
    p.add_argument("--stick-neutral-s", type=float, default=STICK_NEUTRAL_S)
    p.add_argument("--j2-backward-limit", type=float, default=J2_BACKWARD_LIMIT)
    p.add_argument("--j4-lean-limit", type=float, default=J4_LEAN_LIMIT)
    p.add_argument("--j7-sign", type=float, default=1.0, choices=(-1.0, 1.0), help="J7 方向：+1 或 -1")
    p.add_argument("--signs", default="-1,-1,-1,1,1,1", help="J1..J6 方向，逗号分隔 +1/-1")
    p.add_argument("--estop-button", default="capture", help="电子急停按键名，默认 capture")
    p.add_argument("--gripper-force", type=float, default=1.0, help="夹爪力 N，默认 1.0")
    p.add_argument("--grasp-force", type=float, default=3.0, help="双击抓取力 N，默认 3.0（最大）")
    p.add_argument("--manual-grip-force", type=float, default=1.0, help="长按手动闭合的力 N，默认 1.0")
    p.add_argument("--pregrasp-j2", type=float, default=80.0, help="双击抓取前 J2 目标角，默认 80°")
    p.add_argument("--pregrasp-j4", type=float, default=0.0, help="双击抓取前 J4 目标角，默认 0°")
    p.add_argument("--pregrasp-max-delta", type=float, default=12.0, help="预对齐单次最大角度，默认 12°")
    p.add_argument("--pregrasp-timeout-ms", type=float, default=2500.0, help="预对齐超时 ms")
    p.add_argument("--no-pregrasp", action="store_true", help="关闭双击前的 J2/J4 水平预对齐")
    p.add_argument("--release-force", type=float, default=3.0, help="松开力 N，默认 3.0")
    p.add_argument("--release-time-ms", type=float, default=1000.0, help="松开最长时间 ms")
    p.add_argument("--gripper-rate", type=float, default=0.03, help="夹爪开合速度 m/s，默认 0.03")
    p.add_argument("--gripper-max", type=float, default=0.08, help="夹爪最大宽度 m，默认 0.08")
    p.add_argument("--interface", default=config.can_interface(), help="python-can interface (RA_CAN_INTERFACE): agx_cando | gs_usb | socketcan")
    p.add_argument("--channel", default=config.can_channel())
    p.add_argument("--bitrate", type=int, default=config.can_bitrate())
    p.add_argument("--firmware", default="auto", help="NERO 固件档: auto/v121/v120/v112/v111/default")
    p.add_argument("--log-dir", default=str(config.data_dir() / "logs" / "nero-teleop"))
    p.add_argument(
        "--pose-file",
        default=os.environ.get("ARM_POSE", ""),
        help="compact live pose JSON; default <RA_DATA_DIR>/arm-pose.json",
    )
    p.add_argument("--stop-file", default="", help="graceful exit when this file appears; default <RA_DATA_DIR>/STOP")
    p.add_argument(
        "--record-control",
        default=os.environ.get("ARM_RECORD_CONTROL", ""),
        help="recording control JSON; default <RA_DATA_DIR>/arm-record-control.json",
    )
    p.add_argument(
        "--record-dir",
        default=os.environ.get("ARM_RECORD_DIR", ""),
        help="raw recording JSONL dir; default <RA_DATA_DIR>/arm-recordings",
    )
    p.add_argument(
        "--record-status",
        default=os.environ.get("ARM_RECORD_STATUS", ""),
        help="recording status JSON; default <RA_DATA_DIR>/arm-record-status.json",
    )
    p.add_argument(
        "--broker-port",
        type=int,
        default=config.broker_port(),
        help="arm broker port on 127.0.0.1 (RA_BROKER_PORT)",
    )
    p.add_argument(
        "--broker-status",
        default=os.environ.get("RA_BROKER_STATUS", ""),
        help="broker status JSON (RA_BROKER_STATUS); default chosen by the broker",
    )
    p.add_argument(
        "--no-broker",
        action="store_true",
        help="disable the local multi-client IPC broker",
    )
    p.add_argument(
        "--parent-pid",
        type=int,
        default=0,
        help="exit when this supervising process PID disappears (0 = no watchdog)",
    )
    p.add_argument(
        "--learn-rest",
        action="store_true",
        help="sample and save this controller's raw resting centers, then start",
    )
    p.add_argument(
        "--force-rest",
        action="store_true",
        help="allow --learn-rest to replace a baseline that differs materially",
    )
    p.add_argument(
        "--probe-centers",
        default="",
        help="JSON stick centers measured by a supervisor probe; refuse if this process differs",
    )
    p.add_argument(
        "--record-selftest",
        action="store_true",
        help="只测录制控制/状态状态机（不连 CAN、不打开手柄）",
    )
    return p.parse_args()


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "gripper":
        sys.argv.pop(1)
        return gripper_cli()

    args = parse_args()
    if not (0.0 <= args.gripper_force <= 3.0):
        print("--gripper-force 必须在 0..3 N")
        return 2
    if args.gripper_rate < 0 or args.gripper_max <= 0:
        print("--gripper-rate 必须 ≥0，--gripper-max 必须 >0")
        return 2
    if args.execute and args.dry_run:
        print("--execute 与 --dry-run 不能同时使用")
        return 2
    if args.execute and args.mock:
        print("--execute 与 --mock 不能同时使用")
        return 2

    if args.record_selftest:
        from record_hook import selftest

        return selftest()

    if args.list:
        from gamepad import list_controllers

        try:
            controllers = list_controllers()
        except GamepadError as exc:
            print(f"手柄错误: {exc}")
            return 2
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
            app.monitor_gamepad(args.monitor)
        finally:
            gamepad.close()
        return 0
    if not app.connect_arm():
        app.shutdown()
        return 2
    return app.run()


if __name__ == "__main__":
    raise SystemExit(main())
