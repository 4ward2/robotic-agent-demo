#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""File-based recording hook for the NERO gamepad teleop.

A supervising UI owns the recording controls and must not open a second control channel to
the teleop.  Instead it writes one tiny JSON command file:

    <RA_DATA_DIR>/arm-record-control.json
    {"seq": 7, "action": "arm|disarm|start|pause|resume|stop", "ts": ...}

The teleop applies commands with a strictly newer ``seq`` at ~20 Hz and
publishes its state, elapsed time, sample count and current pose to:

    <RA_DATA_DIR>/arm-record-status.json

While recording, measured joint angles (and the already-read gripper status)
are written at ~50 Hz to ``<RA_DATA_DIR>/arm-recordings/record-YYYYmmdd-HHMMSS.jsonl``.

This module contains no CAN code and no pygame import, so its state machine can
be tested without an arm or a controller:

    python record_hook.py --selftest

Capture semantics are implemented here as pure state helpers; the teleop loop
still owns the actual button read and the e-stop call:

* recording not armed -> the existing Capture e-stop is untouched;
* recording armed     -> Capture short press = start / pause / resume,
                          Capture hold >= 1.0 s = stop and finalize,
                          L + R held >= 0.15 s = edge-triggered e-stop.
"""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Callable

SAMPLE_HZ = 50.0
STATUS_HZ = 5.0
CONTROL_POLL_S = 1.0 / 20.0
LONG_PRESS_S = 1.0
ESTOP_COMBO_DEBOUNCE_S = 0.15
RECORD_DIR_NAME = "arm-recordings"
STATUS_NAMES = (
    "idle",
    "armed",
    "recording",
    "paused",
    "stopping",
    "stopped",
    "error",
)
RECORD_ACTIONS = ("arm", "disarm", "start", "pause", "resume", "stop")


def data_home() -> Path:
    """Base folder for the recording control/status files (RA_DATA_DIR)."""
    from _paths import data_dir

    return data_dir()


def default_control_path() -> Path:
    raw = os.environ.get("ARM_RECORD_CONTROL", "").strip()
    return Path(raw) if raw else data_home() / "arm-record-control.json"


def default_status_path() -> Path:
    raw = os.environ.get("ARM_RECORD_STATUS", "").strip()
    return Path(raw) if raw else data_home() / "arm-record-status.json"


def default_record_dir() -> Path:
    raw = os.environ.get("ARM_RECORD_DIR", "").strip()
    return Path(raw) if raw else data_home() / RECORD_DIR_NAME


def _read_json(path: Path) -> dict[str, Any] | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    return value if isinstance(value, dict) else None


def _atomic_write(path: Path, payload: dict[str, Any]) -> bool:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
        tmp.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        os.replace(tmp, path)
        return True
    except Exception:
        return False


def _safe_float(value: Any) -> float | None:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def _clean_joints(values: Any) -> list[float] | None:
    if not isinstance(values, (list, tuple)) or len(values) < 7:
        return None
    joints: list[float] = []
    for value in values[:7]:
        number = _safe_float(value)
        if number is None:
            return None
        joints.append(round(number, 3))
    return joints


def _clean_gripper(status: Any) -> dict[str, float] | None:
    """Convert the teleop's gripper status row into the raw sample shape."""
    if not isinstance(status, dict):
        return None
    width = _safe_float(status.get("width_m", status.get("value")))
    force = _safe_float(status.get("force_n", status.get("force")))
    if width is None:
        return None
    result = {"width_m": round(width, 5)}
    if force is not None:
        result["force_n"] = round(abs(force), 3)
    return result


class RecordController:
    """Deterministic arming / recording / pause state machine.

    All time values are epoch seconds.  Methods accept an explicit ``now`` so
    tests can drive the machine without sleeping.  Disk failures are surfaced
    through the status ``error`` field and never raise into the control loop.
    """

    def __init__(
        self,
        control_path: str | Path | None = None,
        record_dir: str | Path | None = None,
        status_path: str | Path | None = None,
        *,
        sample_hz: float = SAMPLE_HZ,
        execution: str = "unknown",
        pid: int | None = None,
        now: float | None = None,
    ) -> None:
        self.control_path = Path(control_path) if control_path else default_control_path()
        self.record_dir = Path(record_dir) if record_dir else default_record_dir()
        self.status_path = Path(status_path) if status_path else default_status_path()
        self.sample_hz = max(1.0, float(sample_hz))
        self.execution = str(execution)
        self.pid = int(os.getpid() if pid is None else pid)
        self.teleop_started_at = time.time() if now is None else float(now)
        self.state = "idle"
        self.recording_armed = False
        self.teleop_armed = False
        self.q_deg: list[float] | None = None
        self.gripper: dict[str, float] | None = None
        self.raw_path: Path | None = None
        self.sample_count = 0
        self.skipped_samples = 0
        self.error: str | None = None
        self.last_control_error: str | None = None
        self.finalize_reason: str | None = None
        self.recording_started_at: float | None = None
        self.stopped_at: float | None = None
        self._active_elapsed = 0.0
        self._segment_started: float | None = None
        self._last_sample = 0.0
        self._last_status = 0.0
        self._last_control_poll = 0.0
        self._last_seq = self._read_control_seq()
        self._capture_since: float | None = None
        self._capture_long = False
        self._combo_since: float | None = None
        self._combo_latched = False
        self._segment_index = 0
        self._segment_count = 0
        self._segments: list[dict[str, Any]] = []
        self._fh: Any = None
        self._closed = False
        self._dirty = True
        self.write_status(force=True)

    # -- files -------------------------------------------------------------
    def _read_control_seq(self) -> int:
        data = _read_json(self.control_path)
        try:
            return int(data.get("seq", 0)) if data else 0
        except (TypeError, ValueError):
            return 0

    @property
    def armed(self) -> bool:
        """Whether the Scratch UI has armed the recording hook."""
        return self.recording_armed

    @property
    def estop_combo(self) -> str:
        return "l+r" if self.recording_armed else "capture"

    def elapsed_s(self, now: float | None = None) -> float:
        now = time.time() if now is None else float(now)
        elapsed = self._active_elapsed
        if self.state == "recording" and self._segment_started is not None:
            elapsed += max(0.0, now - self._segment_started)
        return round(elapsed, 3)

    # -- commands ----------------------------------------------------------
    def poll(self, now: float | None = None) -> str | None:
        """Apply the newest control command; throttled status publishing."""
        if self._closed:
            return None
        now = time.time() if now is None else float(now)
        action: str | None = None
        if now - self._last_control_poll >= CONTROL_POLL_S:
            self._last_control_poll = now
            command = _read_json(self.control_path)
            if command is not None:
                try:
                    seq = int(command.get("seq", 0))
                except (TypeError, ValueError):
                    seq = 0
                if seq > self._last_seq:
                    self._last_seq = seq
                    action = self.apply_action(str(command.get("action") or ""), now)
        self.write_status(now=now)
        return action

    def apply_action(self, action: str, now: float) -> str | None:
        """Apply one control action.  Returns the resulting event name."""
        if action not in RECORD_ACTIONS:
            self.last_control_error = f"unknown action {action!r}"
            self._dirty = True
            return None
        event: str | None = None
        if action == "arm":
            if self.state in ("idle", "stopped", "error"):
                self.state = "armed"
                self.recording_armed = True
                self.error = None
                self.finalize_reason = None
                event = "record_arm"
            elif not self.recording_armed:
                self.recording_armed = True
                event = "record_arm"
        elif action == "disarm":
            if self.state in ("recording", "paused"):
                self._finish("disarmed", now)
            self.recording_armed = False
            if self.state != "stopped":
                self.state = "idle"
            event = "record_disarm"
        elif action == "start":
            if not self.recording_armed:
                self.last_control_error = "start refused: recording is not armed"
            elif self.state == "recording":
                event = None
            elif self.state == "paused":
                self._resume(now)
                event = "record_resume"
            elif self.state in ("armed", "stopped", "error"):
                if self._begin(now):
                    event = "record_start"
        elif action == "pause":
            if self.state == "recording":
                self._pause(now)
                event = "record_pause"
            else:
                self.last_control_error = f"pause refused in state {self.state}"
        elif action == "resume":
            if self.state == "paused":
                self._resume(now)
                event = "record_resume"
            else:
                self.last_control_error = f"resume refused in state {self.state}"
        elif action == "stop":
            if self.state in ("recording", "paused"):
                self._finish("user_stop", now)
                event = "record_stop"
            elif self.state in ("armed", "stopped"):
                self.state = "stopped"
                self.stopped_at = now
                event = "record_stop"
            else:
                self.last_control_error = f"stop refused in state {self.state}"
        if event is not None:
            self._dirty = True
        return event

    # -- capture / e-stop helpers -----------------------------------------
    def capture_tick(self, pressed: bool, now: float) -> str | None:
        """Track Capture hold/release while recording is armed.

        Returns ``record_start``, ``record_pause``, ``record_resume`` or
        ``record_stop`` when a short press / long hold completes.  The caller
        only invokes this when ``self.armed`` is true; when it is false the
        teleop keeps the legacy Capture e-stop path.
        """
        if not self.recording_armed:
            self._capture_since = None
            self._capture_long = False
            return None
        if pressed:
            if self._capture_since is None:
                self._capture_since = now
                self._capture_long = False
            if (
                not self._capture_long
                and now - self._capture_since >= LONG_PRESS_S
            ):
                self._capture_long = True
                if self.state in ("recording", "paused"):
                    self._finish("capture_long_press", now)
                    return "record_stop"
                return None
            return None
        # Released.
        if self._capture_since is None:
            return None
        was_long = self._capture_long
        self._capture_since = None
        self._capture_long = False
        if was_long:
            return None
        if self.state in ("armed", "stopped", "error"):
            if self._begin(now):
                return "record_start"
            return None
        if self.state == "recording":
            self._pause(now)
            return "record_pause"
        if self.state == "paused":
            self._resume(now)
            return "record_resume"
        return None

    def estop_combo_tick(self, pressed: bool, now: float) -> bool:
        """Edge-triggered L+R e-stop used while recording is armed."""
        if not self.recording_armed:
            self._combo_since = None
            self._combo_latched = False
            return False
        if not pressed:
            self._combo_since = None
            self._combo_latched = False
            return False
        if self._combo_since is None:
            self._combo_since = now
        if (
            not self._combo_latched
            and now - self._combo_since >= ESTOP_COMBO_DEBOUNCE_S
        ):
            self._combo_latched = True
            return True
        return False

    # -- recording lifecycle ----------------------------------------------
    def _write_marker(self, event: str, now: float, **extra: Any) -> None:
        if self._fh is None:
            return
        record = {
            "ts": round(now, 6),
            "event": event,
            "segment_index": self._segment_index,
        }
        record.update(extra)
        try:
            self._fh.write(json.dumps(record, ensure_ascii=False) + "\n")
            self._fh.flush()
        except Exception as exc:  # noqa: BLE001
            self.error = f"raw marker write failed: {type(exc).__name__}: {exc}"

    def _open_segment(self, now: float) -> None:
        self._segment_index += 1
        self._segment_count = max(self._segment_count, self._segment_index)
        self._segments.append(
            {"index": self._segment_index, "start_ts": round(now, 6), "end_ts": None}
        )
        self._write_marker("segment_start", now)

    def _close_segment(self, now: float, reason: str) -> None:
        if not self._segments:
            return
        current = self._segments[-1]
        if current.get("end_ts") is None:
            current["end_ts"] = round(now, 6)
            current["reason"] = reason
        self._write_marker("segment_end", now, reason=reason)

    def _begin(self, now: float) -> bool:
        try:
            self.record_dir.mkdir(parents=True, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(now))
            path = self.record_dir / f"record-{stamp}.jsonl"
            suffix = 1
            while path.exists():
                path = self.record_dir / f"record-{stamp}-{suffix}.jsonl"
                suffix += 1
            self._fh = path.open("a", encoding="utf-8")
            self.raw_path = path
        except Exception as exc:  # noqa: BLE001 - reported, teleop keeps running
            self.error = f"cannot open raw recording: {type(exc).__name__}: {exc}"
            self.state = "error"
            self._dirty = True
            return False
        self.state = "recording"
        self.error = None
        self.last_control_error = None
        self.finalize_reason = None
        self.recording_started_at = now
        self.stopped_at = None
        self.sample_count = 0
        self.skipped_samples = 0
        self._active_elapsed = 0.0
        self._segment_started = now
        self._last_sample = 0.0
        self._segment_index = 0
        self._segment_count = 0
        self._segments = []
        self._dirty = True
        self._open_segment(now)
        self.write_status(force=True, now=now)
        return True

    def _pause(self, now: float) -> None:
        if self.state != "recording":
            return
        self._close_segment(now, "pause")
        if self._segment_started is not None:
            self._active_elapsed += max(0.0, now - self._segment_started)
        self._segment_started = None
        self.state = "paused"
        self._dirty = True
        self.write_status(force=True, now=now)

    def _resume(self, now: float) -> None:
        if self.state != "paused":
            return
        self._segment_started = now
        self._open_segment(now)
        self.state = "recording"
        self._dirty = True
        self.write_status(force=True, now=now)

    def _finish(self, reason: str, now: float) -> None:
        if self.state == "recording" and self._segment_started is not None:
            self._active_elapsed += max(0.0, now - self._segment_started)
        if self.state == "recording":
            self._close_segment(now, reason)
        self._write_marker("recording_end", now, reason=reason)
        self._segment_started = None
        self.state = "stopping"
        self.finalize_reason = reason
        self._dirty = True
        self.write_status(force=True, now=now)
        try:
            if self._fh is not None:
                self._fh.flush()
                self._fh.close()
        except Exception as exc:  # noqa: BLE001
            self.error = f"raw file close failed: {type(exc).__name__}: {exc}"
        finally:
            self._fh = None
        self.stopped_at = now
        self.state = "error" if self.error else "stopped"
        self.write_status(force=True, now=now)

    def stop_for_estop(self, now: float | None = None) -> None:
        """Finalize a live recording before the teleop applies its e-stop."""
        now = time.time() if now is None else float(now)
        if self.state in ("recording", "paused"):
            self._finish("estop", now)

    def close(self, now: float | None = None) -> None:
        """Finalize on teleop exit; idempotent and never raises."""
        if self._closed:
            return
        now = time.time() if now is None else float(now)
        if self.state in ("recording", "paused"):
            self._finish("teleop_exit", now)
        elif self.state in ("armed", "stopping"):
            self.state = "idle"
            self.stopped_at = now
        if self._fh is not None:
            try:
                self._fh.close()
            except Exception:
                pass
            self._fh = None
        self.recording_armed = False
        self._closed = True
        self._dirty = True
        self.write_status(force=True, now=now)

    # -- samples -----------------------------------------------------------
    def set_pose(
        self,
        q_deg: Any = None,
        gripper: Any = None,
        *,
        teleop_armed: bool | None = None,
    ) -> None:
        joints = _clean_joints(q_deg)
        if joints is not None:
            self.q_deg = joints
        if gripper is not None:
            cleaned = _clean_gripper(gripper)
            if cleaned is not None:
                self.gripper = cleaned
        if teleop_armed is not None:
            self.teleop_armed = bool(teleop_armed)

    def maybe_sample(
        self,
        now: float | None = None,
        *,
        q_deg: Any = None,
        gripper: Any = None,
        teleop_armed: bool | None = None,
    ) -> bool:
        """Append one 50 Hz raw sample while recording (not paused)."""
        now = time.time() if now is None else float(now)
        if q_deg is not None or gripper is not None or teleop_armed is not None:
            self.set_pose(q_deg, gripper, teleop_armed=teleop_armed)
        if self.state != "recording" or self._fh is None:
            return False
        interval = 1.0 / self.sample_hz
        if self._last_sample and now - self._last_sample < interval * 0.9:
            return False
        if self.q_deg is None:
            self.skipped_samples += 1
            return False
        sample = {
            "ts": round(now, 6),
            "q_deg": list(self.q_deg),
            "gripper": dict(self.gripper) if self.gripper else None,
            "armed": bool(self.teleop_armed),
            "segment": self._segment_index,
        }
        try:
            self._fh.write(json.dumps(sample, ensure_ascii=False) + "\n")
            self._fh.flush()
        except Exception as exc:  # noqa: BLE001 - report and stop cleanly
            self.error = f"raw sample write failed: {type(exc).__name__}: {exc}"
            self._finish("write_error", now)
            return False
        self._last_sample = now
        self.sample_count += 1
        return True

    # -- status ------------------------------------------------------------
    def status_dict(self, now: float | None = None) -> dict[str, Any]:
        now = time.time() if now is None else float(now)
        return {
            "ok": True,
            "state": self.state,
            "pid": self.pid,
            "started_at": self.recording_started_at,
            "teleop_started_at": self.teleop_started_at,
            "elapsed_s": self.elapsed_s(now),
            "sample_count": self.sample_count,
            "skipped_samples": self.skipped_samples,
            "segment_index": self._segment_index,
            "segment_count": len(self._segments),
            "segments": [dict(item) for item in self._segments],
            "q_deg": list(self.q_deg) if self.q_deg else None,
            "gripper": dict(self.gripper) if self.gripper else None,
            "raw_path": str(self.raw_path) if self.raw_path else None,
            "error": self.error,
            "last_control_error": self.last_control_error,
            "armed": self.recording_armed,
            "teleop_armed": self.teleop_armed,
            "estop_combo": self.estop_combo,
            "sample_hz": self.sample_hz,
            "execution": self.execution,
            "recording_started_at": self.recording_started_at,
            "stopped_at": self.stopped_at,
            "finalize_reason": self.finalize_reason,
            "seq": self._last_seq,
            "control_path": str(self.control_path),
            "record_dir": str(self.record_dir),
            "closed": self._closed,
            "ts": now,
        }

    def write_status(
        self,
        *,
        force: bool = False,
        now: float | None = None,
    ) -> bool:
        now = time.time() if now is None else float(now)
        if not force and now - self._last_status < 1.0 / STATUS_HZ:
            return False
        self._last_status = now
        ok = _atomic_write(self.status_path, self.status_dict(now))
        if ok:
            self._dirty = False
        return ok


def selftest() -> int:
    """Exercise the whole state machine with no CAN / no gamepad."""
    clock = [1_000_000.0]

    def tick(seconds: float = 0.02) -> float:
        clock[0] += seconds
        return clock[0]

    with tempfile.TemporaryDirectory(prefix="nero-record-selftest-", ignore_cleanup_errors=True) as tmp:
        root = Path(tmp)
        control = root / "control.json"
        status = root / "status.json"
        record_dir = root / "raw"
        controller = RecordController(
            control_path=control,
            status_path=status,
            record_dir=record_dir,
            execution="selftest",
            now=clock[0],
        )

        def command(seq: int, action: str) -> None:
            _atomic_write(control, {"seq": seq, "action": action, "ts": tick(0)})

        command(1, "arm")
        controller.poll(tick(0.06))
        assert controller.state == "armed", controller.state
        controller.set_pose([0, 10, -20, 0, 0, 0, 0], {"value": 0.06, "force": 0.1}, teleop_armed=True)

        # Short Capture press starts recording.
        assert controller.capture_tick(True, tick()) is None
        assert controller.capture_tick(False, tick(0.12)) == "record_start"
        assert controller.state == "recording"
        for _ in range(12):
            controller.maybe_sample(tick())
        assert controller.sample_count >= 8, controller.sample_count

        command(2, "pause")
        controller.poll(tick(0.06))
        assert controller.state == "paused", controller.state
        before = controller.sample_count
        controller.maybe_sample(tick())
        assert controller.sample_count == before

        command(3, "resume")
        controller.poll(tick(0.06))
        assert controller.state == "recording", controller.state
        controller.maybe_sample(tick())
        assert controller.sample_count == before + 1

        # Long Capture hold stops and finalizes.
        start = tick()
        controller.capture_tick(True, start)
        controller.capture_tick(True, start + 0.5)
        assert controller.capture_tick(True, start + 1.05) == "record_stop"
        controller.capture_tick(False, start + 1.2)
        assert controller.state == "stopped", controller.state
        assert controller.raw_path is not None and controller.raw_path.is_file()
        lines = [
            json.loads(line)
            for line in controller.raw_path.read_text(encoding="utf-8").splitlines()
            if line.strip()
        ]
        samples = [item for item in lines if "q_deg" in item]
        markers = [item for item in lines if item.get("event")]
        assert len(samples) == controller.sample_count
        assert all(len(item["q_deg"]) == 7 for item in samples)
        assert sum(1 for item in markers if item["event"] == "segment_start") == 2
        assert sum(1 for item in markers if item["event"] == "segment_end") == 2
        assert status.is_file()
        saved_status = json.loads(status.read_text(encoding="utf-8"))
        assert saved_status.get("segment_count") == 2, saved_status.get("segment_count")

        # Disarm cleans the latch; L+R helper is only active while armed.
        assert controller.estop_combo == "l+r"
        command(4, "disarm")
        controller.poll(tick(0.06))
        assert controller.state in ("idle", "stopped")
        assert controller.recording_armed is False
        assert controller.estop_combo == "capture"
        assert controller.estop_combo_tick(True, tick()) is False

        # A second L+R press is required after release.
        command(5, "arm")
        controller.poll(tick(0.06))
        press = tick()
        controller.estop_combo_tick(True, press)
        assert controller.estop_combo_tick(True, press + 0.2) is True
        assert controller.estop_combo_tick(True, press + 0.4) is False
        controller.estop_combo_tick(False, tick())
        controller.estop_combo_tick(True, tick())
        assert controller.estop_combo_tick(True, tick(0.2)) is True

        controller.close()
        final = json.loads(status.read_text(encoding="utf-8"))
        assert final["state"] in ("stopped", "idle"), final
        print(
            json.dumps(
                {
                    "ok": True,
                    "samples": len(samples),
                    "state": final["state"],
                    "raw": str(controller.raw_path),
                    "status": str(status),
                },
                ensure_ascii=False,
            )
        )
    return 0


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        raise SystemExit(selftest())
    print("usage: python record_hook.py --selftest")
    raise SystemExit(2)
