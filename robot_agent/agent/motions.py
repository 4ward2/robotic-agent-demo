"""Pre-recorded motion library: load, check, preview and play joint trajectories.

A motion is a time-stamped joint path recorded on a real arm (gamepad teleop
or a scripted demo).  Files live in ``examples/motions/`` (shipped) and
``$RA_DATA_DIR/motions/`` (your own recordings).  Format
``robot-agent-motion/1``::

    {"format": "robot-agent-motion/1", "name": "nero-pick-demo",
     "robot": "nero", "joint_count": 7, "units": "deg",
     "duration_s": 49.8, "description": "...",
     "samples": [{"t": 0.0, "q": [..7..]}, ...],
     "gripper": [{"t": 0.0, "width_m": 0.0}, ...]}        # optional

The legacy recorder formats (``{"kind": "nero_trajectory", "samples": ...}``
and ``{"robot": "piper", "points": ...}``) load as well.

Playback goes through the broker like every other client, so the owner's
soft limits, step guard, lead cap and ramp still apply.  It is a preview
unless ``execute=True``:

1. check the motion against the live arm (joint count, soft limits,
   distance to the start pose);
2. move to the start pose in segments below the broker's 60 deg step guard
   and wait until the arm settles there;
3. stream the interpolated path at ``rate_hz`` with a time scale ``speed``
   (0.5 = half speed), sending gripper changes when the motion has them;
4. wait for the final pose to settle and report the end error.

A ``threading.Event`` passed as ``stop_event`` aborts between samples and
sends ``hold``.
"""

from __future__ import annotations

import bisect
import json
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from robot_agent import config

FORMAT = "robot-agent-motion/1"
REPO_MOTIONS = Path(__file__).resolve().parents[2] / "examples" / "motions"
MAX_SEGMENT_DEG = 45.0  # below the broker's 60 deg single-command step guard
MAX_SPEED_SCALE = 1.5
# A recording may graze the hardware limit (e.g. NERO J7 at 89.9 deg while the
# broker's soft limit is 87 deg).  Excursions up to this many degrees past the
# soft limit are clipped to the soft limit with a warning; larger ones block.
CLIP_TOLERANCE_DEG = 5.0
DEFAULT_RATE_HZ = 25.0


@dataclass
class Motion:
    name: str
    robot: str
    joint_count: int
    times: list[float]
    joints: list[list[float]]
    description: str = ""
    gripper: list[tuple[float, float]] = field(default_factory=list)
    path: str | None = None

    @property
    def duration_s(self) -> float:
        return self.times[-1] if self.times else 0.0

    @property
    def start(self) -> list[float]:
        return list(self.joints[0])

    @property
    def end(self) -> list[float]:
        return list(self.joints[-1])

    def at(self, t: float) -> list[float]:
        """Joint pose at time ``t`` (linear interpolation, clamped to the ends)."""
        if t <= self.times[0]:
            return list(self.joints[0])
        if t >= self.times[-1]:
            return list(self.joints[-1])
        i = bisect.bisect_right(self.times, t) - 1
        t0, t1 = self.times[i], self.times[i + 1]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return [x + (y - x) * a for x, y in zip(self.joints[i], self.joints[i + 1])]

    def gripper_at(self, t: float) -> float | None:
        if not self.gripper:
            return None
        i = bisect.bisect_right([g[0] for g in self.gripper], t) - 1
        return self.gripper[max(0, i)][1]

    def ranges(self) -> list[tuple[float, float]]:
        return [(min(col), max(col)) for col in zip(*self.joints)]

    def peak_speed_deg_s(self) -> float:
        peak = 0.0
        for i in range(1, len(self.times)):
            dt = self.times[i] - self.times[i - 1]
            if dt <= 0:
                continue
            step = max(abs(a - b) for a, b in zip(self.joints[i], self.joints[i - 1]))
            peak = max(peak, step / dt)
        return peak

    def summary(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "robot": self.robot,
            "joint_count": self.joint_count,
            "duration_s": round(self.duration_s, 2),
            "samples": len(self.times),
            "description": self.description,
            "has_gripper": bool(self.gripper),
            "start_deg": [round(v, 2) for v in self.start],
            "end_deg": [round(v, 2) for v in self.end],
            "peak_speed_deg_s": round(self.peak_speed_deg_s(), 1),
        }


# -- loading -------------------------------------------------------------------
def parse_motion(data: dict[str, Any], name: str | None = None, path: str | None = None) -> Motion:
    if not isinstance(data, dict):
        raise ValueError("motion file must be a JSON object")
    points = data.get("samples") or data.get("points")
    if not isinstance(points, list) or len(points) < 2:
        raise ValueError("motion needs at least 2 samples")
    robot = str(data.get("robot") or ("nero" if data.get("kind") == "nero_trajectory" else "unknown")).lower()
    times: list[float] = []
    joints: list[list[float]] = []
    gripper: list[tuple[float, float]] = []
    for p in points:
        t = float(p["t"])
        q = [float(v) for v in p["q"]]
        if not all(math.isfinite(v) for v in q) or not math.isfinite(t):
            raise ValueError("motion contains non-finite values")
        if times and t <= times[-1]:
            continue  # drop duplicate / out-of-order stamps
        if joints and len(q) != len(joints[0]):
            raise ValueError("inconsistent joint count inside motion")
        times.append(t)
        joints.append(q)
        g = p.get("gripper")
        if isinstance(g, (int, float)):
            gripper.append((t, float(g)))
    for g in data.get("gripper") or []:
        gripper.append((float(g["t"]), float(g["width_m"])))
    gripper.sort()
    if len(times) < 2:
        raise ValueError("motion needs at least 2 distinct time stamps")
    t0 = times[0]
    times = [t - t0 for t in times]
    gripper = [(t - t0, w) for t, w in gripper]
    count = int(data.get("joint_count") or len(joints[0]))
    if count != len(joints[0]):
        raise ValueError(f"joint_count={count} but samples have {len(joints[0])} values")
    return Motion(
        name=str(data.get("name") or name or "motion"),
        robot=robot,
        joint_count=count,
        times=times,
        joints=joints,
        description=str(data.get("description") or ""),
        gripper=gripper,
        path=path,
    )


def library_dirs() -> list[Path]:
    return [REPO_MOTIONS, config.data_dir() / "motions"]


def list_motions() -> list[dict[str, Any]]:
    seen: dict[str, dict[str, Any]] = {}
    for folder in library_dirs():
        if not folder.is_dir():
            continue
        for path in sorted(folder.glob("*.json")):
            try:
                motion = load_motion(path)
            except (ValueError, KeyError, TypeError, OSError, json.JSONDecodeError) as exc:
                seen[path.stem] = {"name": path.stem, "error": str(exc)}
                continue
            info = motion.summary()
            info["source"] = "examples" if folder == REPO_MOTIONS else "user"
            seen[motion.name] = info  # user recordings override shipped ones
    return list(seen.values())


def load_motion(name_or_path: str | Path) -> Motion:
    path = Path(name_or_path)
    if not path.suffix and not path.exists():
        for folder in reversed(library_dirs()):  # user folder wins
            candidate = folder / f"{name_or_path}.json"
            if candidate.exists():
                path = candidate
                break
    if not path.exists():
        raise ValueError(f"motion not found: {name_or_path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    return parse_motion(data, name=path.stem, path=str(path))


# -- checks ----------------------------------------------------------------------
def check_motion(motion: Motion, q_now: list[float] | None,
                 soft_limits: list[tuple[float, float]] | None) -> list[str]:
    """Problems that block playback on the live arm (empty list = OK)."""
    return _limit_report(motion, q_now, soft_limits)[0]


def _limit_report(motion: Motion, q_now: list[float] | None,
                  soft_limits: list[tuple[float, float]] | None) -> tuple[list[str], list[str]]:
    problems: list[str] = []
    warnings: list[str] = []
    if q_now is not None and len(q_now) != motion.joint_count:
        problems.append(f"motion is for a {motion.joint_count}-joint arm ({motion.robot}), "
                        f"the connected arm reports {len(q_now)} joints")
        return problems, warnings
    if soft_limits:
        for j, ((lo, hi), (mn, mx)) in enumerate(zip(soft_limits, motion.ranges()), start=1):
            over = max(lo - mn, mx - hi, 0.0)
            if over <= 1e-6:
                continue
            text = f"J{j} range [{mn:.1f}, {mx:.1f}] deg leaves soft limits [{lo:.1f}, {hi:.1f}]"
            if over <= CLIP_TOLERANCE_DEG:
                warnings.append(text + f" by {over:.1f} deg; clipped to the soft limit")
            else:
                problems.append(text)
    return problems, warnings


def clip(q: list[float], soft_limits: list[tuple[float, float]] | None) -> list[float]:
    if not soft_limits:
        return list(q)
    return [min(max(v, lo), hi) for v, (lo, hi) in zip(q, soft_limits)]


def segments(start: list[float], target: list[float], max_step: float = MAX_SEGMENT_DEG) -> list[list[float]]:
    span = max(abs(b - a) for a, b in zip(start, target))
    n = max(1, math.ceil(span / max_step))
    return [[a + (b - a) * k / n for a, b in zip(start, target)] for k in range(1, n + 1)]


# -- playback ----------------------------------------------------------------------
class MotionPlayer:
    """Plays a :class:`Motion` through an agent transport (broker or fake)."""

    def __init__(self, transport, emit: Callable[[dict], None] | None = None):
        self.transport = transport
        self.emit = emit or (lambda _event: None)

    def _live(self) -> tuple[list[float] | None, list[tuple[float, float]] | None, dict]:
        state = self.transport.raw_state()
        q = [float(v) for v in (state.get("q_deg") or [])] or None
        soft = state.get("soft_limits_deg")
        limits = [tuple(map(float, pair)) for pair in soft] if soft else None
        if limits is None and q is not None and len(q) == 7:
            from robot_agent.arm import kinematics

            limits = [tuple(map(float, pair)) for pair in kinematics.DEFAULT_LIMITS_DEG]
        return q, limits, state

    def preview(self, motion: Motion, speed: float = 0.5) -> dict[str, Any]:
        speed = _clamp_speed(speed)
        q, limits, state = self._live()
        problems, warnings = _limit_report(motion, q, limits)
        approach = None
        start = clip(motion.start, limits)
        if q is not None and len(q) == motion.joint_count:
            approach = round(max(abs(a - b) for a, b in zip(q, start)), 2)
        return {
            "motion": motion.summary(),
            "speed": speed,
            "play_time_s": round(motion.duration_s / speed, 1),
            "approach_max_deg": approach,
            "approach_segments": len(segments(q, start)) if approach else 0,
            "problems": problems,
            "warnings": warnings,
            "ok": not problems,
            "blocked": state.get("dry_run") and "broker is in dry-run mode" or None,
        }

    def play(self, motion: Motion, *, speed: float = 0.5, execute: bool = False,
             rate_hz: float = DEFAULT_RATE_HZ, stop_event: threading.Event | None = None,
             settle_timeout_s: float = 30.0, tolerance_deg: float = 1.0) -> dict[str, Any]:
        report = self.preview(motion, speed)
        speed = report["speed"]
        if not report["ok"] or not execute:
            report["executed"] = False
            report["message"] = ("blocked: " + "; ".join(report["problems"])) if report["problems"] \
                else "preview only: pass execute=true to play"
            return report
        stop_event = stop_event or threading.Event()
        q, limits, _state = self._live()
        start, end = clip(motion.start, limits), clip(motion.end, limits)
        self.emit({"motion": motion.name, "phase": "approach"})
        for seg in segments(q, start):
            ok, err = self.transport.move_joints(seg, 10)
            if not ok:
                return _fail(report, f"approach rejected: {err}")
            if self.transport.wait_settled(seg, settle_timeout_s, tolerance_deg) is None:
                return _fail(report, "approach did not settle (feedback lost or timeout)")
            if stop_event.is_set():
                self.transport.hold()
                return _fail(report, "stopped during approach")

        self.emit({"motion": motion.name, "phase": "play", "play_time_s": report["play_time_s"]})
        period = 1.0 / max(1.0, float(rate_hz))
        t_start = time.monotonic()
        sent = 0
        last_grip: float | None = None
        last_progress = -1
        while True:
            if stop_event.is_set():
                self.transport.hold()
                return _fail(report, "stopped by request", sent=sent)
            t_motion = (time.monotonic() - t_start) * speed
            done = t_motion >= motion.duration_s
            target = end if done else clip(motion.at(t_motion), limits)
            ok, err = self.transport.move_joints(target, 10)
            if not ok:
                return _fail(report, f"stream rejected at t={t_motion:.2f}s: {err}", sent=sent)
            sent += 1
            grip = motion.gripper_at(t_motion)
            if grip is not None and (last_grip is None or abs(grip - last_grip) >= 0.002):
                self.transport.gripper(grip)
                last_grip = grip
            progress = int(100 * min(1.0, t_motion / max(1e-6, motion.duration_s)))
            if progress // 10 != last_progress // 10:
                self.emit({"motion": motion.name, "phase": "play", "progress": progress})
                last_progress = progress
            if done:
                break
            time.sleep(max(0.0, period - ((time.monotonic() - t_start) % period)))

        final = self.transport.wait_settled(end, settle_timeout_s, tolerance_deg)
        if final is None:
            return _fail(report, "final pose did not settle", sent=sent)
        q_end = final.joints_deg if hasattr(final, "joints_deg") else final.get("q_deg")
        err_deg = max(abs(a - b) for a, b in zip(q_end, end))
        report.update(executed=True, sent=sent, end_error_deg=round(err_deg, 3),
                      message="played" if err_deg <= tolerance_deg else "played, but final pose is off target")
        self.emit({"motion": motion.name, "phase": "done", "end_error_deg": report["end_error_deg"]})
        return report


def _clamp_speed(speed: float) -> float:
    speed = float(speed)
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError("speed must be a positive time scale (0.5 = half speed)")
    return min(MAX_SPEED_SCALE, speed)


def _fail(report: dict[str, Any], message: str, **extra: Any) -> dict[str, Any]:
    report.update(executed=False, message=message, **extra)
    return report
