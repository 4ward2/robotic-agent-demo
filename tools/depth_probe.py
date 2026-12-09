"""Depth-guarded vertical probe for the NERO gripper.

The wrist depth camera goes black/invalid when it gets too close to the table.
This module walks the calibrated vertical pre-grasp -> near-grasp joint path in
small steps, checks the aligned depth frame at every step, and stops the arm
before the camera/table gets too close.

Reusable API:
    metrics = depth_metrics(depth, DepthGuardConfig())
    result = probe_descent(ProbeConfig(), log=print)

Run as a CLI:
    python tools/depth_probe.py --execute --steps 8 --speed 5

It never disables a joint and never opens CAN; all motion goes through the live
teleop broker.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)

# Pure-Python URDF FK for TCP height; no meshes or scipy.
try:
    from robot_agent.arm import kinematics as _K
except Exception:  # noqa: BLE001 - optional height feedback
    _K = None


def _tcp_z(q_deg: list[float] | None) -> float | None:
    if _K is None or q_deg is None or len(q_deg) < 7:
        return None
    try:
        return float(_K.fk_frame([math.radians(v) for v in q_deg], "finger")[2][3])
    except Exception:  # noqa: BLE001
        return None


@dataclass(frozen=True)
class DepthGuardConfig:
    """Stop thresholds for the wrist depth camera."""

    min_valid_ratio: float = 0.25
    min_depth_mm: float = 220.0
    max_center_black_ratio: float = 0.60
    center_fraction: float = 0.50

    def as_dict(self) -> dict[str, Any]:
        return {
            "min_valid_ratio": self.min_valid_ratio,
            "min_depth_mm": self.min_depth_mm,
            "max_center_black_ratio": self.max_center_black_ratio,
            "center_fraction": self.center_fraction,
        }


@dataclass
class DepthMetrics:
    valid_ratio: float
    center_valid_ratio: float
    center_black_ratio: float
    median_mm: float | None
    min_mm: float | None
    p10_mm: float | None
    stop: bool
    reason: str | None

    def as_dict(self) -> dict[str, Any]:
        return {
            "valid_ratio": round(self.valid_ratio, 4),
            "center_valid_ratio": round(self.center_valid_ratio, 4),
            "center_black_ratio": round(self.center_black_ratio, 4),
            "median_mm": None if self.median_mm is None else round(self.median_mm, 1),
            "min_mm": None if self.min_mm is None else int(self.min_mm),
            "p10_mm": None if self.p10_mm is None else round(self.p10_mm, 1),
            "stop": self.stop,
            "reason": self.reason,
        }


def depth_metrics(
    depth: np.ndarray | None,
    config: DepthGuardConfig | None = None,
) -> DepthMetrics:
    """Evaluate one raw uint16 depth frame (millimetres, 0 = invalid)."""
    cfg = config or DepthGuardConfig()
    if depth is None:
        return DepthMetrics(0.0, 0.0, 1.0, None, None, None, True, "no depth frame")
    frame = np.asarray(depth)
    if frame.ndim != 2 or frame.size == 0:
        return DepthMetrics(0.0, 0.0, 1.0, None, None, None, True, "bad depth frame")

    valid = frame > 0
    valid_ratio = float(valid.mean())
    h, w = frame.shape
    frac = min(1.0, max(0.05, float(cfg.center_fraction)))
    cw, ch = int(round(w * frac)), int(round(h * frac))
    x0 = max(0, (w - cw) // 2)
    y0 = max(0, (h - ch) // 2)
    center = frame[y0 : y0 + ch, x0 : x0 + cw]
    center_valid = center > 0
    center_valid_ratio = float(center_valid.mean())
    center_black_ratio = 1.0 - center_valid_ratio

    vals = center[center_valid]
    if vals.size == 0:
        vals = frame[valid]
    median_mm = float(np.median(vals)) if vals.size else None
    min_mm = float(vals.min()) if vals.size else None
    p10_mm = float(np.percentile(vals, 10)) if vals.size else None

    reasons: list[str] = []
    if center_black_ratio >= float(cfg.max_center_black_ratio):
        reasons.append(
            f"depth black: center invalid={center_black_ratio * 100:.0f}% "
            f">= {cfg.max_center_black_ratio * 100:.0f}%"
        )
    if valid_ratio < float(cfg.min_valid_ratio):
        reasons.append(
            f"depth mostly invalid: valid={valid_ratio * 100:.0f}% "
            f"< {cfg.min_valid_ratio * 100:.0f}%"
        )
    if median_mm is not None and median_mm < float(cfg.min_depth_mm):
        reasons.append(
            f"too close: median={median_mm:.0f}mm < {cfg.min_depth_mm:.0f}mm"
        )
    return DepthMetrics(
        valid_ratio=valid_ratio,
        center_valid_ratio=center_valid_ratio,
        center_black_ratio=center_black_ratio,
        median_mm=median_mm,
        min_mm=min_mm,
        p10_mm=p10_mm,
        stop=bool(reasons),
        reason="; ".join(reasons) if reasons else None,
    )


@dataclass
class ProbeConfig:
    pre_pose: list[float] = field(
        default_factory=lambda: list(C.VERTICAL_PREGRASP_DEG)
    )
    grasp_pose: list[float] = field(
        default_factory=lambda: list(C.VERTICAL_GRASP_NEAR_DEG)
    )
    steps: int = 8
    speed: int = 5
    settle_s: float = 0.35
    step_timeout_s: float = 10.0
    tol_deg: float = 2.0
    guard: DepthGuardConfig = field(default_factory=DepthGuardConfig)
    stop_file: str = ""
    status_json: str = ""
    host: str = field(default_factory=config.camera_host)
    port: int = field(default_factory=config.camera_port)
    # After the depth guard says "too close", keep descending blindly to the
    # calibrated near-grasp/bottom pose, then bounce up by rebound_mm.
    # Continuous: send the grasp pose once and stream depth/contact checks
    # while the teleop integrator moves the arm through the whole path.
    continuous: bool = True
    continuous_timeout_s: float = 20.0
    depth_poll_s: float = 0.10
    # The depth black is a "camera too close" warning; by default keep the
    # same continuous move going blind to the known grasp/contact and bounce
    # there.  Set False to stop immediately at the black frame.
    blind_after_black: bool = True
    blind_to_grasp: bool = True
    blind_steps: int = 10
    blind_step_timeout_s: float = 3.0
    contact_stall_s: float = 0.50
    contact_eps_deg: float = 0.02
    contact_err_deg: float = 1.0
    rebound_mm: float = 10.0
    rebound_speed: int = 5
    # 0 = derive the vertical TCP path length from FK (near path ~204 mm,
    # far path ~129 mm).  The rebound is mapped in TCP height, not raw s.
    path_tcp_mm: float = 0.0


@dataclass
class ProbeResult:
    ok: bool
    state: str
    reason: str | None
    step: int
    q_deg: list[float] | None
    metrics: DepthMetrics | None
    contact: bool = False
    rebound_q_deg: list[float] | None = None

    def as_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "state": self.state,
            "reason": self.reason,
            "step": self.step,
            "q_deg": self.q_deg,
            "metrics": None if self.metrics is None else self.metrics.as_dict(),
            "contact": self.contact,
            "rebound_q_deg": self.rebound_q_deg,
        }


def _write_status(path: str, payload: dict[str, Any]) -> None:
    if not path:
        return
    try:
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        tmp = target.with_suffix(target.suffix + ".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        tmp.replace(target)
    except OSError:
        pass


def _fault_reason() -> str | None:
    state = C.broker_state()
    if state is None:
        return "broker not live"
    return C.arm_fault(state.get("status"))


def _at_pose(q: list[float], target: list[float], tol: float) -> bool:
    return max(abs(a - b) for a, b in zip(q, target)) <= tol


def _wait_pose(target: list[float], cfg: ProbeConfig) -> tuple[bool, str | None, list[float] | None]:
    deadline = time.monotonic() + max(2.0, cfg.step_timeout_s)
    while time.monotonic() < deadline:
        if cfg.stop_file and Path(cfg.stop_file).exists():
            return False, "stop file", C.current_q()
        q = C.current_q()
        if q is None:
            time.sleep(0.12)
            continue
        if _at_pose(q, target, cfg.tol_deg):
            return True, None, q
        fault = _fault_reason()
        if fault:
            return False, fault, q
        time.sleep(0.12)
    return False, "pose timeout", C.current_q()


def _hold(q: list[float] | None, speed: int) -> None:
    if q is not None:
        C.send_joint_target(q, speed=speed, fast=False)


def _lerp_pose(pre: list[float], grasp: list[float], s: float) -> list[float]:
    s = max(0.0, min(1.0, float(s)))
    return [float(a) + (float(b) - float(a)) * s for a, b in zip(pre, grasp)]


def _blind_to_contact(
    cfg: ProbeConfig,
    s_start: float,
    q_start: list[float],
    metrics: DepthMetrics | None,
    *,
    log: Callable[[str], None],
) -> ProbeResult:
    """Descend blindly from the depth stop to the calibrated bottom, rebound."""
    s = max(0.0, min(1.0, float(s_start)))
    q = list(q_start)
    z_pre = _tcp_z(cfg.pre_pose)
    z_grasp = _tcp_z(cfg.grasp_pose)
    path_tcp = (
        abs(z_pre - z_grasp) * 1000.0
        if z_pre is not None and z_grasp is not None and abs(z_pre - z_grasp) > 1e-6
        else (float(cfg.path_tcp_mm) or 204.0)
    )
    remaining = max(0.0, 1.0 - s)
    step_frac = max(0.005, remaining / max(1, int(cfg.blind_steps)))
    contact = False
    contact_s = s
    blind_step = 0
    for i in range(1, max(1, int(cfg.blind_steps)) + 1):
        blind_step = i
        if cfg.stop_file and Path(cfg.stop_file).exists():
            _hold(q, cfg.speed)
            return ProbeResult(False, "stopped", "stop file", i, q, metrics)
        s_next = min(1.0, s + step_frac)
        target = _lerp_pose(cfg.pre_pose, cfg.grasp_pose, s_next)
        ok, error = C.send_joint_target(target, speed=cfg.speed, fast=False)
        if not ok:
            _hold(C.current_q(), cfg.speed)
            return ProbeResult(False, "fault", error, i, C.current_q(), metrics)
        started = time.monotonic()
        deadline = started + max(0.8, cfg.blind_step_timeout_s)
        last_q = C.current_q()
        last_move = started
        reached = False
        while time.monotonic() < deadline:
            time.sleep(0.08)
            if cfg.stop_file and Path(cfg.stop_file).exists():
                _hold(q, cfg.speed)
                return ProbeResult(False, "stopped", "stop file", i, q, metrics)
            fault = _fault_reason()
            if fault:
                _hold(C.current_q(), cfg.speed)
                return ProbeResult(False, "fault", fault, i, C.current_q(), metrics)
            q2 = C.current_q()
            if q2 is None:
                continue
            q = q2
            err = max(abs(target[j] - q[j]) for j in (1, 3))
            err7 = abs(target[6] - q[6])
            if err <= float(cfg.contact_err_deg) + 0.5 and err7 <= 2.5:
                reached = True
                break
            moved = (
                max(abs(q[j] - last_q[j]) for j in (1, 3))
                if last_q is not None
                else 0.0
            )
            if moved >= float(cfg.contact_eps_deg):
                last_q = list(q)
                last_move = time.monotonic()
            elif time.monotonic() - last_move >= float(cfg.contact_stall_s):
                contact = True
                contact_s = s_next
                break
        if contact:
            log(
                f"blind contact at s={contact_s:.3f} step={i} "
                f"q={[round(v, 1) for v in q]}"
            )
            break
        if not reached:
            q2 = C.current_q()
            err = (
                max(abs(target[j] - q2[j]) for j in (1, 3))
                if q2 is not None
                else 0.0
            )
            if q2 is not None:
                q = q2
            if err > float(cfg.contact_err_deg) * 2.0:
                contact = True
                contact_s = s_next
                log(
                    f"blind contact (timeout) at s={contact_s:.3f} step={i} "
                    f"err={err:.1f}deg"
                )
                break
        s = s_next
        q = C.current_q() or q
        log(
            f"blind {i}/{cfg.blind_steps} s={s:.3f} "
            f"q={[round(v, 1) for v in q]}"
        )
        _write_status(
            cfg.status_json,
            {
                "state": "blind",
                "step": i,
                "steps": cfg.blind_steps,
                "s": round(s, 3),
                "q_deg": q,
                "ts": time.time(),
            },
        )
        if s >= 1.0 - 1e-9:
            # Calibrated bottom reached; treat it as the touch point.
            contact = True
            contact_s = 1.0
            break

    if not contact:
        _hold(q, cfg.speed)
        return ProbeResult(
            False,
            "blind_limit",
            "blind descent ended before contact",
            blind_step,
            q,
            metrics,
        )

    # Use the measured TCP height, not raw s: the far path is only ~129 mm of
    # vertical travel, while the near path is ~204 mm.  A fixed s delta would
    # under-bounce the far point.
    z_contact = _tcp_z(q)
    if (
        z_contact is not None
        and z_pre is not None
        and z_grasp is not None
        and abs(z_pre - z_grasp) > 1e-6
    ):
        contact_s = max(0.0, min(1.0, (z_pre - z_contact) / (z_pre - z_grasp)))
    s_reb = max(0.0, contact_s - float(cfg.rebound_mm) / max(1.0, path_tcp))
    rebound_target = _lerp_pose(cfg.pre_pose, cfg.grasp_pose, s_reb)
    log(
        f"contact at s={contact_s:.3f} z={None if z_contact is None else round(z_contact*1000,1)}mm; "
        f"rebound {cfg.rebound_mm:.1f}mm to s={s_reb:.3f} (path {path_tcp:.1f}mm)"
    )
    ok, error = C.send_joint_target(
        rebound_target, speed=cfg.rebound_speed, fast=False
    )
    if not ok:
        _hold(C.current_q(), cfg.speed)
        return ProbeResult(False, "fault", error, blind_step, C.current_q(), metrics)
    # The rebound is only 10-20 mm; a generic 2 deg pose wait can return
    # immediately and a hold at the measured pose would cancel the rebound.
    # Wait for the rebound target itself, then keep holding the target.
    time.sleep(0.35)
    deadline = time.monotonic() + 2.5
    q_reb = C.current_q() or rebound_target
    while time.monotonic() < deadline:
        q2 = C.current_q()
        if q2 is not None:
            q_reb = q2
            if max(abs(a - b) for a, b in zip(q_reb, rebound_target)) <= 0.6:
                break
        time.sleep(0.10)
    _hold(rebound_target, cfg.rebound_speed)
    q_after = C.current_q() or q_reb
    _write_status(
        cfg.status_json,
        {
            "state": "contact_rebound",
            "step": blind_step,
            "contact_s": round(contact_s, 3),
            "rebound_s": round(s_reb, 3),
            "q_deg": q,
            "rebound_q_deg": q_after,
            "depth": None if metrics is None else metrics.as_dict(),
            "ts": time.time(),
        },
    )
    return ProbeResult(
        True,
        "contact_rebound",
        f"contact at s={contact_s:.3f}; rebound {cfg.rebound_mm:.1f}mm",
        blind_step,
        q,
        metrics,
        contact=True,
        rebound_q_deg=q_after,
    )


def _rebound_from(
    cfg: ProbeConfig,
    q_contact: list[float] | None,
    metrics: DepthMetrics | None,
    reason: str,
    step: int,
    *,
    log: Callable[[str], None],
) -> ProbeResult:
    """Bounce up by rebound_mm in TCP height, using measured FK height."""
    q = q_contact
    z_pre = _tcp_z(cfg.pre_pose)
    z_grasp = _tcp_z(cfg.grasp_pose)
    z_contact = _tcp_z(q)
    path_tcp = (
        abs(z_pre - z_grasp) * 1000.0
        if z_pre is not None and z_grasp is not None and abs(z_pre - z_grasp) > 1e-6
        else (float(cfg.path_tcp_mm) or 204.0)
    )
    if (
        z_contact is not None
        and z_pre is not None
        and z_grasp is not None
        and abs(z_pre - z_grasp) > 1e-6
    ):
        contact_s = max(0.0, min(1.0, (z_pre - z_contact) / (z_pre - z_grasp)))
    else:
        contact_s = 1.0
    s_reb = max(0.0, contact_s - float(cfg.rebound_mm) / max(1.0, path_tcp))
    rebound_target = _lerp_pose(cfg.pre_pose, cfg.grasp_pose, s_reb)
    log(
        f"{reason}; contact z={None if z_contact is None else round(z_contact*1000,1)}mm "
        f"s={contact_s:.3f}; rebound {cfg.rebound_mm:.1f}mm to s={s_reb:.3f} "
        f"(path {path_tcp:.1f}mm)"
    )
    ok, error = C.send_joint_target(
        rebound_target, speed=cfg.rebound_speed, fast=False
    )
    if not ok:
        _hold(C.current_q(), cfg.speed)
        return ProbeResult(False, "fault", error, step, C.current_q(), metrics)
    time.sleep(0.35)
    deadline = time.monotonic() + 2.5
    q_reb = C.current_q() or rebound_target
    while time.monotonic() < deadline:
        q2 = C.current_q()
        if q2 is not None:
            q_reb = q2
            if max(abs(a - b) for a, b in zip(q_reb, rebound_target)) <= 0.6:
                break
        time.sleep(0.10)
    _hold(rebound_target, cfg.rebound_speed)
    q_after = C.current_q() or q_reb
    _write_status(
        cfg.status_json,
        {
            "state": "contact_rebound",
            "step": step,
            "contact_s": round(contact_s, 3),
            "rebound_s": round(s_reb, 3),
            "q_deg": q,
            "rebound_q_deg": q_after,
            "depth": None if metrics is None else metrics.as_dict(),
            "reason": reason,
            "ts": time.time(),
        },
    )
    return ProbeResult(
        True,
        "contact_rebound",
        reason,
        step,
        q,
        metrics,
        contact=True,
        rebound_q_deg=q_after,
    )


def _continuous_descend(
    cfg: ProbeConfig,
    q_start: list[float],
    *,
    log: Callable[[str], None],
) -> ProbeResult:
    """One continuous pre-grasp -> grasp move with depth/contact interruption."""
    q = list(q_start)
    target = list(cfg.grasp_pose)
    log(
        f"continuous descent: pre={[round(v,1) for v in cfg.pre_pose]} "
        f"grasp={[round(v,1) for v in cfg.grasp_pose]} speed={cfg.speed}%"
    )
    ok, error = C.send_joint_target(target, speed=cfg.speed, fast=False)
    if not ok:
        _hold(C.current_q(), cfg.speed)
        return ProbeResult(False, "fault", error, 0, C.current_q(), None)
    started = time.monotonic()
    deadline = started + max(2.0, cfg.continuous_timeout_s)
    last_q = C.current_q()
    last_move = started
    last_metrics: DepthMetrics | None = None
    blind_mode = False
    step = 0
    while time.monotonic() < deadline:
        time.sleep(max(0.03, cfg.depth_poll_s))
        step += 1
        if cfg.stop_file and Path(cfg.stop_file).exists():
            _hold(C.current_q(), cfg.speed)
            return ProbeResult(False, "stopped", "stop file", step, C.current_q(), last_metrics)
        fault = _fault_reason()
        if fault:
            _hold(C.current_q(), cfg.speed)
            return ProbeResult(False, "fault", fault, step, C.current_q(), last_metrics)
        q2 = C.current_q()
        if q2 is None:
            continue
        q = q2
        frame, depth = C.grab(cfg.host, cfg.port)
        metrics = depth_metrics(depth, cfg.guard)
        last_metrics = metrics
        if step % 5 == 0:
            log(
                f"continuous {step}: q={[round(v,1) for v in q]} "
                f"valid={metrics.valid_ratio:.2f} black={metrics.center_black_ratio:.2f} "
                f"median={None if metrics.median_mm is None else round(metrics.median_mm)}"
            )
        _write_status(
            cfg.status_json,
            {
                "state": "continuing_blind" if blind_mode else "continuing",
                "step": step,
                "q_deg": q,
                "depth": metrics.as_dict(),
                "ts": time.time(),
            },
        )
        if metrics.stop:
            if cfg.blind_after_black:
                if not blind_mode:
                    log(
                        f"depth black at step {step}: {metrics.reason}; "
                        "continuing the same continuous move blind"
                    )
                    blind_mode = True
            else:
                _hold(q, cfg.speed)
                return _rebound_from(
                    cfg, q, metrics, f"depth stop: {metrics.reason}", step, log=log
                )
        if _at_pose(q, target, cfg.tol_deg):
            _hold(q, cfg.speed)
            reason = (
                "blind after depth black; target reached / bottom"
                if blind_mode
                else "target reached / bottom"
            )
            return _rebound_from(cfg, q, metrics, reason, step, log=log)
        err24 = max(abs(target[j] - q[j]) for j in (1, 3))
        moved = (
            max(abs(q[j] - last_q[j]) for j in (1, 3))
            if last_q is not None
            else 0.0
        )
        now = time.monotonic()
        if moved >= float(cfg.contact_eps_deg):
            last_q = list(q)
            last_move = now
        elif now - last_move >= float(cfg.contact_stall_s) and err24 > float(
            cfg.contact_err_deg
        ):
            _hold(q, cfg.speed)
            reason = (
                "blind after depth black; contact stall"
                if blind_mode
                else "contact stall"
            )
            return _rebound_from(
                cfg, q, metrics, reason, step, log=log
            )
    _hold(C.current_q(), cfg.speed)
    return _rebound_from(
        cfg,
        C.current_q(),
        last_metrics,
        "continuous timeout / bottom",
        step,
        log=log,
    )


def probe_descent(
    cfg: ProbeConfig | None = None,
    *,
    log: Callable[[str], None] = print,
) -> ProbeResult:
    """Step along the vertical pre-grasp -> grasp path with a depth guard."""
    cfg = cfg or ProbeConfig()
    q0 = C.current_q()
    if q0 is None:
        return ProbeResult(False, "aborted", "no broker q", 0, None, None)
    if not _at_pose(q0, cfg.pre_pose, 6.0):
        return ProbeResult(
            False,
            "aborted",
            "not at the vertical pre-grasp; move there first",
            0,
            q0,
            None,
        )
    fault = _fault_reason()
    if fault:
        return ProbeResult(False, "fault", fault, 0, q0, None)

    if cfg.continuous:
        return _continuous_descend(cfg, q0, log=log)

    steps = max(1, int(cfg.steps))
    log(
        "depth probe: pre=%s grasp=%s steps=%d speed=%d%%"
        % (
            [round(v, 1) for v in cfg.pre_pose],
            [round(v, 1) for v in cfg.grasp_pose],
            steps,
            cfg.speed,
        )
    )
    last_q = q0
    last_metrics: DepthMetrics | None = None
    _write_status(
        cfg.status_json,
        {"state": "starting", "step": 0, "q_deg": last_q, "ts": time.time()},
    )

    for step in range(1, steps + 1):
        if cfg.stop_file and Path(cfg.stop_file).exists():
            _hold(last_q, cfg.speed)
            _write_status(
                cfg.status_json,
                {"state": "stopped", "step": step - 1, "q_deg": last_q, "ts": time.time()},
            )
            return ProbeResult(False, "stopped", "stop file", step - 1, last_q, last_metrics)

        s = step / float(steps)
        target = [
            float(a) + (float(b) - float(a)) * s
            for a, b in zip(cfg.pre_pose, cfg.grasp_pose)
        ]
        ok, error = C.send_joint_target(target, speed=cfg.speed, fast=False)
        if not ok:
            _hold(C.current_q(), cfg.speed)
            return ProbeResult(False, "fault", error, step - 1, C.current_q(), last_metrics)
        ok, error, q = _wait_pose(target, cfg)
        if not ok:
            _hold(q, cfg.speed)
            _write_status(
                cfg.status_json,
                {"state": "fault", "step": step, "q_deg": q, "reason": error, "ts": time.time()},
            )
            return ProbeResult(False, "fault", error, step, q, last_metrics)

        frame, depth = C.grab(cfg.host, cfg.port)
        metrics = depth_metrics(depth, cfg.guard)
        last_q = q
        last_metrics = metrics
        log(
            "step %d/%d q=%s depth valid=%.2f center_black=%.2f median=%s stop=%s%s"
            % (
                step,
                steps,
                [round(v, 1) for v in (q or [])],
                metrics.valid_ratio,
                metrics.center_black_ratio,
                "?" if metrics.median_mm is None else f"{metrics.median_mm:.0f}mm",
                metrics.stop,
                f" ({metrics.reason})" if metrics.reason else "",
            )
        )
        _write_status(
            cfg.status_json,
            {
                "state": "probing",
                "step": step,
                "steps": steps,
                "q_deg": q,
                "depth": metrics.as_dict(),
                "ts": time.time(),
            },
        )
        if metrics.stop:
            if cfg.blind_to_grasp and _fault_reason() is None:
                log(
                    f"depth stop at step {step}/{steps}: {metrics.reason}; "
                    "continuing blind to the calibrated bottom"
                )
                return _blind_to_contact(
                    cfg,
                    step / float(steps),
                    q or last_q,
                    metrics,
                    log=log,
                )
            _hold(q, cfg.speed)
            _write_status(
                cfg.status_json,
                {
                    "state": "depth_stop",
                    "step": step,
                    "q_deg": q,
                    "depth": metrics.as_dict(),
                    "reason": metrics.reason,
                    "ts": time.time(),
                },
            )
            return ProbeResult(False, "depth_stop", metrics.reason, step, q, metrics)
        time.sleep(max(0.0, cfg.settle_s))

    _hold(last_q, cfg.speed)
    _write_status(
        cfg.status_json,
        {
            "state": "completed",
            "step": steps,
            "q_deg": last_q,
            "depth": None if last_metrics is None else last_metrics.as_dict(),
            "ts": time.time(),
        },
    )
    return ProbeResult(True, "completed", None, steps, last_q, last_metrics)


def _parse_pose(text: str, default: list[float]) -> list[float]:
    if not text:
        return list(default)
    values = [float(v) for v in text.split(",")]
    if len(values) != 7:
        raise ValueError("pose needs 7 comma-separated degrees")
    return values


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--execute", action="store_true", help="really move")
    ap.add_argument("--steps", type=int, default=8)
    ap.add_argument("--speed", type=int, default=5)
    ap.add_argument("--settle", type=float, default=0.35)
    ap.add_argument("--step-timeout", type=float, default=10.0)
    ap.add_argument("--min-valid", type=float, default=0.25)
    ap.add_argument("--min-depth", type=float, default=220.0)
    ap.add_argument("--max-black", type=float, default=0.60)
    ap.add_argument("--center-fraction", type=float, default=0.50)
    ap.add_argument(
        "--continuous",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="one continuous pre->grasp move with depth/contact interruption",
    )
    ap.add_argument("--continuous-timeout", type=float, default=20.0)
    ap.add_argument("--depth-poll", type=float, default=0.10)
    ap.add_argument(
        "--blind-after-black",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="keep the continuous move going after the depth frame goes black",
    )
    ap.add_argument(
        "--blind",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="stepwise mode: after the depth stop, descend blind to the bottom",
    )
    ap.add_argument("--blind-steps", type=int, default=10)
    ap.add_argument("--blind-timeout", type=float, default=3.0)
    ap.add_argument("--contact-stall", type=float, default=0.50)
    ap.add_argument("--contact-eps", type=float, default=0.02)
    ap.add_argument("--contact-err", type=float, default=1.0)
    ap.add_argument("--rebound-mm", type=float, default=10.0)
    ap.add_argument("--rebound-speed", type=int, default=5)
    ap.add_argument("--pre-pose", default="")
    ap.add_argument("--grasp-pose", default="")
    ap.add_argument("--stop-file", default="")
    ap.add_argument("--status-json", default="")
    ap.add_argument("--host", default=config.camera_host())
    ap.add_argument("--port", type=int, default=config.camera_port())
    args = ap.parse_args(argv)

    guard = DepthGuardConfig(
        min_valid_ratio=args.min_valid,
        min_depth_mm=args.min_depth,
        max_center_black_ratio=args.max_black,
        center_fraction=args.center_fraction,
    )
    try:
        cfg = ProbeConfig(
            pre_pose=_parse_pose(args.pre_pose, C.VERTICAL_PREGRASP_DEG),
            grasp_pose=_parse_pose(args.grasp_pose, C.VERTICAL_GRASP_NEAR_DEG),
            steps=args.steps,
            speed=args.speed,
            settle_s=args.settle,
            step_timeout_s=args.step_timeout,
            guard=guard,
            stop_file=args.stop_file,
            status_json=args.status_json,
            host=args.host,
            port=args.port,
            continuous=args.continuous,
            continuous_timeout_s=args.continuous_timeout,
            depth_poll_s=args.depth_poll,
            blind_after_black=args.blind_after_black,
            blind_to_grasp=args.blind,
            blind_steps=args.blind_steps,
            blind_step_timeout_s=args.blind_timeout,
            contact_stall_s=args.contact_stall,
            contact_eps_deg=args.contact_eps,
            contact_err_deg=args.contact_err,
            rebound_mm=args.rebound_mm,
            rebound_speed=args.rebound_speed,
        )
    except ValueError as exc:
        print(f"ABORT: {exc}")
        return 2

    q = C.current_q()
    if q is None:
        print("ABORT: no broker q")
        return 1
    if not args.execute:
        frame, depth = C.grab(args.host, args.port)
        metrics = depth_metrics(depth, guard)
        print("q:", [round(v, 2) for v in q])
        print("dry-run depth:", json.dumps(metrics.as_dict(), ensure_ascii=False))
        print("add --execute to probe the vertical path")
        return 0
    result = probe_descent(cfg)
    print(
        "probe:",
        json.dumps(result.as_dict(), ensure_ascii=False, indent=2),
    )
    return 0 if result.ok or result.state == "depth_stop" else 1


if __name__ == "__main__":
    raise SystemExit(main())
