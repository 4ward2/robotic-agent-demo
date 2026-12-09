#!/usr/bin/env python3
"""Headless arm daemon: the single owner of one arm.

It opens the backend (simulator or real arm over CAN), runs a ~50 Hz control
loop, and serves the JSON-lines broker so any number of local clients (MCP
tools, UIs, scripts) can share the arm safely::

    ra-armd                                   # NERO simulator on 127.0.0.1:7789
    ra-armd --backend sim --model piper       # Piper simulator
    ra-armd --backend nero                    # real NERO, read-only (dry run)
    ra-armd --backend nero --execute          # real NERO, motion allowed

Per control tick:

1. advance the simulator / read joint feedback; a feedback jump > 15 deg,
   a non-NORMAL status, a driver fault or a disabled J1-J5 stops and holds;
2. ``poll`` the broker: ``estop``/``stop`` preempt everything, otherwise the
   highest-priority command wins (web > mcp > cli > playback) and the rest
   are acked ``superseded``;
3. joint targets pass the 60 deg step guard, then ``Integrator6`` (soft
   limits, ramp), then the 8 deg lead cap, then go to the backend;
4. publish state (~12.5 Hz) to every client and the status file.

Real backends start dry: without ``--execute`` the daemon only reads state
and rejects motion with ``dry run``.  Stopping the daemon never disables the
arm; the controller keeps holding its last position.
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from typing import Any, Callable

from .. import config
from ..arm.base import MODELS, NERO, PIPER, ArmBackend, ArmModel, LegacyArmAdapter
from ..arm.safety import (
    MAX_LOOP_JUMP_DEG,
    Integrator6,
    clamp,
    feedback_jump,
    lead_cap,
    step_guard,
)
from .server import NeroBroker

PRIORITY = {"web": 50, "mcp": 40, "cli": 30, "playback": 20}
DEFAULT_PRIORITY = 10
PLAYBACK_HOLDOFF_S = 0.75
STATUS_INTERVAL_S = 0.25
OK_ARM_STATUS = ("NORMAL",)


def _public(command: dict[str, Any] | None) -> dict[str, Any]:
    return {
        k: v for k, v in (command or {}).items()
        if not str(k).startswith("_") and k != "joints_deg"
    }


class ArmDaemon:
    def __init__(
        self,
        backend: ArmBackend,
        broker: NeroBroker,
        *,
        motion_allowed: bool,
        backend_name: str = "sim",
        rate_hz: float = 50.0,
        speed_percent: int = 20,
        speed_scale: float = 1.0,
        log: Callable[[str], None] = print,
    ) -> None:
        self.backend = backend
        self.model: ArmModel = backend.model
        self.broker = broker
        self.backend_name = backend_name
        self.motion_allowed = bool(motion_allowed)
        self.period = 1.0 / max(5.0, float(rate_hz))
        self.speed_percent = int(speed_percent)
        self.speed_scale = clamp(float(speed_scale), 0.01, 1.0)
        self.log = log
        n = self.model.joints
        self.integrator = Integrator6(self.model.limits_deg, self.model.max_vel_deg_s, self.model.soft_margin_deg)
        self.armed = False
        self.estopped = False
        self.fault: str | None = None
        self.q: list[float] | None = None
        self.prev_q: list[float] | None = None
        self.status: dict[str, Any] | None = None
        self.last_status_at = 0.0
        self.goto_owner: str | None = None
        self.last_command: dict[str, Any] | None = None
        self.playback_until = 0.0
        self.playback_holdoff_until = 0.0
        self.gripper_external_until = 0.0
        self.sweep_pitch: dict[str, float] | None = None
        self.zero = [0.0] * n
        self._stop = threading.Event()
        # Test hook: while set, the loop does not tick (commands stay queued).
        self.paused = threading.Event()
        self._thread: threading.Thread | None = None

    # -- lifecycle -------------------------------------------------------------
    def start(self) -> None:
        self.backend.connect()
        self.q = self.backend.read_joints_deg()
        self.prev_q = list(self.q)
        self.integrator.reset(self.q)
        self.status = self.backend.read_status()
        self.last_status_at = time.monotonic()
        if self.motion_allowed:
            self._arm("startup")
        if not self.broker.start():
            self.backend.close()
            raise RuntimeError(f"cannot bind broker {self.broker.host}:{self.broker.port} (another owner running?)")
        self.log(
            f"armd: {self.backend_name}/{self.model.name} on {self.broker.host}:{self.broker.port} "
            f"({'motion allowed' if self.motion_allowed else 'DRY RUN, read-only'}; armed={self.armed})"
        )
        self.publish(force=True)

    def _arm(self, reason: str) -> bool:
        if self.estopped:
            return False
        status = self.backend.read_status()
        if not self.backend.enable_all():
            self.fault = f"enable failed ({reason})"
            self.log(f"armd: {self.fault}")
            return False
        try:
            self.backend.set_speed(self.speed_percent)
        except Exception:  # noqa: BLE001 - simulator/older firmware
            pass
        status = self.backend.read_status()
        problem = self._status_problem(status)
        if problem:
            self.fault = problem
            self.log(f"armd: not arming: {problem}")
            return False
        self.q = self.backend.read_joints_deg()
        self.prev_q = list(self.q)
        self.integrator.reset(self.q)
        self.status = status
        self.fault = None
        self.armed = True
        return True

    def run_forever(self) -> None:
        last = time.monotonic()
        while not self._stop.is_set():
            start = time.monotonic()
            if not self.paused.is_set():
                self.tick(start - last)
            last = start
            elapsed = time.monotonic() - start
            self._stop.wait(max(0.0, self.period - elapsed))

    def start_thread(self) -> "ArmDaemon":
        self.start()
        self._thread = threading.Thread(target=self.run_forever, name="armd", daemon=True)
        self._thread.start()
        return self

    def shutdown(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self.integrator.hold()
        self.broker.close()
        try:
            self.backend.close()
        except Exception:  # noqa: BLE001
            pass

    # -- safety ------------------------------------------------------------------
    def _status_problem(self, status: dict[str, Any] | None) -> str | None:
        if not status:
            return None
        arm_status = str(status.get("arm_status", "?"))
        if arm_status not in OK_ARM_STATUS and arm_status != "?":
            return f"arm status {arm_status}"
        faults = status.get("driver_faults") or []
        if faults:
            return "driver fault: " + ", ".join(map(str, faults))
        enabled = status.get("enabled") or []
        if self.model.name == "nero" and len(enabled) >= 5 and not all(enabled[:5]):
            return "J1-J5 must stay enabled; one is reported disabled"
        return None

    def _halt(self, reason: str) -> None:
        if self.armed:
            self.log(f"armd: stop + hold: {reason}")
        self.armed = False
        self.fault = reason
        self.integrator.hold()
        self.goto_owner = None
        self.sweep_pitch = None

    # -- control loop --------------------------------------------------------------
    def tick(self, dt: float) -> None:
        dt = clamp(float(dt), 0.0, 0.1)
        sim_tick = getattr(self.backend, "tick", None)
        if callable(sim_tick):
            sim_tick(dt)
        try:
            q = self.backend.read_joints_deg()
        except Exception as exc:  # noqa: BLE001
            self._halt(f"feedback read failed: {exc}")
            q = None
        if q is not None:
            jump = feedback_jump(self.prev_q, q)
            if jump > MAX_LOOP_JUMP_DEG:
                self._halt(f"feedback jumped {jump:.1f} deg in one cycle")
            self.prev_q, self.q = self.q, q
        now_m = time.monotonic()
        if now_m - self.last_status_at >= STATUS_INTERVAL_S:
            self.last_status_at = now_m
            try:
                self.status = self.backend.read_status()
            except Exception as exc:  # noqa: BLE001
                self.status = {"arm_status": "?", "errors": [f"status_read: {exc}"]}
            problem = self._status_problem(self.status)
            if problem and self.armed:
                self._halt(problem)

        applied = self._handle_commands(self.broker.poll(time.time()), now_m)

        if self.armed and self.q is not None:
            self._update_sweep_pitch(now_m)
            target = self.integrator.step(self.zero, dt, self.speed_scale)
            capped = lead_cap(target, self.q)
            if capped != target:
                self.integrator.target = list(capped)  # no wind-up past the cap
            try:
                self.backend.command_joints_deg(capped)
            except Exception as exc:  # noqa: BLE001
                self._halt(f"command failed: {exc}")
        self.publish(force=applied)

    def _update_sweep_pitch(self, now: float) -> None:
        sp = self.sweep_pitch
        if not sp or self.integrator.goto is None:
            self.sweep_pitch = None
            return
        i = int(sp["joint"]) - 1
        value = sp["base"] + sp["amplitude"] * math.sin(2 * math.pi * (now - sp["t0"]) / max(0.5, sp["period"]))
        lo, hi = self.integrator.limits[i]
        self.integrator.goto[i] = clamp(value, lo, hi)

    # -- commands ------------------------------------------------------------------
    def _handle_commands(self, commands: list[dict[str, Any]], now: float) -> bool:
        if not commands:
            return False
        ack = self.broker.ack
        for command in commands:
            kind = command.get("type")
            if kind in ("estop", "stop"):
                ack(command, True)
                self.last_command = command
                if kind == "estop":
                    try:
                        self.backend.estop()
                    except Exception as exc:  # noqa: BLE001
                        self.log(f"armd: backend estop failed: {exc}")
                    self.estopped = True
                    self._halt("e-stop latched by " + str(command.get("client_id")))
                else:
                    self._halt("stopped by " + str(command.get("client_id")))
                for other in commands:
                    if other is not command:
                        ack(other, False, f"preempted by broker {kind}")
                return True

        commands.sort(
            key=lambda c: (
                -int(c.get("priority") or PRIORITY.get(str(c.get("client_kind") or ""), DEFAULT_PRIORITY)),
                float(c.get("_received_at", 0.0)),
            )
        )
        applied = False
        for command in commands:
            if applied:
                ack(command, False, "superseded by a higher-priority command this tick")
                continue
            error = self._apply(command, now)
            if error is None:
                ack(command, True)
                self.last_command = command
                applied = True
            else:
                ack(command, False, error)
        return applied

    def _apply(self, command: dict[str, Any], now: float) -> str | None:
        kind = command.get("type")
        client_id = str(command.get("client_id") or "unknown")
        n = self.model.joints
        if kind == "mode":
            if str(command.get("mode") or "").strip().lower() != "hold":
                return "only mode=hold is supported at runtime"
            self._halt("hold requested by " + client_id)
            self.fault = None
            return None
        if self.estopped:
            return "e-stop latched; restart armd after inspecting the arm"
        if kind == "resume":
            if not self.motion_allowed:
                return "dry run: start armd with --execute to move the arm"
            if self.armed:
                return None
            return None if self._arm("resume by " + client_id) else (self.fault or "arming failed")
        if kind not in ("joint_target", "home", "gripper", "sweep"):
            return f"unsupported command {kind!r}"
        if not self.motion_allowed:
            return "dry run: start armd with --execute to move the arm"
        if not self.armed:
            return "arm is not armed (send resume after stop/hold)" + (f"; fault: {self.fault}" if self.fault else "")
        is_playback = command.get("client_kind") == "playback"
        if is_playback and self.playback_holdoff_until > now:
            return "operator target has priority"

        if kind == "gripper":
            try:
                width = float(command.get("width_m", 0.0))
            except (TypeError, ValueError):
                return "width_m must be numeric"
            try:
                force = clamp(float(command.get("force_n", 1.0)), 0.0, 3.0)
            except (TypeError, ValueError):
                force = 1.0
            try:
                self.backend.move_gripper(clamp(width, 0.0, self.model.gripper_max_m), force)
            except Exception as exc:  # noqa: BLE001
                return f"gripper failed: {exc}"
            self.gripper_external_until = now + float(command.get("ttl_s", 1.0))
            self._note_source(is_playback, now, command)
            return None

        current = list(self.q) if self.q is not None else list(self.integrator.target or self.zero)
        if kind == "sweep":
            try:
                joint = int(command.get("joint", 1))
                direction = 1 if float(command.get("direction", -1)) >= 0 else -1
                pitch_joint = int(command.get("pitch_joint", 0))
                amplitude = float(command.get("pitch_amplitude", 0.0))
                period = float(command.get("pitch_period", 3.0))
            except (TypeError, ValueError):
                return "bad sweep fields"
            if not 1 <= joint <= n:
                return f"sweep joint must be 1..{n}"
            if not 0 <= pitch_joint <= n or pitch_joint == joint:
                return f"sweep pitch_joint must be 0..{n} and differ from joint"
            lo, hi = self.integrator.limits[joint - 1]
            target = list(current)
            target[joint - 1] = hi if direction > 0 else lo
            # The only command that bypasses the 60 deg step guard; soft
            # limits and velocity limits still apply.
            self.integrator.set_goto(target, fast=True)
            self.sweep_pitch = (
                {"joint": pitch_joint, "base": current[pitch_joint - 1], "amplitude": amplitude,
                 "period": period, "t0": now}
                if pitch_joint and abs(amplitude) > 1e-6 else None
            )
        else:
            if kind == "home":
                target = list(self.model.home_deg)
                if self.model.name == "nero":
                    target[6] = current[6]  # J7 (wrist roll) stays where it is
            else:
                values = command.get("joints_deg")
                if not isinstance(values, list) or len(values) != n:
                    return f"joints_deg must contain {n} values for {self.model.name}"
                try:
                    target = [float(v) for v in values]
                except (TypeError, ValueError):
                    return "joints_deg must be numeric"
                error = step_guard(target, current)
                if error:
                    return error
            self.sweep_pitch = None
            self.integrator.set_goto(target, fast=bool(command.get("fast", False)))
        self.goto_owner = client_id
        self._note_source(is_playback, now, command)
        return None

    def _note_source(self, is_playback: bool, now: float, command: dict[str, Any]) -> None:
        if is_playback:
            self.playback_until = now + float(command.get("ttl_s", 1.0))
        else:
            # Web/MCP/CLI outrank playback: preempt it and hold it off briefly.
            self.playback_until = 0.0
            self.playback_holdoff_until = now + PLAYBACK_HOLDOFF_S

    # -- feedback --------------------------------------------------------------------
    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        status = self.status or {}
        enabled = status.get("enabled")
        return {
            "q_deg": [round(v, 4) for v in self.q] if self.q is not None else None,
            "target_deg": [round(v, 4) for v in self.integrator.target] if self.integrator.target else None,
            "status": status,
            "armed": self.armed,
            "enabled": bool(enabled) and all(enabled),
            "enabled_joints": enabled,
            "gripper": status.get("gripper"),
            "active_client": self.goto_owner,
            "goto_active": self.integrator.goto is not None,
            "playback": self.playback_until > now,
            "gripper_external": self.gripper_external_until > now,
            "last_command": _public(self.last_command),
            "model": self.model.name,
            "joints": self.model.joints,
            "soft_limits_deg": self.integrator.limits,
            "backend": self.backend_name,
            "execute": self.motion_allowed,
            "dry_run": not self.motion_allowed,
            "estopped": self.estopped,
            "fault": self.fault,
        }

    def publish(self, force: bool = False) -> None:
        self.broker.publish(self.snapshot(), force=force)


def make_backend(name: str, model_name: str, args: argparse.Namespace | None = None) -> tuple[ArmBackend, str]:
    name = name.lower()
    if name == "sim":
        from ..arm.sim import SimArm

        return SimArm(MODELS[model_name]), "sim"
    if name == "nero":
        from ..arm import nero_can

        overrides = {k: v for k, v in vars(args or argparse.Namespace()).items()
                     if k in ("interface", "channel", "bitrate", "firmware") and v is not None}
        return LegacyArmAdapter(nero_can.NeroArm(nero_can.default_args(**overrides)), NERO), "nero"
    if name == "piper":
        from ..arm import piper_can

        overrides = {k: v for k, v in vars(args or argparse.Namespace()).items()
                     if k in ("interface", "channel", "bitrate", "firmware") and v is not None}
        return LegacyArmAdapter(piper_can.PiperArm(piper_can.default_args(**overrides)), PIPER), "piper"
    raise ValueError(f"unknown backend {name!r}")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Single-owner arm daemon (JSON-lines broker)")
    p.add_argument("--backend", choices=("sim", "nero", "piper"), default="sim")
    p.add_argument("--model", choices=tuple(MODELS), default="nero", help="arm model for --backend sim")
    p.add_argument("--execute", action="store_true", help="allow motion on a real arm")
    p.add_argument("--dry-run", action="store_true", help="read-only, even for the simulator")
    p.add_argument("--host", default=None, help="default: RA_BROKER_HOST or 127.0.0.1")
    p.add_argument("--port", type=int, default=None, help="default: RA_BROKER_PORT or 7789")
    p.add_argument("--status-file", default=None, help="default: RA_BROKER_STATUS or <data dir>/arm-broker.json")
    p.add_argument("--rate", type=float, default=50.0, help="control loop rate (Hz)")
    p.add_argument("--speed", type=int, default=20, help="controller speed percent for real arms")
    p.add_argument("--speed-scale", type=float, default=1.0, help="scale for broker goto ramps (0.01-1)")
    p.add_argument("--interface", default=None, help="CAN interface (default RA_CAN_INTERFACE)")
    p.add_argument("--channel", default=None, help="CAN channel (default RA_CAN_CHANNEL)")
    p.add_argument("--bitrate", type=int, default=None)
    p.add_argument("--firmware", default=None, help="pyAgxArm firmware profile or 'auto'")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    backend, backend_name = make_backend(args.backend, args.model, args)
    real = backend_name != "sim"
    motion_allowed = (args.execute or not real) and not args.dry_run
    if real and args.execute:
        print("armd: --execute on a real arm. Keep the physical e-stop in reach and the workspace clear.")
    broker = NeroBroker(
        host=args.host or config.broker_host(),
        port=config.broker_port() if args.port is None else args.port,
        status_file=args.status_file,
        log=print,
    )
    daemon = ArmDaemon(
        backend,
        broker,
        motion_allowed=motion_allowed,
        backend_name=backend_name,
        rate_hz=args.rate,
        speed_percent=args.speed,
        speed_scale=args.speed_scale,
    )
    try:
        daemon.start()
    except Exception as exc:  # noqa: BLE001
        print(f"armd: startup failed: {type(exc).__name__}: {exc}")
        return 2
    try:
        daemon.run_forever()
    except KeyboardInterrupt:
        print("armd: interrupted; holding position (the arm is not disabled)")
    finally:
        daemon.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
