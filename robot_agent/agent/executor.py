"""Plan -> check -> dispatch -> verify, for one intent or a block program.

Every motion follows the same closed loop:

1. read settled feedback and refuse on fault, invalid joints or limits;
2. plan a joint target (IK for Cartesian moves) and check it against limits;
3. stop here unless ``execute=True`` (preview is the default);
4. re-read feedback and refuse if the arm moved since planning;
5. run the optional ``before_dispatch`` re-check (e.g. a fresh range reading);
6. send the target (split into <= 45 deg segments for the broker step guard);
7. wait for a still arm, re-read, and verify joint / position / orientation error.

Return codes match the original CLI: 0 verified, 3 rejected by the arm,
6 arrived outside tolerance.  Precondition failures raise ``ValueError``.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Callable

from robot_agent.arm import kinematics
from robot_agent.agent import blocks as blocks_mod
from robot_agent.agent import semantic
from robot_agent.agent.semantic import Intent

DEFAULT_SPEED = 10
MAX_SPEED = 30
MAX_SEGMENT_DEG = 45.0  # below the broker's 60 deg single-command step guard
REPLAN_JOINT_TOL_DEG = 0.15
ARRIVAL_JOINT_TOL_DEG = 0.3


def _r(values, digits=4):
    return [round(float(v), digits) for v in values]


class ArmAgent:
    def __init__(self, transport, emit: Callable[[dict], None] | None = None):
        self.transport = transport
        self.emit = emit or (lambda event: None)

    # -- helpers ---------------------------------------------------------------
    def _checked_snapshot(self, *, moving: bool):
        snap = self.transport.snapshot(settled=True)
        if snap.fault:
            raise ValueError(f"arm reports a fault: {snap.fault}")
        if not snap.still:
            raise ValueError("joints are not still; wait for the arm to settle")
        if moving and snap.enabled is False:
            raise ValueError("arm is not enabled; enable it on the arm owner first")
        if moving and snap.blocked:
            raise ValueError(snap.blocked)
        snap.check_valid()
        return snap

    def state(self) -> dict[str, Any]:
        snap = self.transport.snapshot(settled=False)
        result: dict[str, Any] = {"joints_deg": _r(snap.joints_deg), "enabled": snap.enabled,
                                  "fault": snap.fault, "motion_blocked": snap.blocked}
        if len(snap.joints_deg) == 7:
            pose = kinematics.link7_pose_values(snap.joints_deg)
            result["link7_xyz_mm"] = _r(pose[:3], 3)
            result["link7_rpy_deg"] = _r([math.degrees(v) for v in pose[3:]], 3)
        for key in ("armed", "model", "backend", "dry_run", "gripper", "active_client", "clients"):
            if key in snap.raw:
                result[key] = snap.raw[key]
        return result

    def points(self) -> list[str]:
        return semantic.waypoint(Intent("list"), self.transport.scope)

    def teach(self, name: str, update: bool = False) -> dict[str, Any]:
        snap = self._checked_snapshot(moving=False)
        semantic.waypoint(Intent("update" if update else "teach", name), self.transport.scope, snap.joints_deg)
        return {"saved": name, "joints_deg": _r(snap.joints_deg),
                "link7_xyz_mm": _r(kinematics.link7_xyz_mm(snap.joints_deg), 3)}

    # -- natural language --------------------------------------------------------
    def say(self, text: str, *, execute: bool = False, speed: float = DEFAULT_SPEED) -> dict[str, Any]:
        intent = semantic.parse(text)
        if intent.action == "status":
            return {"intent": "status", **self.state()}
        if intent.action == "list":
            return {"intent": "list", "points": self.points()}
        if intent.action in ("teach", "update"):
            return {"intent": intent.action, **self.teach(intent.name, update=intent.action == "update")}
        return self.run_motion(intent, execute=execute, speed=speed)

    # -- one motion --------------------------------------------------------------
    def plan(self, intent: Intent, snap) -> dict[str, Any]:
        current, limits = snap.joints_deg, snap.limits_deg
        start_pose = kinematics.link7_pose_values(current)
        rotation_tol = 2.0
        if intent.action == "translate":
            target = semantic.translate(current, limits, intent.delta_mm)
            goal = [a + b for a, b in zip(start_pose[:3], intent.delta_mm)] + start_pose[3:]
            pos_tol = min(1.0, 0.25 * math.hypot(*intent.delta_mm))
        else:
            if intent.action == "upright":
                # With J2/J4/J6/J7 neutral, J1/J3/J5 only rotate about base +Z.
                target = [current[0], 0.0, current[2], 0.0, current[4], 0.0, 0.0]
            elif intent.action == "goto":
                target = semantic.waypoint(intent, self.transport.scope)
            elif intent.action == "turn":
                target = list(current)
                target[0] += intent.turn_deg
                rotation_tol = min(rotation_tol, abs(intent.turn_deg) / 4)
            elif intent.action == "joints":
                target = list(intent.joints_deg)
                if len(target) != 7 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in target):
                    raise ValueError("need 7 finite joint angles in degrees")
            else:
                raise ValueError(f"unknown motion: {intent.action}")
            goal = kinematics.link7_pose_values(target)
            pos_tol = 3.0
        if len(target) != 7 or not all(lo <= q <= hi for q, (lo, hi) in zip(target, limits)):
            raise ValueError("target is outside the joint limits")
        return {"target": [float(q) for q in target], "goal": goal, "start_pose": start_pose,
                "pos_tol": pos_tol, "rotation_tol": rotation_tol}

    def run_motion(self, intent: Intent, *, execute: bool = False, speed: float = DEFAULT_SPEED,
                   before_dispatch: Callable[[], None] | None = None) -> dict[str, Any]:
        if not 1 <= speed <= MAX_SPEED:
            raise ValueError(f"speed must be 1..{MAX_SPEED} percent")
        snap = self._checked_snapshot(moving=execute)
        plan = self.plan(intent, snap)
        current, target, goal = snap.joints_deg, plan["target"], plan["goal"]
        result: dict[str, Any] = {
            "intent": intent.action,
            "start_deg": _r(current),
            "target_deg": _r(target),
            "goal_link7_xyz_mm": _r(goal[:3], 3),
            "speed_percent": speed,
        }
        if intent.action == "translate":
            result["base_delta_mm"] = list(intent.delta_mm)
        elif intent.action == "turn":
            result["base_turn_deg"] = intent.turn_deg
        elif intent.action == "goto":
            result["waypoint"] = intent.name
        if not execute:
            result.update(executed=False, code=0, message="preview only: no motion sent (pass execute to move)")
            self.emit({"preview": result})
            return result

        before = self._checked_snapshot(moving=True)
        if (max(abs(a - b) for a, b in zip(current, before.joints_deg)) > REPLAN_JOINT_TOL_DEG
                or list(before.limits_deg) != list(snap.limits_deg)):
            raise ValueError("the arm moved after planning; re-plan from the current pose")
        if before_dispatch is not None:
            before_dispatch()

        segments = split_segments(before.joints_deg, target, MAX_SEGMENT_DEG)
        settled = None
        for i, segment in enumerate(segments):
            accepted, error = self.transport.move_joints(segment, speed)
            if not accepted:
                result.update(executed=True, code=3, message=f"arm rejected the target: {error}")
                return result
            tol = ARRIVAL_JOINT_TOL_DEG if i == len(segments) - 1 else 1.0
            settled = self.transport.wait_settled(segment, timeout_s=90.0, tolerance_deg=tol)
            if settled is None and i < len(segments) - 1:
                result.update(executed=True, code=6, message="lost feedback between segments; stopped")
                return result
        if settled is None:
            result["note"] = "feedback stream interrupted; re-read a still pose to verify the original target"
        final = self.transport.snapshot(settled=True)
        actual = kinematics.link7_pose_values(final.joints_deg)
        joint_err = max(abs(a - b) for a, b in zip(final.joints_deg, target))
        pos_err = math.dist(actual[:3], goal[:3])
        rot_err = kinematics.rotation_error_deg(actual[3:], goal[3:])
        result.update(
            executed=True,
            final_deg=_r(final.joints_deg),
            actual_delta_xyz_mm=_r([a - b for a, b in zip(actual[:3], plan["start_pose"][:3])], 3),
            joint_error_deg=round(joint_err, 4),
            position_error_mm=round(pos_err, 4),
            orientation_error_deg=round(rot_err, 4),
        )
        if final.fault:
            result.update(code=6, message=f"arm reports a fault after motion: {final.fault}")
        elif joint_err > ARRIVAL_JOINT_TOL_DEG or pos_err > plan["pos_tol"] or rot_err > plan["rotation_tol"]:
            result.update(code=6, message="measured pose is outside the target tolerance")
        else:
            result.update(code=0, message="verified: target reached")
        self.emit({"executed": result})
        return result

    def move_joints(self, joints_deg, *, execute: bool = False, speed: float = DEFAULT_SPEED) -> dict[str, Any]:
        intent = Intent("joints", joints_deg=tuple(float(v) for v in joints_deg))
        return self.run_motion(intent, execute=execute, speed=speed)

    # -- block programs ----------------------------------------------------------
    def waypoint_vector(self, name: str) -> tuple[float, float, float]:
        target = semantic.waypoint(Intent("goto", name), self.transport.scope)
        snap = self._checked_snapshot(moving=False)
        here = kinematics.link7_xyz_mm(snap.joints_deg)
        return tuple(g - x for g, x in zip(kinematics.link7_xyz_mm(target), here))

    def run_blocks(self, plan: dict, *, mode: str = "validate", scene: dict | None = None,
                   observations: str | Path | None = None, speed: float = DEFAULT_SPEED) -> dict[str, Any]:
        events: list[dict] = []

        def emit(event):
            events.append(event)
            self.emit(event)

        if mode == "validate":
            budget = blocks_mod.validate(plan)
            return {"mode": mode, "valid": True, "max_block_visits": budget}
        if mode == "simulate":
            from robot_agent.agent.simulate import KinematicScene

            if scene is None:
                raise ValueError("simulate needs a scene")
            sim = KinematicScene(scene, kinematics.DEFAULT_LIMITS_DEG)
            emit({"mode": "offline_kinematics"})
            blocks_mod.run(plan, sim.move, lambda n: math.hypot(*sim.vector({"waypoint": n}, 0)),
                           observations, emit, vector=sim.vector, guarded_motion=sim.move)
            emit({"simulated_final_deg": _r(sim.q)})
            return {"mode": mode, "ok": True, "events": events, "final_deg": _r(sim.q)}
        if mode != "execute":
            raise ValueError("mode must be validate, simulate or execute")

        def vector(source, after):
            if "range" in source:
                return blocks_mod.range_vector(source["range"], observations, after)
            return self.waypoint_vector(source["waypoint"])

        def move(intent, recheck=None):
            return self.run_motion(intent, execute=True, speed=speed, before_dispatch=recheck)["code"]

        blocks_mod.run(plan, move, lambda n: math.hypot(*self.waypoint_vector(n)), observations, emit,
                       vector=vector, guarded_motion=move)
        return {"mode": mode, "ok": True, "events": events}


def split_segments(start, target, max_step_deg: float) -> list[list[float]]:
    """Linear joint-space segments whose largest per-joint step is <= max_step_deg."""
    span = max(abs(b - a) for a, b in zip(start, target))
    count = max(1, math.ceil(span / max_step_deg))
    return [[a + (b - a) * (i / count) for a, b in zip(start, target)] for i in range(1, count + 1)]


def load_json(path: str | Path) -> Any:
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))
