"""Finite JSON action programs ("blocks") that an LLM can write once.

A program is ``{"version": 1, "blocks": [...]}``.  The whole program —
including branches that will not be taken — is validated before the first
motion: at most 8 nesting levels, at most 128 block visits on any execution
path, every loop bounded by ``max_steps`` in 1..64.

Blocks (direction words may be Chinese or English)::

    {"move": "left" | "左", "mm": 2}           orientation-preserving base-frame translation
    {"turn": "right" | "右", "deg": 3}          relative J1 rotation (left = counter-clockwise from above)
    {"goto": "pick"}                           taught joint pose
    {"approach": {"waypoint": "pre"} | {"range": "tof_down"},
     "distance_mm": 3, "tolerance_mm": 0.3, "step_mm": 5, "max_steps": 6}
    {"if": <condition>, "then": [...], "else": [...]}
    {"until": <condition>, "do": [...], "max_steps": 4}

Conditions::

    {"near_waypoint": "pick", "mm": 5}                link7 distance to a taught pose
    {"recognized": "part_a", "min_confidence": 0.9}   from an observation file
    {"near_object": "part_a", "mm": 20}               tool distance from an observation file

Observation files are complete JSON snapshots that a local perception process
replaces atomically; samples must be <= 1 s old and newer than the last motion.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

from robot_agent.agent.semantic import DIRECTIONS, Intent, direction_key

TURNS = {"左": 1, "left": 1, "右": -1, "right": -1}


def fields(obj, *keys):
    if not isinstance(obj, dict) or set(obj) != set(keys):
        raise ValueError(f"expected exactly these block fields: {', '.join(keys)}")


def number(value, *, minimum=0, exclusive=False):
    if (type(value) not in (int, float) or not math.isfinite(value) or value < minimum
            or (exclusive and value == minimum)):
        raise ValueError(f"invalid numeric argument: {value!r}")
    return value


def name(value):
    if not isinstance(value, str) or not value.strip() or len(value) > 64:
        raise ValueError("expected a nonempty target name (up to 64 characters)")
    return value


def action_intent(block):
    if "move" in block:
        fields(block, "move", "mm")
        if not isinstance(block["move"], str):
            raise ValueError("move direction must be a string")
        axis, sign = DIRECTIONS[direction_key(block["move"])]
        delta = [0.0] * 3
        delta[axis] = sign * number(block["mm"], exclusive=True)
        return Intent("translate", delta_mm=tuple(delta))
    if "turn" in block:
        fields(block, "turn", "deg")
        if not isinstance(block["turn"], str) or block["turn"] not in TURNS:
            raise ValueError("turn direction must be left/right (左/右)")
        angle = number(block["deg"], exclusive=True)
        return Intent("turn", turn_deg=angle * TURNS[block["turn"]])
    fields(block, "goto")
    return Intent("goto", name=name(block["goto"]))


def validate_condition(c):
    if not isinstance(c, dict):
        raise ValueError("expected a condition object")
    if "recognized" in c:
        fields(c, "recognized", "min_confidence")
        name(c["recognized"])
        if number(c["min_confidence"]) > 1:
            raise ValueError("min_confidence must be in [0,1]")
    else:
        kind = "near_waypoint" if "near_waypoint" in c else "near_object"
        fields(c, kind, "mm")
        name(c[kind])
        number(c["mm"], exclusive=True)


def validate(plan):
    """Validate the whole program; return the worst-case number of block visits."""
    fields(plan, "version", "blocks")
    if type(plan["version"]) is not int or plan["version"] != 1:
        raise ValueError("expected program version 1")

    def visit(blocks, depth):
        if not isinstance(blocks, list) or depth > 8:
            raise ValueError("expected a block list nested at most eight levels")
        cost = 0
        for b in blocks:
            if not isinstance(b, dict):
                raise ValueError("expected a block object")
            cost += 1
            if "approach" in b:
                fields(b, "approach", "distance_mm", "tolerance_mm", "step_mm", "max_steps")
                source = b["approach"]
                if not isinstance(source, dict) or set(source) not in ({"waypoint"}, {"range"}):
                    raise ValueError("approach needs one named waypoint or range sensor")
                name(next(iter(source.values())))
                stop = number(b["distance_mm"], exclusive=True)
                tolerance = number(b["tolerance_mm"], exclusive=True)
                number(b["step_mm"], exclusive=True)
                if tolerance >= stop or type(b["max_steps"]) is not int or not 1 <= b["max_steps"] <= 64:
                    raise ValueError("approach needs tolerance < distance and max_steps in 1..64")
                cost += b["max_steps"]
            elif "if" in b:
                fields(b, "if", "then", "else")
                validate_condition(b["if"])
                cost += max(visit(b["then"], depth + 1), visit(b["else"], depth + 1))
            elif "until" in b:
                fields(b, "until", "do", "max_steps")
                validate_condition(b["until"])
                limit = b["max_steps"]
                if type(limit) is not int or not 1 <= limit <= 64 or not b["do"]:
                    raise ValueError("until needs a body and max_steps in 1..64")
                cost += limit * visit(b["do"], depth + 1)
            else:
                action_intent(b)
            if cost > 128:
                raise ValueError("program exceeds 128 block visits on a possible execution path")
        return cost

    return visit(plan["blocks"], 0)


def fresh_observations(observation_path, after):
    """Read an observation snapshot that is <= 1 s old and newer than ``after``."""
    if observation_path is None:
        raise ValueError("perception condition needs an observation file (--observations)")
    deadline = time.monotonic() + 1.0
    while True:
        obj = json.loads(Path(observation_path).read_text(encoding="utf-8-sig"))
        stamp = number(obj["observed_at"])
        if 0 <= time.time() - stamp <= 1.0 and stamp > after:
            return obj
        if time.monotonic() >= deadline:
            raise ValueError("observation is stale or older than the last completed motion")
        time.sleep(0.05)


def range_vector(sensor, observation_path, after):
    """Base-frame offset (mm) from the tool reference point to the surface hit by a range sensor."""
    obj = fresh_observations(observation_path, after)
    sample = obj.get("ranges", {}).get(sensor)
    if not isinstance(sample, dict) or sample.get("valid") is not True:
        raise ValueError(f"range sensor {sensor!r} has no valid reading")
    distance = number(sample.get("distance_mm"))
    axis = sample.get("toward_base")
    if (not isinstance(axis, list) or len(axis) != 3
            or not all(type(v) in (float, int) and math.isfinite(v) for v in axis)
            or abs(math.hypot(*axis) - 1) > 0.001):
        raise ValueError("range sensor needs a valid base-frame unit direction (toward_base)")
    norm = math.hypot(*axis)
    return tuple(distance * v / norm for v in axis)


def sensor_condition(condition, observation_path, after):
    obj = fresh_observations(observation_path, after)
    key = "recognized" if "recognized" in condition else "near_object"
    result = obj.get("targets", {}).get(condition[key])
    if not isinstance(result, dict) or type(result.get("seen")) is not bool:
        raise ValueError(f"no valid observation for target {condition[key]!r}")
    if key == "recognized":
        if not result["seen"]:
            return False
        confidence = number(result["confidence"])
        if confidence > 1:
            raise ValueError("invalid recognition confidence")
        return confidence >= condition["min_confidence"]
    if not result["seen"]:
        raise ValueError("target is not visible; distance unknown")
    return number(result["tool_distance_mm"]) <= condition["mm"]


def approach(block, vector, guarded_motion, after, emit):
    """Step toward a target, re-measuring after each verified step and just before dispatch."""
    source = block["approach"]
    goal, tolerance = block["distance_mm"], block["tolerance_mm"]
    previous = None

    def sample():
        offset = vector(source, after)
        if len(offset) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in offset):
            raise ValueError("invalid distance or direction feedback")
        return tuple(offset)

    for completed in range(block["max_steps"] + 1):
        offset = sample()
        distance = number(math.hypot(*offset))
        gap = distance - goal
        emit({"approach": source, "step_count": completed, "distance_mm": round(distance, 4)})
        if abs(gap) <= tolerance:
            return after
        if gap < 0:
            raise RuntimeError("measured distance is already smaller than the allowed gap; stopping")
        if previous is not None and distance >= previous:
            raise RuntimeError("distance did not decrease; stopping")
        if completed == block["max_steps"]:
            raise RuntimeError("max_steps reached before entering the tolerance band")
        length = min(block["step_mm"], gap)
        delta = tuple(length * (x / distance) for x in offset)

        def recheck():
            latest = sample()
            remaining = math.hypot(*latest) - goal
            if remaining <= tolerance or remaining < length - tolerance or math.dist(offset, latest) > tolerance:
                raise RuntimeError("target distance or direction changed before dispatch; step cancelled")

        code = guarded_motion(Intent("translate", delta_mm=delta), recheck)
        if code != 0:
            raise RuntimeError(f"approach step not verified (code={code})")
        previous = distance
        after = time.time()
        emit({"verified_delta_mm": [round(x, 4) for x in delta]})


def run(plan, motion, waypoint_distance, observation_path=None, emit=print, *, vector=None, guarded_motion=None):
    """Execute a validated program.

    ``motion(intent) -> code`` performs one verified motion (0 = verified);
    ``waypoint_distance(name) -> mm``; ``vector``/``guarded_motion`` serve
    ``approach`` blocks.  Any failure raises and stops the whole program.
    """
    validate(plan)  # includes untaken branches, before the first motion
    last_motion = 0.0

    def test(condition):
        if "near_waypoint" in condition:
            distance = number(waypoint_distance(condition["near_waypoint"]))
            value = distance <= condition["mm"]
            detail = {"link7_distance_mm": round(distance, 4)}
        else:
            value = sensor_condition(condition, observation_path, last_motion)
            detail = {}
        emit({"condition": condition, "result": value, **detail})
        return value

    def sequence(blocks):
        nonlocal last_motion
        for b in blocks:
            if "approach" in b:
                if vector is None or guarded_motion is None:
                    raise ValueError("approach needs a distance source and a guarded motion interface")
                last_motion = approach(b, vector, guarded_motion, last_motion, emit)
            elif "if" in b:
                sequence(b["then"] if test(b["if"]) else b["else"])
            elif "until" in b:
                for completed in range(b["max_steps"] + 1):
                    if test(b["until"]):
                        break
                    if completed == b["max_steps"]:
                        raise RuntimeError("max_steps reached and the condition still fails; program stopped")
                    sequence(b["do"])
            else:
                emit({"start": b})
                code = motion(action_intent(b))
                if code != 0:
                    raise RuntimeError(f"motion not verified (code={code}): {b}")
                last_motion = time.time()
                emit({"verified": b})

    sequence(plan["blocks"])
