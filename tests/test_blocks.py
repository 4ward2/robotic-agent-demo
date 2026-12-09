import json
import time
from pathlib import Path
from unittest.mock import patch

import pytest

from robot_agent.agent import blocks as b

ROOT = Path(__file__).resolve().parents[1]


def test_validate_inactive_branch_before_any_motion():
    then = [{"move": "左", "mm": 1}]
    for bad in ({"turn": "左", "deg": -90}, {"exec": "anything"}, {"move": "右", "mm": True},
                {"move": "下", "mm": float("nan")}, {"goto": "工位", "force": True}, {"move": "sideways", "mm": 1}):
        plan = {"version": 1, "blocks": then + [{"if": {"near_waypoint": "A", "mm": 2}, "then": [], "else": [bad]}]}
        with pytest.raises(ValueError):
            b.run(plan, lambda _: pytest.fail("unexpected motion"), lambda _: 0)


def test_english_and_chinese_directions_are_equivalent():
    assert b.action_intent({"move": "left", "mm": 2}) == b.action_intent({"move": "左", "mm": 2})
    assert b.action_intent({"turn": "right", "deg": 3}).turn_deg == -3


def test_turn_sample_and_closed_loop():
    plan = json.loads((ROOT / "examples/blocks/turn-and-return.json").read_text(encoding="utf-8"))
    distances = iter([0, 1.23, .82, .41, .02])
    steps = []
    b.run(plan, lambda a: steps.append(a) or 0, lambda _: next(distances), emit=lambda e: None)
    assert [a.turn_deg for a in steps[:-1]] == [3, -1, -1, -1]
    assert steps[-1].action == "goto"


def test_failed_movement_and_loop_exhaustion_stop_program():
    loop = {"until": {"near_waypoint": "A", "mm": 2}, "do": [{"move": "前", "mm": 1}], "max_steps": 2}
    plan = {"version": 1, "blocks": [loop, {"goto": "B"}]}
    for code, count in ((0, 2), (6, 1)):
        steps = []
        with pytest.raises(RuntimeError):
            b.run(plan, lambda a: steps.append(a) or code, lambda _: 10, emit=lambda e: None)
        assert len(steps) == count
        assert all(a.action == "translate" for a in steps)


def test_fresh_seen_and_range_from_local_observations(tmp_path):
    seen = {"recognized": "A", "min_confidence": .8}
    near = {"near_object": "A", "mm": 15}
    path = tmp_path / "obs.json"

    def publish(targets):
        path.write_text(json.dumps({"observed_at": time.time() - .02, "targets": targets}))

    publish({"A": {"seen": True, "confidence": .9, "tool_distance_mm": 14}})
    assert b.sensor_condition(seen, path, 0)
    assert b.sensor_condition(near, path, 0)
    with patch.object(b.time, "monotonic", side_effect=[1, 3]), pytest.raises(ValueError, match="stale"):
        b.sensor_condition(near, path, time.time())
    publish({"A": {"seen": False}})
    assert not b.sensor_condition(seen, path, 0)
    with pytest.raises(ValueError, match="unknown"):
        b.sensor_condition(near, path, 0)
    publish({})
    with pytest.raises(ValueError, match="observation"):
        b.sensor_condition(seen, path, 0)


def test_all_examples_validate():
    for path in (ROOT / "examples/blocks").glob("*.json"):
        if path.name.endswith("-scene.json"):
            continue
        assert b.validate(json.loads(path.read_text(encoding="utf-8"))) > 0, path.name
