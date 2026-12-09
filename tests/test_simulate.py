"""Distance-guided approach and offline kinematic scenes (ported from the original distance tests)."""

import contextlib
import io
import json
import math
import time
from pathlib import Path
from unittest.mock import patch

import pytest

from robot_agent.agent import blocks
from robot_agent.agent import cli
from robot_agent.agent.executor import ArmAgent
from robot_agent.agent.simulate import KinematicScene
from robot_agent.agent.transport import FakeTransport

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples/blocks"


def task(source, **options):
    return {"approach": source, "distance_mm": 10, "tolerance_mm": .25, "step_mm": 4, "max_steps": 8, **options}


def run_readings(readings, **options):
    readings = iter(readings)
    dispatched = []

    def guarded(intent, check):
        check()
        dispatched.append(intent.delta_mm)
        return 0

    try:
        blocks.approach(task({"range": "tof"}, **options), lambda src, t: (0, 0, -next(readings)), guarded, 0,
                        lambda e: None)
    finally:
        run_readings.dispatched = dispatched
    return dispatched


def test_partial_steps_and_noisy_feedback():
    dispatched = run_readings([20, 20, 16.3, 16.3, 12.6, 12.6, 10.15])
    assert len(dispatched) == 3
    for delta, expected in zip(dispatched, (-4, -4, -2.6)):
        assert delta[2] == pytest.approx(expected)
    assert run_readings([9.85]) == []


@pytest.mark.parametrize("readings,options,count,reason", [
    ([9.6], {}, 0, "smaller"), ([20, 15], {}, 0, "before dispatch"),
    ([20, 20, 20], {}, 1, "did not decrease"), ([20, 20, 21], {}, 1, "did not decrease"),
    ([20, 20, 9.5], {}, 1, "smaller"), ([20, 20, 16], {"max_steps": 1}, 1, "max_steps"),
    ([20, math.nan], {}, 0, "invalid"),
])
def test_stop_conditions_and_dispatch_count(readings, options, count, reason):
    with pytest.raises((ValueError, RuntimeError), match=reason):
        run_readings(readings, **options)
    assert len(run_readings.dispatched) == count


def test_range_input_is_fresh_calibrated_and_separate_from_recognition(tmp_path):
    path = tmp_path / "obs.json"
    sample = {"valid": True, "distance_mm": 15, "toward_base": [0, .6, -.8]}

    def publish(s, stamp=None):
        path.write_text(json.dumps({"observed_at": time.time() if stamp is None else stamp, "ranges": {"tof": s}}))

    publish(sample)
    assert blocks.range_vector("tof", path, 0) == pytest.approx((0, 9, -12))
    for change in ({"valid": False}, {"distance_mm": -2}, {"toward_base": [0, 0, 0]}):
        publish({**sample, **change})
        with pytest.raises(ValueError):
            blocks.range_vector("tof", path, 0)
    publish(sample, time.time() - 3)
    with patch.object(blocks.time, "monotonic", side_effect=[1, 3]), pytest.raises(ValueError, match="stale"):
        blocks.range_vector("tof", path, 0)


def test_loss_after_first_step_does_not_run_next_block():
    readings = iter(((0, 0, -20), (0, 0, -20)))

    def vector(src, after):
        try:
            return next(readings)
        except StopIteration:
            raise ValueError("range feedback lost") from None

    dispatched = []

    def move(intent, check):
        check()
        dispatched.append(intent)
        return 0

    plan = {"version": 1, "blocks": [task({"range": "tof"}), {"goto": "start"}]}
    with pytest.raises(ValueError, match="feedback lost"):
        blocks.run(plan, lambda _: pytest.fail("unexpected goto"), lambda _: 0, emit=lambda e: None,
                   vector=vector, guarded_motion=move)
    assert len(dispatched) == 1


def test_recheck_failure_prevents_dispatch_on_the_arm(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_WAYPOINTS", str(tmp_path / "p.sqlite3"))
    arm = FakeTransport([50.0, 30.0, 32.0, 59.0, 0.0, 0.0, 0.0])

    def recheck():
        raise ValueError("observation stale")

    from robot_agent.agent.semantic import Intent

    with pytest.raises(ValueError, match="stale"):
        ArmAgent(arm).run_motion(Intent("translate", delta_mm=(0, 0, 2)), execute=True, before_dispatch=recheck)
    assert arm.sent == []


def test_program_is_prevalidated_and_budget_counts_each_step():
    for options in ({"distance_mm": 0}, {"step_mm": 0}, {"tolerance_mm": 10}, {"max_steps": True}):
        with pytest.raises(ValueError):
            blocks.validate({"version": 1, "blocks": [{"move": "上", "mm": 1}, task({"range": "tof"}, **options)]})
    with pytest.raises(ValueError, match="128"):
        blocks.validate({"version": 1, "blocks": [task({"waypoint": "A"}, max_steps=64)] * 2})


def test_example_runs_offline_and_returns_to_start():
    program, scene = EXAMPLES / "blind-distance.json", EXAMPLES / "blind-distance-scene.json"
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert cli.main(["blocks", str(program), "--simulate", str(scene)]) == 0
    events = [json.loads(line) for line in out.getvalue().splitlines()]
    for key, goal in (("range", 12), ("waypoint", 3)):
        distances = [e["distance_mm"] for e in events if key in e.get("approach", {})]
        assert distances[0] > goal
        assert distances[-1] == pytest.approx(goal, abs=.3)
    assert events[-1]["simulated_final_deg"] == json.loads(scene.read_text(encoding="utf-8"))["start_deg"]


def test_square_returns_to_start_in_simulation():
    plan = json.loads((EXAMPLES / "square.json").read_text(encoding="utf-8"))
    scene = json.loads((EXAMPLES / "square-scene.json").read_text(encoding="utf-8"))
    result = ArmAgent(None).run_blocks(plan, mode="simulate", scene=scene)
    sim_start = KinematicScene(scene).xyz(scene["start_deg"])
    sim_end = KinematicScene({**scene, "start_deg": result["final_deg"]}).xyz(result["final_deg"])
    assert math.dist(sim_start, sim_end) < 0.5
