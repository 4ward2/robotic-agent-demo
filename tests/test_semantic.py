import math

import pytest

from robot_agent.agent import semantic
from robot_agent.agent.executor import ArmAgent, split_segments
from robot_agent.agent.transport import FakeTransport, StationaryWindow
from robot_agent.arm import kinematics

START = [50.0, 30.0, 32.0, 59.0, 0.0, 0.0, 0.0]


@pytest.fixture(autouse=True)
def waypoint_db(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_WAYPOINTS", str(tmp_path / "points.sqlite3"))
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))


def test_chinese_instructions_and_units():
    for text, delta in [("向上移动 ５ mm", (0, 0, 5)), ("抬高半厘米", (0, 0, 5)),
                        ("往左移两厘米", (0, 20, 0)), ("下降十二毫米", (0, 0, -12)),
                        ("向后平移0.5cm", (-5, 0, 0)), ("向右一毫米", (0, -1, 0))]:
        assert semantic.parse(text).delta_mm == delta, text
    for text in ("抬高", "向上 5", "抬高 0 毫米", "不要向左移5毫米", "抬高1厘米然后向左1厘米", "抓住杯子"):
        with pytest.raises(ValueError):
            semantic.parse(text)


def test_english_instructions():
    cases = {"up 5 mm": (0, 0, 5), "move left 2 cm": (0, 20, 0), "back 0.5 cm": (-5, 0, 0),
             "lower 12mm": (0, 0, -12), "Move forward by 3 millimeters.": (3, 0, 0)}
    for text, delta in cases.items():
        assert semantic.parse(text).delta_mm == delta, text
    assert semantic.parse("turn left 90 deg").turn_deg == 90
    assert semantic.parse("rotate right 0.5 degrees").turn_deg == -0.5
    assert semantic.parse("remember pick") == semantic.Intent("teach", "pick")
    assert semantic.parse("go to pick") == semantic.Intent("goto", "pick")
    assert semantic.parse("update pick").action == "update"
    assert semantic.parse("list points").action == "list"
    assert semantic.parse("upright").action == "upright"
    for text in ("up", "up 0 mm", "grab the cup", "up 5"):
        with pytest.raises(ValueError):
            semantic.parse(text)


def test_turns():
    assert semantic.parse("左转九十度").turn_deg == 90
    assert semantic.parse("底座向右转半度").turn_deg == -0.5
    with pytest.raises(ValueError):
        semantic.parse("左移90度")


def test_xy_left_right_stay_in_the_neutral_base_frame():
    for text, dy in (("按回正时的基座向左移 1 毫米", 1), ("在XY平面向右侧平移 1 mm", -1)):
        intent = semantic.parse(text)
        assert intent.delta_mm == (0, dy, 0)
        for yaw in (0, 90):
            q = [yaw, *START[1:]]
            start = kinematics.link7_pose_values(q)
            end = kinematics.link7_pose_values(semantic.translate(q, kinematics.DEFAULT_LIMITS_DEG, intent.delta_mm))
            assert end[1] - start[1] == pytest.approx(dy, abs=0.1)
            assert math.hypot(end[0] - start[0], end[2] - start[2]) < 0.1
    for invalid in ("在XY平面向上移1厘米", "夹爪向左转3度"):
        with pytest.raises(ValueError):
            semantic.parse(invalid)


def test_teach_recall_and_scoping():
    arm = FakeTransport(START)
    agent = ArmAgent(arm)
    assert agent.say("记住取料位")["saved"] == "取料位"
    assert agent.say("回到点位 取料位")["code"] == 0
    with pytest.raises(ValueError, match="already exists"):
        agent.say("记住点位 取料位")
    with pytest.raises(ValueError, match="not been taught"):
        agent.say("更新点位 未知")
    assert agent.say("更新点位 取料位")["intent"] == "update"
    assert agent.say("点位列表")["points"] == ["取料位"]
    other = ArmAgent(FakeTransport(START, scope="broker://other:7789"))
    with pytest.raises(ValueError, match="not been taught"):
        other.say("回到取料位")
    assert arm.sent == []  # teach/recall previews never move


def test_preview_never_sends_motion():
    arm = FakeTransport(START)
    result = ArmAgent(arm).say("抬高半厘米")
    assert result["executed"] is False and result["code"] == 0
    assert arm.sent == [] and "move_joints" not in arm.calls
    goal = result["goal_link7_xyz_mm"]
    start = kinematics.link7_xyz_mm(START)
    assert goal[2] - start[2] == pytest.approx(5, abs=1e-3)


def test_broker_state_mapping():
    from robot_agent.agent.transport import BrokerTransport

    class Client:
        host, port = "127.0.0.1", 7789

        def __init__(self, **extra):
            self.extra = extra

        def state(self):
            return {"q_deg": list(START), "enabled": True, "armed": True, "dry_run": False,
                    "estopped": False, "fault": None, "soft_limits_deg": [[-150, 150]] * 7, **self.extra}

    snap = BrokerTransport(client=Client()).snapshot()
    assert snap.fault is None and snap.blocked is None and snap.limits_deg[0] == (-150.0, 150.0)
    assert BrokerTransport(client=Client(estopped=True)).snapshot().fault == "e-stop is latched"
    assert "read-only" in BrokerTransport(client=Client(dry_run=True)).snapshot().blocked
    assert "not armed" in BrokerTransport(client=Client(armed=False)).snapshot().blocked
    with pytest.raises(ValueError, match="q_deg"):
        BrokerTransport(client=Client(q_deg=None)).snapshot()


@pytest.mark.parametrize("break_it", ["fault", "disabled", "nan", "out_of_limits"])
def test_invalid_feedback_never_sends_motion(break_it):
    arm = FakeTransport(START)
    if break_it == "fault":
        arm.fault = "e-stop is latched"
    elif break_it == "disabled":
        arm.enabled = False
    elif break_it == "nan":
        arm.q[2] = float("nan")
    else:
        arm.q[1] = 120.0  # J2 upper limit is 100 deg
    with pytest.raises(ValueError):
        ArmAgent(arm).say("抬高半厘米", execute=True)
    assert arm.sent == []


@pytest.mark.parametrize("outcome,code", [("reached", 0), ("timeout", 0), ("wrong_position", 6),
                                          ("stuck", 6), ("rejected", 3)])
def test_execution_is_verified_against_feedback(outcome, code):
    arm = FakeTransport(START)
    arm.outcome = outcome
    result = ArmAgent(arm).say("up 5 mm", execute=True)
    assert result["code"] == code
    assert len(arm.sent) == (0 if outcome == "rejected" else 1)
    if code == 0:
        assert result["position_error_mm"] < 0.2


def test_speed_cap_and_large_moves_are_segmented():
    arm = FakeTransport(START)
    with pytest.raises(ValueError, match="speed"):
        ArmAgent(arm).say("up 5 mm", execute=True, speed=80)
    target = [-50.0, 30.0, 32.0, 59.0, 0.0, 0.0, 0.0]
    result = ArmAgent(arm).move_joints(target, execute=True)
    assert result["code"] == 0
    assert len(arm.sent) == 3  # 100 deg on J1 -> 3 segments of <= 45 deg
    assert arm.sent[-1] == target
    segs = split_segments([0] * 7, [10] * 7, 45)
    assert segs == [[10.0] * 7]


def test_stillness_requires_a_continuous_encoder_window():
    window = StationaryWindow()
    q = [0.0] * 7
    for i in range(20):
        q[0] = i * 0.02 * 2  # moving 0.04 deg per sample
        assert not window.update(q, i * 0.02)
    result = False
    for i in range(20, 40):
        result = window.update(q, i * 0.02)
    assert result
    assert not window.update(q, 2.0)  # a gap restarts the window
    assert not window.update([0.0] * 6, 2.02)
