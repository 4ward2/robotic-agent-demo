"""Pre-recorded motion library: loading, checks, preview and playback."""

import json
import threading

import pytest

from robot_agent.agent import motions
from robot_agent.agent.transport import BrokerTransport, FakeTransport
from robot_agent.arm.base import NERO, PIPER
from robot_agent.arm.sim import SimArm
from robot_agent.broker.armd import ArmDaemon
from robot_agent.broker.client import BrokerClient
from robot_agent.broker.server import NeroBroker


def _short(robot="nero", joints=7, start=None, end=None, duration=1.0):
    start = start or [0.0, 30.0, 0.0, 60.0, 0.0, 0.0, 0.0][:joints]
    end = end or [v + 5.0 for v in start]
    return motions.parse_motion({
        "format": motions.FORMAT, "name": "t", "robot": robot, "joint_count": joints,
        "samples": [{"t": 0.0, "q": start}, {"t": duration, "q": end}],
    })


def test_shipped_library_loads_and_is_sane():
    listed = motions.list_motions()
    names = {m["name"] for m in listed}
    assert {"nero-pick-demo", "nero-pick-demo-smooth", "piper-teleop-89s"} <= names
    assert not [m for m in listed if "error" in m]
    for info in listed:
        m = motions.load_motion(info["name"])
        assert m.joint_count == (7 if m.robot == "nero" else 6)
        assert m.duration_s > 1.0
        assert all(b > a for a, b in zip(m.times, m.times[1:]))
    nero_limits = [tuple(p) for p in NERO.soft_limits()]
    for name in ("nero-pick-demo", "nero-pick-demo-smooth"):
        problems, warnings = motions._limit_report(motions.load_motion(name), None, nero_limits)
        assert problems == []  # J7 grazes 90 deg: clipped to the soft limit, not blocked
        assert all("J7" in w for w in warnings)
    piper_limits = [tuple(p) for p in PIPER.soft_limits()]
    for info in listed:
        if info["robot"] == "piper":
            assert motions.check_motion(motions.load_motion(info["name"]), None, piper_limits) == []


def test_legacy_formats_parse():
    legacy_nero = {"kind": "nero_trajectory", "samples": [{"t": 1.0, "q": [0] * 7}, {"t": 2.0, "q": [1] * 7}]}
    m = motions.parse_motion(legacy_nero)
    assert m.robot == "nero" and m.times == [0.0, 1.0]
    legacy_piper = {"robot": "piper", "joint_count": 6,
                    "points": [{"t": 0.0, "q": [0] * 6, "gripper": 0.01}, {"t": 0.5, "q": [2] * 6, "gripper": 0.05}]}
    m = motions.parse_motion(legacy_piper)
    assert m.joint_count == 6 and m.gripper_at(0.6) == 0.05


def test_interpolation_and_bad_input():
    m = _short()
    assert m.at(0.5)[0] == pytest.approx(2.5)
    assert m.at(-1) == m.start and m.at(9) == m.end
    with pytest.raises(ValueError):
        motions.parse_motion({"samples": [{"t": 0, "q": [0, 1]}, {"t": 1, "q": [0]}]})
    with pytest.raises(ValueError):
        motions.parse_motion({"samples": [{"t": 0, "q": [0]}]})


def test_check_rejects_wrong_arm_and_limits():
    piper = _short("piper", 6)
    assert "6-joint" in motions.check_motion(piper, [0.0] * 7, None)[0]
    far = _short(end=[0, 30, 0, 60, 0, 0, 500.0])
    problems = motions.check_motion(far, [0.0] * 7, [(-180, 180)] * 7)
    assert problems and "J7" in problems[0]
    graze = _short(end=[0, 30, 0, 60, 0, 0, 182.0])
    problems, warnings = motions._limit_report(graze, [0.0] * 7, [(-180, 180)] * 7)
    assert problems == [] and warnings
    assert motions.clip([0, 0, 0, 0, 0, 0, 182.0], [(-180, 180)] * 7)[-1] == 180


def test_preview_does_not_move():
    fake = FakeTransport()
    report = motions.MotionPlayer(fake).play(_short(), execute=False)
    assert report["executed"] is False and report["ok"] is True
    assert fake.sent == []
    assert report["play_time_s"] == pytest.approx(2.0)  # default half speed


def test_play_with_fake_transport_streams_path():
    fake = FakeTransport(joints_deg=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    m = _short(duration=0.4)
    report = motions.MotionPlayer(fake).play(m, speed=1.0, execute=True, rate_hz=50)
    assert report["executed"] is True, report
    assert fake.sent[0] != m.start  # approach segments come first
    assert fake.sent[-1] == m.end
    assert report["sent"] >= 10


def test_stop_event_aborts_and_holds():
    fake = FakeTransport()
    stop = threading.Event()
    stop.set()
    report = motions.MotionPlayer(fake).play(_short(), execute=True, stop_event=stop)
    assert report["executed"] is False and "stop" in report["message"]
    assert "hold" in fake.calls


def _daemon(tmp_path, model):
    broker = NeroBroker(host="127.0.0.1", port=0, status_file=tmp_path / "arm-broker.json")
    daemon = ArmDaemon(SimArm(model), broker, motion_allowed=True, log=lambda _m: None)
    daemon.start_thread()
    return daemon


@pytest.mark.parametrize("model,robot,joints", [(NERO, "nero", 7), (PIPER, "piper", 6)])
def test_play_end_to_end_against_sim_broker(tmp_path, model, robot, joints):
    daemon = _daemon(tmp_path, model)
    try:
        client = BrokerClient("127.0.0.1", daemon.broker.port, client_id="play", client_kind="playback")
        transport = BrokerTransport(client=client)
        q0 = [float(v) for v in transport.raw_state()["q_deg"]]
        # step toward the middle of each joint's soft range so the path stays legal
        mids = [(lo + hi) / 2 for lo, hi in model.soft_limits()]
        sign = [1.0 if mid >= v else -1.0 for v, mid in zip(q0, mids)]
        m = _short(robot, joints, start=[v + 3.0 * s for v, s in zip(q0, sign)],
                   end=[v + 8.0 * s for v, s in zip(q0, sign)], duration=0.6)
        report = motions.MotionPlayer(transport).play(m, speed=1.0, execute=True, tolerance_deg=0.5)
        assert report["executed"] is True, report
        assert report["end_error_deg"] <= 0.5
    finally:
        daemon.shutdown()


def test_cli_lists_motions(capsys):
    from robot_agent.agent import cli

    assert cli.main(["motions"]) == 0
    out = json.loads(capsys.readouterr().out)
    assert any(m["name"] == "nero-pick-demo" for m in out["motions"])
