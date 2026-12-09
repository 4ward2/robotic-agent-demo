"""End-to-end broker tests over real TCP against the simulator daemon."""

import json
import time

import pytest

from robot_agent.arm.base import NERO, PIPER
from robot_agent.arm.sim import SimArm
from robot_agent.broker import client as client_mod
from robot_agent.broker.armd import ArmDaemon
from robot_agent.broker.client import BrokerClient
from robot_agent.broker.server import NeroBroker


def _start(tmp_path, model=NERO, motion_allowed=True):
    broker = NeroBroker(host="127.0.0.1", port=0, status_file=tmp_path / "arm-broker.json")
    daemon = ArmDaemon(SimArm(model), broker, motion_allowed=motion_allowed, log=lambda _m: None)
    daemon.start_thread()
    return daemon


@pytest.fixture
def nero(tmp_path):
    daemon = _start(tmp_path)
    yield daemon
    daemon.shutdown()


def _client(daemon, kind="cli", cid="test"):
    return BrokerClient("127.0.0.1", daemon.broker.port, client_id=cid, client_kind=kind).connect()


def test_state_and_move_converges(nero):
    with _client(nero) as arm:
        state = arm.state()
        assert state["model"] == "nero" and state["armed"] is True and state["dry_run"] is False
        assert len(state["q_deg"]) == 7
        goal = [5.0, 25.0, -15.0, 12.0, 3.0, -4.0, 2.0]
        ack = arm.move_joints(goal, fast=True)
        assert ack["accepted"], ack
        done = arm.wait_reached(goal, tol_deg=0.3, timeout=10.0)
        assert done is not None, arm.last_state
        settled = arm.wait_until(lambda s: s["goto_active"] is False, timeout=5.0)
        assert settled["active_client"] == "test"


def test_step_guard_rejects_big_jump(nero):
    with _client(nero) as arm:
        q = arm.state()["q_deg"]
        ack = arm.move_joints([q[0] + 70.0] + q[1:])
        assert not ack["accepted"] and "exceeds 60" in ack["error"]


def test_joint_count_must_match_model(nero, tmp_path):
    with _client(nero) as arm:
        ack = arm.move_joints([0.0] * 6)
        assert not ack["accepted"] and "7 values" in ack["error"]
    piper = _start(tmp_path / "p", model=PIPER)
    try:
        with _client(piper) as arm:
            q = arm.state()["q_deg"]
            assert len(q) == 6
            assert "6 values" in arm.move_joints([0.0] * 7)["error"]
            assert arm.move_joints(q)["accepted"]
    finally:
        piper.shutdown()


def test_expired_ttl_is_never_executed_late(nero):
    with _client(nero) as arm:
        q = arm.state()["q_deg"]
        nero.paused.set()
        seq = arm.send("joint_target", 0.05, joints_deg=[q[0] + 5] + q[1:], speed_percent=10)
        time.sleep(0.2)
        nero.paused.clear()
        ack = arm.wait(seq, 2.0)
        assert not ack["accepted"] and "expired" in ack["error"]


def test_priority_supersedes_lower_class_in_same_tick(nero):
    with _client(nero, "cli", "low") as low, _client(nero, "web", "high") as high:
        q = low.state()["q_deg"]
        high.state()
        nero.paused.set()
        s_low = low.send("joint_target", 2.0, joints_deg=[q[0] + 3] + q[1:])
        s_high = high.send("joint_target", 2.0, joints_deg=[q[0] - 3] + q[1:])
        time.sleep(0.1)
        nero.paused.clear()
        a_low, a_high = low.wait(s_low, 2.0), high.wait(s_high, 2.0)
        assert a_high["accepted"], a_high
        assert not a_low["accepted"] and "superseded" in a_low["error"]


def test_stop_disarms_until_resume(nero):
    with _client(nero) as arm:
        q = arm.state()["q_deg"]
        assert arm.stop()["accepted"]
        assert arm.wait_until(lambda s: s["armed"] is False, 2.0) is not None
        ack = arm.move_joints(q)
        assert not ack["accepted"] and "not armed" in ack["error"]
        assert arm.resume()["accepted"]
        assert arm.move_joints(q)["accepted"]


def test_hold_mode_and_gripper(nero):
    with _client(nero) as arm:
        assert arm.gripper(0.02, 1.0)["accepted"]
        done = arm.wait_until(lambda s: abs((s.get("gripper") or {}).get("value", 1) - 0.02) < 0.002, 5.0)
        assert done is not None
        assert not arm.request("mode", 1.0, mode="servo")["accepted"]
        assert arm.hold()["accepted"]
        assert arm.wait_until(lambda s: s["armed"] is False, 2.0) is not None


def test_estop_latches(nero):
    with _client(nero) as arm:
        q = arm.state()["q_deg"]
        assert arm.estop()["accepted"]
        state = arm.wait_until(lambda s: s["estopped"] is True, 2.0)
        assert state is not None and state["armed"] is False
        assert "e-stop latched" in arm.move_joints(q)["error"]
        assert not arm.resume()["accepted"]


def test_home_keeps_nero_j7(nero):
    with _client(nero) as arm:
        q = arm.state()["q_deg"]
        goal = list(q)
        goal[6] = 15.0
        assert arm.move_joints(goal, fast=True)["accepted"]
        assert arm.wait_reached(goal, 0.3, 10.0) is not None
        assert arm.home()["accepted"]
        state = arm.wait_until(lambda s: s["goto_active"] is False and abs(s["q_deg"][1]) < 0.5, 15.0)
        assert state is not None
        assert state["q_deg"][6] == pytest.approx(15.0, abs=0.5)


def test_runtime_fault_stops_and_holds(nero):
    with _client(nero) as arm:
        arm.state()
        nero.backend.inject_fault("collision")
        state = arm.wait_until(lambda s: s["armed"] is False and s["fault"], 3.0)
        assert state is not None and "driver fault" in state["fault"]


def test_dry_run_rejects_motion(tmp_path):
    daemon = _start(tmp_path, motion_allowed=False)
    try:
        with _client(daemon) as arm:
            state = arm.state()
            assert state["dry_run"] is True and state["armed"] is False
            ack = arm.move_joints(state["q_deg"])
            assert not ack["accepted"] and "dry run" in ack["error"]
            assert arm.stop()["accepted"]  # safety commands always work
    finally:
        daemon.shutdown()


def test_status_file_and_cli(nero, tmp_path, capsys):
    deadline = time.time() + 2
    path = tmp_path / "arm-broker.json"
    while time.time() < deadline and not path.exists():
        time.sleep(0.05)
    data = json.loads(path.read_text(encoding="utf-8"))
    assert data["running"] is True and data["port"] == nero.broker.port
    port = str(nero.broker.port)
    assert client_mod.main(["--port", port, "--state"]) == 0
    assert json.loads(capsys.readouterr().out)["model"] == "nero"
    q = nero.q
    assert client_mod.main(["--port", port, "--joints", *map(str, q)]) == 0
    assert json.loads(capsys.readouterr().out)["accepted"] is True
