"""Offline tests for arm models, the simulator and the safety clamps."""

import importlib
import sys

import pytest

from robot_agent.arm.base import NERO, PIPER, ArmBackend, LegacyArmAdapter
from robot_agent.arm.safety import (
    GOTO_SCALE,
    MAX_LEAD_DEG,
    Integrator6,
    lead_cap,
    step_guard,
)
from robot_agent.arm.sim import SimArm


def test_models_are_consistent():
    assert NERO.joints == 7 and len(NERO.limits_deg) == 7
    assert PIPER.joints == 6 and len(PIPER.limits_deg) == 6
    for lo, hi in NERO.soft_limits():
        assert hi - lo > 0


def test_sim_is_a_backend_and_tracks_target():
    arm = SimArm(NERO)
    assert isinstance(arm, ArmBackend)
    arm.connect()
    assert arm.enable_all()
    goal = [10.0, 20.0, -10.0, 5.0, 3.0, -2.0, 1.0]
    arm.command_joints_deg(goal)
    for _ in range(200):
        arm.tick(0.02)
    assert max(abs(a - b) for a, b in zip(arm.read_joints_deg(), goal)) < 0.01


def test_sim_rejects_wrong_joint_count_and_latches_estop():
    arm = SimArm(PIPER)
    with pytest.raises(ValueError):
        arm.command_joints_deg([0.0] * 7)
    arm.estop()
    q = arm.read_joints_deg()
    arm.command_joints_deg([q[0] + 10] + q[1:])
    arm.tick(0.1)
    assert arm.read_joints_deg() == q
    assert arm.read_status()["arm_status"] == "EMERGENCY_STOP"
    assert arm.enable_all() is False


def test_integrator_default_matches_nero_six_joints():
    integ = Integrator6()
    assert integ.n == 6
    assert integ.limits[0] == (-152.0, 152.0)  # 155 deg minus 3 deg soft margin


def test_integrator_goto_respects_soft_limits_and_ramp():
    integ = Integrator6(NERO.limits_deg, NERO.max_vel_deg_s)
    integ.reset([0.0] * 7)
    integ.set_goto([200.0, 0, 0, 0, 0, 0, 0])
    assert integ.goto[0] == pytest.approx(152.0)
    target = integ.step([0.0] * 7, 0.1)
    assert target[0] == pytest.approx(NERO.max_vel_deg_s[0] * GOTO_SCALE * 0.1)
    integ.set_goto([10.0, 0, 0, 0, 0, 0, 0], fast=True)
    for _ in range(100):
        integ.step([0.0] * 7, 0.02)
    assert integ.goto is None and integ.target[0] == pytest.approx(10.0)


def test_integrator_widens_limit_when_starting_outside():
    integ = Integrator6(NERO.limits_deg, NERO.max_vel_deg_s)
    start = [0.0, 99.5, 0, 0, 0, 0, 0]  # beyond the 97 deg soft limit of J2
    integ.reset(start)
    assert integ.target[1] == pytest.approx(99.5)


def test_step_guard_and_lead_cap():
    assert step_guard([0.0] * 7, [0.0] * 7) is None
    assert "exceeds" in step_guard([61.0] + [0.0] * 6, [0.0] * 7)
    assert "finite" in step_guard([float("nan")] + [0.0] * 6, [0.0] * 7)
    capped = lead_cap([20.0, -20.0, 1.0], [0.0, 0.0, 0.0])
    assert capped == [MAX_LEAD_DEG, -MAX_LEAD_DEG, 1.0]


def test_mock_nero_through_adapter_without_sdk():
    sys.modules.pop("pyAgxArm", None)
    nero_can = importlib.import_module("robot_agent.arm.nero_can")
    assert nero_can.JOINTS == 7 and nero_can.CTRL == 6 and nero_can.FRESH_HZ > 0
    backend = LegacyArmAdapter(nero_can.MockNeroArm(), NERO)
    backend.connect()
    backend.command_joints_deg([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    assert backend.read_joints_deg() == pytest.approx([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    assert backend.read_status()["gripper"]["value"] == pytest.approx(0.06)


def test_strict_nero_disable_rule():
    nero_can = importlib.import_module("robot_agent.arm.nero_can")
    arm = nero_can.NeroArm(nero_can.default_args())
    for joint in (1, 2, 3, 4, 5, 8):
        with pytest.raises(RuntimeError, match="STRICT"):
            arm._raw_disable(joint)
    with pytest.raises(RuntimeError, match="STRICT"):
        arm.disable_all_ordered(confirm=True)
    with pytest.raises(RuntimeError):
        arm.reset()


def test_piper_module_imports_without_sdk():
    piper_can = importlib.import_module("robot_agent.arm.piper_can")
    arm = piper_can.PiperArm()
    assert arm.args.robot == "piper" and piper_can.JOINT_COUNT == 6
