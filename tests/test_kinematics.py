import math

import pytest

from robot_agent.arm import kinematics as nero_kin

START = [50.0, 30.0, 32.0, 59.0, 0.0, 0.0, 0.0]


def test_zero_pose_is_upright():
    # All joints at zero: the arm points straight up the base Z axis
    # (link7 sits 23.5 mm off-axis, the URDF offset of the last joint).
    p = nero_kin.pose([0.0] * 7)
    assert abs(p["X_mm"]) < 1e-6
    assert p["Y_mm"] == pytest.approx(-23.5, abs=1e-6)
    assert p["Z_mm"] == pytest.approx(718.0, abs=0.01)  # 138 + 310 + 270.01 mm


def test_frames_chain_and_api_names():
    q = [math.radians(v) for v in START]
    for frame in ("link7", "flange", "gripper_base", "finger"):
        m = nero_kin.fk_frame(q, frame)
        assert len(m) == 4 and m[3] == [0.0, 0.0, 0.0, 1.0]
    with pytest.raises(ValueError):
        nero_kin.fk_frame(q, "elbow")
    with pytest.raises(ValueError):
        nero_kin.fk_link7([0.0] * 6)
    assert callable(nero_kin.residual) and callable(nero_kin.rpy_from_matrix)


def test_rpy_round_trip_and_residual():
    q = [math.radians(v) for v in START]
    m = nero_kin.fk_link7(q)
    rpy = nero_kin.rpy_from_matrix(m)
    assert nero_kin.rotation_error_deg(rpy, rpy) == pytest.approx(0.0, abs=1e-6)
    p = nero_kin.pose(q)
    measured = {"X": p["X_mm"], "Y": p["Y_mm"], "Z": p["Z_mm"], "RX": p["RX_rad"], "RY": p["RY_rad"], "RZ": p["RZ_rad"]}
    assert nero_kin.residual(q, measured)["dxyz_norm_mm"] == pytest.approx(0.0, abs=1e-9)


def test_j1_rotates_about_base_z():
    a = nero_kin.link7_xyz_mm(START)
    b = nero_kin.link7_xyz_mm([START[0] + 90, *START[1:]])
    assert math.hypot(a[0], a[1]) == pytest.approx(math.hypot(b[0], b[1]), abs=1e-6)
    assert a[2] == pytest.approx(b[2], abs=1e-6)


def test_ik_translate_six_directions_and_limits():
    initial = nero_kin.link7_pose_values(START)
    for axis in range(3):
        for step in (5, -5):
            delta = [0, 0, 0]
            delta[axis] = step
            q = nero_kin.translate(START, nero_kin.DEFAULT_LIMITS_DEG, delta)
            pose = nero_kin.link7_pose_values(q)
            assert math.dist(pose[:3], [x + d for x, d in zip(initial, delta)]) < 0.15
            assert nero_kin.rotation_error_deg(initial[3:], pose[3:]) < 0.15
            assert all(lo <= v <= hi for v, (lo, hi) in zip(q, nero_kin.DEFAULT_LIMITS_DEG))
    with pytest.raises(nero_kin.IKError):
        nero_kin.translate(START, [(q - 0.01, q + 0.01) for q in START], (0, 0, 5))
