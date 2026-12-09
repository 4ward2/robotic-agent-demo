"""Pure-Python forward kinematics for the AgileX NERO 7-DOF arm.

Frames follow the official AgileX NERO URDF (agx_arm_urdf, MIT). The link7
frame matched the controller's own pose readout to ~0.01 mm on a real arm
(base frame = identity install). Units:
  - joint angles: radians
  - position: millimetres
  - RPY: radians, fixed-axis XYZ (URDF Rz @ Ry @ Rx convention)

FK has no numpy dependency; the IK helper ``translate`` needs numpy + scipy.
"""

from __future__ import annotations

import math

# URDF joint chain: (origin xyz, origin rpy), joint rotation around local Z.
JOINTS = [
    ((0.0, 0.0, 0.138), (0.0, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (math.pi / 2, math.pi, 0.0)),
    ((0.0, -0.31, 0.0), (-math.pi / 2, 0.0, math.pi)),
    ((0.0, 0.0, 0.0), (-math.pi / 2, 0.0, math.pi)),
    ((0.0, -0.27001, 0.0), (math.pi / 2, -math.pi / 2, 0.0)),
    ((0.0, 0.0, 0.0), (math.pi / 2, -math.pi / 2, 0.0)),
    ((0.0, -0.0235, 0.0), (math.pi / 2, 0.0, 0.0)),
]

# Fixed frames after link7, from nero_with_flange_description.xacro and
# nero_with_gripper_description.xacro.
FLANGE_FROM_LINK7 = ((0.031, 0.0, -0.0235), (-math.pi / 2, 0.0, -math.pi / 2))
GRIPPER_BASE_FROM_FLANGE = ((0.0, 0.0, 0.006), (0.0, 0.0, 0.0))
FINGER_FROM_GRIPPER_BASE = ((0.0, 0.0, 0.138), (math.pi / 2, 0.0, math.pi))


def _mat4_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _trans(x, y, z):
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return [
        [c, -s, 0.0, 0.0],
        [s, c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rpy_matrix(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    # R = Rz(y) @ Ry(p) @ Rx(r), matching URDF fixed-axis rpy.
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0.0],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0.0],
        [-sp, cp * sr, cp * cr, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _fixed(origin, rpy):
    return _mat4_mul(_trans(*origin), _rpy_matrix(*rpy))


def fk_link7(q_rad):
    """Return the 4x4 link7 pose in the URDF base frame."""
    if len(q_rad) != 7:
        raise ValueError("need 7 joint angles")
    m = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for (origin, rpy), angle in zip(JOINTS, q_rad):
        m = _mat4_mul(m, _fixed(origin, rpy))
        m = _mat4_mul(m, _rot_z(float(angle)))
    return m


def fk_frame(q_rad, frame="link7"):
    m = fk_link7(q_rad)
    if frame == "link7":
        return m
    if frame == "flange":
        return _mat4_mul(m, _fixed(*FLANGE_FROM_LINK7))
    if frame == "gripper_base":
        return _mat4_mul(_mat4_mul(m, _fixed(*FLANGE_FROM_LINK7)), _fixed(*GRIPPER_BASE_FROM_FLANGE))
    if frame == "finger":
        return _mat4_mul(
            _mat4_mul(_mat4_mul(m, _fixed(*FLANGE_FROM_LINK7)), _fixed(*GRIPPER_BASE_FROM_FLANGE)),
            _fixed(*FINGER_FROM_GRIPPER_BASE),
        )
    raise ValueError(f"unknown frame: {frame}")


def rpy_from_matrix(m):
    """Extract fixed-axis XYZ rpy (radians) from a 3x3/4x4 matrix."""
    r20 = max(-1.0, min(1.0, float(m[2][0])))
    pitch = math.asin(-r20)
    if abs(math.cos(pitch)) > 1e-8:
        roll = math.atan2(float(m[2][1]), float(m[2][2]))
        yaw = math.atan2(float(m[1][0]), float(m[0][0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(m[0][1]), float(m[1][1]))
    return roll, pitch, yaw


def rotation_error_deg(a_rpy, b_rpy):
    """Geodesic angle between two fixed-axis XYZ orientations (inputs in radians)."""
    a = _rpy_matrix(*a_rpy)
    b = _rpy_matrix(*b_rpy)
    trace = sum(a[i][j] * b[i][j] for i in range(3) for j in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def pose(q_rad, frame="link7"):
    m = fk_frame(q_rad, frame)
    roll, pitch, yaw = rpy_from_matrix(m)
    return {
        "frame": frame,
        "X_mm": float(m[0][3]) * 1000.0,
        "Y_mm": float(m[1][3]) * 1000.0,
        "Z_mm": float(m[2][3]) * 1000.0,
        "RX_rad": roll,
        "RY_rad": pitch,
        "RZ_rad": yaw,
        "RX_deg": math.degrees(roll),
        "RY_deg": math.degrees(pitch),
        "RZ_deg": math.degrees(yaw),
    }


def residual(q_rad, measured_pose, frame="link7"):
    """Compare FK against a measured pose dict {X,Y,Z [mm], RX,RY,RZ [rad]}."""
    p = pose(q_rad, frame)
    dx = p["X_mm"] - float(measured_pose.get("X", 0.0))
    dy = p["Y_mm"] - float(measured_pose.get("Y", 0.0))
    dz = p["Z_mm"] - float(measured_pose.get("Z", 0.0))
    dr = p["RX_rad"] - float(measured_pose.get("RX", 0.0))
    dp = p["RY_rad"] - float(measured_pose.get("RY", 0.0))
    dyaw = p["RZ_rad"] - float(measured_pose.get("RZ", 0.0))
    return {
        "dxyz_mm": (dx, dy, dz),
        "dxyz_norm_mm": math.sqrt(dx * dx + dy * dy + dz * dz),
        "drpy_deg": (math.degrees(dr), math.degrees(dp), math.degrees(dyaw)),
    }


# ---------------------------------------------------------------------------
# Joint limits and inverse kinematics helpers used by the agent layer.
# ---------------------------------------------------------------------------

# Conservative NERO joint limits in degrees (J1..J7), used when the arm backend
# does not report live limits.
DEFAULT_LIMITS_DEG = [
    (-155.0, 155.0),
    (-150.0, 100.0),
    (-158.0, 158.0),
    (-58.0, 123.0),
    (-158.0, 158.0),
    (-42.0, 55.0),
    (-90.0, 90.0),
]

POSE_KEYS = ("X", "Y", "Z", "RX", "RY", "RZ")


def link7_pose_values(joints_deg):
    """[X, Y, Z (mm), RX, RY, RZ (rad)] of link7 for joint angles in degrees."""
    p = pose([math.radians(q) for q in joints_deg])
    return [p[k + ("_mm" if i < 3 else "_rad")] for i, k in enumerate(POSE_KEYS)]


def link7_xyz_mm(joints_deg):
    return link7_pose_values(joints_deg)[:3]


class IKError(ValueError):
    """No bounded IK solution was found."""


def translate(current_deg, limits_deg, delta_mm):
    """Joint target (deg) that moves link7 by ``delta_mm`` in the base frame.

    Keeps the link7 orientation, stays inside ``limits_deg`` and prefers the
    solution nearest to ``current_deg``.  Raises :class:`IKError` when no
    solution within 0.15 mm / 0.15 deg exists.
    """
    try:
        import numpy as np
        from scipy.optimize import least_squares
        from scipy.spatial.transform import Rotation
    except ImportError as exc:  # pragma: no cover - dependency hint
        raise IKError("Cartesian moves need numpy and scipy (pip install numpy scipy)") from exc

    start = np.radians(np.asarray(current_deg, dtype=float))
    frame = np.array(fk_link7(start))
    goal_mm = frame[:3, 3] * 1000 + np.asarray(delta_mm, dtype=float)
    bounds = np.radians(np.array(limits_deg, dtype=float).T)
    start = np.clip(start, bounds[0], bounds[1])

    def errors(q):
        trial = np.array(fk_link7(q))
        xyz = trial[:3, 3] * 1000 - goal_mm
        rot = Rotation.from_matrix(trial[:3, :3] @ frame[:3, :3].T).as_rotvec()
        # Weigh radians at a nominal 100 mm lever arm and prefer small joint changes.
        return np.concatenate((xyz, 100 * rot, 0.25 * (q - start)))

    solution = least_squares(errors, start, bounds=bounds, max_nfev=100)
    error = errors(solution.x)
    position_tol = min(0.15, float(np.linalg.norm(delta_mm)) * 0.1)
    if np.linalg.norm(error[:3]) > position_tol or np.linalg.norm(error[3:6]) > 100 * math.radians(0.15):
        raise IKError("no orientation-preserving IK solution within the joint limits from this pose "
                      "(the goal may be outside the reachable workspace, e.g. with the elbow already near straight)")
    return np.degrees(solution.x).tolist()
