"""Shared helpers for the rig scripts: camera frames + arm broker motion.

Used by the calibration tools in ``tools/`` and by ``apps/object_track``.
Every motion goes through the single-owner arm broker
(``RA_BROKER_HOST:RA_BROKER_PORT``, see docs/broker-protocol.md); nothing here
opens CAN.  Camera frames come from the camera service (real or replay,
``RA_CAMERA_HOST:RA_CAMERA_PORT``).

The joint poses below were taught on one NERO + wrist-camera rig (degrees,
J1..J7).  They are examples: re-teach them for your own mounting before using
them on hardware.
"""

from __future__ import annotations

import itertools
import json
import math
import socket
import time

from robot_agent import config
from robot_agent.camera.client import grab as _grab

# --------------------------------------------------------------- poses ------
# Pixel the gripper jaw-gap midpoint projects to in the wrist camera image.
TARGET_U = 285.0
TARGET_V = 385.0
RESTORE_POSE = [-0.603, 90.152, 0.019, 1.563, 0.077, 7.716, -10.768]
# Top-down (vertical gripper) grasp family; J1 is zeroed, the posture keeps the
# tool axis vertical.
VERTICAL_PREGRASP_DEG = [0.0, 7.773, -6.404, 100.298, -0.394, -2.475, 70.0]
VERTICAL_GRASP_NEAR_DEG = [0.0, 37.773, -6.404, 110.298, -0.394, -2.475, 22.714]
# Farthest vertical grasp: horizontal arm, nearly straight elbow.
VERTICAL_GRASP_FAR_DEG = [0.0, 86.946, 0.358, 4.928, -0.433, -2.494, 79.016]
# ~100 mm above the far table point.
VERTICAL_PREGRASP_FAR_DEG = [0.0, 61.946, 0.358, 29.928, -0.433, -2.494, 80.0]
# Cartesian midpoint between near and far on the near->far joint path.
VERTICAL_GRASP_MID_DEG = [0.0, 53.51, -4.24, 76.58, -0.41, -2.48, 40.73]
VERTICAL_PREGRASP_MID_DEG = [0.0, 43.51, -4.24, 66.58, -0.41, -2.48, 65.0]
# Cartesian 3/4 point between near and far (s=0.54 on the joint path).
VERTICAL_GRASP_3Q_DEG = [0.0, 64.326, -2.753, 53.398, -0.415, -2.485, 53.117]
VERTICAL_PREGRASP_3Q_DEG = [0.0, 54.326, -2.753, 43.398, -0.415, -2.485, 75.0]


# --------------------------------------------------------------- camera -----
def grab(host: str | None = None, port: int | None = None, tries: int = 4):
    """One ``(color_bgr, depth_mm)`` frame from the camera service."""
    return _grab(host, port, tries)


# --------------------------------------------------------------- broker -----
CLIENT_ID = "rig-tools"
_seq = itertools.count(int(time.time() * 1000) % 1_000_000_000)


def broker_request(command: dict, timeout: float = 1.5, client_id: str = CLIENT_ID) -> dict:
    """Send one command line to the broker and return its ack."""
    seq = next(_seq)
    payload = {
        "client_id": client_id,
        "seq": seq,
        "ttl_s": 1.0,
        "ts": time.time(),
        "client_kind": "cli",
        **command,
    }
    try:
        sock = socket.create_connection((config.broker_host(), config.broker_port()), timeout=timeout)
    except OSError as exc:
        return {"accepted": False, "error": f"broker not reachable: {exc}"}
    sock.settimeout(timeout)
    buf = b""
    try:
        sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                chunk = sock.recv(65536)
            except socket.timeout:
                break
            if not chunk:
                break
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                if not raw.strip():
                    continue
                try:
                    msg = json.loads(raw.decode("utf-8"))
                except ValueError:
                    continue
                if msg.get("type") == "ack" and msg.get("seq") in (None, seq):
                    return msg
    except OSError as exc:
        return {"accepted": False, "error": f"broker I/O error: {exc}"}
    finally:
        sock.close()
    return {"accepted": False, "error": "ack timeout"}


# Backwards-compatible name used by the original scripts.
broker_send = broker_request


def broker_state(max_age: float = 2.0) -> dict | None:
    """Latest broker state snapshot, or None if the broker is not live.

    The broker acks do not embed state; ``BrokerClient.state()`` reads the
    broadcast ``state`` frame that follows a heartbeat.
    """
    from robot_agent.broker.client import BrokerClient, BrokerError

    try:
        client = BrokerClient(client_id="rig-state", client_kind="cli", timeout=1.5)
    except (BrokerError, OSError):
        return None
    try:
        data = client.state()
    except (BrokerError, OSError):
        return None
    finally:
        try:
            client.close()
        except Exception:  # noqa: BLE001
            pass
    if not isinstance(data, dict) or data.get("running") is not True:
        return None
    try:
        age = time.time() - float(data.get("updated_at") or 0.0)
    except (TypeError, ValueError):
        return None
    if not (-1.0 <= age <= max_age):
        return None
    return data


def current_q() -> list[float] | None:
    st = broker_state()
    if st is None or not st.get("q_deg"):
        return None
    return [float(v) for v in st["q_deg"]]


def send_joint_target(q_target, speed: int = 10, fast: bool = False):
    """Send a joint target without waiting for arrival -> ``(ok, error)``.

    The owner still applies the 60° step guard, soft limits, lead cap, ramp and
    runtime fault checks.  ``fast`` uses its full goto speed.
    """
    ack = broker_request(
        {
            "type": "joint_target",
            "joints_deg": [float(v) for v in q_target],
            "speed_percent": int(speed),
            "fast": bool(fast),
        }
    )
    if not ack.get("accepted"):
        return False, ack.get("error") or "rejected"
    return True, None


def send_sweep(joint: int, direction: int, speed: int = 100, pitch_joint: int = 0,
               pitch_amplitude: float = 0.0, pitch_period: float = 3.0):
    """Continuous scan of one joint towards its soft limit (owner-side)."""
    ack = broker_request(
        {
            "type": "sweep",
            "joint": int(joint),
            "direction": 1 if int(direction) >= 0 else -1,
            "speed_percent": int(speed),
            "pitch_joint": int(pitch_joint),
            "pitch_amplitude": float(pitch_amplitude),
            "pitch_period": float(pitch_period),
        }
    )
    if not ack.get("accepted"):
        return False, ack.get("error") or "rejected"
    return True, None


def move_joints(q_target, speed: int = 10, timeout: float = 8.0, tol: float = 1.2, fast: bool = False):
    """Goto a joint target and wait (J1..J6 within ``tol`` or settled)."""
    ok, error = send_joint_target(q_target, speed=speed, fast=fast)
    if not ok:
        return False, error
    t0 = time.monotonic()
    last = None
    stable_since = None
    while time.monotonic() - t0 < timeout:
        q = current_q()
        if q is not None:
            diff = max(abs(a - b) for a, b in zip(q_target[:6], q[:6]))
            if diff <= tol:
                return True, None
            if last is not None and max(abs(a - b) for a, b in zip(q, last)) < 0.02:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since > 0.5:
                    return True, "settled-offset"
            else:
                stable_since = None
            last = q
        time.sleep(0.12)
    return False, "goto timeout"


def move_j7_to(target_deg: float, speed: int = 10, timeout: float = 12.0, tol: float = 1.5):
    """Move J7 alone while J1-J6 hold, in <=50° sub-steps (60° step guard)."""
    q = current_q()
    if q is None:
        return False, "no broker q"
    target = float(target_deg)
    if abs(float(q[6]) - target) <= tol:
        return True, None
    steps = max(1, int(math.ceil(abs(target - float(q[6])) / 50.0)))
    overall_deadline = time.monotonic() + max(4.0, timeout) * steps
    while abs(target - float(q[6])) > tol:
        if time.monotonic() > overall_deadline:
            return False, "J7 goto timeout"
        step = max(-50.0, min(50.0, target - float(q[6])))
        sub = float(q[6]) + step
        joint_target = list(q)
        joint_target[6] = sub
        ok, error = send_joint_target(joint_target, speed=speed, fast=False)
        if not ok:
            return False, error
        deadline = time.monotonic() + max(4.0, timeout)
        start_q6 = float(q[6])
        moved = False
        while time.monotonic() < deadline:
            q2 = current_q()
            if q2 is not None:
                q = q2
                if abs(float(q[6]) - sub) <= tol:
                    moved = True
                    break
            time.sleep(0.12)
        if not moved and abs(float(q[6]) - start_q6) < 0.2:
            return False, "J7 goto timeout"
    return True, None


def move_pose_stepped(q_home, speed: int = 10, timeout: float = 25.0, max_step: float = 50.0,
                      tol: float = 1.5, preserve_j1: bool = True):
    """Move to a pose through intermediates that respect the 60° step guard.

    J1-J6 move through stepped targets; J7 moves separately at the end.
    ``preserve_j1`` holds the base joint at its measured angle.
    """
    target = [float(v) for v in q_home[:7]]
    deadline = time.monotonic() + max(5.0, timeout)
    for _ in range(8):
        q = current_q()
        if q is None:
            return False, "no broker q"
        indices = range(1, 6) if preserve_j1 else range(6)
        if max(abs(target[i] - q[i]) for i in indices) <= tol:
            remaining = deadline - time.monotonic()
            return move_j7_to(target[6], speed=speed, timeout=max(2.0, remaining), tol=tol)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False, "home timeout"
        intermediate = [q[i] + max(-max_step, min(max_step, target[i] - q[i])) for i in range(7)]
        if preserve_j1:
            intermediate[0] = q[0]
        intermediate[6] = q[6]
        ok, error = move_joints(intermediate, speed=speed, timeout=max(5.0, remaining), fast=True)
        if not ok and error != "settled-offset":
            return False, error
    return False, "home not reached"


def arm_fault(status: dict | None) -> str | None:
    """Return a contact/fault string from a broker ``status`` dict, or None when healthy."""
    status = status or {}
    enabled = status.get("enabled") or []
    if len(enabled) >= 7 and (not enabled[1] or not enabled[3]):
        return "STRICT J2/J4 disabled"
    if status.get("arm_status") not in (None, "NORMAL"):
        return f"arm_status={status.get('arm_status')}"
    if status.get("driver_faults"):
        return f"driver_faults={status.get('driver_faults')}"
    if status.get("errors"):
        return f"errors={status.get('errors')}"
    return None


# Backwards-compatible name used by the original scripts.
_explore_fault = arm_fault
