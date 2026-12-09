"""How the agent layer reaches an arm.

``BrokerTransport`` talks JSON lines to the single-owner arm daemon
(``robot_agent.broker.armd``) through ``BrokerClient``; it never opens CAN.
``FakeTransport`` is an in-memory arm for tests and dry demos.

Both expose the same small surface used by :mod:`robot_agent.agent.executor`:

- ``scope``                       string that scopes taught points to one arm endpoint
- ``snapshot(settled=False)``     -> :class:`Snapshot`
- ``move_joints(target_deg, speed_percent)`` -> ``(accepted, error)``
- ``wait_settled(target_deg, timeout_s, tolerance_deg)`` -> Snapshot | None
- ``home()``, ``gripper(width_m, force_n)``, ``hold()``, ``stop()``, ``resume()``, ``estop()`` -> ack dict
- ``raw_state()`` -> dict (whatever the arm reports, for display)
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any

from robot_agent.arm import kinematics

JOINT_COUNT = 7


@dataclass
class Snapshot:
    joints_deg: list[float]
    limits_deg: list[tuple[float, float]] = field(default_factory=lambda: list(kinematics.DEFAULT_LIMITS_DEG))
    enabled: bool | None = None
    fault: str | None = None  # None when healthy; otherwise a short reason
    blocked: str | None = None  # why the owner would refuse motion right now (dry run, not armed)
    still: bool = True
    stamp: float = field(default_factory=time.time)
    raw: dict[str, Any] = field(default_factory=dict)

    def check_valid(self) -> None:
        """Raise ValueError unless joints and limits are finite and consistent."""
        q, lim = self.joints_deg, self.limits_deg
        if len(q) != JOINT_COUNT or len(lim) != JOINT_COUNT:
            raise ValueError("need 7 joint values and 7 joint limits")
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in q):
            raise ValueError("joint feedback is not finite")
        if not all(math.isfinite(lo) and math.isfinite(hi) and lo < hi and lo <= v <= hi
                   for v, (lo, hi) in zip(q, lim)):
            raise ValueError("joint feedback or joint limits are invalid")


class StationaryWindow:
    """Encoder-window stillness: every joint must stay within 0.04 deg for >= 0.25 s.

    A single quiet frame is not enough; samples older than 0.35 s are dropped
    and a gap > ``max_gap_s`` restarts the window.
    """

    def __init__(self, span_deg: float = 0.04, window_s: float = 0.25, max_gap_s: float = 0.3):
        self.samples: deque[tuple[float, tuple[float, ...]]] = deque()
        self.span_deg = span_deg
        self.window_s = window_s
        self.max_gap_s = max_gap_s

    def update(self, joints_deg, now: float) -> bool:
        if (not isinstance(joints_deg, (list, tuple)) or not joints_deg
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in joints_deg)):
            self.samples.clear()
            return False
        if self.samples and now - self.samples[-1][0] > self.max_gap_s:
            self.samples.clear()
        self.samples.append((now, tuple(float(v) for v in joints_deg)))
        while now - self.samples[0][0] > self.window_s + 0.1:
            self.samples.popleft()
        if len(self.samples) < 3 or now - self.samples[0][0] < self.window_s:
            return False
        return all(max(axis) - min(axis) <= self.span_deg for axis in zip(*(q for _, q in self.samples)))


def _blocked_from_state(state: dict[str, Any]) -> str | None:
    """Why the broker would refuse a motion command right now (None = it would accept)."""
    if state.get("dry_run") is True:
        return "arm owner runs read-only (start armd with --execute for a real arm)"
    if state.get("armed") is False:
        return "arm is not armed (resume it after stop/hold: ra-arm --resume)"
    return None


def _fault_from_state(state: dict[str, Any]) -> str | None:
    """Best-effort fault reason from a broker ``state`` frame."""
    if state.get("running") is False:
        return "arm owner is not running"
    if state.get("estopped") or state.get("estop") or state.get("estop_latched"):
        return "e-stop is latched"
    for key in ("fault", "error"):
        value = state.get(key)
        if value:
            return str(value)
    status = state.get("status")
    if isinstance(status, dict):
        for key in ("estop", "estop_latched", "fault", "error", "collision", "driver_error"):
            value = status.get(key)
            if value:
                return f"{key}: {value}"
    return None


class BrokerTransport:
    """Agent transport over the arm broker (JSON lines on TCP)."""

    def __init__(self, host: str | None = None, port: int | None = None,
                 client_id: str = "agent", client_kind: str = "mcp", client=None):
        if client is None:
            from robot_agent.broker.client import BrokerClient

            client = BrokerClient(host=host, port=port, client_id=client_id, client_kind=client_kind)
        self.client = client
        self.scope = f"broker://{getattr(client, 'host', host)}:{getattr(client, 'port', port)}"

    # -- feedback --------------------------------------------------------------
    def raw_state(self) -> dict[str, Any]:
        try:
            state = self.client.state()
        except OSError as exc:  # refused / timed out / reset
            raise ConnectionError(
                f"cannot reach the arm broker at {self.scope.removeprefix('broker://')} ({exc}); "
                "start it with: python -m robot_agent.broker.armd --backend sim"
            ) from exc
        if not isinstance(state, dict):
            raise ValueError("broker returned no state")
        return state

    def _snapshot_from(self, state: dict[str, Any], still: bool) -> Snapshot:
        q = state.get("q_deg")
        if not isinstance(q, list) or not q:
            raise ValueError("broker state has no joint feedback (q_deg)")
        # NERO reports 7 joints, Piper 6.  Cartesian agent commands still
        # require 7 (Snapshot.check_valid); motion playback works with both.
        n = JOINT_COUNT if len(q) >= JOINT_COUNT else len(q)
        # Prefer the owner's soft limits (hard limits minus a safety margin).
        limits = state.get("soft_limits_deg") or state.get("limits_deg")
        if not (isinstance(limits, list) and len(limits) >= n):
            limits = kinematics.DEFAULT_LIMITS_DEG if n == JOINT_COUNT else [(-360.0, 360.0)] * n
        return Snapshot(
            joints_deg=[float(v) for v in q[:n]],
            limits_deg=[(float(lo), float(hi)) for lo, hi in limits[:n]],
            enabled=state.get("enabled"),
            fault=_fault_from_state(state),
            blocked=_blocked_from_state(state),
            still=still,
            raw=state,
        )

    def snapshot(self, settled: bool = False, timeout_s: float = 3.0) -> Snapshot:
        if not settled:
            return self._snapshot_from(self.raw_state(), still=False)
        window = StationaryWindow()
        deadline = time.monotonic() + timeout_s
        state: dict[str, Any] = {}
        while time.monotonic() < deadline:
            state = self.raw_state()
            if window.update((state.get("q_deg") or [])[:JOINT_COUNT], time.monotonic()):
                return self._snapshot_from(state, still=True)
            time.sleep(0.04)
        snap = self._snapshot_from(state, still=False) if state else None
        if snap is None:
            raise ValueError("no arm feedback")
        return snap

    # -- commands --------------------------------------------------------------
    @staticmethod
    def _ack(result: Any) -> tuple[bool, str | None]:
        if isinstance(result, dict):
            return bool(result.get("accepted")), result.get("error")
        return bool(result), None

    def move_joints(self, target_deg, speed_percent: float) -> tuple[bool, str | None]:
        return self._ack(self.client.move_joints(list(map(float, target_deg)),
                                                 speed_percent=int(round(speed_percent)), ttl_s=0.5))

    def wait_settled(self, target_deg, timeout_s: float, tolerance_deg: float) -> Snapshot | None:
        """Wait until the joints are still and within ``tolerance_deg`` of the target."""
        window = StationaryWindow()
        deadline = time.monotonic() + timeout_s
        stall_since: float | None = None
        while time.monotonic() < deadline:
            try:
                state = self.raw_state()
            except Exception:  # noqa: BLE001 - stream hiccup; caller re-reads
                return None
            q = (state.get("q_deg") or [])[:JOINT_COUNT]
            if _fault_from_state(state):
                return self._snapshot_from(state, still=False)
            now = time.monotonic()
            if window.update(q, now):
                if max(abs(a - b) for a, b in zip(q, target_deg)) <= tolerance_deg:
                    return self._snapshot_from(state, still=True)
                # Still, but not at the target: give the owner 1.5 s more to
                # start moving, then let the caller judge the arrival error.
                stall_since = stall_since if stall_since is not None else now
                if now - stall_since > 1.5:
                    return self._snapshot_from(state, still=True)
            else:
                stall_since = None
            time.sleep(0.04)
        return None

    def home(self):
        return self.client.home()

    def gripper(self, width_m: float, force_n: float = 1.0):
        return self.client.gripper(width_m, force_n=force_n)

    def hold(self):
        return self.client.hold()

    def stop(self):
        return self.client.stop()

    def resume(self):
        return self.client.resume()

    def estop(self):
        return self.client.estop()


class FakeTransport:
    """In-memory 7-joint arm.

    ``outcome`` simulates the execution result of the next moves:
    ``reached`` (default), ``rejected``, ``timeout`` (feedback lost, but the arm
    arrived), ``stuck`` (feedback lost and the arm did not move) or
    ``wrong_position`` (settles 2 deg off on J1).
    """

    def __init__(self, joints_deg=None, limits_deg=None, scope: str = "fake://arm"):
        self.q = list(joints_deg if joints_deg is not None else [0.0, 30.0, 0.0, 60.0, 0.0, 0.0, 0.0])
        self.limits = list(limits_deg if limits_deg is not None else kinematics.DEFAULT_LIMITS_DEG)
        self.scope = scope
        self.enabled = True
        self.fault: str | None = None
        self.outcome = "reached"
        self.sent: list[list[float]] = []
        self.calls: list[str] = []
        self.gripper_width: float | None = None

    def raw_state(self) -> dict[str, Any]:
        return {"q_deg": list(self.q), "enabled": self.enabled, "armed": self.enabled,
                "fault": self.fault, "running": True, "gripper": {"width_m": self.gripper_width}}

    def snapshot(self, settled: bool = False, timeout_s: float = 3.0) -> Snapshot:
        return Snapshot(joints_deg=list(self.q), limits_deg=list(self.limits), enabled=self.enabled,
                        fault=self.fault, still=True, raw=self.raw_state())

    def move_joints(self, target_deg, speed_percent: float) -> tuple[bool, str | None]:
        self.calls.append("move_joints")
        if self.outcome == "rejected":
            return False, "rejected by fake arm"
        self.sent.append(list(map(float, target_deg)))
        if self.outcome == "wrong_position":
            self.q = list(target_deg)
            self.q[0] += 2.0
        elif self.outcome != "stuck":
            self.q = list(map(float, target_deg))
        return True, None

    def wait_settled(self, target_deg, timeout_s: float, tolerance_deg: float) -> Snapshot | None:
        if self.outcome in ("timeout", "stuck"):
            return None
        return self.snapshot(settled=True)

    def _ok(self, name: str) -> dict[str, Any]:
        self.calls.append(name)
        return {"type": "ack", "accepted": True, "error": None}

    def home(self):
        return self._ok("home")

    def gripper(self, width_m: float, force_n: float = 1.0):
        self.gripper_width = width_m
        return self._ok("gripper")

    def hold(self):
        return self._ok("hold")

    def stop(self):
        return self._ok("stop")

    def resume(self):
        if self.fault and "e-stop" in self.fault:
            self.calls.append("resume")
            return {"type": "ack", "accepted": False, "error": "e-stop latched; restart the arm owner"}
        return self._ok("resume")

    def estop(self):
        self.fault = "e-stop is latched"
        return self._ok("estop")
