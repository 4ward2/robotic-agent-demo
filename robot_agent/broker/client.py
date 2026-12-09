#!/usr/bin/env python3
"""Talk to the arm broker without opening the CAN adapter (stdlib only).

Library use::

    from robot_agent.broker.client import BrokerClient

    with BrokerClient(client_id="demo", client_kind="mcp") as arm:
        print(arm.state()["q_deg"])
        ack = arm.move_joints([0, 30, -20, 10, 0, 0, 0])
        assert ack["accepted"], ack["error"]
        arm.wait_until(lambda s: s.get("goto_active") is False, timeout=10)

CLI (compatible with the original ``nero_client.py`` flags)::

    ra-arm --state
    ra-arm --joints 0 30 -20 10 0 0 0 --ttl 0.5
    ra-arm --home | --gripper 0.06 --force 1.0 | --hold | --resume | --stop | --estop

A streaming client should keep one connection open, send something at least
every 10 s (``heartbeat()``), use a short TTL (0.5 s) for motion, and read the
``ack`` before claiming that a command was applied.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import time
from typing import Any, Callable

from .. import config


class BrokerError(RuntimeError):
    pass


class BrokerClient:
    def __init__(
        self,
        host: str | None = None,
        port: int | None = None,
        client_id: str = "cli",
        client_kind: str = "cli",
        timeout: float = 2.0,
    ) -> None:
        self.host = host or config.broker_host()
        self.port = int(config.broker_port() if port is None else port)
        self.client_id = client_id
        self.client_kind = client_kind
        self.timeout = float(timeout)
        self.sock: socket.socket | None = None
        self.buffer = b""
        self.seq = int(time.time() * 1000) % 1_000_000_000
        self.last_state: dict[str, Any] | None = None

    # -- connection ----------------------------------------------------------
    def connect(self) -> "BrokerClient":
        if self.sock is None:
            self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
            self.sock.settimeout(self.timeout)
            self.buffer = b""
        return self

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def __enter__(self) -> "BrokerClient":
        return self.connect()

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    # -- low level -----------------------------------------------------------
    def send(self, kind: str, ttl_s: float = 1.0, **fields: Any) -> int:
        """Send one command and return its sequence number (no wait)."""
        payload_fields = {"client_kind": self.client_kind, **fields}
        for attempt in (0, 1):
            self.connect()
            self.seq += 1
            payload = {
                "type": kind,
                "client_id": self.client_id,
                "seq": self.seq,
                "ttl_s": float(ttl_s),
                "ts": time.time(),
                **payload_fields,
            }
            try:
                assert self.sock is not None
                self.sock.sendall((json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8"))
                return self.seq
            except OSError:
                self.close()  # broker dropped an idle connection: reconnect once
                if attempt:
                    raise
        raise BrokerError("unreachable")

    def _read(self, deadline: float) -> dict[str, Any] | None:
        assert self.sock is not None
        while b"\n" not in self.buffer:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.sock.settimeout(max(0.01, min(self.timeout, remaining)))
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                return None
            if not chunk:
                self.close()
                raise BrokerError("broker closed the connection")
            self.buffer += chunk
        raw, self.buffer = self.buffer.split(b"\n", 1)
        if not raw.strip():
            return None
        value = json.loads(raw.decode("utf-8"))
        if not isinstance(value, dict):
            return None
        if value.get("type") == "state":
            self.last_state = value
        return value

    def wait(self, seq: int, timeout: float | None = None) -> dict[str, Any]:
        """Wait for the ack of ``seq``; attaches the latest state if seen."""
        deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
        while time.monotonic() < deadline:
            message = self._read(deadline)
            if message is None:
                continue
            if message.get("type") == "ack" and message.get("seq") == seq:
                if isinstance(message.get("state"), dict):
                    self.last_state = message["state"]
                elif self.last_state is not None:
                    message.setdefault("state", self.last_state)
                return message
        return {"accepted": False, "error": "ack timeout", "seq": seq, "state": self.last_state}

    def request(self, kind: str, ttl_s: float = 1.0, timeout: float | None = None, **fields: Any) -> dict[str, Any]:
        return self.wait(self.send(kind, ttl_s, **fields), timeout)

    # -- commands --------------------------------------------------------------
    def heartbeat(self) -> dict[str, Any]:
        return self.request("heartbeat", 1.0)

    def state(self) -> dict[str, Any]:
        """Latest broker snapshot (``q_deg``, ``armed``, ``status`` ...)."""
        ack = self.heartbeat()
        state = ack.get("state") if isinstance(ack.get("state"), dict) else None
        if state is None:
            state = self.wait_until(lambda _s: True, timeout=self.timeout)
        if state is None:
            raise BrokerError(ack.get("error") or "no state from broker")
        return state

    def move_joints(
        self,
        joints_deg: list[float],
        speed_percent: int = 10,
        ttl_s: float = 0.5,
        fast: bool = False,
    ) -> dict[str, Any]:
        values = [float(v) for v in joints_deg]
        if not all(math.isfinite(v) for v in values):
            raise ValueError("joints_deg must be finite")
        fields: dict[str, Any] = {"joints_deg": values, "speed_percent": int(speed_percent)}
        if fast:
            fields["fast"] = True
        return self.request("joint_target", ttl_s, **fields)

    def home(self, ttl_s: float = 1.0) -> dict[str, Any]:
        return self.request("home", ttl_s)

    def gripper(self, width_m: float, force_n: float = 1.0, ttl_s: float = 1.0) -> dict[str, Any]:
        return self.request(
            "gripper",
            ttl_s,
            width_m=max(0.0, float(width_m)),
            force_n=max(0.0, min(3.0, float(force_n))),
        )

    def sweep(self, joint: int, direction: int = -1, speed_percent: int = 100, ttl_s: float = 2.0, **pitch: Any) -> dict[str, Any]:
        return self.request("sweep", ttl_s, joint=int(joint), direction=int(direction), speed_percent=int(speed_percent), **pitch)

    def hold(self, ttl_s: float = 1.0) -> dict[str, Any]:
        return self.request("mode", ttl_s, mode="hold")

    def resume(self, ttl_s: float = 1.0) -> dict[str, Any]:
        """Re-arm after ``stop``/``hold`` (an ``estop`` latch needs a daemon restart)."""
        return self.request("resume", ttl_s)

    def stop(self, ttl_s: float = 1.0) -> dict[str, Any]:
        return self.request("stop", ttl_s)

    def estop(self, ttl_s: float = 1.0) -> dict[str, Any]:
        return self.request("estop", ttl_s)

    def wait_until(
        self,
        predicate: Callable[[dict[str, Any]], bool],
        timeout: float = 10.0,
    ) -> dict[str, Any] | None:
        """Read state frames until ``predicate(state)`` is true; None on timeout."""
        self.connect()
        deadline = time.monotonic() + float(timeout)
        last_beat = time.monotonic()
        while time.monotonic() < deadline:
            if time.monotonic() - last_beat > 5.0:
                self.send("heartbeat", 1.0)  # keep the lease while waiting
                last_beat = time.monotonic()
            message = self._read(min(deadline, time.monotonic() + 0.5))
            if message is not None and message.get("type") == "state" and predicate(message):
                return message
        return None

    def wait_reached(self, joints_deg: list[float], tol_deg: float = 0.5, timeout: float = 15.0) -> dict[str, Any] | None:
        target = [float(v) for v in joints_deg]

        def reached(state: dict[str, Any]) -> bool:
            q = state.get("q_deg")
            return isinstance(q, list) and len(q) == len(target) and max(
                abs(a - b) for a, b in zip(q, target)
            ) <= tol_deg

        return self.wait_until(reached, timeout)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Arm broker client (never opens CAN)")
    parser.add_argument("--host", default=None, help="default: RA_BROKER_HOST or 127.0.0.1")
    parser.add_argument("--port", type=int, default=None, help="default: RA_BROKER_PORT or 7789")
    parser.add_argument("--client-id", default=f"cli-{os.getpid()}")
    parser.add_argument("--ttl", type=float, default=1.0)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--wait", action="store_true", help="with --joints/--home: wait until reached")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--state", action="store_true", help="print the latest broker snapshot")
    group.add_argument("--joints", nargs="+", type=float, metavar="DEG", help="7 values (NERO) or 6 (Piper)")
    group.add_argument("--home", action="store_true")
    group.add_argument("--gripper", type=float, metavar="WIDTH_M")
    group.add_argument("--hold", action="store_true", help="mode=hold: lock motion, keep the link")
    group.add_argument("--resume", action="store_true", help="re-arm after stop/hold")
    group.add_argument("--stop", action="store_true")
    group.add_argument("--estop", action="store_true")
    parser.add_argument("--force", type=float, default=1.0, help="gripper force N")
    args = parser.parse_args(argv)

    client = BrokerClient(args.host, args.port, args.client_id, "cli", args.timeout)
    try:
        client.connect()
    except OSError as exc:
        print(json.dumps({"ok": False, "error": f"broker not reachable at {client.host}:{client.port}: {exc}",
                          "hint": "start it with: ra-armd --backend sim"}))
        return 2
    try:
        if args.state:
            print(json.dumps(client.state(), ensure_ascii=False, indent=2))
            return 0
        if args.joints is not None:
            result = client.move_joints(args.joints, ttl_s=args.ttl)
        elif args.home:
            result = client.home(args.ttl)
        elif args.gripper is not None:
            result = client.gripper(args.gripper, args.force, args.ttl)
        elif args.hold:
            result = client.hold(args.ttl)
        elif args.resume:
            result = client.resume(args.ttl)
        elif args.stop:
            result = client.stop(args.ttl)
        elif args.estop:
            result = client.estop(args.ttl)
        else:
            result = client.heartbeat()
        if args.wait and result.get("accepted") and (args.joints is not None or args.home):
            done = client.wait_until(lambda s: s.get("goto_active") is False, 30.0)
            result["reached"] = done is not None
            if done is not None:
                result["state"] = done
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0 if result.get("accepted") else 1
    except Exception as exc:  # noqa: BLE001 - CLI reports, never opens CAN
        print(json.dumps({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, ensure_ascii=False))
        return 1
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
