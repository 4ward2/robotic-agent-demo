"""Local IPC broker for the one process that owns the arm's CAN bus.

The owner (``armd`` or the gamepad teleop app) opens the adapter.  Every
other local client (MCP tools, web UI, playback, CLI) connects to
``RA_BROKER_HOST:RA_BROKER_PORT`` and sends JSON lines; clients never open
CAN.  Commands carry a client id, sequence number, TTL and priority class.
The owner calls ``poll()`` from its control loop, applies at most one motion
command per tick, answers each command with ``ack()`` and broadcasts feedback
with ``publish()``.  The latest snapshot is also written atomically to a
status file for reconnecting UIs.

Wire protocol: see docs/broker-protocol.md.
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any, Callable

from .. import config

MAX_TTL_S = 10.0
LEASE_S = 10.0
PUBLISH_INTERVAL_S = 0.08      # ~12.5 Hz socket broadcast
FILE_PUBLISH_INTERVAL_S = 0.25  # ~4 Hz status file
MAX_QUEUED_FRAMES = 64


def default_status_file() -> Path:
    raw = os.environ.get("RA_BROKER_STATUS", "").strip()
    return Path(raw).expanduser() if raw else config.data_dir() / "arm-broker.json"


def _json_line(payload: dict[str, Any]) -> bytes:
    return (json.dumps(payload, ensure_ascii=False, default=str) + "\n").encode("utf-8")


class BrokerClientConnection:
    """One TCP client.  Sends go through a queue drained by a writer thread,
    so a slow or stalled client can never block the owner's control loop."""

    def __init__(self, sock: socket.socket, address: tuple[str, int]):
        self.sock = sock
        self.address = address
        self.client_id: str | None = None
        self.last_seen = time.time()
        self.last_seq = 0
        self.alive = True
        self._queue: deque[bytes] = deque()
        self._cond = threading.Condition()
        self._writer = threading.Thread(target=self._write_loop, name="broker-writer", daemon=True)
        self._writer.start()

    def send(self, payload: dict[str, Any]) -> None:
        if not self.alive:
            return
        data = _json_line(payload)
        with self._cond:
            if len(self._queue) >= MAX_QUEUED_FRAMES:
                if payload.get("type") == "state":
                    return  # drop feedback for a client that is not reading
                self._queue.popleft()
            self._queue.append(data)
            self._cond.notify()

    def _write_loop(self) -> None:
        while True:
            with self._cond:
                while self.alive and not self._queue:
                    self._cond.wait(0.5)
                if not self.alive:
                    return
                data = self._queue.popleft()
            try:
                self.sock.sendall(data)
            except OSError:
                self.close()
                return

    def close(self) -> None:
        with self._cond:
            self.alive = False
            self._cond.notify_all()
        try:
            self.sock.close()
        except OSError:
            pass


class NeroBroker:
    """Generic JSON-lines command broker (the name is historical; it serves
    any arm model)."""

    def __init__(
        self,
        *,
        host: str | None = None,
        port: int | None = None,
        status_file: Path | str | None = None,
        log: Callable[[str], None] | None = None,
    ) -> None:
        self.host = host or config.broker_host()
        self.port = int(config.broker_port() if port is None else port)
        self.status_file = Path(status_file) if status_file else default_status_file()
        self.log = log or (lambda _text: None)
        self._lock = threading.RLock()
        self._server: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._shutdown = threading.Event()
        self._connections: list[BrokerClientConnection] = []
        self._commands: list[dict[str, Any]] = []
        self._last_publish = 0.0
        self._last_file_publish = 0.0
        self.started_at = 0.0
        self._snapshot: dict[str, Any] = {}

    # -- lifecycle ---------------------------------------------------------
    def start(self) -> bool:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            if os.name == "nt":
                # Windows SO_REUSEADDR allows two listeners on one port; use
                # exclusive bind so a second owner fails loudly instead.
                server.setsockopt(socket.SOL_SOCKET, getattr(socket, "SO_EXCLUSIVEADDRUSE", 0xFFFFFFFB), 1)
            else:
                server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((self.host, self.port))
            if self.port == 0:
                self.port = int(server.getsockname()[1])
            server.listen(16)
            server.settimeout(0.5)
        except OSError as exc:
            self.log(f"broker: cannot bind {self.host}:{self.port}: {exc}")
            server.close()
            return False
        self._server = server
        self.started_at = time.time()
        self._thread = threading.Thread(target=self._accept_loop, name="arm-broker", daemon=True)
        self._thread.start()
        self.publish({"q_deg": None, "status": None, "armed": False}, force=True)
        self.log(f"broker: listening on {self.host}:{self.port}")
        return True

    def close(self) -> None:
        self._shutdown.set()
        try:
            if self._server is not None:
                self._server.close()
        except OSError:
            pass
        with self._lock:
            connections = list(self._connections)
            self._connections.clear()
        for conn in connections:
            conn.close()
        try:
            if self.status_file.exists():
                data = _read_json(self.status_file) or {}
                data.update({"ok": False, "running": False, "updated_at": time.time()})
                _write_json(self.status_file, data)
        except Exception:
            pass

    # -- server ------------------------------------------------------------
    def _accept_loop(self) -> None:
        while not self._shutdown.is_set():
            try:
                if self._server is None:
                    return
                sock, address = self._server.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            conn = BrokerClientConnection(sock, address)
            with self._lock:
                self._connections.append(conn)
            threading.Thread(
                target=self._client_loop, args=(conn,), name="arm-broker-client", daemon=True
            ).start()

    def _client_loop(self, conn: BrokerClientConnection) -> None:
        buffer = b""
        try:
            conn.sock.settimeout(1.0)
            while not self._shutdown.is_set() and conn.alive:
                try:
                    chunk = conn.sock.recv(8192)
                except socket.timeout:
                    if time.time() - conn.last_seen > LEASE_S:
                        break
                    continue
                if not chunk:
                    break
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    if not raw.strip():
                        continue
                    try:
                        value = json.loads(raw.decode("utf-8"))
                    except Exception:
                        conn.send({"type": "ack", "accepted": False, "error": "invalid JSON"})
                        continue
                    if not isinstance(value, dict):
                        continue
                    self._receive(conn, value)
        except Exception:
            pass
        finally:
            with self._lock:
                if conn in self._connections:
                    self._connections.remove(conn)
            conn.close()

    def _receive(self, conn: BrokerClientConnection, value: dict[str, Any]) -> None:
        now = time.time()
        kind = str(value.get("type") or "").strip().lower()
        client_id = str(value.get("client_id") or "").strip()
        if not client_id:
            conn.send({"type": "ack", "accepted": False, "error": "client_id required"})
            return
        conn.client_id = client_id
        conn.last_seen = now
        try:
            seq = int(value.get("seq", 0))
        except (TypeError, ValueError):
            seq = 0
        if seq and seq <= conn.last_seq:
            return  # duplicate or reordered command: dropped silently
        if seq:
            conn.last_seq = seq
        if kind in ("hello", "heartbeat"):
            conn.send(
                {
                    "type": "ack",
                    "client_id": client_id,
                    "seq": seq,
                    "accepted": True,
                    "kind": kind,
                    "broker": True,
                    "port": self.port,
                    "state": self.snapshot() or None,
                }
            )
            return
        try:
            ttl = max(0.05, min(MAX_TTL_S, float(value.get("ttl_s", 1.0))))
        except (TypeError, ValueError):
            ttl = 1.0
        command = {
            **value,
            "type": kind,
            "client_id": client_id,
            "seq": seq,
            "ttl_s": ttl,
            "_received_at": now,
            "_expires_at": now + ttl,
            "_conn": conn,
        }
        with self._lock:
            self._commands.append(command)

    # -- owner API ---------------------------------------------------------
    def poll(self, now: float | None = None) -> list[dict[str, Any]]:
        """Return pending commands; expired/orphaned ones are acked as rejected."""
        now = time.time() if now is None else now
        with self._lock:
            commands = self._commands
            self._commands = []
        valid: list[dict[str, Any]] = []
        for command in commands:
            if command.get("_expires_at", 0) < now:
                self.ack(command, False, "command expired before the control loop")
                continue
            conn = command.get("_conn")
            if isinstance(conn, BrokerClientConnection) and (
                not conn.alive or conn.last_seen < now - LEASE_S
            ):
                self.ack(command, False, "client lease expired")
                continue
            valid.append(command)
        return valid

    def ack(self, command: dict[str, Any], accepted: bool, error: str | None = None) -> None:
        conn = command.get("_conn")
        if isinstance(conn, BrokerClientConnection):
            conn.send(
                {
                    "type": "ack",
                    "client_id": command.get("client_id"),
                    "seq": command.get("seq"),
                    "accepted": bool(accepted),
                    "error": error,
                }
            )

    def publish(self, snapshot: dict[str, Any], force: bool = False) -> None:
        now = time.time()
        if not force and now - self._last_publish < PUBLISH_INTERVAL_S:
            return
        self._last_publish = now
        with self._lock:
            clients = [
                conn.client_id
                for conn in self._connections
                if conn.client_id and now - conn.last_seen < LEASE_S
            ]
            self._snapshot = {
                **snapshot,
                "type": "state",
                "broker": "robot_agent",
                "pid": os.getpid(),
                "port": self.port,
                "started_at": self.started_at,
                "updated_at": now,
                "clients": clients,
                "running": not self._shutdown.is_set(),
            }
            connections = list(self._connections)
        payload = dict(self._snapshot)
        payload.pop("_conn", None)
        for conn in connections:
            conn.send(payload)
        if force or now - self._last_file_publish >= FILE_PUBLISH_INTERVAL_S:
            self._last_file_publish = now
            _write_json(self.status_file, self._snapshot)

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._snapshot)


def _read_json(path: Path) -> dict[str, Any] | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    return value if isinstance(value, dict) else None


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        os.replace(tmp, path)
    except Exception:
        pass
