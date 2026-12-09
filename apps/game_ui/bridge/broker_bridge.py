#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""VECTOR-7 browser UI <-> arm broker bridge.

The browser never talks to the arm.  This bridge serves the static UI and a
small same-origin HTTP/SSE API, and forwards operator intent to the arm
broker (``robot_agent.broker``) as ``joint_target`` commands over JSON lines.
The broker is the single owner of the CAN bus; start it first, e.g.:

    python -m robot_agent.broker.armd --backend sim            # no hardware
    python -m robot_agent.broker.armd --backend nero --execute  # real NERO

Then:

    python apps/game_ui/bridge/broker_bridge.py --execute
    # open http://127.0.0.1:8090/

Safety (in addition to every clamp the broker owner applies):

* No motion unless ``--execute`` is supplied (otherwise monitor only).
* A fresh deadman intent (< 0.35 s old, ``deadman: true``) is required for
  every command; commands carry a short TTL so a stalled UI never moves late.
* Targets are capped to ``--max-lead`` degrees ahead of measured feedback.
* J7 is never commanded by the UI: it is held at its measured angle.
* E-stop forwards the broker ``estop`` and latches in the bridge until the
  operator clears it.  Faults are never cleared automatically.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from datetime import datetime
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

BASE_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = BASE_DIR.parents[1]
if str(REPO_DIR) not in sys.path:
    sys.path.insert(0, str(REPO_DIR))

from robot_agent import config  # noqa: E402
from robot_agent.broker.client import BrokerClient  # noqa: E402

APP_VERSION = "2.0.0"
BRIDGE_NAME = "nero-broker"     # the UI activates the link for names starting with "nero"
JOINTS = 7
CTRL = 6                        # J1..J6 commanded; J7 held
DEFAULT_SPEED = 20
DEFAULT_MAX_LEAD = 8.0
INTENT_STALE_S = 0.35
COMMAND_TTL_S = 0.5
HEARTBEAT_S = 2.0
TARGET_EPS_DEG = 0.04


def now_iso() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


def clamp(value: float, lo: float, hi: float) -> float:
    return min(hi, max(lo, value))


def finite_7(value) -> list[float] | None:
    if not isinstance(value, list) or len(value) < JOINTS:
        return None
    try:
        out = [float(x) for x in value[:JOINTS]]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(x) for x in out):
        return None
    return out


def _accepted(ack) -> tuple[bool, str | None]:
    if isinstance(ack, dict):
        return bool(ack.get("accepted")), ack.get("error")
    return bool(ack), None


class BridgeWorker:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.execute = bool(args.execute)
        self.speed = int(clamp(args.speed, 1, 100))
        self.max_lead = float(clamp(args.max_lead, 1.0, 30.0))
        self.lock = threading.RLock()
        self.client_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.client: BrokerClient | None = None
        self.connected = False
        self.broker_state: dict = {}
        self.joints: list[float] | None = None
        self.last_target: list[float] | None = None
        self.last_error: str | None = None
        self.status = "STARTING"
        self.estop_latched = False
        self.last_intent: dict | None = None
        self.last_intent_at = 0.0
        self.last_heartbeat = 0.0
        self.log_path = config.data_dir() / "logs" / f"game-ui-bridge-{datetime.now():%Y%m%d-%H%M%S}.jsonl"
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_lock = threading.Lock()
        self.log("bridge_start", {
            "execute": self.execute, "speed": self.speed, "max_lead": self.max_lead,
            "broker": f"{args.broker_host}:{args.broker_port}",
        })

    # ------------------------------------------------------------------ log
    def log(self, event: str, data: dict | None = None) -> None:
        record = {"ts": now_iso(), "event": event, "data": data or {}}
        try:
            with self.log_lock, self.log_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + "\n")
        except Exception:
            pass
        print(f"[{record['ts']}] {event} {json.dumps(data or {}, ensure_ascii=False)}", flush=True)

    def set_status(self, status: str, error: str | None = None) -> None:
        with self.lock:
            changed = self.status != status or error != self.last_error
            self.status = status
            self.last_error = error
        if changed:
            self.log("status", {"status": status, "error": error})

    # --------------------------------------------------------------- broker
    def _client(self) -> BrokerClient:
        with self.lock:
            client = self.client
        if client is None:
            client = BrokerClient(
                host=self.args.broker_host,
                port=self.args.broker_port,
                client_id="game-ui",
                client_kind="web",
            )
            with self.lock:
                self.client = client
        return client

    def _drop_client(self, error: str) -> None:
        with self.lock:
            client = self.client
            self.client = None
            self.connected = False
        if client is not None:
            close = getattr(client, "close", None)
            if callable(close):
                try:
                    close()
                except Exception:
                    pass
        self.set_status("BROKER DOWN", error)

    def _call(self, name: str, *args, **kwargs):
        """Call one BrokerClient method under the client lock."""
        client = self._client()
        with self.client_lock:
            return getattr(client, name)(*args, **kwargs)

    # --------------------------------------------------------------- start
    def start(self) -> None:
        threading.Thread(target=self._state_loop, name="broker-state", daemon=True).start()
        threading.Thread(target=self._control_loop, name="broker-control", daemon=True).start()

    def stop(self) -> None:
        self.stop_event.set()
        self._drop_client("bridge stopped")
        self.log("bridge_stop", {})

    def _state_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                state = self._call("state")
                if not isinstance(state, dict):
                    raise RuntimeError("broker returned no state")
                q = finite_7(state.get("q_deg"))
                with self.lock:
                    self.broker_state = state
                    self.connected = bool(state.get("running", True)) and q is not None
                    if q is not None:
                        self.joints = q
                        if self.last_target is None:
                            self.last_target = list(q)
                now = time.monotonic()
                if now - self.last_heartbeat >= HEARTBEAT_S:
                    self.last_heartbeat = now
                    self._call("heartbeat")
            except Exception as exc:  # noqa: BLE001
                self._drop_client(f"{type(exc).__name__}: {exc}")
                self.stop_event.wait(1.0)
                continue
            self.stop_event.wait(0.1)

    # ------------------------------------------------------------- control
    def _control_loop(self) -> None:
        while not self.stop_event.is_set():
            try:
                self._control_tick()
            except Exception as exc:  # noqa: BLE001
                self.set_status("BRIDGE ERROR", f"{type(exc).__name__}: {exc}")
                self.log("control_error", {"error": str(exc)})
            self.stop_event.wait(0.05)

    def _owner_ready(self) -> tuple[bool, str]:
        with self.lock:
            st = dict(self.broker_state or {})
            q = list(self.joints or [])
        if not self.connected or len(q) < JOINTS:
            return False, "no 7-joint feedback from the broker"
        if st.get("estopped"):
            return False, "broker owner is e-stopped"
        status = st.get("status") if isinstance(st.get("status"), dict) else {}
        errors = list(status.get("errors") or []) + list(status.get("driver_faults") or [])
        if errors:
            return False, "driver errors: " + ",".join(str(x) for x in errors)
        if not st.get("armed", False):
            return False, "arm owner is not armed"
        if not st.get("enabled", False):
            return False, "joints not enabled"
        return True, ""

    def _control_tick(self) -> None:
        if not self.execute:
            self.set_status("MONITOR" if self.connected else "BROKER DOWN", None if self.connected else self.last_error)
            return
        if self.estop_latched:
            self.set_status("E-STOP LATCHED", None)
            return
        ready, why = self._owner_ready()
        if not ready:
            self.set_status("HOLD", why)
            return
        with self.lock:
            intent = self.last_intent
            intent_at = self.last_intent_at
            q = list(self.joints or [])
        if not intent:
            self.set_status("ENABLED / NO INTENT", None)
            return
        if time.monotonic() - intent_at > INTENT_STALE_S:
            self.set_status("ENABLED / INTENT STALE", None)
            return
        if not intent.get("deadman"):
            self.set_status("ENABLED / SAFE", None)
            return
        targets = intent["jointsDeg"]
        safe = [clamp(targets[i], q[i] - self.max_lead, q[i] + self.max_lead) for i in range(CTRL)]
        command = [*safe, float(q[6])]       # J7 held at its measured angle
        changed = self.last_target is None or any(
            abs(a - b) > TARGET_EPS_DEG for a, b in zip(safe, self.last_target[:CTRL])
        )
        if not changed:
            self.set_status("LIVE / HOLD", None)
            return
        try:
            ack = self._call("move_joints", command, speed_percent=self.speed, ttl_s=COMMAND_TTL_S)
        except Exception as exc:  # noqa: BLE001
            self._drop_client(f"move: {exc}")
            return
        accepted, error = _accepted(ack)
        if accepted:
            with self.lock:
                self.last_target = command
            self.set_status("LIVE", None)
        else:
            self.set_status("REJECTED", str(error or "broker rejected the target"))

    # --------------------------------------------------------------- API
    def set_intent(self, payload: dict) -> tuple[bool, str]:
        targets = finite_7(payload.get("jointsDeg"))
        if targets is None:
            return False, "jointsDeg must contain 7 finite numbers"
        if not isinstance(payload.get("deadman"), bool):
            return False, "deadman must be boolean"
        with self.lock:
            self.last_intent = {
                "jointsDeg": targets,
                "deadman": payload["deadman"],
                "precision": bool(payload.get("precision")),
                "source": str(payload.get("source") or "vector7"),
            }
            self.last_intent_at = time.monotonic()
        return True, "ok"

    def request_estop(self) -> dict:
        with self.lock:
            self.estop_latched = True
        result: dict = {"latched": True, "sent": False}
        try:
            accepted, error = _accepted(self._call("estop"))
            result["sent"] = accepted
            if error:
                result["error"] = error
        except Exception as exc:  # noqa: BLE001
            result["error"] = str(exc)
        self.log("estop", result)
        self.set_status("E-STOP LATCHED", None)
        return result

    def clear_estop(self) -> dict:
        with self.lock:
            self.estop_latched = False
        self.log("estop_cleared", {})
        self.set_status("CLEARED", "bridge latch cleared; controller faults must be handled on site")
        return {"latched": False}

    def request_enable(self) -> dict:
        """Enable/arm belongs to the arm owner; forward it only if the client supports it."""
        if not self.execute:
            return {"ok": False, "error": "bridge is not in --execute mode"}
        if self.estop_latched:
            return {"ok": False, "error": "estop latched"}
        client = self._client()
        method = getattr(client, "enable", None)
        if not callable(method):
            return {"ok": False, "error": "enable is owned by the arm daemon (start armd with --execute)"}
        try:
            with self.client_lock:
                accepted, error = _accepted(method())
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        return {"ok": accepted, "error": error}

    def snapshot(self) -> dict:
        with self.lock:
            st = dict(self.broker_state or {})
            q = list(self.joints) if self.joints else None
            target = list(self.last_target) if self.last_target else q
            status = self.status
            last_error = self.last_error
            intent_age = (time.monotonic() - self.last_intent_at) * 1000 if self.last_intent_at else None
            estop = self.estop_latched
            connected = self.connected
        arm_status = st.get("status") if isinstance(st.get("status"), dict) else {}
        enabled_list = st.get("enabled_joints") or arm_status.get("enabled") or []
        gripper = st.get("gripper") if isinstance(st.get("gripper"), dict) else None
        return {
            "type": "state",
            "ts": time.time(),
            "bridge": BRIDGE_NAME,
            "version": APP_VERSION,
            "mock": str(st.get("backend", "")).lower() in {"sim", "mock"},
            "backend": st.get("backend"),
            "brokerEstopped": bool(st.get("estopped")),
            "connected": connected,
            "execute": self.execute,
            "autoEnable": False,
            "armed": bool(st.get("armed")),
            "enabled": bool(st.get("enabled")),
            "enabledList": [bool(x) for x in enabled_list[:JOINTS]],
            "ctrlMode": arm_status.get("ctrl_mode"),
            "armStatus": arm_status.get("arm_status"),
            "mode": arm_status.get("mode"),
            "status": status,
            "faults": list(arm_status.get("errors") or []) + list(arm_status.get("driver_faults") or []),
            "jointsDeg": [round(x, 3) for x in q] if q else None,
            "targetsDeg": [round(x, 3) for x in target] if target else None,
            "j7Hold": True,
            "controlledJoints": CTRL,
            "gripperAvailable": gripper is not None,
            "pose": None,
            "speed": self.speed,
            "activeClient": st.get("active_client"),
            "estop": estop,
            "lastError": last_error,
            "intentAgeMs": round(intent_age, 1) if intent_age is not None else None,
        }

    def health(self) -> dict:
        snap = self.snapshot()
        return {
            "ok": True,
            "bridge": BRIDGE_NAME,
            "version": APP_VERSION,
            "execute": self.execute,
            "autoEnable": False,
            "connected": snap["connected"],
            "enabled": snap["enabled"],
            "status": snap["status"],
            "lastError": snap.get("lastError"),
            "mock": snap["mock"],
            "speed": snap["speed"],
            "j7Hold": True,
        }


class BridgeHandler(SimpleHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    worker: BridgeWorker

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(BASE_DIR), **kwargs)

    def log_message(self, fmt: str, *args) -> None:
        return

    def _json(self, data: dict, status: int = 200) -> None:
        body = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        path = urlsplit(self.path).path
        if path == "/api/health":
            self._json(self.worker.health())
        elif path == "/api/state":
            self._json(self.worker.snapshot())
        elif path == "/api/events":
            self._events()
        elif path.startswith("/api/"):
            self._json({"ok": False, "error": "unknown api"}, 404)
        else:
            super().do_GET()

    def do_POST(self) -> None:  # noqa: N802
        path = urlsplit(self.path).path
        if not path.startswith("/api/"):
            self._json({"ok": False, "error": "not found"}, 404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length else b"{}"
            payload = json.loads(raw.decode("utf-8")) if raw else {}
            if not isinstance(payload, dict):
                raise ValueError("expected a JSON object")
        except Exception as exc:  # noqa: BLE001
            self._json({"ok": False, "error": f"bad json: {exc}"}, 400)
            return
        if path == "/api/intent":
            ok, message = self.worker.set_intent(payload)
            self._json({"ok": ok, "message": message}, 200 if ok else 400)
        elif path == "/api/estop":
            self._json({"ok": True, **self.worker.request_estop()})
        elif path == "/api/clear-estop":
            self._json({"ok": True, **self.worker.clear_estop()})
        elif path == "/api/enable":
            result = self.worker.request_enable()
            self._json(result, 200 if result.get("ok") else 409)
        else:
            self._json({"ok": False, "error": "unknown api"}, 404)

    def _events(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()
        try:
            while not self.worker.stop_event.is_set():
                data = json.dumps(self.worker.snapshot(), ensure_ascii=False)
                self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                self.wfile.flush()
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="VECTOR-7 UI <-> arm broker bridge")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP bind address (default 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8090, help="HTTP port (default 8090)")
    parser.add_argument("--broker-host", default=config.broker_host(), help="arm broker host (RA_BROKER_HOST)")
    parser.add_argument("--broker-port", type=int, default=config.broker_port(), help="arm broker port (RA_BROKER_PORT)")
    parser.add_argument("--execute", action="store_true", help="forward deadman intent as motion (default: monitor only)")
    parser.add_argument("--speed", type=int, default=DEFAULT_SPEED, help="speed_percent sent with each target (default 20)")
    parser.add_argument("--max-lead", type=float, default=DEFAULT_MAX_LEAD, help="max target lead over feedback, deg (default 8)")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    worker = BridgeWorker(args)
    worker.start()
    BridgeHandler.worker = worker
    server = ThreadingHTTPServer((args.host, args.port), BridgeHandler)
    server.daemon_threads = True
    print(f"VECTOR-7 bridge: http://{args.host}:{args.port}/  (broker {args.broker_host}:{args.broker_port})")
    print(f"  execute={worker.execute} speed={worker.speed}% max_lead={worker.max_lead} deg; Ctrl+C stops")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        worker.stop()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
