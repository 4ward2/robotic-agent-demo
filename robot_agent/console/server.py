"""Agent console: one web page for the arm, the camera and the agent.

    python -m robot_agent.console.server            # http://127.0.0.1:8080
    python -m robot_agent.console.server --port 8080 --broker-port 7789

The page is the shared robot UI (``integrations/ui``), mounted full-page over
this server's ``/api/...`` endpoints: live state, camera snapshot, the joint
strip with soft limits, safety controls and the recorded motion library.
``?skin=codex|dsh|mcp|web`` picks the visual skin, ``?theme=light|dark`` the
theme.  Everything goes through the arm broker; motion requests are previews
unless the page explicitly asks to execute.

Standard library only (plus the optional camera decoders already used by
``robot_agent.camera``).  Requests coming from a loopback page on another port
(the MCP Apps dev host) are answered with CORS headers for that origin only.
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import mimetypes
import queue
import socket
import sys
import tempfile
import threading
import time
import traceback
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable
from urllib.parse import parse_qs, unquote, urlparse

from robot_agent import config
from robot_agent.console import chat as chat_mod
from robot_agent.console import programs as program_mod
from robot_agent.console.logs import LogRing

HERE = Path(__file__).resolve().parent
WEB = HERE / "web"
REPO = HERE.parents[1]
SHARED = REPO / "apps" / "game_ui"
BLOCKS = REPO / "examples" / "blocks"
ARM_MODEL_DIRS = (
    REPO / "integrations" / "ui" / "assets" / "arms",
    WEB / "assets" / "arms",
)
STATE_HZ = 8.0

mimetypes.add_type("text/javascript", ".js")
mimetypes.add_type("text/javascript", ".mjs")
mimetypes.add_type("image/svg+xml", ".svg")


# -- event bus -----------------------------------------------------------------
class Bus:
    def __init__(self) -> None:
        self._subs: list[queue.Queue] = []
        self._lock = threading.Lock()

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=200)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)

    def publish(self, event: dict[str, Any]) -> None:
        event.setdefault("ts", time.time())
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait(event)
            except queue.Full:
                pass  # slow viewer: drop, the next state frame catches it up


# -- console core ---------------------------------------------------------------
class Console:
    def __init__(self, broker_host: str | None, broker_port: int | None,
                 camera_host: str | None, camera_port: int | None) -> None:
        self.broker_host = broker_host or config.broker_host()
        self.broker_port = broker_port or config.broker_port()
        self.camera_host = camera_host or config.camera_host()
        self.camera_port = camera_port or config.camera_port()
        self.bus = Bus()
        self.logs = LogRing(publish=self.bus.publish)
        self.last_state: dict[str, Any] = {"connected": False}
        self.job: dict[str, Any] | None = None
        self.job_stop = threading.Event()
        self._job_lock = threading.Lock()
        self._ids = itertools.count(1)
        self._running = True
        self.camera = CameraRelay(self.camera_host, self.camera_port, log=self.log)
        self.chat = chat_mod.ChatEngine(self)
        self._connected: bool | None = None

    def log(self, level: str, source: str, text: str) -> dict[str, Any]:
        """One console log record: appended to the ring buffer and published."""
        return self.logs.record(level, source, text)

    def arm_registry(self):
        """A fresh registry per call: enabled state always comes from disk."""
        from robot_agent.arms import ArmRegistry

        return ArmRegistry()

    # transports: one per thread so sockets are never shared
    def transport(self, kind: str = "web", cid: str = "console"):
        from robot_agent.agent.transport import BrokerTransport

        return BrokerTransport(host=self.broker_host, port=self.broker_port, client_id=cid, client_kind=kind)

    def agent(self, emit: Callable[[dict], None] | None = None, kind: str = "web"):
        from robot_agent.agent.executor import ArmAgent

        return ArmAgent(self.transport(kind, f"console-{kind}"), emit)

    # live state ---------------------------------------------------------------
    def poll_state_forever(self) -> None:
        from robot_agent.arm import kinematics

        transport = None
        period = 1.0 / STATE_HZ
        while self._running:
            started = time.monotonic()
            try:
                if transport is None:
                    transport = self.transport("web", "console-state")
                raw = transport.raw_state()
                q = [float(v) for v in raw.get("q_deg") or []]
                state = {
                    "type": "state",
                    "connected": True,
                    "broker": f"{self.broker_host}:{self.broker_port}",
                    "q_deg": q,
                    "target_deg": raw.get("target_deg"),
                    "soft_limits_deg": raw.get("soft_limits_deg"),
                    "model": raw.get("model") or ("nero" if len(q) == 7 else "piper" if len(q) == 6 else None),
                    "backend": raw.get("backend"),
                    "armed": raw.get("armed"),
                    "enabled": raw.get("enabled"),
                    "dry_run": raw.get("dry_run"),
                    "estopped": raw.get("estopped"),
                    "fault": raw.get("fault"),
                    "gripper": raw.get("gripper"),
                    "active_client": raw.get("active_client"),
                    "clients": raw.get("clients"),
                }
                if len(q) == 7:
                    state["link7_xyz_mm"] = [round(v, 2) for v in kinematics.link7_xyz_mm(q)]
            except Exception as exc:  # noqa: BLE001 - keep polling; show why
                transport = None
                state = {"type": "state", "connected": False,
                         "broker": f"{self.broker_host}:{self.broker_port}", "error": str(exc)}
            self.last_state = state
            connected = bool(state.get("connected"))
            if connected and self._connected is not True:
                self.log("info", "broker", f"broker connected at {self.broker_host}:{self.broker_port}")
            elif not connected and self._connected is not False:
                self.log("warn", "broker",
                         f"broker unavailable at {self.broker_host}:{self.broker_port}: {state.get('error')}")
            self._connected = connected
            self.bus.publish(dict(state))
            time.sleep(max(0.05, period - (time.monotonic() - started)))

    # jobs ---------------------------------------------------------------------
    def start_job(self, kind: str, label: str, fn: Callable[[Callable[[dict], None], threading.Event], dict]) -> dict:
        with self._job_lock:
            if self.job and self.job.get("running"):
                raise RuntimeError(f"another task is running: {self.job['label']}")
            job_id = next(self._ids)
            self.job = {"id": job_id, "kind": kind, "label": label, "running": True, "started": time.time()}
            self.job_stop = threading.Event()
        stop = self.job_stop

        def emit(event: dict) -> None:
            self.bus.publish({"type": "job_event", "job": job_id, "kind": kind, "event": event})

        def run() -> None:
            self.bus.publish({"type": "job_start", "job": job_id, "kind": kind, "label": label})
            self.log("info", "job", f"job {job_id} started: {kind} {label}")
            try:
                result = fn(emit, stop)
            except Exception as exc:  # noqa: BLE001
                result = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
                traceback.print_exc()
            with self._job_lock:
                if self.job and self.job["id"] == job_id:
                    self.job["running"] = False
                    self.job["finished"] = time.time()
                    self.job["result"] = result
            self.bus.publish({"type": "job_done", "job": job_id, "kind": kind, "label": label, "result": result})
            ok = _job_ok(result)
            detail = _job_line(result)
            self.log("info" if ok else "warn", "job",
                     f"job {job_id} {'finished' if ok else 'failed'}: {kind} {label}" + (f" - {detail}" if detail else ""))

        threading.Thread(target=run, name=f"job-{job_id}", daemon=True).start()
        return {"job": job_id, "label": label}

    def stop_job(self) -> None:
        self.job_stop.set()
        job = self.job
        if job and job.get("running"):
            self.log("info", "job", f"stop requested for job {job['id']} ({job['kind']} {job['label']})")

    def close(self) -> None:
        self._running = False
        self.chat.close()
        self.camera.close()


# -- camera relay: NRC1 frames -> JPEG ----------------------------------------
class CameraRelay:
    """Reads the camera service on demand and keeps the latest JPEG per stream."""

    def __init__(self, host: str, port: int,
                 log: Callable[[str, str, str], Any] | None = None) -> None:
        self.host, self.port = host, port
        self.latest: dict[str, bytes] = {}
        self.error: str | None = None
        self.viewers = 0
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._thread: threading.Thread | None = None
        self._closed = False
        self._probe_until = 0.0
        self._log = log

    def acquire(self) -> None:
        with self._lock:
            self.viewers += 1
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._loop, name="camera-relay", daemon=True)
                self._thread.start()

    def probe(self, seconds: float = 5.0) -> None:
        """Keep the reader alive for ``seconds`` after the latest request."""
        with self._lock:
            first = self._probe_until <= time.monotonic()
            self._probe_until = time.monotonic() + seconds
        if first:
            self.acquire()
            threading.Thread(target=self._probe_release, daemon=True).start()

    def _probe_release(self) -> None:
        while time.monotonic() < self._probe_until and not self._closed:
            time.sleep(0.25)
        self.release()

    def release(self) -> None:
        with self._lock:
            self.viewers = max(0, self.viewers - 1)

    def wait_frame(self, stream: str, after: bytes | None, timeout: float = 2.0) -> bytes | None:
        with self._cond:
            self._cond.wait_for(lambda: self.latest.get(stream) is not after or self._closed, timeout)
            return self.latest.get(stream)

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._cond.notify_all()

    def _loop(self) -> None:
        from robot_agent.camera.client import CameraStream

        while not self._closed:
            with self._lock:
                if self.viewers == 0:
                    self._thread = None
                    return
            try:
                with CameraStream(self.host, self.port, timeout=3.0) as cam:
                    if self.error:
                        self.error = None
                        self._note("info", f"camera stream at {self.host}:{self.port} is available again")
                    while not self._closed and self.viewers > 0:
                        frame = cam.read()
                        if frame is None:
                            break
                        encoded = {}
                        if frame.get("color") is not None:
                            encoded["color"] = _jpeg(frame["color"])
                        if frame.get("depth") is not None:
                            encoded["depth"] = _jpeg(_colorize_depth(frame["depth"]))
                        with self._cond:
                            self.latest.update({k: v for k, v in encoded.items() if v})
                            self._cond.notify_all()
            except Exception as exc:  # noqa: BLE001
                message = f"camera service {self.host}:{self.port} unavailable ({exc})"
                if message != self.error:
                    self._note("error", message)
                self.error = message
                with self._cond:
                    self._cond.notify_all()
                time.sleep(1.5)

    def _note(self, level: str, text: str) -> None:
        if self._log is not None:
            try:
                self._log(level, "camera", text)
            except Exception:  # noqa: BLE001 - logging must not kill the relay
                pass


def _jpeg(bgr) -> bytes | None:
    try:
        import cv2

        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 78])
        return buf.tobytes() if ok else None
    except ImportError:
        pass
    try:
        import io

        from PIL import Image

        out = io.BytesIO()
        Image.fromarray(bgr[:, :, ::-1]).save(out, "JPEG", quality=78)
        return out.getvalue()
    except ImportError:
        return None


def _colorize_depth(depth_mm):
    import numpy as np

    d = depth_mm.astype("float32")
    valid = d > 0
    if not valid.any():
        return np.zeros(d.shape + (3,), dtype="uint8")
    lo, hi = np.percentile(d[valid], [2, 98])
    t = np.clip((d - lo) / max(1.0, hi - lo), 0, 1)
    # near = amber, far = deep teal (the console palette), holes = black
    near = np.array([31, 176, 255], dtype="float32")  # BGR of #ffb01f
    far = np.array([40, 60, 14], dtype="float32")
    img = (near * (1 - t)[..., None] + far * t[..., None]).astype("uint8")
    img[~valid] = 0
    return img


# -- HTTP ----------------------------------------------------------------------
def _number(value, default, lo, hi) -> float:
    try:
        v = float(value)
    except (TypeError, ValueError):
        return default
    return min(hi, max(lo, v)) if math.isfinite(v) else default


class UploadError(Exception):
    """A rejected multipart-less zip upload (carries the HTTP status)."""

    def __init__(self, status: int, message: str) -> None:
        super().__init__(message)
        self.status = status


ZIP_LIMIT = 20 * 1024 * 1024


def read_zip_upload(handler, limit: int = ZIP_LIMIT) -> Path:
    """Read one ``application/zip`` request body into a temporary file."""
    content_type = (handler.headers.get("Content-Type") or "").split(";")[0].strip().lower()
    if content_type not in ("application/zip", "application/x-zip-compressed"):
        raise UploadError(415, "Content-Type must be application/zip")
    length = int(handler.headers.get("Content-Length") or 0)
    if length <= 0:
        raise UploadError(400, "empty upload")
    if length > limit:
        raise UploadError(413, f"zip is larger than {limit} bytes")
    data = handler.rfile.read(length)
    if len(data) > limit:
        raise UploadError(413, f"zip is larger than {limit} bytes")
    with tempfile.NamedTemporaryFile(suffix=".zip", delete=False) as handle:
        handle.write(data)
        return Path(handle.name)


def _job_ok(result: Any) -> bool:
    if isinstance(result, dict):
        if "ok" in result:
            return bool(result["ok"]) and not result.get("error")
        if "code" in result:
            return result.get("code") == 0
        if "accepted" in result:
            return bool(result.get("accepted"))
        return "error" not in result
    return bool(result)


def _job_line(result: Any) -> str:
    if isinstance(result, dict):
        for key in ("message", "error"):
            value = result.get(key)
            if value:
                return str(value)[:200]
    return ""


def make_handler(console: Console):
    class Handler(BaseHTTPRequestHandler):
        server_version = "RobotAgentConsole/0.1"

        def log_message(self, fmt, *args):  # quieter default log
            if not str(args[0] if args else "").startswith(("GET /api/state", "GET /api/events")):
                super().log_message(fmt, *args)

        # helpers
        def _allowed_origin(self) -> str | None:
            """Echo only loopback origins (the MCP Apps dev host runs on another port)."""
            origin = self.headers.get("Origin")
            if not origin:
                return None
            parsed = urlparse(origin)
            if parsed.scheme != "http":
                return None
            if (parsed.hostname or "") not in ("127.0.0.1", "localhost", "::1"):
                return None
            return origin

        def end_headers(self) -> None:
            origin = self._allowed_origin()
            if origin:
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header("Vary", "Origin")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.send_header("Access-Control-Allow-Headers", "content-type")
                self.send_header("Access-Control-Max-Age", "600")
            super().end_headers()

        def do_OPTIONS(self):  # noqa: N802
            self.send_response(HTTPStatus.NO_CONTENT)
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _json(self, payload: Any, status: int = 200) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length") or 0)
            if length <= 0:
                return {}
            data = json.loads(self.rfile.read(min(length, 1_000_000)).decode("utf-8"))
            return data if isinstance(data, dict) else {}

        def _file(self, path: Path, root: Path) -> None:
            try:
                path = path.resolve()
                path.relative_to(root.resolve())
            except (ValueError, OSError):
                return self._json({"error": "not found"}, 404)
            if not path.is_file():
                return self._json({"error": "not found"}, 404)
            data = path.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        # routes
        def do_GET(self):  # noqa: N802
            url = urlparse(self.path)
            path = url.path
            if path in ("/", "/index.html"):
                return self._file(WEB / "index.html", WEB)
            if path.startswith("/static/"):
                return self._file(WEB / path[len("/static/"):], WEB)
            if path.startswith("/shared/"):
                if not SHARED.is_dir():
                    return self._json({"error": "apps/game_ui not found; run the console from a repo checkout"}, 404)
                return self._file(SHARED / path[len("/shared/"):], SHARED)
            if path == "/api/config":
                return self._json({
                    "broker": f"{console.broker_host}:{console.broker_port}",
                    "camera": f"{console.camera_host}:{console.camera_port}",
                    "links": {
                        "teleop": config._env("RA_TELEOP_URL", "http://127.0.0.1:8090/"),
                        "vision": config._env("RA_VISION_URL", "http://127.0.0.1:8000/"),
                    },
                })
            if path == "/api/state":
                return self._json(console.last_state)
            if path == "/api/job":
                # Latest task (say / play / blocks execute): poll until running is false.
                job = dict(console.job) if console.job else None
                want = parse_qs(url.query).get("id")
                if job and want and str(job["id"]) != want[0]:
                    return self._json({"error": f"job {want[0]} is not the latest job"}, 404)
                return self._json({"job": job})
            if path == "/api/events":
                return self._sse()
            if path == "/api/motions":
                from robot_agent.agent import motions

                return self._json({"motions": motions.list_motions()})
            if path.startswith("/api/motions/"):
                return self._motion_path(path.rsplit("/", 1)[-1])
            if path == "/api/arms":
                return self._arms()
            if path.startswith("/api/arms/"):
                return self._arm_path(path[len("/api/arms/"):])
            if path == "/api/blocks":
                items = []
                for f in sorted(BLOCKS.glob("*.json")):
                    if f.stem.endswith("-scene"):
                        continue
                    scene = BLOCKS / f"{f.stem}-scene.json"
                    items.append({"name": f.stem, "has_scene": scene.exists()})
                return self._json({"programs": items})
            if path == "/api/programs":
                return self._json({"programs": program_mod.list_programs()})
            if path.startswith("/api/programs/"):
                return self._program_get(path[len("/api/programs/"):])
            if path == "/api/logs":
                limit = (parse_qs(url.query).get("limit") or ["200"])[0]
                return self._json({"logs": console.logs.recent(limit)})
            if path == "/api/settings/chat":
                return self._json(chat_mod.public_settings())
            if path.startswith("/api/chat/"):
                return self._chat_history(path[len("/api/chat/"):])
            if path == "/api/algos":
                return self._algos()
            if path.startswith("/api/algos/"):
                return self._algo_path(path[len("/api/algos/"):])
            if path == "/api/points":
                try:
                    return self._json({"points": console.agent().points()})
                except Exception as exc:  # noqa: BLE001
                    return self._json({"points": [], "error": str(exc)})
            if path == "/camera.mjpg":
                stream = (parse_qs(url.query).get("stream") or ["color"])[0]
                return self._mjpeg("depth" if stream == "depth" else "color")
            if path == "/camera.jpg":
                stream = (parse_qs(url.query).get("stream") or ["color"])[0]
                return self._snapshot("depth" if stream == "depth" else "color")
            if path == "/api/camera":
                console.camera.probe()
                return self._json({"error": console.camera.error, "streams": sorted(console.camera.latest)})
            return self._json({"error": "not found"}, 404)

        def do_POST(self):  # noqa: N802
            path = urlparse(self.path).path
            try:
                if path == "/api/arms/import":
                    return self._arm_import()
                if path == "/api/algos/import":
                    return self._algo_import()
                body = self._body()
                return self._json(self._post(path, body))
            except UploadError as exc:
                return self._json({"ok": False, "error": str(exc)}, exc.status)
            except RuntimeError as exc:
                return self._json({"ok": False, "error": str(exc)}, 409)
            except Exception as exc:  # noqa: BLE001
                return self._json({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, 400)

        # -- arm skills ---------------------------------------------------------
        def _arms(self) -> None:
            registry = console.arm_registry()
            return self._json({"arms": registry.list(), "enabled": registry.enabled_ids()})

        def _arm_path(self, rest: str) -> None:
            parts = [part for part in rest.split("/") if part]
            if len(parts) != 2:
                return self._json({"error": "not found"}, 404)
            arm_id, kind = parts
            if kind == "icon":
                return self._arm_icon(arm_id)
            if kind == "skill":
                return self._arm_skill(arm_id)
            if kind == "model":
                return self._arm_model(arm_id)
            return self._json({"error": "not found"}, 404)

        def _arm_model(self, arm_id: str) -> None:
            try:
                entry = console.arm_registry().get(arm_id)
            except KeyError:
                return self._json({"error": f"unknown arm skill {arm_id}"}, 404)
            # Local photo-textured model wins over the repo procedural model.
            local = None
            try:
                local = console.arm_registry().local_model_path(arm_id)
            except Exception:
                local = None
            if local is not None:
                try:
                    data = local.read_bytes()
                except OSError:
                    return self._json({"error": "model is not readable"}, 404)
                self.send_response(200)
                self.send_header(
                    "Content-Type",
                    "model/gltf-binary" if local.name.lower().endswith(".glb")
                    else "model/gltf+json",
                )
                self.send_header("X-Model-Source", "local")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            name = entry.get("model3d")
            if not isinstance(name, str) or not name:
                return self._json({"error": f"arm skill {arm_id} has no 3D model"}, 404)
            filename = Path(name).name
            if filename != name:
                return self._json({"error": "invalid model3d file name"}, 404)
            for root in ARM_MODEL_DIRS:
                path = Path(root) / filename
                if path.is_file():
                    try:
                        data = path.read_bytes()
                    except OSError:
                        return self._json({"error": "model is not readable"}, 404)
                    self.send_response(200)
                    self.send_header(
                        "Content-Type",
                        "model/gltf-binary" if filename.lower().endswith(".glb")
                        else "model/gltf+json",
                    )
                    self.send_header("X-Model-Source", "repo")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
            return self._json({"error": f"arm skill {arm_id} model file not found"}, 404)

        def _arm_icon(self, arm_id: str) -> None:
            try:
                entry = console.arm_registry().get(arm_id)
            except KeyError:
                return self._json({"error": f"unknown arm skill {arm_id}"}, 404)
            icon = entry.get("icon")
            if not icon:
                return self._json({"error": f"arm skill {arm_id} has no icon"}, 404)
            path = Path(str(icon))
            try:
                data = path.read_bytes()
            except OSError:
                return self._json({"error": "icon is not readable"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", entry.get("icon_mime") or
                             mimetypes.guess_type(path.name)[0] or "application/octet-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _arm_skill(self, arm_id: str) -> None:
            try:
                text = console.arm_registry().skill_text(arm_id)
            except KeyError:
                return self._json({"error": f"unknown arm skill {arm_id}"}, 404)
            body = text.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/markdown; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _arm_import(self) -> None:
            upload = read_zip_upload(self)
            try:
                registry = console.arm_registry()
                entry = registry.import_package(upload, overwrite=True)
                return self._json({
                    "ok": True,
                    "arm": entry,
                    "arms": registry.list(),
                    "enabled": registry.enabled_ids(),
                })
            finally:
                try:
                    upload.unlink()
                except OSError:
                    pass

        # -- algorithms (lazy: robot_agent.algos is optional) -------------------
        def _algos(self) -> None:
            try:
                registry = chat_mod.algo_registry()
            except chat_mod.AlgoUnavailable as exc:
                return self._json({"algos": [], "enabled": [], "error": str(exc)}, 503)
            return self._json({"algos": registry.list(), "enabled": registry.enabled_ids()})

        def _algo_path(self, rest: str) -> None:
            parts = [part for part in rest.split("/") if part]
            if len(parts) != 2:
                return self._json({"error": "not found"}, 404)
            algo_id, kind = unquote(parts[0]), parts[1]
            if kind == "icon":
                return self._algo_icon(algo_id)
            if kind == "doc":
                return self._algo_doc(algo_id)
            return self._json({"error": "not found"}, 404)

        def _algo_icon(self, algo_id: str) -> None:
            try:
                registry = chat_mod.algo_registry()
            except chat_mod.AlgoUnavailable as exc:
                return self._json({"error": str(exc)}, 503)
            try:
                found = registry.icon_path(algo_id)
            except KeyError:
                return self._json({"error": f"unknown algorithm {algo_id}"}, 404)
            if not found:
                return self._json({"error": f"algorithm {algo_id} has no icon"}, 404)
            path, mime = found
            try:
                data = Path(str(path)).read_bytes()
            except OSError:
                return self._json({"error": "icon is not readable"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", mime or mimetypes.guess_type(str(path))[0]
                             or "application/octet-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _algo_doc(self, algo_id: str) -> None:
            try:
                registry = chat_mod.algo_registry()
            except chat_mod.AlgoUnavailable as exc:
                return self._json({"error": str(exc)}, 503)
            try:
                text = registry.doc_text(algo_id)
            except KeyError:
                return self._json({"error": f"unknown algorithm {algo_id}"}, 404)
            body = str(text).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/markdown; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _algo_import(self) -> None:
            upload = read_zip_upload(self)
            try:
                try:
                    registry = chat_mod.algo_registry()
                except chat_mod.AlgoUnavailable as exc:
                    raise UploadError(503, str(exc)) from exc
                entry = registry.import_package(upload, overwrite=True)
                return self._json({
                    "ok": True,
                    "algo": entry,
                    "algos": registry.list(),
                    "enabled": registry.enabled_ids(),
                })
            finally:
                try:
                    upload.unlink()
                except OSError:
                    pass

        def _algo_select(self, body: dict[str, Any]) -> dict[str, Any]:
            try:
                registry = chat_mod.algo_registry()
            except chat_mod.AlgoUnavailable as exc:
                raise UploadError(503, str(exc)) from exc
            action = str(body.get("action") or "set")
            ids = body.get("ids")
            if ids is None:
                ids = []
            if not isinstance(ids, list) or not all(isinstance(item, str) for item in ids):
                raise ValueError("ids must be a list of algorithm ids")
            if action == "set":
                enabled = registry.set_enabled(ids)
            elif action == "enable":
                enabled = registry.enable(ids)
            elif action == "disable":
                enabled = registry.disable(ids)
            elif action == "all":
                enabled = registry.select_all()
            elif action == "none":
                enabled = registry.deselect_all()
            elif action == "invert":
                enabled = registry.invert()
            else:
                raise ValueError("action must be set, enable, disable, all, none or invert")
            return {"ok": True, "enabled": enabled, "algos": registry.list()}

        def _algo_remove(self, algo_id: str) -> dict[str, Any]:
            try:
                registry = chat_mod.algo_registry()
            except chat_mod.AlgoUnavailable as exc:
                raise UploadError(503, str(exc)) from exc
            try:
                registry.remove(algo_id)
            except KeyError as exc:
                raise ValueError(f"unknown algorithm id: {algo_id}") from exc
            return {"ok": True, "enabled": registry.enabled_ids(), "algos": registry.list()}

        # -- programs -----------------------------------------------------------
        def _program_get(self, rest: str) -> None:
            name = unquote(rest.strip("/"))
            try:
                entry = program_mod.load_program(name)
            except KeyError:
                return self._json({"error": f"unknown program {name!r}"}, 404)
            except ValueError as exc:
                return self._json({"error": str(exc)}, 400)
            return self._json(entry)

        def _program_save(self, rest: str, body: dict[str, Any]) -> dict[str, Any]:
            name = unquote(rest.strip("/"))
            if "program" not in body:
                raise ValueError("body needs the block program under 'program'")
            saved = program_mod.save_program(name, body.get("program"), body.get("workspace"))
            console.log("info", "ui", f"program {saved['name']} saved")
            return {"ok": True, "name": saved["name"], "source": saved["source"],
                    "updated": saved["updated"]}

        # -- chat ----------------------------------------------------------------
        def _chat_history(self, rest: str) -> None:
            session_id = unquote(rest.strip("/"))
            try:
                return self._json(console.chat.history(session_id))
            except KeyError as exc:
                return self._json({"error": str(exc)}, 404)

        def _chat_start(self, body: dict[str, Any]) -> dict[str, Any]:
            message = body.get("message")
            session = body.get("session")
            return console.chat.start(message, str(session) if session else None)

        def _chat_confirm(self, body: dict[str, Any]) -> dict[str, Any]:
            action = body.get("action")
            if not action:
                raise ValueError("action id is required")
            try:
                return console.chat.confirm(action, bool(body.get("approve")))
            except KeyError as exc:
                raise ValueError(str(exc)) from exc

        def _chat_stop(self, body: dict[str, Any]) -> dict[str, Any]:
            session = body.get("session")
            if not session:
                raise ValueError("session id is required")
            try:
                return console.chat.stop(session)
            except KeyError as exc:
                raise ValueError(str(exc)) from exc

        def _settings_chat(self, body: dict[str, Any]) -> dict[str, Any]:
            kwargs: dict[str, Any] = {}
            if "base_url" in body:
                kwargs["base_url"] = body.get("base_url")
            if "model" in body:
                kwargs["model"] = body.get("model")
            if "api_key" in body:
                key = body.get("api_key")
                kwargs["api_key"] = "" if key is None else str(key).strip()
            saved = chat_mod.save_settings(**kwargs)
            console.log("info", "ui", "chat settings updated")
            return saved

        def _post(self, path: str, body: dict[str, Any]) -> dict[str, Any]:
            execute = bool(body.get("execute"))
            if path == "/api/say":
                text = str(body.get("text") or "").strip()
                if not text:
                    raise ValueError("type an instruction, e.g. 向上 2 厘米")
                speed = _number(body.get("speed"), 10, 1, 30)
                if not execute:
                    return console.agent().say(text, execute=False, speed=speed)
                return console.start_job("say", text, lambda emit, _stop: console.agent(emit).say(
                    text, execute=True, speed=speed))
            if path == "/api/play":
                from robot_agent.agent import motions

                motion = motions.load_motion(str(body.get("name") or ""))
                speed = _number(body.get("speed"), 0.5, 0.1, motions.MAX_SPEED_SCALE)
                if not execute:
                    return motions.MotionPlayer(console.transport("playback", "console-play")).preview(motion, speed)
                return console.start_job("play", motion.name, lambda emit, stop: motions.MotionPlayer(
                    console.transport("playback", "console-play"), emit).play(
                        motion, speed=speed, execute=True, stop_event=stop))
            if path == "/api/blocks":
                from robot_agent.agent.executor import load_json

                mode = str(body.get("mode") or "validate")
                if mode not in ("validate", "simulate", "execute"):
                    raise ValueError("mode must be validate, simulate or execute")
                inline = body.get("program")
                if isinstance(inline, dict):
                    # Inline program from the Scratch editor: no approval needed
                    # for validate/simulate, execute goes through the job flow.
                    scene = body.get("scene") if isinstance(body.get("scene"), dict) else None
                    label = Path(str(body.get("name") or "inline")).name
                    if mode == "simulate" and scene is None:
                        raise ValueError("simulate needs a scene")
                    if mode != "execute":
                        return console.agent().run_blocks(inline, mode=mode, scene=scene)
                    return console.start_job("blocks", label, lambda emit, _stop: console.agent(emit).run_blocks(
                        inline, mode="execute"))
                name = Path(str(body.get("name") or "")).name
                program = load_json(BLOCKS / f"{name}.json")
                scene_file = BLOCKS / f"{name}-scene.json"
                scene = load_json(scene_file) if mode == "simulate" and scene_file.exists() else None
                if mode != "execute":
                    return console.agent().run_blocks(program, mode=mode, scene=scene)
                return console.start_job("blocks", name, lambda emit, _stop: console.agent(emit).run_blocks(
                    program, mode="execute"))
            if path == "/api/teach":
                name = str(body.get("name") or "").strip()
                if not name:
                    raise ValueError("name the point first")
                return console.agent().teach(name, update=bool(body.get("update")))
            if path == "/api/home":
                return _ack(console.transport().home()) if execute else {"ok": True, "message": "preview only"}
            if path == "/api/gripper":
                width = _number(body.get("width_m"), 0.05, 0.0, 0.1)
                return _ack(console.transport().gripper(width, _number(body.get("force_n"), 1.0, 0.1, 3.0)))
            if path == "/api/stop":
                console.stop_job()
                return _ack(console.transport().stop())
            if path == "/api/resume":
                return _ack(console.transport().resume())
            if path == "/api/estop":
                console.stop_job()
                return _ack(console.transport().estop())
            if path == "/api/job/stop":
                console.stop_job()
                return {"ok": True}
            if path == "/api/arms/select":
                return self._arm_select(body)
            if path.startswith("/api/arms/") and path.endswith("/remove"):
                return self._arm_remove(path[len("/api/arms/"):-len("/remove")].strip("/"))
            if path == "/api/chat":
                return self._chat_start(body)
            if path == "/api/chat/confirm":
                return self._chat_confirm(body)
            if path == "/api/chat/stop":
                return self._chat_stop(body)
            if path == "/api/settings/chat":
                return self._settings_chat(body)
            if path.startswith("/api/programs/"):
                return self._program_save(path[len("/api/programs/"):], body)
            if path == "/api/algos/select":
                return self._algo_select(body)
            if path.startswith("/api/algos/") and path.endswith("/remove"):
                return self._algo_remove(unquote(path[len("/api/algos/"):-len("/remove")].strip("/")))
            raise ValueError(f"unknown endpoint {path}")

        def _arm_select(self, body: dict[str, Any]) -> dict[str, Any]:
            action = str(body.get("action") or "set")
            ids = body.get("ids")
            if ids is None:
                ids = []
            if not isinstance(ids, list) or not all(isinstance(item, str) for item in ids):
                raise ValueError("ids must be a list of arm skill ids")
            registry = console.arm_registry()
            if action == "set":
                enabled = registry.set_enabled(ids)
            elif action == "enable":
                enabled = registry.enable(ids)
            elif action == "disable":
                enabled = registry.disable(ids)
            elif action == "all":
                enabled = registry.select_all()
            elif action == "none":
                enabled = registry.deselect_all()
            elif action == "invert":
                enabled = registry.invert()
            else:
                raise ValueError("action must be set, enable, disable, all, none or invert")
            return {"ok": True, "enabled": enabled, "arms": registry.list()}

        def _arm_remove(self, arm_id: str) -> dict[str, Any]:
            registry = console.arm_registry()
            try:
                registry.remove(arm_id)
            except KeyError as exc:
                raise ValueError(f"unknown arm skill id: {arm_id}") from exc
            return {"ok": True, "enabled": registry.enabled_ids(), "arms": registry.list()}

        def _motion_path(self, name: str) -> None:
            from robot_agent.agent import motions

            try:
                m = motions.load_motion(name)
            except ValueError as exc:
                return self._json({"error": str(exc)}, 404)
            n = min(160, len(m.times))
            ts = [m.duration_s * i / max(1, n - 1) for i in range(n)]
            return self._json({**m.summary(), "t": [round(t, 3) for t in ts],
                               "q": [[round(v, 2) for v in m.at(t)] for t in ts]})

        def _sse(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            q = console.bus.subscribe()
            try:
                self.wfile.write(f"data: {json.dumps(console.last_state, ensure_ascii=False)}\n\n".encode())
                while True:
                    try:
                        event = q.get(timeout=15)
                        chunk = f"data: {json.dumps(event, ensure_ascii=False)}\n\n"
                    except queue.Empty:
                        chunk = ": keepalive\n\n"
                    self.wfile.write(chunk.encode("utf-8"))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                console.bus.unsubscribe(q)

        def _snapshot(self, stream: str) -> None:
            """Latest JPEG of one stream; the page pulls frames one by one."""
            console.camera.probe()
            jpg = console.camera.latest.get(stream)
            if jpg is None:
                return self._json({"error": console.camera.error or "no frame yet"}, 503)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(jpg)))
            self.end_headers()
            self.wfile.write(jpg)

        def _mjpeg(self, stream: str) -> None:
            relay = console.camera
            relay.acquire()
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = None
            try:
                idle_since = time.monotonic()
                while True:
                    jpg = relay.wait_frame(stream, last, timeout=2.0)
                    if jpg is None or jpg is last:
                        if time.monotonic() - idle_since > 6.0:
                            break  # no frames: let the page show the camera hint and retry
                        continue
                    idle_since = time.monotonic()
                    last = jpg
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                relay.release()

    return Handler


def _ack(result: Any) -> dict[str, Any]:
    if isinstance(result, dict):
        return {"ok": bool(result.get("accepted")), "error": result.get("error")}
    return {"ok": bool(result)}


class ConsoleHTTPServer(ThreadingHTTPServer):
    """HTTP server that refuses to share its port.

    ``HTTPServer`` sets SO_REUSEADDR, which on Windows lets a second console
    bind the same port silently (requests keep going to the first one).  Use
    an exclusive bind there so a busy port fails loudly at startup.
    """

    allow_reuse_address = sys.platform != "win32"
    daemon_threads = True

    def server_bind(self) -> None:
        if sys.platform == "win32" and hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def serve(host: str, port: int, console: Console) -> ThreadingHTTPServer:
    httpd = ConsoleHTTPServer((host, port), make_handler(console))
    httpd.daemon_threads = True
    threading.Thread(target=console.poll_state_forever, name="state-poll", daemon=True).start()
    return httpd


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Robot agent web console")
    ap.add_argument("--host", default="127.0.0.1", help="HTTP bind address (default 127.0.0.1)")
    ap.add_argument("--port", type=int, default=int(config._env("RA_CONSOLE_PORT", "8080")))
    ap.add_argument("--broker-host", default=None)
    ap.add_argument("--broker-port", type=int, default=None)
    ap.add_argument("--camera-host", default=None)
    ap.add_argument("--camera-port", type=int, default=None)
    args = ap.parse_args(argv)
    console = Console(args.broker_host, args.broker_port, args.camera_host, args.camera_port)
    httpd = serve(args.host, args.port, console)
    print(f"agent console: http://{args.host}:{httpd.server_port}/  "
          f"(broker {console.broker_host}:{console.broker_port}, camera {console.camera_host}:{console.camera_port})",
          flush=True)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        console.close()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
