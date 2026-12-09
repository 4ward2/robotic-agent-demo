"""DeepSeek chat for the workbench console.

The model talks to the arm through the same internals the UI uses (``ArmAgent``,
``MotionPlayer``, the arm and algorithm registries).  Two classes of tools:

* read-only / preview tools run immediately and are reported as ``chat_tool``;
* motion tools never run from the model: they emit ``chat_pending`` with a
  preview and wait for ``POST /api/chat/confirm`` from the operator.

Transport is the OpenAI-compatible chat completions API spoken over ``urllib``
(no extra dependency): a streaming SSE request, parsed chunk by chunk, with a
cancel flag checked between chunks.

Configuration (first hit wins, see :func:`chat_config`):

1. ``DEEPSEEK_API_KEY`` (the key in the environment always wins),
   ``RA_CHAT_BASE_URL``, ``RA_CHAT_MODEL``;
2. ``$RA_DATA_DIR/settings.json`` -> ``{"chat": {"base_url", "model", "api_key"}}``;
3. built-in defaults (:data:`DEFAULT_BASE_URL`, :data:`DEFAULT_MODEL`).

The API key is never returned by an endpoint, never logged, and never placed in
an event: :func:`_scrub` removes it from every error string as a last guard.
"""

from __future__ import annotations

import itertools
import json
import math
import os
import threading
import time
import urllib.error
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from robot_agent import config

# Verified against https://api-docs.deepseek.com/ on 2026-12-08 (see docs/chat.md).
DEFAULT_BASE_URL = "https://api.deepseek.com"
DEFAULT_MODEL = "deepseek-flash"
KNOWN_MODELS = ("deepseek-flash", "deepseek-v4-pro")

SETTINGS_SECTION = "chat"
MAX_TOOL_ROUNDS = 6
PENDING_TIMEOUT_S = 180.0
JOB_TIMEOUT_S = 300.0
MAX_SKILL_CHARS = 6000
MAX_DOC_CHARS = 6000
MAX_TOOL_CHARS = 6000
MAX_PENDING = 64


class ChatError(RuntimeError):
    """A chat turn failed (network, HTTP status, bad response)."""


class ChatCancelled(Exception):
    """The operator stopped the turn."""


class AlgoUnavailable(RuntimeError):
    """The algorithm registry package is not in this checkout."""


# -- configuration ---------------------------------------------------------------
@dataclass
class ChatConfig:
    base_url: str
    model: str
    api_key: str
    source: str  # "env" | "settings" | "none"

    @property
    def configured(self) -> bool:
        return bool(self.api_key)


def settings_path() -> Path:
    return config.data_dir() / "settings.json"


def read_settings() -> dict[str, Any]:
    try:
        data = json.loads(settings_path().read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def chat_settings() -> dict[str, Any]:
    """The ``chat`` section of ``settings.json`` (empty when unset)."""
    section = read_settings().get(SETTINGS_SECTION)
    return section if isinstance(section, dict) else {}


def _clean_url(value: str) -> str:
    url = str(value or "").strip().rstrip("/")
    return url or DEFAULT_BASE_URL


def chat_config() -> ChatConfig:
    """Effective chat configuration (env wins over ``settings.json``)."""
    saved = chat_settings()
    key = os.environ.get("DEEPSEEK_API_KEY", "").strip()
    source = "env"
    if not key:
        key = str(saved.get("api_key") or "").strip()
        source = "settings" if key else "none"
    base_url = (os.environ.get("RA_CHAT_BASE_URL", "").strip()
                or str(saved.get("base_url") or "").strip() or DEFAULT_BASE_URL)
    model = (os.environ.get("RA_CHAT_MODEL", "").strip()
             or str(saved.get("model") or "").strip() or DEFAULT_MODEL)
    return ChatConfig(base_url=_clean_url(base_url), model=model, api_key=key, source=source)


_UNSET: Any = object()


def save_settings(base_url: Any = None, model: Any = None, api_key: Any = _UNSET) -> dict[str, Any]:
    """Merge ``base_url`` / ``model`` / ``api_key`` into settings.json atomically.

    ``api_key=None`` leaves the stored key alone, ``api_key=""`` removes it.
    Returns the public view (never the key itself).
    """
    data = read_settings()
    section = dict(chat_settings())
    if base_url is not None:
        text = str(base_url).strip()
        if text:
            section["base_url"] = text.rstrip("/")
        else:
            section.pop("base_url", None)
    if model is not None:
        text = str(model).strip()
        if text:
            if any(ch.isspace() for ch in text):
                raise ValueError("model id must not contain spaces")
            section["model"] = text
        else:
            section.pop("model", None)
    if api_key is not _UNSET and api_key is not None:
        text = str(api_key).strip()
        if text:
            section["api_key"] = text
        else:
            section.pop("api_key", None)
    if section:
        data[SETTINGS_SECTION] = section
    else:
        data.pop(SETTINGS_SECTION, None)
    _write_settings(data)
    return public_settings()


def _write_settings(data: dict[str, Any]) -> None:
    path = settings_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    body = json.dumps(data, ensure_ascii=False, indent=2) + "\n"
    tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(body)
        handle.flush()
        os.fsync(handle.fileno())
    try:  # best effort: Windows ignores POSIX modes
        os.chmod(tmp, 0o600)
    except OSError:
        pass
    os.replace(tmp, path)
    try:
        os.chmod(path, 0o600)
    except OSError:
        pass


def public_settings() -> dict[str, Any]:
    """Settings as the UI may see them: ``has_key``, never the key."""
    cfg = chat_config()
    return {
        "base_url": cfg.base_url,
        "model": cfg.model,
        "has_key": cfg.configured,
        "source": cfg.source,
        "models": list(KNOWN_MODELS),
        "default_base_url": DEFAULT_BASE_URL,
        "default_model": DEFAULT_MODEL,
    }


def _scrub(text: Any, api_key: str = "") -> str:
    out = str(text or "")
    for secret in (api_key, os.environ.get("DEEPSEEK_API_KEY", "").strip()):
        if secret:
            out = out.replace(secret, "***")
    return out


def request_timeout() -> float:
    raw = os.environ.get("RA_CHAT_TIMEOUT", "").strip()
    try:
        value = float(raw) if raw else 90.0
    except ValueError:
        value = 90.0
    if not math.isfinite(value):
        value = 90.0
    return min(600.0, max(5.0, value))


def _completions_url(base_url: str) -> str:
    url = _clean_url(base_url)
    if url.endswith("/chat/completions"):
        return url
    return f"{url}/chat/completions"


def algo_registry():
    """A fresh :class:`AlgoRegistry`, or ``AlgoUnavailable`` if task A is absent."""
    try:
        from robot_agent.algos import AlgoRegistry  # noqa: PLC0415 - optional package
    except ImportError as exc:
        raise AlgoUnavailable(
            "the algorithm registry (robot_agent.algos) is not installed in this checkout"
        ) from exc
    return AlgoRegistry()


def _number(value: Any, default: float, lo: float, hi: float) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return min(hi, max(lo, number)) if math.isfinite(number) else default


# -- tool schemas ----------------------------------------------------------------
def _tool(name: str, description: str, properties: dict[str, Any] | None = None,
          required: list[str] | None = None) -> dict[str, Any]:
    return {
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": {"type": "object", "properties": properties or {},
                           "required": list(required or [])},
        },
    }


TOOL_SCHEMAS: list[dict[str, Any]] = [
    _tool("robot_state",
          "Read the live state of the connected arm: joint angles in degrees, link7 position in mm, "
          "enabled/estopped/fault flags, gripper opening, broker address, the active job and any taught "
          "point count. Always call this before proposing a motion."),
    _tool("arm_skills",
          "List the installed robot-arm skill packages (id, name, vendor, joint count, enabled). "
          "Use the ids with arm_load_skill."),
    _tool("arm_load_skill",
          "Load the operating guide (SKILL.md) of one arm skill. Call this before the first motion of a "
          "session so you follow that arm's limits, home pose and safety rules.",
          {"id": {"type": "string", "description": "Arm skill id from arm_skills, e.g. nero or piper."}},
          ["id"]),
    _tool("algo_list",
          "List the model/algorithm packages installed in the workbench with their kind, readiness status "
          "and whether they are enabled."),
    _tool("algo_doc",
          "Read the documentation (SKILL.md) of one algorithm package. Call algo_list first for the ids.",
          {"id": {"type": "string", "description": "Algorithm package id from algo_list."}}, ["id"]),
    _tool("motions_list",
          "List the recorded motions in the motion library: name, arm robot, joint count, duration and "
          "peak speed. Use these names with play_preview / play_execute."),
    _tool("points_list",
          "List the taught point names on this arm. Only these names work for go-to instructions and "
          "goto blocks; never invent a name."),
    _tool("say_preview",
          "Plan one natural-language arm instruction (e.g. 向上 2 厘米 / up 2 cm / 左转 3 度 / go to pick) "
          "and return the joint target without moving the arm. Run this before say_execute.",
          {"instruction": {"type": "string", "description": "The instruction, Chinese or English."},
           "speed_percent": {"type": "integer", "minimum": 1, "maximum": 30,
                             "description": "Joint speed in percent of the maximum (default 10)."}},
          ["instruction"]),
    _tool("play_preview",
          "Preview a recorded motion on the live arm: play time, approach distance, joint-limit problems. "
          "Run this before play_execute.",
          {"name": {"type": "string", "description": "Motion name from motions_list."},
           "speed": {"type": "number", "minimum": 0.1, "maximum": 1.5,
                     "description": "Time scale, 0.5 = half speed (default 0.5)."}},
          ["name"]),
    _tool("blocks_validate",
          "Validate a block program {version: 1, blocks: [...]} and report the worst-case block budget. "
          "Always validate before blocks_execute.",
          {"program": {"type": "object", "description": "The block program JSON."}}, ["program"]),
    _tool("blocks_simulate",
          "Run a block program in an offline kinematic scene; moves a virtual arm only. A scene is required.",
          {"program": {"type": "object", "description": "The block program JSON."},
           "scene": {"type": "object", "description": "The scene JSON used by the offline simulator."}},
          ["program"]),
    _tool("say_execute",
          "Ask the operator to execute one natural-language instruction. This does not run immediately: it "
          "queues an action that the operator must approve, and the preview shows the planned joint target.",
          {"instruction": {"type": "string", "description": "The instruction, Chinese or English."},
           "speed_percent": {"type": "integer", "minimum": 1, "maximum": 30,
                             "description": "Joint speed in percent of the maximum (default 10)."}},
          ["instruction"]),
    _tool("play_execute",
          "Ask the operator to play a recorded motion. Queues an action for approval; the preview runs first.",
          {"name": {"type": "string", "description": "Motion name from motions_list."},
           "speed": {"type": "number", "minimum": 0.1, "maximum": 1.5,
                     "description": "Time scale, 0.5 = half speed (default 0.5)."}},
          ["name"]),
    _tool("blocks_execute",
          "Ask the operator to execute a block program on the real arm. Queues an action for approval and "
          "validates the program first.",
          {"program": {"type": "object", "description": "The block program JSON."}}, ["program"]),
    _tool("home",
          "Ask the operator to send the arm to its broker home pose. Queues an action for approval."),
    _tool("gripper",
          "Ask the operator to set the gripper opening. Queues an action for approval.",
          {"width_m": {"type": "number", "minimum": 0.0, "maximum": 0.1,
                       "description": "Opening in metres (0.0 closed .. 0.1 fully open)."},
           "force_n": {"type": "number", "minimum": 0.1, "maximum": 3.0,
                       "description": "Grip force in newtons (default 1.0)."}}),
]

READ_TOOLS = frozenset({
    "robot_state", "arm_skills", "arm_load_skill", "algo_list", "algo_doc",
    "motions_list", "points_list", "say_preview", "play_preview",
    "blocks_validate", "blocks_simulate",
})
ACTION_TOOLS = frozenset({"say_execute", "play_execute", "blocks_execute", "home", "gripper"})

SYSTEM_PROMPT = """\
You are the operator assistant inside a robot-arm workbench console. The console can drive an AgileX NERO
(7-DoF) or a Piper (6-DoF) arm through an arm broker; the operator supervises every move.

How to work:
- Answer in the user's language: Chinese when the user writes Chinese, English otherwise. Be short and practical.
- Before proposing any motion call robot_state for the live joints, then arm_skills and arm_load_skill(id) to
  load the operating guide of the connected arm. Follow that guide's limits and safety rules.
- Use points_list for taught point names; never invent one. Use motions_list before referencing a motion.
- Motion never runs from your side. say_execute, play_execute, blocks_execute, home and gripper only queue an
  action that the operator must approve in the console; the tool result tells you whether it ran.
- Never claim that the arm moved or that a job finished unless a tool result confirms it. If an action was
  declined or stopped, say so plainly and propose the next step.
- Prefer previews (say_preview, play_preview, blocks_validate) and describe the planned target, speed and the
  expected joint changes before asking the operator to execute.
- You cannot see the camera: no images are available to you, and there is no vision tool.
- Units: mm / cm for positions, degrees for joints, percent (1-30) for say speed, a time scale for play.
- On a tool error, report the message and suggest one concrete fix; do not retry blindly.
"""


# -- sessions and pending actions ---------------------------------------------------
@dataclass
class Pending:
    id: str
    session: str
    turn: int
    tool: str
    args: dict[str, Any]
    preview: Any
    interactive: bool
    event: threading.Event = field(default_factory=threading.Event)
    approved: bool = False
    declined_reason: str = ""


@dataclass
class Session:
    id: str
    messages: list[dict[str, Any]] = field(default_factory=list)
    history: list[dict[str, Any]] = field(default_factory=list)
    turn: int = 0
    cancel: threading.Event = field(default_factory=threading.Event)
    running: int = 0
    notice_sent: bool = False


class ChatEngine:
    """Turns, tools, pending confirmations and history for one console."""

    def __init__(self, console) -> None:
        self.console = console
        self.bus = console.bus
        self._lock = threading.RLock()
        self.sessions: dict[str, Session] = {}
        self.pending: dict[str, Pending] = {}
        self._session_ids = itertools.count(1)
        self._action_ids = itertools.count(1)

    # -- plumbing ------------------------------------------------------------
    def _emit(self, kind: str, session: Session, turn: int, **fields: Any) -> dict[str, Any]:
        event = {"type": kind, "session": session.id, "turn": turn, **fields}
        self.bus.publish(event)
        return event

    def _log(self, level: str, text: str) -> None:
        self.console.log(level, "chat", text)

    def session(self, session_id: str | None = None) -> Session:
        with self._lock:
            if session_id:
                existing = self.sessions.get(session_id)
                if existing is not None:
                    return existing
                created = Session(id=str(session_id))
            else:
                created = Session(id=f"chat-{next(self._session_ids)}")
            self.sessions[created.id] = created
            return created

    def _record(self, session: Session, role: str, text: str, **extra: Any) -> None:
        entry = {"role": role, "text": text, "ts": round(time.time(), 3), **extra}
        session.history.append(entry)

    # -- public API ----------------------------------------------------------
    def start(self, message: Any, session_id: str | None = None) -> dict[str, Any]:
        text = str(message or "").strip()
        if not text:
            raise ValueError("message is empty")
        cfg = chat_config()
        session = self.session(session_id)
        with self._lock:
            session.turn += 1
            turn = session.turn
            session.cancel = threading.Event()
            session.running += 1
            cancel = session.cancel
        self._record(session, "user", text)
        self._log("info", f"session {session.id} turn {turn}: {text[:120]}")
        thread = threading.Thread(target=self._run_turn, args=(session, turn, text, cfg, cancel),
                                  name=f"chat-{session.id}-{turn}", daemon=True)
        thread.start()
        return {"session": session.id, "turn": turn, "configured": cfg.configured}

    def confirm(self, action_id: Any, approve: Any) -> dict[str, Any]:
        action_id = str(action_id or "").strip()
        with self._lock:
            pending = self.pending.get(action_id)
            if pending is None:
                raise KeyError(f"unknown chat action {action_id!r}")
            if pending.event.is_set():
                raise ValueError(f"chat action {action_id} was already answered")
            pending.approved = bool(approve)
            pending.declined_reason = "" if approve else "declined by the operator"
            pending.event.set()
            interactive = pending.interactive
            session = self.sessions.get(pending.session) or Session(id=pending.session)
        if not interactive:
            if pending.approved:
                self._log("info", f"action {action_id} ({pending.tool}) approved; running in the background")
                threading.Thread(target=self._run_detached, args=(session, pending),
                                 name=f"chat-action-{action_id}", daemon=True).start()
            else:
                self._log("info", f"action {action_id} ({pending.tool}) declined by the operator")
                self._forget(pending)
        return {"ok": True, "action": action_id, "approved": pending.approved,
                "tool": pending.tool, "executed": bool(pending.approved and not interactive)}

    def stop(self, session_id: Any) -> dict[str, Any]:
        session_id = str(session_id or "").strip()
        with self._lock:
            session = self.sessions.get(session_id)
            if session is None:
                raise KeyError(f"unknown chat session {session_id!r}")
            session.cancel.set()
            for pending in list(self.pending.values()):
                if pending.session == session_id and not pending.event.is_set():
                    pending.approved = False
                    pending.declined_reason = "stopped by the operator"
                    pending.event.set()
        self._log("info", f"session {session_id} stop requested")
        return {"ok": True, "session": session_id}

    def history(self, session_id: Any) -> dict[str, Any]:
        session_id = str(session_id or "").strip()
        with self._lock:
            session = self.sessions.get(session_id)
            if session is None:
                raise KeyError(f"unknown chat session {session_id!r}")
            pending = self.pending_for(session.id)
            return {"session": session.id, "turn": session.turn,
                    "running": session.running > 0,
                    "messages": list(session.history),
                    "history": list(session.history),
                    "pending": pending}

    def pending_for(self, session_id: str | None = None) -> list[dict[str, Any]]:
        with self._lock:
            items = [p for p in self.pending.values()
                     if not p.event.is_set() and (session_id is None or p.session == session_id)]
            return [{"id": p.id, "session": p.session, "turn": p.turn, "tool": p.tool,
                     "args": p.args, "preview": p.preview} for p in items]

    def close(self) -> None:
        with self._lock:
            sessions = list(self.sessions.values())
            for pending in self.pending.values():
                pending.approved = False
                pending.declined_reason = "console is shutting down"
                pending.event.set()
        for session in sessions:
            session.cancel.set()

    # -- one turn ------------------------------------------------------------
    def _run_turn(self, session: Session, turn: int, text: str, cfg: ChatConfig,
                  cancel: threading.Event) -> None:
        try:
            if cfg.configured:
                self._llm_turn(session, turn, text, cfg, cancel)
            else:
                self._rule_turn(session, turn, text)
        except ChatCancelled:
            self._emit("chat_done", session, turn, stopped=True)
            self._log("info", f"session {session.id} turn {turn} stopped")
        except Exception as exc:  # noqa: BLE001 - report, never crash the thread
            error = _scrub(f"{type(exc).__name__}: {exc}" if str(exc) else type(exc).__name__,
                           cfg.api_key)
            self._emit("chat_error", session, turn, error=error)
            self._log("error", f"session {session.id} turn {turn} failed: {error}")
        finally:
            with self._lock:
                session.running = max(0, session.running - 1)

    def _llm_turn(self, session: Session, turn: int, text: str, cfg: ChatConfig,
                  cancel: threading.Event) -> None:
        session.messages.append({"role": "user", "content": text})
        for _round in range(MAX_TOOL_ROUNDS):
            if cancel.is_set():
                raise ChatCancelled()
            reply, reasoning, calls = self._stream_completion(cfg, session, turn, cancel)
            assistant: dict[str, Any] = {"role": "assistant", "content": reply}
            if reasoning:
                assistant["reasoning_content"] = reasoning
            if calls:
                assistant["tool_calls"] = calls
            session.messages.append(assistant)
            if reply:
                self._record(session, "assistant", reply)
            if not calls:
                self._emit("chat_done", session, turn)
                return
            for call in calls:
                if cancel.is_set():
                    raise ChatCancelled()
                content = self._dispatch(session, turn, call, cancel)
                session.messages.append({"role": "tool", "tool_call_id": call["id"],
                                         "content": content})
        note = ("工具调用轮数已达上限，先停在这里。 / Stopped: too many tool rounds in one turn.")
        self._emit("chat_delta", session, turn, text=note)
        self._record(session, "assistant", note)
        self._emit("chat_done", session, turn)

    # -- streaming -----------------------------------------------------------
    def _stream_completion(self, cfg: ChatConfig, session: Session, turn: int,
                           cancel: threading.Event) -> tuple[str, str, list[dict[str, Any]]]:
        body = {
            "model": cfg.model,
            "messages": [{"role": "system", "content": SYSTEM_PROMPT}] + session.messages,
            "tools": TOOL_SCHEMAS,
            "tool_choice": "auto",
            "stream": True,
            "thinking": {"type": "disabled"},  # fast answers; no reasoning_content to replay
        }
        request = urllib.request.Request(
            _completions_url(cfg.base_url),
            data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
            headers={
                "Content-Type": "application/json",
                "Accept": "text/event-stream",
                "Authorization": f"Bearer {cfg.api_key}",
            },
            method="POST",
        )
        text_parts: list[str] = []
        reasoning_parts: list[str] = []
        slots: dict[int, dict[str, Any]] = {}
        try:
            with urllib.request.urlopen(request, timeout=request_timeout()) as response:
                for raw in response:
                    if cancel.is_set():
                        raise ChatCancelled()
                    line = raw.decode("utf-8", "replace").strip()
                    if not line or line.startswith(":"):
                        continue
                    if not line.startswith("data:"):
                        continue
                    payload = line[len("data:"):].strip()
                    if payload == "[DONE]":
                        break
                    try:
                        chunk = json.loads(payload)
                    except json.JSONDecodeError:
                        continue
                    if not isinstance(chunk, dict):
                        continue
                    if chunk.get("error"):
                        raise ChatError(_scrub(str(chunk["error"]), cfg.api_key))
                    for choice in chunk.get("choices") or []:
                        if not isinstance(choice, dict):
                            continue
                        delta = choice.get("delta") or {}
                        piece = delta.get("content")
                        if isinstance(piece, str) and piece:
                            text_parts.append(piece)
                            self._emit("chat_delta", session, turn, text=piece)
                        thought = delta.get("reasoning_content")
                        if isinstance(thought, str) and thought:
                            reasoning_parts.append(thought)
                        for part in delta.get("tool_calls") or []:
                            if not isinstance(part, dict):
                                continue
                            try:
                                index = int(part.get("index") or 0)
                            except (TypeError, ValueError):
                                index = 0
                            slot = slots.setdefault(index, {"id": "", "name": "", "arguments": ""})
                            if part.get("id"):
                                slot["id"] = str(part["id"])
                            function = part.get("function") or {}
                            if function.get("name"):
                                slot["name"] = str(function["name"])
                            if isinstance(function.get("arguments"), str):
                                slot["arguments"] += function["arguments"]
        except ChatCancelled:
            raise
        except urllib.error.HTTPError as exc:
            detail = ""
            try:
                raw_body = exc.read(4000).decode("utf-8", "replace")
                try:
                    parsed = json.loads(raw_body)
                    detail = str((parsed.get("error") or {}).get("message") or raw_body)
                except (ValueError, AttributeError):
                    detail = raw_body
            except Exception:  # noqa: BLE001 - the body is optional
                detail = ""
            raise ChatError(_scrub(f"DeepSeek returned HTTP {exc.code}: {detail}".strip(),
                                   cfg.api_key)) from exc
        except (urllib.error.URLError, OSError, TimeoutError) as exc:
            raise ChatError(_scrub(f"cannot reach {cfg.base_url}: {exc}", cfg.api_key)) from exc

        calls: list[dict[str, Any]] = []
        for index in sorted(slots):
            slot = slots[index]
            if not slot["name"]:
                continue
            calls.append({
                "id": slot["id"] or f"call_{session.id}_{turn}_{index}",
                "type": "function",
                "function": {"name": slot["name"], "arguments": slot["arguments"] or "{}"},
            })
        return "".join(text_parts), "".join(reasoning_parts), calls

    # -- tool dispatch -------------------------------------------------------
    def _dispatch(self, session: Session, turn: int, call: dict[str, Any],
                  cancel: threading.Event) -> str:
        name = str((call.get("function") or {}).get("name") or "")
        raw = (call.get("function") or {}).get("arguments") or "{}"
        try:
            args = json.loads(raw) if isinstance(raw, str) else dict(raw or {})
        except (json.JSONDecodeError, TypeError, ValueError):
            args = {}
        if not isinstance(args, dict):
            args = {}
        if name in ACTION_TOOLS:
            return self._queue_action(session, turn, call, name, args, cancel)
        try:
            result = self._read_tool(name, args)
        except ChatCancelled:
            raise
        except Exception as exc:  # noqa: BLE001 - the model gets the message
            result = {"ok": False, "error": _scrub(f"{type(exc).__name__}: {exc}")}
        ok = not (isinstance(result, dict) and result.get("ok") is False)
        self._emit("chat_tool", session, turn,
                   call={"id": call["id"], "name": name, "args": args}, result=result)
        self._record(session, "tool", _tool_summary(name, result), name=name, call=call["id"])
        self._log("info", f"tool {name} -> {'ok' if ok else 'error'}")
        return _tool_content(result)

    # -- read-only tools -----------------------------------------------------
    def _read_tool(self, name: str, args: dict[str, Any]) -> Any:
        if name == "robot_state":
            return self._robot_state()
        if name == "arm_skills":
            registry = self.console.arm_registry()
            rows = []
            for entry in registry.list():
                row = {key: entry.get(key) for key in
                       ("id", "name", "vendor", "joints", "model", "enabled", "source")}
                if entry.get("error"):
                    row["error"] = entry["error"]
                rows.append(row)
            return {"arms": rows, "enabled": registry.enabled_ids()}
        if name == "arm_load_skill":
            skill_id = str(args.get("id") or "").strip()
            if not skill_id:
                raise ValueError("id is required; call arm_skills for the ids")
            text = self.console.arm_registry().skill_text(skill_id)
            return {"id": skill_id, "skill": _clip(text, MAX_SKILL_CHARS)}
        if name == "algo_list":
            registry = algo_registry()
            rows = []
            for entry in registry.list():
                rows.append({key: entry.get(key) for key in
                             ("id", "name", "kind", "vendor", "version", "status",
                              "status_detail", "enabled", "source")})
            return {"algos": rows, "enabled": registry.enabled_ids()}
        if name == "algo_doc":
            algo_id = str(args.get("id") or "").strip()
            if not algo_id:
                raise ValueError("id is required; call algo_list for the ids")
            return {"id": algo_id, "doc": _clip(algo_registry().doc_text(algo_id), MAX_DOC_CHARS)}
        if name == "motions_list":
            from robot_agent.agent import motions

            rows = []
            for motion in motions.list_motions():
                if motion.get("error"):
                    rows.append({"name": motion.get("name"), "error": motion["error"]})
                    continue
                rows.append({key: motion.get(key) for key in
                             ("name", "robot", "joint_count", "duration_s", "description",
                              "has_gripper", "peak_speed_deg_s", "source")})
            return {"motions": rows}
        if name == "points_list":
            return {"points": self.console.agent().points()}
        if name == "say_preview":
            return self._say_preview(args.get("instruction"), args.get("speed_percent"))
        if name == "play_preview":
            return self._play_preview(args.get("name"), args.get("speed"))
        if name == "blocks_validate":
            program = args.get("program")
            if not isinstance(program, dict):
                raise ValueError("program must be a block program object")
            return self.console.agent().run_blocks(program, mode="validate")
        if name == "blocks_simulate":
            program = args.get("program")
            scene = args.get("scene")
            if not isinstance(program, dict):
                raise ValueError("program must be a block program object")
            if not isinstance(scene, dict):
                raise ValueError("blocks_simulate needs a scene object (offline simulator)")
            result = self.console.agent().run_blocks(program, mode="simulate", scene=scene)
            if isinstance(result.get("events"), list) and len(result["events"]) > 20:
                result["events"] = result["events"][-20:]
            return result
        raise ValueError(f"unknown tool {name!r}")

    def _robot_state(self) -> dict[str, Any]:
        state = dict(self.console.last_state or {})
        state.pop("type", None)
        job = dict(self.console.job) if self.console.job else None
        if job is not None:
            job.pop("result", None)
        return {"state": state, "job": job, "broker": f"{self.console.broker_host}:{self.console.broker_port}"}

    def _say_preview(self, instruction: Any, speed_percent: Any) -> dict[str, Any]:
        text = str(instruction or "").strip()
        if not text:
            raise ValueError("instruction is empty")
        speed = _number(speed_percent, 10, 1, 30)
        return self.console.agent().say(text, execute=False, speed=speed)

    def _play_preview(self, name: Any, speed: Any) -> dict[str, Any]:
        from robot_agent.agent import motions

        motion_name = str(name or "").strip()
        if not motion_name:
            raise ValueError("name is required; call motions_list first")
        motion = motions.load_motion(motion_name)
        scale = _number(speed, 0.5, 0.1, motions.MAX_SPEED_SCALE)
        player = motions.MotionPlayer(self.console.transport("playback", "console-chat"))
        return player.preview(motion, scale)

    # -- actions that need confirmation --------------------------------------
    def _action_preview(self, name: str, args: dict[str, Any]) -> Any:
        if name == "say_execute":
            return self._say_preview(args.get("instruction"), args.get("speed_percent"))
        if name == "play_execute":
            return self._play_preview(args.get("name"), args.get("speed"))
        if name == "blocks_execute":
            program = args.get("program")
            if not isinstance(program, dict):
                raise ValueError("program must be a block program object")
            return self.console.agent().run_blocks(program, mode="validate")
        if name == "home":
            state = self.console.last_state or {}
            return {"tool": "home", "q_deg": state.get("q_deg"),
                    "note": "send the arm to the broker home pose"}
        if name == "gripper":
            width = _number(args.get("width_m"), 0.05, 0.0, 0.1)
            force = _number(args.get("force_n"), 1.0, 0.1, 3.0)
            state = self.console.last_state or {}
            return {"tool": "gripper", "width_m": width, "force_n": force,
                    "current": state.get("gripper")}
        raise ValueError(f"unknown action {name!r}")

    def _queue_action(self, session: Session, turn: int, call: dict[str, Any], name: str,
                      args: dict[str, Any], cancel: threading.Event) -> str:
        try:
            preview = self._action_preview(name, args)
        except Exception as exc:  # noqa: BLE001 - the model gets the message
            result = {"ok": False, "error": _scrub(f"{type(exc).__name__}: {exc}")}
            self._emit("chat_tool", session, turn,
                       call={"id": call["id"], "name": name, "args": args}, result=result)
            return _tool_content(result)
        pending = self._register(session, turn, name, args, preview, interactive=True)
        self._emit("chat_pending", session, turn,
                   action={"id": pending.id, "tool": name, "args": args, "preview": preview})
        self._log("info", f"pending {pending.id}: {name} (awaiting confirmation)")
        deadline = time.monotonic() + PENDING_TIMEOUT_S
        while not pending.event.is_set():
            if cancel.is_set():
                pending.approved = False
                pending.declined_reason = "stopped by the operator"
                pending.event.set()
            elif time.monotonic() > deadline:
                pending.approved = False
                pending.declined_reason = "timed out waiting for confirmation"
                pending.event.set()
            else:
                time.sleep(0.05)
        if cancel.is_set():
            self._forget(pending)
            raise ChatCancelled()
        if not pending.approved:
            reason = pending.declined_reason or "declined"
            self._log("info", f"action {pending.id} not run: {reason}")
            result = {"ok": False, "approved": False, "executed": False,
                      "error": f"the operator did not approve the action ({reason})"}
            self._emit("chat_tool", session, turn,
                       call={"id": pending.id, "name": name, "args": args}, result=result)
            self._forget(pending)
            return _tool_content(result)
        result = self._execute(pending, session)
        self._emit("chat_tool", session, turn,
                   call={"id": pending.id, "name": name, "args": args}, result=result)
        self._record(session, "tool", _tool_summary(name, result), name=name, call=pending.id)
        self._forget(pending)
        return _tool_content(result)

    def _register(self, session: Session, turn: int, name: str, args: dict[str, Any],
                  preview: Any, interactive: bool) -> Pending:
        with self._lock:
            pending = Pending(id=f"act-{next(self._action_ids)}", session=session.id, turn=turn,
                              tool=name, args=args, preview=preview, interactive=interactive)
            self.pending[pending.id] = pending
            while len(self.pending) > MAX_PENDING:  # drop the oldest answered one
                for key in list(self.pending):
                    if self.pending[key].event.is_set():
                        del self.pending[key]
                        break
                else:
                    break
            return pending

    def _forget(self, pending: Pending) -> None:
        with self._lock:
            self.pending.pop(pending.id, None)

    def _execute(self, pending: Pending, session: Session) -> dict[str, Any]:
        console = self.console
        args = pending.args
        tool = pending.tool
        self._log("info", f"action {pending.id} approved: {tool}")
        if tool == "say_execute":
            text = str(args.get("instruction") or "").strip()
            speed = _number(args.get("speed_percent"), 10, 1, 30)
            return self._run_job("say", text,
                                 lambda emit, _stop: console.agent(emit).say(text, execute=True, speed=speed),
                                 session)
        if tool == "play_execute":
            from robot_agent.agent import motions

            motion = motions.load_motion(str(args.get("name") or ""))
            speed = _number(args.get("speed"), 0.5, 0.1, motions.MAX_SPEED_SCALE)
            return self._run_job("play", motion.name, lambda emit, stop: motions.MotionPlayer(
                console.transport("playback", "console-play"), emit).play(
                motion, speed=speed, execute=True, stop_event=stop), session)
        if tool == "blocks_execute":
            program = args.get("program")
            return self._run_job("blocks", "chat-program", lambda emit, _stop: console.agent(emit).run_blocks(
                program, mode="execute"), session)
        if tool == "home":
            return self._run_job("home", "home", lambda _emit, _stop: _ack(console.transport().home()),
                                 session)
        if tool == "gripper":
            width = _number(args.get("width_m"), 0.05, 0.0, 0.1)
            force = _number(args.get("force_n"), 1.0, 0.1, 3.0)
            return self._run_job("gripper", f"gripper {width:.3f} m",
                                 lambda _emit, _stop: _ack(console.transport().gripper(width, force)),
                                 session)
        return {"ok": False, "error": f"unknown action {tool!r}"}

    def _run_detached(self, session: Session, pending: Pending) -> None:
        """Run an approved action whose turn already ended (rule-parser fallback)."""
        try:
            result = self._execute(pending, session)
        except Exception as exc:  # noqa: BLE001
            result = {"ok": False, "error": _scrub(f"{type(exc).__name__}: {exc}")}
        self._emit("chat_tool", session, pending.turn,
                   call={"id": pending.id, "name": pending.tool, "args": pending.args}, result=result)
        self._record(session, "tool", _tool_summary(pending.tool, result),
                     name=pending.tool, call=pending.id)
        self._forget(pending)

    def _run_job(self, kind: str, label: str,
                 fn: Callable[[Callable[[dict], None], threading.Event], dict],
                 session: Session) -> dict[str, Any]:
        try:
            started = self.console.start_job(kind, label, fn)
        except RuntimeError as exc:
            return {"ok": False, "error": str(exc)}
        job_id = started.get("job")
        deadline = time.monotonic() + JOB_TIMEOUT_S
        while time.monotonic() < deadline:
            job = self.console.job
            if job and job.get("id") == job_id and not job.get("running"):
                result = job.get("result")
                if isinstance(result, dict):
                    return {"job": job_id, **result}
                return {"job": job_id, "result": result}
            if session.cancel.is_set():
                self.console.stop_job()
            time.sleep(0.05)
        return {"job": job_id, "ok": False, "error": "the job did not finish within the chat timeout"}

    # -- rule-parser fallback (no API key) -----------------------------------
    def _rule_turn(self, session: Session, turn: int, text: str) -> None:
        from robot_agent.agent import semantic

        note = ""
        if not session.notice_sent:
            note = ("提示：尚未配置 DeepSeek，当前使用规则解析器。在设置（齿轮）中填入 API Key 即可启用对话。"
                    " / Note: DeepSeek is not configured, so the rule parser answers. Add an API key in "
                    "the settings gear to enable the assistant.")
            session.notice_sent = True
        motion_actions = {"translate", "turn", "upright", "goto", "joints"}
        try:
            intent = semantic.parse(text)
        except ValueError:
            intent = None
        if intent is not None and intent.action in motion_actions:
            try:
                preview = self._say_preview(text, 10)
            except Exception as exc:  # noqa: BLE001
                reply = (f"无法规划这个动作：{exc} / Cannot plan that motion: {exc}")
                self._finish_rule_turn(session, turn, note, reply)
                return
            pending = self._register(session, turn, "say_execute",
                                     {"instruction": text, "speed_percent": 10}, preview,
                                     interactive=False)
            reply = ("已按规则生成动作预览，确认后执行。 / Preview ready - approve it to move the arm.")
            self._finish_rule_turn(session, turn, note, reply, pending=pending)
            return
        if intent is not None and intent.action in ("status", "list"):
            name = "robot_state" if intent.action == "status" else "points_list"
            result = self._read_tool(name, {})
            self._emit("chat_tool", session, turn,
                       call={"id": f"rule_{turn}_{name}", "name": name, "args": {}}, result=result)
            reply = _rule_summary(intent.action, result)
            self._finish_rule_turn(session, turn, note, reply)
            return
        if intent is not None and intent.action in ("teach", "update"):
            # teaching only records the current pose; nothing moves
            try:
                result = self.console.agent().say(text, execute=False)
            except Exception as exc:  # noqa: BLE001
                result = {"ok": False, "error": str(exc)}
            self._emit("chat_tool", session, turn,
                       call={"id": f"rule_{turn}_teach", "name": "say", "args": {"instruction": text}},
                       result=result)
            reply = _rule_summary(intent.action, result)
            self._finish_rule_turn(session, turn, note, reply)
            return
        reply = ("我可以做的例子 / Example commands:\n"
                 "- 向上 2 厘米 / up 2 cm\n"
                 "- 左转 3 度 / turn left 3 deg\n"
                 "- 回到取料位 / go to pick\n"
                 "- 点位列表 / list points\n"
                 "- 状态 / status\n"
                 "接入 DeepSeek 后可以用自然语言对话。 / Configure DeepSeek in the settings gear for "
                 "free-form chat.")
        self._finish_rule_turn(session, turn, note, reply)

    def _finish_rule_turn(self, session: Session, turn: int, note: str, reply: str,
                          pending: Pending | None = None) -> None:
        if note:
            self._emit("chat_delta", session, turn, text=note)
        self._emit("chat_delta", session, turn, text=reply)
        self._record(session, "assistant", f"{note}\n\n{reply}".strip() if note else reply)
        if pending is not None:
            self._emit("chat_pending", session, turn,
                       action={"id": pending.id, "tool": pending.tool, "args": pending.args,
                               "preview": pending.preview})
            self._log("info", f"pending {pending.id}: {pending.tool} (rule parser, awaiting confirmation)")
        self._emit("chat_done", session, turn)


# -- helpers ---------------------------------------------------------------------
def _clip(text: Any, limit: int) -> str:
    value = str(text or "")
    return value if len(value) <= limit else value[:limit] + f"\n... ({len(value) - limit} more characters)"


def _tool_content(result: Any) -> str:
    try:
        body = json.dumps(result, ensure_ascii=False, default=str)
    except (TypeError, ValueError):
        body = str(result)
    return _clip(body, MAX_TOOL_CHARS)


def _tool_summary(name: str, result: Any) -> str:
    if isinstance(result, dict):
        if result.get("ok") is False:
            return f"{name}: {result.get('error') or 'failed'}"
        for key in ("message", "error", "valid", "ok", "executed"):
            if key in result:
                return f"{name}: {result[key]}"
    return f"{name}: ok"


def _rule_summary(action: str, result: Any) -> str:
    if not isinstance(result, dict):
        return "完成 / done"
    if result.get("ok") is False:
        return f"未完成 / not done: {result.get('error') or 'error'}"
    if action == "status":
        state = result.get("state") or result
        joints = state.get("q_deg") or state.get("joints_deg") or []
        text = ", ".join(f"J{i}={q:.1f}" for i, q in enumerate(joints, start=1))
        return f"当前状态 / Current state: {text or 'unknown'}"
    if isinstance(result.get("points"), list):
        points = result["points"]
        return "已示教点位 / Taught points: " + (", ".join(points) if points else "none")
    if result.get("saved"):
        return f"已保存点位 / Saved point: {result['saved']}"
    return "完成 / done"


def _ack(result: Any) -> dict[str, Any]:
    if isinstance(result, dict):
        return {"ok": bool(result.get("accepted")), "error": result.get("error")}
    return {"ok": bool(result)}
