"""Chat backend: streaming, tools, confirmation, cancellation, fallback.

No network: an in-process OpenAI-compatible endpoint replays canned SSE
scripts, so the whole DeepSeek path runs against the real console HTTP surface
and the real simulator arm.
"""

from __future__ import annotations

import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from robot_agent.arm.base import NERO
from robot_agent.arm.sim import SimArm
from robot_agent.broker.armd import ArmDaemon
from robot_agent.broker.server import NeroBroker
from robot_agent.console import chat as chat_mod
from robot_agent.console.server import Console, serve

from test_console import connected_state, json_request

SECRET = "sk-test-0123456789abcdef-SECRET"
MODEL = "deepseek-flash"


# -- fake OpenAI-compatible endpoint ---------------------------------------------
def delta(text):
    return {"choices": [{"index": 0, "delta": {"content": text}, "finish_reason": None}]}


def tool_delta(index, *, call_id=None, name=None, arguments=None):
    part = {"index": index}
    if call_id:
        part["id"] = call_id
        part["type"] = "function"
    function = {}
    if name:
        function["name"] = name
    if arguments is not None:
        function["arguments"] = arguments
    if function:
        part["function"] = function
    return {"choices": [{"index": 0, "delta": {"tool_calls": [part]}, "finish_reason": None}]}


def finish(reason="stop"):
    return {"choices": [{"index": 0, "delta": {}, "finish_reason": reason}]}


def pause(seconds):
    return {"__sleep": seconds}


class FakeDeepSeek:
    """Replays queued SSE scripts, one per request; records every request."""

    def __init__(self) -> None:
        self.scripts: list[list] = []
        self.requests: list[dict] = []
        self.lock = threading.Lock()
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
        self.httpd.daemon_threads = True
        self.thread = threading.Thread(target=self.httpd.serve_forever, name="fake-deepseek",
                                       daemon=True)

    @property
    def base_url(self) -> str:
        return f"http://127.0.0.1:{self.httpd.server_port}"

    def queue(self, *chunks) -> None:
        self.scripts.append(list(chunks))

    def start(self) -> "FakeDeepSeek":
        self.thread.start()
        return self

    def close(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(timeout=5)

    def _handler(self):
        fake = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *_args):
                pass

            def do_POST(self):  # noqa: N802
                length = int(self.headers.get("Content-Length") or 0)
                raw = self.rfile.read(length)
                try:
                    body = json.loads(raw.decode("utf-8") or "{}")
                except ValueError:
                    body = {}
                with fake.lock:
                    fake.requests.append({"path": self.path, "headers": dict(self.headers),
                                          "body": body})
                    script = fake.scripts.pop(0) if fake.scripts else [delta("(no script)"), finish()]
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                try:
                    for chunk in script:
                        if isinstance(chunk, dict) and "__sleep" in chunk:
                            time.sleep(float(chunk["__sleep"]))
                            continue
                        self.wfile.write(b"data: " + json.dumps(chunk, ensure_ascii=False).encode() + b"\n\n")
                        self.wfile.flush()
                        time.sleep(0.004)
                    self.wfile.write(b"data: [DONE]\n\n")
                    self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass

        return Handler


# -- console fixture ---------------------------------------------------------------
@pytest.fixture()
def console(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    monkeypatch.delenv("DEEPSEEK_API_KEY", raising=False)
    monkeypatch.delenv("RA_CHAT_BASE_URL", raising=False)
    monkeypatch.delenv("RA_CHAT_MODEL", raising=False)
    broker = NeroBroker(host="127.0.0.1", port=0, status_file=tmp_path / "arm-broker.json")
    daemon = ArmDaemon(SimArm(NERO), broker, motion_allowed=True, log=lambda _m: None)
    daemon.start_thread()
    instance = Console(broker_host="127.0.0.1", broker_port=daemon.broker.port,
                       camera_host="127.0.0.1", camera_port=1)
    httpd = serve("127.0.0.1", 0, instance)
    thread = threading.Thread(target=httpd.serve_forever, name="console-chat-test", daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{httpd.server_port}", instance, tmp_path
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=5.0)
        instance.close()
        daemon.shutdown()


@pytest.fixture()
def fake(tmp_path, monkeypatch):
    server = FakeDeepSeek().start()
    monkeypatch.setenv("DEEPSEEK_API_KEY", SECRET)
    monkeypatch.setenv("RA_CHAT_BASE_URL", server.base_url)
    monkeypatch.setenv("RA_CHAT_MODEL", MODEL)
    try:
        yield server
    finally:
        server.close()


class EventLog:
    """Collects console bus events for assertions."""

    def __init__(self, console):
        self.console = console
        self.queue = console.bus.subscribe()
        self.events: list[dict] = []

    def pump(self) -> None:
        while True:
            try:
                self.events.append(self.queue.get_nowait())
            except queue.Empty:
                return

    def find(self, kind, **match):
        self.pump()
        for event in self.events:
            if event.get("type") == kind and all(event.get(key) == value
                                                 for key, value in match.items()):
                return event
        return None

    def wait(self, kind, timeout=20.0, **match):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            found = self.find(kind, **match)
            if found:
                return found
            time.sleep(0.05)
        kinds = [event.get("type") for event in self.events]
        raise AssertionError(f"no {kind} event matching {match}; saw {kinds}")

    def of(self, kind):
        self.pump()
        return [event for event in self.events if event.get("type") == kind]

    def dump(self) -> str:
        self.pump()
        return json.dumps(self.events, ensure_ascii=False, default=str)

    def close(self) -> None:
        self.console.bus.unsubscribe(self.queue)


@pytest.fixture()
def events(console):
    log = EventLog(console[1])
    try:
        yield log
    finally:
        log.close()


def prompt_text(base, message, session=None, timeout=20.0):
    body = {"message": message}
    if session:
        body["session"] = session
    return json_request(base, "/api/chat", method="POST", body=body, timeout=timeout)


# -- DeepSeek path ----------------------------------------------------------------
def test_streamed_turn_runs_preview_then_waits_for_confirmation(console, fake, events):
    base, instance, _data = console
    assert connected_state(base) is not None

    # request 1: read the state; request 2: preview + a queued motion; request 3: final text.
    fake.queue(tool_delta(0, call_id="call_state", name="robot_state", arguments="{}"),
               finish("tool_calls"))
    fake.queue(tool_delta(0, call_id="call_say", name="say_preview", arguments='{"instruction":'),
               tool_delta(0, arguments=' "\u5411\u4e0a 2 \u5398\u7c73", "speed_percent": 10}'),
               finish("tool_calls"))
    fake.queue(tool_delta(0, call_id="call_do", name="say_execute",
                          arguments='{"instruction": "\u5411\u4e0a 2 \u5398\u7c73", "speed_percent": 10}'),
               finish("tool_calls"))
    fake.queue(delta("\u5df2\u6267\u884c\u3002 / "), delta("Done."), finish())

    status, started = prompt_text(base, "\u5411\u4e0a 2 \u5398\u7c73")
    assert status == 200 and started["configured"] is True
    session, turn = started["session"], started["turn"]

    state_event = events.wait("chat_tool", call={"id": "call_state", "name": "robot_state", "args": {}})
    assert state_event["turn"] == turn and state_event["session"] == session
    assert state_event["result"]["state"]["connected"] is True

    preview_event = events.wait("chat_tool", call={"id": "call_say", "name": "say_preview",
                                                  "args": {"instruction": "\u5411\u4e0a 2 \u5398\u7c73",
                                                           "speed_percent": 10}})
    assert preview_event["result"]["executed"] is False
    assert len(preview_event["result"]["target_deg"]) == 7

    pending_event = events.wait("chat_pending")
    action = pending_event["action"]
    assert action["tool"] == "say_execute"
    assert action["args"]["instruction"] == "\u5411\u4e0a 2 \u5398\u7c73"
    assert action["preview"]["target_deg"], "the preview must run before the pending action"

    # the arm must not have moved while the action waits for the operator
    assert (instance.job or {}).get("running") is not True

    status, answer = json_request(base, "/api/chat/confirm", method="POST",
                                  body={"action": action["id"], "approve": True})
    assert status == 200 and answer["ok"] is True and answer["approved"] is True

    done = events.wait("chat_done", timeout=40.0, turn=turn)
    assert done["session"] == session

    executed = events.wait("chat_tool", call={"id": action["id"], "name": "say_execute",
                                              "args": action["args"]})
    assert executed["result"]["executed"] is True
    assert executed["result"]["code"] == 0

    text = "".join(event["text"] for event in events.of("chat_delta"))
    assert "Done" in text

    # the model actually saw the tool results and the streaming request contract
    assert len(fake.requests) >= 4
    first = fake.requests[0]
    assert first["path"].endswith("/chat/completions")
    assert first["headers"].get("Authorization") == f"Bearer {SECRET}"
    assert first["body"]["model"] == MODEL
    assert first["body"]["stream"] is True
    assert first["body"]["thinking"] == {"type": "disabled"}
    names = {tool["function"]["name"] for tool in first["body"]["tools"]}
    assert {"robot_state", "say_preview", "say_execute", "arm_load_skill", "algo_doc",
            "blocks_simulate", "gripper"} <= names
    last = fake.requests[-1]["body"]["messages"]
    assert any(message.get("role") == "tool" for message in last)
    assert all("api_key" not in str(message) for message in last)

    # nothing secret ever reaches an event, a log or the HTTP answers
    assert SECRET not in events.dump()
    status, logs = json_request(base, "/api/logs?limit=200")
    assert status == 200
    assert SECRET not in json.dumps(logs, ensure_ascii=False)
    assert any(record["source"] == "chat" for record in logs["logs"])

    status, history = json_request(base, f"/api/chat/{session}")
    assert status == 200 and history["turn"] == turn
    roles = [message["role"] for message in history["messages"]]
    assert roles[0] == "user" and "assistant" in roles
    assert SECRET not in json.dumps(history, ensure_ascii=False)


def test_declined_action_is_reported_and_the_turn_still_finishes(console, fake, events):
    base, instance, _data = console
    assert connected_state(base) is not None

    fake.queue(tool_delta(0, call_id="call_do", name="say_execute",
                          arguments='{"instruction": "\u5de6\u8f6c 3 \u5ea6"}'),
               finish("tool_calls"))
    fake.queue(delta("No motion was run."), finish())

    status, started = prompt_text(base, "\u5de6\u8f6c 3 \u5ea6")
    assert status == 200
    pending = events.wait("chat_pending")["action"]
    assert pending["tool"] == "say_execute"

    status, answer = json_request(base, "/api/chat/confirm", method="POST",
                                  body={"action": pending["id"], "approve": False})
    assert status == 200 and answer["approved"] is False

    declined = events.wait("chat_tool", call={"id": pending["id"], "name": "say_execute",
                                              "args": pending["args"]})
    assert declined["result"]["approved"] is False
    assert declined["result"]["executed"] is False
    assert "approve" in declined["result"]["error"]

    events.wait("chat_done", timeout=30.0, turn=started["turn"])
    assert (instance.job or {}).get("kind") != "say", "a declined action must not start a job"
    assert events.find("chat_tool", call={"id": pending["id"], "name": "say_execute",
                                          "args": pending["args"]})["result"]["executed"] is False

    # answering twice is refused
    status, payload = json_request(base, "/api/chat/confirm", method="POST",
                                   body={"action": pending["id"], "approve": True})
    assert status == 400
    assert pending["id"] in payload["error"]


def test_stop_cancels_the_running_turn(console, fake, events):
    base, _instance, _data = console
    assert connected_state(base) is not None

    script = []
    for index in range(60):
        script.append(delta(f"word{index} "))
        script.append(pause(0.02))
    fake.queue(*script, finish())

    status, started = prompt_text(base, "count slowly")
    assert status == 200
    events.wait("chat_delta", timeout=10.0)
    status, payload = json_request(base, "/api/chat/stop", method="POST",
                                   body={"session": started["session"]})
    assert status == 200 and payload["ok"] is True
    done = events.wait("chat_done", timeout=15.0, turn=started["turn"])
    assert done.get("stopped") is True

    status, payload = json_request(base, "/api/chat/stop", method="POST",
                                   body={"session": "no-such-session"})
    assert status == 400 and "unknown" in payload["error"]


def test_chat_settings_store_the_key_and_never_return_it(console, monkeypatch, tmp_path):
    base, _instance, data = console
    monkeypatch.delenv("DEEPSEEK_API_KEY", raising=False)

    status, view = json_request(base, "/api/settings/chat")
    assert status == 200
    assert view["has_key"] is False and view["source"] == "none"
    assert view["base_url"] == chat_mod.DEFAULT_BASE_URL
    assert view["model"] == chat_mod.DEFAULT_MODEL

    status, saved = json_request(base, "/api/settings/chat", method="POST",
                                 body={"api_key": SECRET, "model": "deepseek-v4-pro"})
    assert status == 200
    assert saved["has_key"] is True and saved["source"] == "settings"
    assert saved["model"] == "deepseek-v4-pro"
    assert SECRET not in json.dumps(saved)

    settings = json.loads((data / "settings.json").read_text(encoding="utf-8"))
    assert settings["chat"]["api_key"] == SECRET

    status, view = json_request(base, "/api/settings/chat")
    assert SECRET not in json.dumps(view)
    assert chat_mod.chat_config().source == "settings"

    # the environment wins over the file and still never leaks
    monkeypatch.setenv("DEEPSEEK_API_KEY", SECRET + "-env")
    assert chat_mod.chat_config().api_key == SECRET + "-env"
    assert chat_mod.chat_config().source == "env"
    status, view = json_request(base, "/api/settings/chat")
    assert SECRET not in json.dumps(view) and view["source"] == "env"

    # an explicit empty key clears the stored one
    monkeypatch.delenv("DEEPSEEK_API_KEY", raising=False)
    status, saved = json_request(base, "/api/settings/chat", method="POST", body={"api_key": ""})
    assert status == 200 and saved["has_key"] is False
    settings = json.loads((data / "settings.json").read_text(encoding="utf-8"))
    assert "api_key" not in settings.get("chat", {})


def test_http_errors_become_chat_error_without_the_key(console, monkeypatch, events):
    base, _instance, _data = console
    assert connected_state(base) is not None

    class ErrorServer:
        def __init__(self):
            self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
            self.httpd.daemon_threads = True
            self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

        def _handler(self):
            class Handler(BaseHTTPRequestHandler):
                protocol_version = "HTTP/1.1"

                def log_message(self, *_args):
                    pass

                def do_POST(self):  # noqa: N802
                    body = json.dumps({"error": {"message": "invalid api key"}}).encode()
                    self.send_response(401)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)

            return Handler

        def close(self):
            self.httpd.shutdown()
            self.httpd.server_close()
            self.thread.join(timeout=5)

    server = ErrorServer()
    server.thread.start()
    monkeypatch.setenv("DEEPSEEK_API_KEY", SECRET)
    monkeypatch.setenv("RA_CHAT_BASE_URL", f"http://127.0.0.1:{server.httpd.server_port}")
    try:
        status, started = prompt_text(base, "hello")
        assert status == 200
        error = events.wait("chat_error", timeout=15.0, turn=started["turn"])
        assert "401" in error["error"]
        assert SECRET not in error["error"]
        status, logs = json_request(base, "/api/logs?limit=200")
        assert SECRET not in json.dumps(logs, ensure_ascii=False)
    finally:
        server.close()


# -- no-key rule-parser fallback ---------------------------------------------------
def test_without_a_key_the_rule_parser_answers(console, events):
    base, instance, _data = console
    assert connected_state(base) is not None

    status, started = prompt_text(base, "\u5411\u4e0a 2 \u5398\u7c73")
    assert status == 200 and started["configured"] is False
    events.wait("chat_done", timeout=15.0, turn=started["turn"])
    note = "".join(event["text"] for event in events.of("chat_delta")
                   if event["turn"] == started["turn"])
    assert "DeepSeek" in note and "not configured" in note
    pending = events.find("chat_pending")["action"]
    assert pending["tool"] == "say_execute"
    assert pending["preview"]["executed"] is False
    assert (instance.job or {}).get("running") is not True

    # the fallback action is still executable after the turn ended
    status, answer = json_request(base, "/api/chat/confirm", method="POST",
                                  body={"action": pending["id"], "approve": True})
    assert status == 200 and answer["executed"] is True
    assert events.wait("chat_tool", timeout=40.0,
                       call={"id": pending["id"], "name": "say_execute",
                             "args": pending["args"]})["result"]["executed"] is True

    # a second turn in the same session no longer repeats the "not configured" note
    status, second = prompt_text(base, "hello there", session=started["session"])
    assert status == 200 and second["session"] == started["session"]
    events.wait("chat_done", turn=second["turn"])
    deltas = [event["text"] for event in events.of("chat_delta")
              if event["turn"] == second["turn"]]
    reply = "".join(deltas)
    assert "not configured" not in reply
    assert "Example commands" in reply
    assert "up 2 cm" in reply


def test_unknown_session_and_empty_message_are_rejected(console, fake):
    base, _instance, _data = console

    status, payload = json_request(base, "/api/chat", method="POST", body={"message": "  "})
    assert status == 400 and "empty" in payload["error"]

    status, payload = json_request(base, "/api/chat/unknown-1")
    assert status == 404 and "unknown" in payload["error"]

    status, payload = json_request(base, "/api/chat/confirm", method="POST",
                                   body={"action": "act-999", "approve": True})
    assert status == 400 and "unknown chat action" in payload["error"]
