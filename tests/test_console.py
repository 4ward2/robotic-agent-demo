"""Agent console HTTP surface against an in-process simulator arm.

The console is served on an ephemeral port, backed by the same broker/daemon
pair the CLI uses, so every endpoint exercises the real transport path.
"""

from __future__ import annotations

import io
import json
import queue
import threading
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

import pytest

from robot_agent.arm.base import NERO
from robot_agent.arm.sim import SimArm
from robot_agent.broker.armd import ArmDaemon
from robot_agent.broker.server import NeroBroker
from robot_agent.console import server as server_mod
from robot_agent.console.server import Console, serve


@pytest.fixture()
def live_console(tmp_path, monkeypatch):
    """Simulated NERO + broker + HTTP console, all on ephemeral ports."""
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    broker = NeroBroker(host="127.0.0.1", port=0, status_file=tmp_path / "arm-broker.json")
    daemon = ArmDaemon(SimArm(NERO), broker, motion_allowed=True, log=lambda _message: None)
    daemon.start_thread()

    console = Console(
        broker_host="127.0.0.1",
        broker_port=daemon.broker.port,
        camera_host="127.0.0.1",
        camera_port=1,  # nothing listens here: the relay must report an error
    )
    httpd = serve("127.0.0.1", 0, console)
    thread = threading.Thread(target=httpd.serve_forever, name="console-http-test", daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{httpd.server_port}", console
    finally:
        httpd.shutdown()
        httpd.server_close()
        thread.join(timeout=5.0)
        console.close()
        daemon.shutdown()


# -- HTTP helpers ---------------------------------------------------------------
def request(base, path, *, method="GET", body=None, timeout=20.0, origin=None):
    """Return (status, headers, raw bytes); HTTP errors come back as responses."""
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        headers["Content-Type"] = "application/json"
    if origin is not None:
        headers["Origin"] = origin
    req = urllib.request.Request(base + path, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as res:
            return res.status, dict(res.headers), res.read()
    except urllib.error.HTTPError as exc:
        return exc.code, dict(exc.headers or {}), exc.read()


def json_request(base, path, *, method="GET", body=None, timeout=20.0):
    status, _headers, raw = request(base, path, method=method, body=body, timeout=timeout)
    return status, json.loads(raw.decode("utf-8"))


def raw_request(base, path, data, content_type, timeout=20.0, headers=None):
    merged = {"Content-Type": content_type}
    merged.update(headers or {})
    req = urllib.request.Request(base + path, data=data, headers=merged, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as res:
            return res.status, dict(res.headers), res.read()
    except urllib.error.HTTPError as exc:
        return exc.code, dict(exc.headers or {}), exc.read()


def arm_zip(package_id="demo-arm"):
    """A minimal valid arm skill package as .zip bytes."""
    arm = {
        "format": "robot-agent-arm/1",
        "id": package_id,
        "name": "Demo Arm",
        "vendor": "Demo Vendor",
        "vendor_zh": "演示",
        "version": "0.1.0",
        "model": "demo",
        "backend": "sim",
        "joints": 2,
        "limits_deg": [[-90.0, 90.0], [-45.0, 45.0]],
        "home_deg": [0.0, 0.0],
        "max_vel_deg_s": [30.0, 30.0],
        "gripper": None,
        "cartesian": False,
        "motions": [],
        "summary": {"zh": "演示臂", "en": "demo arm"},
        "description": {"zh": "演示臂", "en": "demo arm"},
    }
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w") as zf:
        zf.writestr(f"{package_id}/arm.json", json.dumps(arm))
        zf.writestr(
            f"{package_id}/SKILL.md",
            "---\nname: demo-arm\ndescription: Demo arm skill for tests.\n---\n\n# Demo\n",
        )
    return buffer.getvalue()


def wait_for(predicate, *, timeout=5.0, interval=0.05):
    """Poll ``predicate`` until it returns something truthy or the timeout wins."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(interval)
    return None


def connected_state(base):
    def check():
        status, state = json_request(base, "/api/state")
        return state if status == 200 and state.get("connected") else None

    return wait_for(check, timeout=5.0)


# -- pages -----------------------------------------------------------------------
def test_serves_pages_and_blocks_path_traversal(live_console):
    base, _console = live_console

    status, headers, raw = request(base, "/")
    assert status == 200
    assert "text/html" in headers.get("Content-Type", "")
    assert b"Agent" in raw

    status, headers, _raw = request(base, "/shared/css/theme.css")
    assert status == 200
    assert "text/css" in headers.get("Content-Type", "")

    status, headers, raw = request(base, "/static/robot-ui.js")
    assert status == 200
    assert "javascript" in headers.get("Content-Type", "")
    assert raw

    status, _headers, raw = request(base, "/shared/../../README.md")
    assert status == 404
    assert b"robotic-agent-demo" not in raw


def test_cors_headers_are_loopback_only(live_console):
    base, _console = live_console

    status, headers, _raw = request(base, "/api/state", origin="http://127.0.0.1:8099")
    assert status == 200
    assert headers.get("Access-Control-Allow-Origin") == "http://127.0.0.1:8099"
    assert "Origin" in headers.get("Vary", "")

    status, headers, _raw = request(base, "/api/state", origin="http://evil.example")
    assert status == 200
    assert "Access-Control-Allow-Origin" not in headers

    status, headers, _raw = request(base, "/api/stop", method="OPTIONS",
                                    origin="http://127.0.0.1:8099")
    assert status == 204
    assert headers.get("Access-Control-Allow-Origin") == "http://127.0.0.1:8099"
    assert "POST" in headers.get("Access-Control-Allow-Methods", "")


def test_state_connects_and_motion_library_is_served(live_console):
    base, _console = live_console

    state = connected_state(base)
    assert state is not None, "console never reported connected: true"
    assert state["connected"] is True
    assert len(state["q_deg"]) == 7

    status, payload = json_request(base, "/api/motions")
    assert status == 200
    names = {motion["name"] for motion in payload["motions"]}
    assert "nero-pick-demo" in names

    status, motion = json_request(base, "/api/motions/nero-pick-demo")
    assert status == 200
    assert isinstance(motion["q"], list) and motion["q"]
    assert all(isinstance(row, list) and len(row) == 7 for row in motion["q"])


# -- previews --------------------------------------------------------------------
def test_say_preview_returns_target_without_moving(live_console):
    base, _console = live_console
    assert connected_state(base) is not None

    status, payload = json_request(base, "/api/say", method="POST",
                                   body={"text": "向上 2 厘米"})
    assert status == 200
    assert len(payload["target_deg"]) == 7
    assert payload["executed"] is False


def test_play_preview_warns_j7_and_flags_wrong_joint_count(live_console):
    base, _console = live_console
    assert connected_state(base) is not None

    status, smooth = json_request(base, "/api/play", method="POST",
                                  body={"name": "nero-pick-demo-smooth", "speed": 0.5})
    assert status == 200
    assert smooth["ok"] is True
    assert any("J7" in warning for warning in smooth["warnings"]), smooth["warnings"]

    status, piper = json_request(base, "/api/play", method="POST",
                                 body={"name": "piper-short-3s", "speed": 0.5})
    assert status == 200
    assert piper["problems"], "a 6-joint motion on a 7-joint arm must be refused"


# -- execution -------------------------------------------------------------------
def test_say_execute_runs_a_job_and_moves_the_arm(live_console):
    base, console = live_console
    state = connected_state(base)
    assert state is not None
    q_before = list(state["q_deg"])

    status, started = json_request(base, "/api/say", method="POST",
                                   body={"text": "向上 2 厘米", "execute": True})
    assert status == 200
    assert "job" in started

    assert wait_for(lambda: console.job is not None and not console.job["running"], timeout=20.0), \
        "say job did not finish"

    def moved():
        status, current = json_request(base, "/api/state")
        if status == 200 and current.get("q_deg") and current["q_deg"] != q_before:
            return current["q_deg"]
        return None

    assert wait_for(moved, timeout=5.0) is not None, "arm did not move"


def test_second_job_conflicts_and_stop_resume_recover(live_console):
    base, console = live_console
    assert connected_state(base) is not None

    # A long playback at 0.1x keeps the job busy while we probe the lock.
    status, started = json_request(base, "/api/play", method="POST",
                                   body={"name": "nero-pick-demo-smooth", "speed": 0.1, "execute": True})
    assert status == 200
    assert "job" in started
    assert console.job is not None and console.job["running"] is True

    status, payload = json_request(base, "/api/say", method="POST",
                                   body={"text": "向上 2 厘米", "execute": True})
    assert status == 409
    assert payload["ok"] is False

    status, payload = json_request(base, "/api/job/stop", method="POST", body={})
    assert status == 200 and payload["ok"] is True
    assert wait_for(lambda: console.job is not None and not console.job["running"], timeout=20.0), \
        "stopped job did not finish"

    status, payload = json_request(base, "/api/stop", method="POST", body={})
    assert status == 200 and payload["ok"] is True

    status, payload = json_request(base, "/api/resume", method="POST", body={})
    assert status == 200 and payload["ok"] is True


# -- camera ----------------------------------------------------------------------
def test_camera_reports_unreachable_service(live_console):
    base, _console = live_console

    def camera_error():
        status, payload = json_request(base, "/api/camera")
        if status == 200 and isinstance(payload.get("error"), str) and payload["error"]:
            return payload["error"]
        return None

    message = wait_for(camera_error, timeout=8.0, interval=0.25)
    assert message is not None, "camera relay never reported an error"
    assert "camera" in message.lower()


# -- arm skills ------------------------------------------------------------------
def test_arms_list_icon_and_skill(live_console):
    base, _console = live_console

    status, payload = json_request(base, "/api/arms")
    assert status == 200
    arms = {arm["id"]: arm for arm in payload["arms"]}
    assert {"nero", "piper"} <= set(arms)
    assert payload["enabled"] == []
    assert arms["nero"]["vendor"] == "AgileX Robotics"
    assert arms["nero"]["vendor_zh"] == "松灵"
    assert arms["nero"]["dof_label"] == {"zh": "七轴", "en": "7-DoF"}
    assert arms["piper"]["dof_label"] == {"zh": "六轴", "en": "6-DoF"}
    assert arms["nero"]["summary"]["zh"]

    status, headers, raw = request(base, "/api/arms/nero/icon")
    assert status == 200
    assert headers.get("Content-Type") == "image/svg+xml"
    assert b"<svg" in raw

    status, headers, raw = request(base, "/api/arms/nero/skill")
    assert status == 200
    assert "text/markdown" in headers.get("Content-Type", "")
    assert b"name: nero-arm" in raw

    assert request(base, "/api/arms/ghost/icon")[0] == 404
    assert request(base, "/api/arms/ghost/skill")[0] == 404
    assert request(base, "/api/arms/ghost/model")[0] == 404


def test_arm_model3d_exposed_and_model_route(live_console, tmp_path, monkeypatch):
    base, _console = live_console

    status, payload = json_request(base, "/api/arms")
    assert status == 200
    arms = {arm["id"]: arm for arm in payload["arms"]}
    assert arms["nero"]["model3d"] == "nero.glb"
    assert arms["piper"]["model3d"] == "piper.glb"

    monkeypatch.setattr(server_mod, "ARM_MODEL_DIRS", (tmp_path,))

    status, payload = json_request(base, "/api/arms/nero/model")
    assert status == 404
    assert payload["error"]

    (tmp_path / "nero.glb").write_bytes(b"glTF-fake-model")
    status, headers, raw = request(base, "/api/arms/nero/model")
    assert status == 200
    assert headers.get("Content-Type") == "model/gltf-binary"
    assert raw == b"glTF-fake-model"

    assert request(base, "/api/arms/ghost/model")[0] == 404


def test_arm_select_actions_round_trip(live_console):
    base, _console = live_console

    status, payload = json_request(base, "/api/arms/select", method="POST",
                                   body={"action": "enable", "ids": ["nero"]})
    assert status == 200 and payload["ok"] is True
    assert payload["enabled"] == ["nero"]
    assert {arm["id"]: arm["enabled"] for arm in payload["arms"]}["nero"] is True

    assert json_request(base, "/api/arms")[1]["enabled"] == ["nero"]

    _status, payload = json_request(base, "/api/arms/select", method="POST",
                                    body={"action": "all"})
    assert payload["enabled"] == ["nero", "piper"]

    _status, payload = json_request(base, "/api/arms/select", method="POST",
                                    body={"action": "none"})
    assert payload["enabled"] == []

    _status, payload = json_request(base, "/api/arms/select", method="POST",
                                    body={"action": "invert"})
    assert payload["enabled"] == ["nero", "piper"]

    _status, payload = json_request(base, "/api/arms/select", method="POST",
                                    body={"action": "set", "ids": ["piper"]})
    assert payload["enabled"] == ["piper"]

    status, payload = json_request(base, "/api/arms/select", method="POST",
                                   body={"action": "set", "ids": ["ghost"]})
    assert status == 400 and payload["ok"] is False
    assert "unknown" in payload["error"]

    status, payload = json_request(base, "/api/arms/select", method="POST",
                                   body={"action": "explode"})
    assert status == 400 and "action" in payload["error"]


def test_arm_import_and_remove(live_console):
    base, _console = live_console

    status, headers, raw = raw_request(base, "/api/arms/import", arm_zip("demo-arm"),
                                       "application/zip")
    assert status == 200, raw
    payload = json.loads(raw.decode("utf-8"))
    assert payload["ok"] is True
    assert payload["arm"]["id"] == "demo-arm"
    assert payload["arm"]["source"] == "imported"
    assert "demo-arm" in {arm["id"] for arm in payload["arms"]}

    assert request(base, "/api/arms/demo-arm/skill")[0] == 200
    _status, payload = json_request(base, "/api/arms/select", method="POST",
                                    body={"action": "enable", "ids": ["demo-arm"]})
    assert payload["enabled"] == ["demo-arm"]

    status, payload = json_request(base, "/api/arms/demo-arm/remove", method="POST", body={})
    assert status == 200 and payload["ok"] is True
    assert "demo-arm" not in {arm["id"] for arm in payload["arms"]}
    assert payload["enabled"] == []
    assert request(base, "/api/arms/demo-arm/skill")[0] == 404

    status, payload = json_request(base, "/api/arms/nero/remove", method="POST", body={})
    assert status == 400 and "built-in" in payload["error"]

    # a second import replaces the first one (overwrite)
    assert raw_request(base, "/api/arms/import", arm_zip("demo-arm"), "application/zip")[0] == 200
    assert raw_request(base, "/api/arms/import", arm_zip("demo-arm"), "application/zip")[0] == 200


def test_arm_import_rejects_bad_uploads(live_console):
    base, _console = live_console

    status, _headers, raw = raw_request(base, "/api/arms/import", arm_zip(), "application/json")
    assert status == 415
    assert b"application/zip" in raw

    status, _headers, raw = raw_request(base, "/api/arms/import", b"",
                                        "application/zip")
    assert status == 400

    status, _headers, raw = raw_request(
        base, "/api/arms/import", b"x", "application/zip",
        headers={"Content-Length": str(20 * 1024 * 1024 + 1)},
    )
    assert status == 413
    assert b"larger" in raw

    status, _headers, raw = raw_request(base, "/api/arms/import", b"not a zip",
                                        "application/zip")
    assert status == 400
    assert b"zip" in raw


# -- programs --------------------------------------------------------------------
def test_programs_list_load_and_save(live_console):
    base, _console = live_console

    status, payload = json_request(base, "/api/programs")
    assert status == 200
    listed = {item["name"]: item for item in payload["programs"]}
    assert "square" in listed and listed["square"]["source"] == "example"
    assert not any(name.endswith("-scene") for name in listed)

    status, payload = json_request(base, "/api/programs/square")
    assert status == 200
    assert payload["source"] == "example" and payload["program"]["version"] == 1
    program = payload["program"]

    status, saved = json_request(base, "/api/programs/ui-test", method="POST",
                                 body={"program": program, "workspace": {"blocks": {}}})
    assert status == 200 and saved["ok"] is True and saved["source"] == "user"

    status, payload = json_request(base, "/api/programs/ui-test")
    assert status == 200
    assert payload["source"] == "user"
    assert payload["program"] == program
    assert payload["workspace"] == {"blocks": {}}

    status, payload = json_request(base, "/api/programs/bad%20name", method="POST",
                                   body={"program": program})
    assert status == 400 and "name" in payload["error"]

    status, payload = json_request(base, "/api/programs/broken", method="POST",
                                   body={"program": {"version": 1,
                                                     "blocks": [{"move": "sideways", "mm": 1}]}})
    assert status == 400
    assert request(base, "/api/programs/broken")[0] == 404
    assert request(base, "/api/programs/ghost")[0] == 404


def test_inline_blocks_validate_and_simulate(live_console):
    base, _console = live_console
    assert connected_state(base) is not None

    status, payload = json_request(base, "/api/blocks", method="POST",
                                   body={"program": {"version": 1, "blocks": [{"move": "up", "mm": 2}]},
                                         "mode": "validate"})
    assert status == 200 and payload["valid"] is True

    status, payload = json_request(base, "/api/blocks", method="POST",
                                   body={"program": {"version": 1, "blocks": [{"move": "up", "mm": 2}]},
                                         "mode": "simulate"})
    assert status == 400 and "scene" in payload["error"]

    status, payload = json_request(base, "/api/blocks", method="POST",
                                   body={"program": {"version": 9, "blocks": []}, "mode": "validate"})
    assert status == 400

    root = Path(__file__).resolve().parents[1]
    program = json.loads((root / "examples/blocks/square.json").read_text(encoding="utf-8"))
    scene = json.loads((root / "examples/blocks/square-scene.json").read_text(encoding="utf-8"))
    status, payload = json_request(base, "/api/blocks", method="POST",
                                   body={"program": program, "scene": scene, "mode": "simulate"})
    assert status == 200 and payload["ok"] is True and payload["final_deg"]


# -- logs ------------------------------------------------------------------------
def test_logs_ring_buffer_and_bus_records(live_console):
    base, console = live_console
    assert connected_state(base) is not None

    queue_events = console.bus.subscribe()
    try:
        status, payload = json_request(base, "/api/logs?limit=50")
        assert status == 200 and isinstance(payload["logs"], list)
        assert any(record["source"] == "broker" for record in payload["logs"])
        for record in payload["logs"]:
            assert {"ts", "level", "source", "text"} <= set(record)
            assert record["level"] in ("info", "warn", "error")
            assert record["source"] in ("broker", "job", "chat", "camera", "ui")

        # a job start and finish land in the ring buffer and on the bus
        status, started = json_request(base, "/api/say", method="POST",
                                       body={"text": "向上 2 厘米", "execute": True})
        assert status == 200 and "job" in started

        started_record = wait_for(lambda: [
            record for record in json_request(base, "/api/logs?limit=50")[1]["logs"]
            if record["source"] == "job" and "started" in record["text"]
        ], timeout=10.0)
        assert started_record, "job start was not logged"

        assert wait_for(lambda: console.job and not console.job["running"], timeout=25.0), \
            "say job did not finish"
        finished = wait_for(lambda: [
            record for record in json_request(base, "/api/logs?limit=50")[1]["logs"]
            if record["source"] == "job" and ("finished" in record["text"] or "failed" in record["text"])
        ], timeout=10.0)
        assert finished, "job finish was not logged"

        events = []
        while True:
            try:
                events.append(queue_events.get_nowait())
            except queue.Empty:
                break
        assert any(event["type"] == "log" and event["source"] == "job" for event in events)

        # the camera relay reports its error into the log too
        assert json_request(base, "/api/camera")[0] == 200
        camera_record = wait_for(lambda: [
            record for record in json_request(base, "/api/logs?limit=50")[1]["logs"]
            if record["source"] == "camera"
        ], timeout=10.0, interval=0.2)
        assert camera_record, "camera error was not logged"
        assert camera_record[0]["level"] in ("error", "warn", "info")

        status, payload = json_request(base, "/api/logs?limit=1")
        assert status == 200 and len(payload["logs"]) <= 1
    finally:
        console.bus.unsubscribe(queue_events)


# -- algorithms ------------------------------------------------------------------
def test_algos_endpoints(monkeypatch, live_console):
    base, _console = live_console
    try:
        import robot_agent.algos  # noqa: F401
    except ImportError:
        status, payload = json_request(base, "/api/algos")
        assert status == 503
        assert "algos" in payload["error"]
        assert json_request(base, "/api/algos/select", method="POST",
                            body={"action": "all"})[0] == 503
        pytest.skip("robot_agent.algos is not installed in this checkout")

    status, payload = json_request(base, "/api/algos")
    assert status == 200
    assert isinstance(payload["algos"], list) and payload["algos"]
    assert isinstance(payload["enabled"], list)
    entry = payload["algos"][0]
    assert {"id", "name", "kind", "status"} <= set(entry)

    status, _headers, raw = request(base, f"/api/algos/{entry['id']}/doc")
    assert status == 200 and raw
    assert request(base, "/api/algos/ghost/doc")[0] == 404

    status, payload = json_request(base, "/api/algos/select", method="POST",
                                   body={"action": "enable", "ids": [entry["id"]]})
    assert status == 200 and payload["ok"] is True
    assert entry["id"] in payload["enabled"]

    status, payload = json_request(base, "/api/algos/select", method="POST",
                                   body={"action": "none"})
    assert payload["enabled"] == []
    assert json_request(base, "/api/algos/select", method="POST",
                        body={"action": "explode"})[0] == 400
