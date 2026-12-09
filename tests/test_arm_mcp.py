import asyncio
import json
from pathlib import Path

import pytest

pytest.importorskip("mcp")

from robot_agent.agent.transport import FakeTransport  # noqa: E402
from robot_agent.mcp import arm_server  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
START = [50.0, 30.0, 32.0, 59.0, 0.0, 0.0, 0.0]


@pytest.fixture
def arm(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_WAYPOINTS", str(tmp_path / "p.sqlite3"))
    fake = FakeTransport(START)
    arm_server.set_transport(fake)
    yield fake
    arm_server.set_transport(None)


def test_tools_are_registered():
    tools = asyncio.run(arm_server.mcp.list_tools())
    names = {t.name for t in tools}
    assert {"arm_state", "arm_points", "arm_predict", "arm_move_joints", "arm_say", "arm_run_blocks",
            "arm_home", "arm_gripper", "arm_stop", "arm_resume", "arm_estop", "arm_motions",
            "arm_play_motion", "arm_camera_frame"} <= names


def test_ui_resource_is_an_mcp_app_and_tools_point_at_it():
    resources = asyncio.run(arm_server.mcp.list_resources())
    panel = next((r for r in resources if str(r.uri) == "ui://robot-agent/panel"), None)
    assert panel is not None, "ui://robot-agent/panel is not listed"
    assert panel.mime_type == "text/html;profile=mcp-app"

    contents = list(asyncio.run(arm_server.mcp.read_resource("ui://robot-agent/panel")))
    assert contents and contents[0].mime_type == "text/html;profile=mcp-app"
    html = contents[0].content
    assert isinstance(html, str)
    assert "robot-agent-panel" in html
    assert "ui/initialize" in html

    tools = {t.name: t for t in asyncio.run(arm_server.mcp.list_tools())}
    for name in ("arm_state", "arm_say", "arm_play_motion", "arm_run_blocks"):
        meta = tools[name].meta or {}
        assert meta.get("ui", {}).get("resourceUri") == "ui://robot-agent/panel", name


def test_camera_frame_reports_a_dead_camera(monkeypatch):
    monkeypatch.setenv("RA_CAMERA_HOST", "127.0.0.1")
    monkeypatch.setenv("RA_CAMERA_PORT", "1")  # nothing listens here
    result = arm_server.arm_camera_frame("color")
    assert isinstance(result, list) and len(result) == 1
    assert "camera unavailable" in result[0]


def test_call_tool_wraps_state_as_text_content(arm):
    result = asyncio.run(arm_server.mcp.call_tool("arm_state", {}))
    assert result.content and result.content[0].type == "text"
    payload = json.loads(result.content[0].text)
    assert payload["ok"] is True
    assert payload["joints_deg"] == START


def test_call_tool_reports_a_dead_camera_as_text(monkeypatch):
    monkeypatch.setenv("RA_CAMERA_HOST", "127.0.0.1")
    monkeypatch.setenv("RA_CAMERA_PORT", "1")
    result = asyncio.run(arm_server.mcp.call_tool("arm_camera_frame", {"stream": "depth"}))
    assert not result.is_error
    assert "camera unavailable" in result.content[0].text


def test_state_and_predict(arm):
    state = arm_server.arm_state()
    assert state["ok"] and state["joints_deg"] == START and len(state["link7_xyz_mm"]) == 3
    pred = arm_server.arm_predict([0, 0, 0, 0, 0, 0, 0])
    assert pred["frames"]["link7"]["xyz_mm"][2] == pytest.approx(718.0, abs=0.01)
    assert arm_server.arm_predict([0, 0])["ok"] is False


def test_motion_tools_preview_by_default(arm):
    assert arm_server.arm_say("up 2 cm")["executed"] is False
    assert arm_server.arm_move_joints([0, 30, 0, 60, 0, 0, 0])["executed"] is False
    assert arm_server.arm_home()["executed"] is False
    assert arm_server.arm_gripper(0.05)["executed"] is False
    assert arm.sent == [] and arm.calls == []


def test_execute_and_errors_are_reported_as_data(arm):
    result = arm_server.arm_say("向上移动 5 毫米", execute=True)
    assert result["ok"] and result["code"] == 0 and len(arm.sent) == 1
    bad = arm_server.arm_say("dance please")
    assert bad["ok"] is False and "unrecognized" in bad["error"]
    assert arm_server.arm_gripper(0.05, execute=True)["accepted"] is True
    assert arm_server.arm_gripper(5.0, execute=True)["ok"] is False


def test_teach_and_points(arm):
    assert arm_server.arm_say("remember pick")["ok"]
    assert arm_server.arm_points()["points"] == ["pick"]


def test_run_blocks_modes(arm):
    program = json.loads((ROOT / "examples/blocks/square.json").read_text(encoding="utf-8"))
    scene = json.loads((ROOT / "examples/blocks/square-scene.json").read_text(encoding="utf-8"))
    assert arm_server.arm_run_blocks(program)["valid"] is True
    sim = arm_server.arm_run_blocks(json.dumps(program), mode="simulate", scene=scene)
    assert sim["ok"] and sim["events"][0] == {"mode": "offline_kinematics"}
    assert arm.sent == []
    run = arm_server.arm_run_blocks(program, mode="execute")
    assert run["ok"] and len(arm.sent) == 6
    assert arm_server.arm_run_blocks({"version": 2, "blocks": []})["ok"] is False


def test_stop_and_estop(arm):
    assert arm_server.arm_stop()["accepted"] is True
    assert arm_server.arm_resume()["accepted"] is True
    assert arm_server.arm_estop()["accepted"] is True
    assert arm_server.arm_resume()["accepted"] is False
    assert arm_server.arm_say("up 1 mm", execute=True)["ok"] is False  # latched fault refuses motion


# -- arm skills ------------------------------------------------------------------
def test_arm_skills_lists_compact_rows(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    result = arm_server.arm_skills()
    assert result["ok"] is True
    assert result["enabled"] == []
    ids = [arm["id"] for arm in result["available"]]
    assert ids == ["nero", "piper"]

    nero = result["available"][0]
    assert nero["name"] == "AgileX NERO"
    assert nero["vendor"] == "AgileX Robotics"
    assert nero["vendor_zh"] == "松灵"
    assert nero["dof_label"] == {"zh": "七轴", "en": "7-DoF"}
    assert nero["summary"]["zh"]
    assert nero["enabled"] is False
    assert nero["icon_data_uri"].startswith("data:image/svg+xml;base64,")
    assert "nero-pick-demo" in nero["motions"]
    assert "SKILL" not in json.dumps(nero), "arm_skills must not carry SKILL.md text"

    piper = result["available"][1]
    assert piper["dof_label"] == {"zh": "六轴", "en": "6-DoF"}


def test_arm_load_skill_requires_enabled(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    refused = arm_server.arm_load_skill("nero")
    assert isinstance(refused, str) and "not enabled" in refused

    selected = arm_server.arm_select_skills("enable", ["nero"])
    assert selected["ok"] is True
    assert selected["enabled"] == ["nero"]
    assert [arm["enabled"] for arm in selected["available"]] == [True, False]

    text = arm_server.arm_load_skill("nero")
    assert text.startswith("---")
    assert "name: nero-arm" in text
    assert "arm_estop" in text

    assert arm_server.arm_load_skill("ghost").startswith("unknown arm skill")
    assert arm_server.arm_select_skills("none")["enabled"] == []
    assert arm_server.arm_load_skill("nero").startswith("arm skill 'nero' is not enabled")


def test_arm_select_skills_actions(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    assert arm_server.arm_select_skills("all")["enabled"] == ["nero", "piper"]
    assert arm_server.arm_select_skills("invert")["enabled"] == []
    assert arm_server.arm_select_skills("invert")["enabled"] == ["nero", "piper"]
    assert arm_server.arm_select_skills("disable", ["nero"])["enabled"] == ["piper"]
    assert arm_server.arm_select_skills("set", ["piper"])["enabled"] == ["piper"]
    bad = arm_server.arm_select_skills("explode")
    assert bad["ok"] is False and "action" in bad["error"]
    unknown = arm_server.arm_select_skills("set", ["ghost"])
    assert unknown["ok"] is False and "unknown" in unknown["error"]


def test_arm_import_skill_from_zip(tmp_path, monkeypatch):
    import base64
    import io
    import zipfile

    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    arm = {
        "format": "robot-agent-arm/1",
        "id": "demo-arm",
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
        zf.writestr("demo-arm/arm.json", json.dumps(arm))
        zf.writestr("demo-arm/SKILL.md",
                    "---\nname: demo-arm\ndescription: Demo arm skill for tests.\n---\n\n# Demo\n")
    payload = base64.b64encode(buffer.getvalue()).decode("ascii")

    result = arm_server.arm_import_skill(payload)
    assert result["ok"] is True, result
    assert result["arm"]["id"] == "demo-arm"
    assert result["arm"]["dof_label"] == {"zh": "二轴", "en": "2-DoF"}
    assert "demo-arm" in [entry["id"] for entry in result["available"]]
    assert "demo-arm" in [entry["id"] for entry in arm_server.arm_skills()["available"]]

    bad = arm_server.arm_import_skill("!!!not base64!!!")
    assert bad["ok"] is False and "base64" in bad["error"]
    assert arm_server.arm_import_skill("")["ok"] is False


def test_arm_skills_tool_is_registered_with_instructions():
    tools = {tool.name for tool in asyncio.run(arm_server.mcp.list_tools())}
    assert {"arm_skills", "arm_load_skill", "arm_select_skills", "arm_import_skill"} <= tools
    instructions = arm_server.mcp.instructions or ""
    assert "arm_skills" in instructions
    assert "arm_load_skill" in instructions
