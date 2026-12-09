"""Validate the local Codex plugin packaging in integrations/codex."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CODEX = ROOT / "integrations" / "codex"
MARKETPLACE = CODEX / ".agents" / "plugins" / "marketplace.json"
PLUGIN = CODEX / "plugins" / "robot-agent"
MANIFEST = PLUGIN / ".codex-plugin" / "plugin.json"
MCP_CONFIG = PLUGIN / ".mcp.json"

MOTION_TOOLS = {
    "arm_say",
    "arm_play_motion",
    "arm_run_blocks",
    "arm_move_joints",
    "arm_home",
    "arm_gripper",
    "arm_import_skill",
}


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def frontmatter(text: str) -> dict[str, str]:
    lines = text.splitlines()
    assert lines and lines[0].strip() == "---", "SKILL.md must start with frontmatter"
    meta: dict[str, str] = {}
    for line in lines[1:]:
        if line.strip() == "---":
            return meta
        key, sep, value = line.partition(":")
        assert sep, f"bad frontmatter line: {line!r}"
        meta[key.strip()] = value.strip().strip("'\"")
    raise AssertionError("SKILL.md frontmatter is not closed")


def resolve_inside_plugin(relative: str) -> Path:
    assert relative.startswith("./"), f"{relative} must be a relative ./ path"
    path = (PLUGIN / relative[2:]).resolve()
    path.relative_to(PLUGIN.resolve())
    return path


def test_marketplace_points_at_the_plugin() -> None:
    data = load_json(MARKETPLACE)
    assert data["name"] == "robot-agent-local"
    plugins = data["plugins"]
    assert len(plugins) == 1
    entry = plugins[0]
    assert entry["name"] == "robot-agent"
    source = entry["source"]
    assert source["source"] == "local"
    assert source["path"].startswith("./")
    target = (CODEX / source["path"][2:]).resolve()
    target.relative_to(CODEX.resolve())
    assert target.is_dir()
    assert (target / ".codex-plugin" / "plugin.json").is_file()


def test_manifest_required_fields_and_paths() -> None:
    manifest = load_json(MANIFEST)
    assert manifest["name"] == "robot-agent"
    assert manifest["version"] == "0.1.0"
    assert manifest["description"]
    assert manifest["author"]["name"] == "robotic-agent-demo contributors"
    assert manifest["license"] == "MIT"
    assert isinstance(manifest["keywords"], list) and manifest["keywords"]
    assert manifest["skills"] == "./skills/"
    assert manifest["mcpServers"] == "./.mcp.json"

    interface = manifest["interface"]
    for key in (
        "displayName",
        "shortDescription",
        "longDescription",
        "developerName",
        "category",
        "capabilities",
        "defaultPrompt",
        "brandColor",
        "composerIcon",
        "logo",
        "logoDark",
    ):
        assert key in interface, f"interface.{key} is missing"
    assert interface["displayName"] == "Robot Agent / 机械臂 Agent"
    assert interface["category"] == "Productivity"
    assert set(interface["capabilities"]) == {"Interactive", "Read", "Write"}
    assert len(interface["defaultPrompt"]) == 3
    assert all(" / " in prompt for prompt in interface["defaultPrompt"])
    assert interface["brandColor"] == "#0F766E"

    for key in ("skills", "mcpServers"):
        assert resolve_inside_plugin(manifest[key]).exists(), f"{key} path does not exist"
    for key in ("composerIcon", "logo", "logoDark"):
        assert resolve_inside_plugin(interface[key]).exists(), f"interface.{key} path does not exist"


def test_mcp_config_approval_modes() -> None:
    config = load_json(MCP_CONFIG)
    server = config["mcpServers"]["robot-agent"]
    assert server["command"] == "python"
    assert server["args"] == ["-m", "robot_agent.mcp.arm_server"]
    assert server["env"]["RA_BROKER_HOST"] == "127.0.0.1"
    assert server["startup_timeout_sec"] == 30
    assert server["tool_timeout_sec"] == 600
    assert server["default_tools_approval_mode"] == "approve"

    tools = server["tools"]
    for name in MOTION_TOOLS:
        assert tools.get(name, {}).get("approval_mode") == "prompt", f"{name} must prompt"
    for name in ("arm_stop", "arm_estop", "arm_resume"):
        assert tools.get(name, {}).get("approval_mode") != "prompt", (
            f"{name} must stay approval-free"
        )
    assert not (MOTION_TOOLS & {"arm_stop", "arm_estop", "arm_resume"})


def test_skills_have_frontmatter_and_assets() -> None:
    skills_dir = resolve_inside_plugin("./skills/")
    assert skills_dir.is_dir()
    folders = sorted(path for path in skills_dir.iterdir() if path.is_dir())
    names = {path.name for path in folders}
    assert {"robot-agent", "nero-arm", "piper-arm"} <= names

    for folder in folders:
        skill = folder / "SKILL.md"
        assert skill.is_file(), f"{folder.name} has no SKILL.md"
        meta = frontmatter(skill.read_text(encoding="utf-8"))
        assert meta.get("name"), f"{folder.name} frontmatter has no name"
        assert meta.get("description"), f"{folder.name} frontmatter has no description"
        assert meta["name"] == folder.name

    for arm_id in ("nero", "piper"):
        folder = skills_dir / f"{arm_id}-arm"
        small = folder / "assets" / f"{arm_id}-small.svg"
        assert small.is_file(), f"missing {small}"
        assert "<svg" in small.read_text(encoding="utf-8")


def test_generated_skills_match_examples_arms() -> None:
    for arm_id in ("nero", "piper"):
        source = ROOT / "examples" / "arms" / arm_id
        target = resolve_inside_plugin(f"./skills/{arm_id}-arm")
        assert (target / "SKILL.md").read_text(encoding="utf-8") == (
            source / "SKILL.md"
        ).read_text(encoding="utf-8")
        assert (target / "assets" / f"{arm_id}-small.svg").read_bytes() == (
            source / "icon.svg"
        ).read_bytes()
