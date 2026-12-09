"""Arm MCP server (stdio): lets an LLM agent observe and move the arm safely.

The server never opens the CAN bus.  It talks JSON lines to the arm broker
(``python -m robot_agent.broker.armd``), which owns the arm (or the simulator)
and applies its own clamps: soft limits, step guard, lead cap, TTL.

Safety model for tools:

- read-only tools (``arm_state``, ``arm_points``, ``arm_predict``) always run;
- motion tools **preview by default** and only move with ``execute=true``;
- ``arm_stop`` / ``arm_estop`` always act immediately;
- every executed motion is verified against measured feedback and reports
  its joint / position / orientation error.

Run:  python -m robot_agent.mcp.arm_server
Env:  RA_BROKER_HOST / RA_BROKER_PORT (default 127.0.0.1:7789)
"""

from __future__ import annotations

import base64
import json
import tempfile
from pathlib import Path
from typing import Any, Callable

from mcp.server.mcpserver import Image, MCPServer

from robot_agent.agent.executor import DEFAULT_SPEED, ArmAgent

mcp = MCPServer(
    "robot-arm",
    instructions=(
        "Control a 7-DoF robot arm through a safety broker. Call arm_skills, then "
        "arm_load_skill for the connected arm before moving. Call arm_state first. "
        "Motion tools (arm_move_joints, arm_say, arm_run_blocks, arm_home, arm_gripper) only "
        "PREVIEW unless execute=true; show the preview to the user before executing. "
        "Prefer small Cartesian steps with arm_say (e.g. 'up 2 cm', '向左移 1 厘米'). "
        "Pre-recorded demo motions: arm_motions lists them, arm_play_motion previews/plays one. "
        "Use arm_stop to hold immediately (arm_resume re-arms) and arm_estop only in an emergency."
    ),
)

# -- MCP App (ui://) -------------------------------------------------------------
# The panel is a single HTML file served as an MCP Apps resource.  Tools that
# carry _meta.ui.resourceUri render it; the standard MIME type tells the host
# this resource is an app view.  arm_camera_frame returns an image block.
UI_RESOURCE_URI = "ui://robot-agent/panel"
UI_MIME_TYPE = "text/html;profile=mcp-app"
UI_META: dict[str, Any] = {
    "ui": {"resourceUri": UI_RESOURCE_URI},
    "openai/outputTemplate": UI_RESOURCE_URI,
}
UI_PANEL_FILE = Path(__file__).resolve().parent / "ui" / "panel.html"
UI_FALLBACK = (
    "<!doctype html><html><body><div id=\"app\">robot-agent-panel</div>"
    "<p>The bundled panel is missing; run integrations/ui/build.mjs.</p></body></html>"
)


@mcp.resource(
    UI_RESOURCE_URI,
    name="robot-agent-panel",
    title="Robot arm panel",
    description="Live robot arm panel: state, camera, joints and motion playback.",
    mime_type=UI_MIME_TYPE,
    meta={"ui": {"resourceUri": UI_RESOURCE_URI}},
)
def robot_panel() -> str:
    """The single-file MCP App view (HTML with inline CSS and JS)."""
    try:
        return UI_PANEL_FILE.read_text(encoding="utf-8")
    except OSError:
        return UI_FALLBACK


_transport = None


def set_transport(transport) -> None:
    """Inject a transport (tests, or a custom broker address)."""
    global _transport
    _transport = transport


def _get_transport():
    global _transport
    if _transport is None:
        from robot_agent.agent.transport import BrokerTransport

        _transport = BrokerTransport(client_id="mcp-arm", client_kind="mcp")
    return _transport


def _agent() -> ArmAgent:
    return ArmAgent(_get_transport())


def _call(fn: Callable[[], Any]) -> dict[str, Any]:
    """Run a tool body; report errors as data so the agent can recover."""
    try:
        result = fn()
    except Exception as exc:  # noqa: BLE001 - tool boundary
        return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
    if isinstance(result, dict):
        ok = result.get("code", 0) == 0 and result.get("ok", True) is not False
        return {"ok": ok, **{k: v for k, v in result.items() if k != "ok"}}
    return {"ok": True, "result": result}


def _ack(result: Any) -> dict[str, Any]:
    if isinstance(result, dict):
        return {"accepted": bool(result.get("accepted")), "error": result.get("error")}
    return {"accepted": bool(result), "error": None}


def _encode_jpeg(bgr, quality: int = 78) -> bytes | None:
    """JPEG-encode a BGR frame with whichever decoder is installed."""
    try:
        import cv2

        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return buf.tobytes() if ok else None
    except ImportError:
        pass
    try:
        import io

        from PIL import Image as PILImage

        out = io.BytesIO()
        PILImage.fromarray(bgr[:, :, ::-1]).save(out, "JPEG", quality=quality)
        return out.getvalue()
    except ImportError:
        return None


def _depth_preview(depth_mm):
    """Near = bright, far = dark, holes = black, as a 3-channel uint8 image."""
    import numpy as np

    d = depth_mm.astype("float32")
    valid = d > 0
    if not valid.any():
        return np.zeros(d.shape + (3,), dtype="uint8")
    lo, hi = np.percentile(d[valid], [2, 98])
    t = np.clip((d - lo) / max(1.0, hi - lo), 0, 1)
    gray = ((1.0 - t) * 215.0 + 20.0).astype("uint8")
    gray[~valid] = 0
    return np.repeat(gray[:, :, None], 3, axis=2)


# ---------------------------------------------------------------------------
# arm skills (no arm motion)
# ---------------------------------------------------------------------------
ARM_ICON_MAX_BYTES = 64 * 1024


def _registry():
    from robot_agent.arms import ArmRegistry

    return ArmRegistry()


def _icon_data_uri(entry: dict[str, Any]) -> str | None:
    icon = entry.get("icon")
    if not icon:
        return None
    try:
        data = Path(str(icon)).read_bytes()
    except OSError:
        return None
    if not data or len(data) > ARM_ICON_MAX_BYTES:
        return None
    mime = entry.get("icon_mime") or "application/octet-stream"
    return f"data:{mime};base64,{base64.b64encode(data).decode('ascii')}"


def _small_arm(entry: dict[str, Any]) -> dict[str, Any]:
    """One sidebar row: no SKILL.md text, icon only when it fits 64 KiB."""
    item: dict[str, Any] = {
        "id": entry.get("id"),
        "name": entry.get("name"),
        "vendor": entry.get("vendor", ""),
        "vendor_zh": entry.get("vendor_zh", ""),
        "dof_label": entry.get("dof_label"),
        "summary": entry.get("summary") or {},
        "enabled": bool(entry.get("enabled")),
        "source": entry.get("source"),
        "joints": entry.get("joints", 0),
        "motions": list(entry.get("motions") or []),
    }
    icon = _icon_data_uri(entry)
    if icon:
        item["icon_data_uri"] = icon
    return item


def _arm_catalog(registry=None) -> dict[str, Any]:
    reg = registry or _registry()
    return {
        "enabled": reg.enabled_ids(),
        "available": [_small_arm(entry) for entry in reg.list()],
    }


@mcp.tool()
def arm_skills() -> dict:
    """List arm skill packages: enabled ids and compact rows (id, name, vendor, dof, summary).

    Arm guides never enter the context here; enable one, then call arm_load_skill with its id.
    """
    return _call(lambda: _arm_catalog())


@mcp.tool()
def arm_load_skill(package_id: str):
    """Load one enabled arm skill's SKILL.md text (limits, safe workflow, caveats).

    This is the only way the arm guide enters the model context. Call arm_skills first and
    enable the arm with arm_select_skills if the reply says it is not enabled.
    """
    try:
        registry = _registry()
        known = {entry["id"] for entry in registry.list()}
        if package_id not in known:
            return f"unknown arm skill {package_id!r}; call arm_skills to list the available ids."
        if package_id not in registry.enabled_ids():
            return (
                f"arm skill {package_id!r} is not enabled. Call arm_skills, then "
                "arm_select_skills(action='enable', ids=[...]) before loading it."
            )
        return registry.skill_text(package_id)
    except KeyError:
        return f"unknown arm skill {package_id!r}; call arm_skills to list the available ids."
    except Exception as exc:  # noqa: BLE001 - tool boundary
        return f"could not load arm skill {package_id!r}: {exc}"


@mcp.tool()
def arm_select_skills(action: str = "set", ids: list[str] | None = None) -> dict:
    """Change the enabled arm skills. action: set | enable | disable | all | none | invert.

    ids is the id list for set/enable/disable; it is ignored by all/none/invert.
    """
    def body():
        registry = _registry()
        wanted = list(ids or [])
        if action == "set":
            enabled = registry.set_enabled(wanted)
        elif action == "enable":
            enabled = registry.enable(wanted)
        elif action == "disable":
            enabled = registry.disable(wanted)
        elif action == "all":
            enabled = registry.select_all()
        elif action == "none":
            enabled = registry.deselect_all()
        elif action == "invert":
            enabled = registry.invert()
        else:
            raise ValueError("action must be set, enable, disable, all, none or invert")
        return {
            "ok": True,
            "enabled": enabled,
            "available": [_small_arm(entry) for entry in registry.list()],
        }

    return _call(body)


@mcp.tool()
def arm_import_skill(zip_base64: str) -> dict:
    """Import an arm skill package from a base64 .zip (arm.json + SKILL.md, max 20 MB).

    Re-importing an existing imported id replaces it; built-in ids cannot be replaced.
    """
    def body():
        payload = zip_base64.strip()
        if payload.startswith("data:") and "," in payload:
            payload = payload.split(",", 1)[1]
        try:
            data = base64.b64decode(payload, validate=True)
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"zip_base64 is not valid base64: {exc}") from exc
        if not data:
            raise ValueError("zip_base64 is empty")
        if len(data) > 20 * 1024 * 1024:
            raise ValueError("zip is larger than 20971520 bytes")
        with tempfile.NamedTemporaryFile(suffix=".zip", delete=False) as handle:
            handle.write(data)
            upload = Path(handle.name)
        try:
            registry = _registry()
            entry = registry.import_package(upload, overwrite=True)
            return {
                "ok": True,
                "arm": _small_arm(entry),
                "enabled": registry.enabled_ids(),
                "available": [_small_arm(item) for item in registry.list()],
            }
        finally:
            try:
                upload.unlink()
            except OSError:
                pass

    return _call(body)


# ---------------------------------------------------------------------------
# read-only
# ---------------------------------------------------------------------------
@mcp.tool(meta=UI_META)
def arm_state() -> dict:
    """Current joints (deg), link7 position (mm) / orientation (deg), enable and fault state."""
    return _call(lambda: _agent().state())


@mcp.tool()
def arm_points() -> dict:
    """Names of the taught points stored for this arm (use them with arm_say 'go to NAME')."""
    return _call(lambda: {"points": _agent().points()})


@mcp.tool()
def arm_predict(joints_deg: list[float]) -> dict:
    """Forward kinematics for 7 joint angles in degrees (no motion): link7, flange and finger poses."""
    from robot_agent.agent.cli import predicted_frames

    def body():
        if len(joints_deg) != 7:
            raise ValueError("need 7 joint angles")
        return {"frames": predicted_frames([float(v) for v in joints_deg])}

    return _call(body)


# ---------------------------------------------------------------------------
# motion (preview unless execute=True)
# ---------------------------------------------------------------------------
@mcp.tool()
def arm_move_joints(joints_deg: list[float], execute: bool = False, speed_percent: float = DEFAULT_SPEED) -> dict:
    """Move to 7 absolute joint angles (deg). Preview unless execute=true; verified on arrival."""
    return _call(lambda: _agent().move_joints(joints_deg, execute=execute, speed=speed_percent))


@mcp.tool(meta=UI_META)
def arm_say(instruction: str, execute: bool = False, speed_percent: float = DEFAULT_SPEED) -> dict:
    """One natural-language arm instruction, Chinese or English.

    Examples: 'up 2 cm', 'move left 5 mm', 'turn right 3 deg', 'remember pick', 'go to pick',
    'upright', 'status', '向上移动 5 毫米', '左转 3 度', '记住取料位', '回到取料位'.
    Motions preview unless execute=true. 'remember'/'update' store the current pose immediately.
    """
    return _call(lambda: _agent().say(instruction, execute=execute, speed=speed_percent))


@mcp.tool(meta=UI_META)
def arm_run_blocks(program: dict | str, mode: str = "validate", scene: dict | str | None = None,
                   observations_path: str | None = None, speed_percent: float = DEFAULT_SPEED) -> dict:
    """Run a block program {"version":1,"blocks":[...]}.

    mode: "validate" (default; checks every branch and the step budget),
    "simulate" (offline kinematic scene, needs `scene`), or "execute" (moves the arm,
    verifying each step; any failure stops the program).
    Blocks: move/turn/goto/approach/if/until — see docs/blocks.md.
    """
    def body():
        plan = json.loads(program) if isinstance(program, str) else program
        scn = json.loads(scene) if isinstance(scene, str) else scene
        agent = _agent() if mode == "execute" else ArmAgent(transport=None)
        return agent.run_blocks(plan, mode=mode, scene=scn, observations=observations_path, speed=speed_percent)

    return _call(body)


@mcp.tool(meta=UI_META)
def arm_motions() -> dict:
    """List pre-recorded demo motions (name, robot, duration, joint count, description)."""
    from robot_agent.agent import motions

    return _call(lambda: {"motions": motions.list_motions()})


@mcp.tool(meta=UI_META)
def arm_play_motion(name: str, speed: float = 0.5, execute: bool = False) -> dict:
    """Preview or play a pre-recorded motion by name. speed is a time scale (0.5 = half speed, max 1.5).
    Preview reports play time, distance to the start pose and limit problems; execute=true moves the arm
    to the start pose in safe segments, streams the path through the broker and verifies the end pose."""
    from robot_agent.agent import motions

    def run():
        motion = motions.load_motion(name)
        result = motions.MotionPlayer(_get_transport()).play(motion, speed=speed, execute=execute)
        result["ok"] = bool(result.get("ok")) and (bool(result.get("executed")) or not execute)
        return result

    return _call(run)


@mcp.tool()
def arm_home(execute: bool = False) -> dict:
    """Send the arm to the broker's home pose. Preview unless execute=true."""
    if not execute:
        return {"ok": True, "executed": False, "message": "preview only: pass execute=true to move home"}
    return _call(lambda: {"executed": True, **_ack(_get_transport().home())})


@mcp.tool(meta=UI_META)
def arm_camera_frame(stream: str = "color"):
    """Grab the latest camera frame as an image (stream: "color" or "depth").

    Returns an MCP image content block.  Fails fast with a text explanation when
    the camera service (ra-camera-replay / ra-camera) is not running.
    """
    def body():
        from robot_agent import config
        from robot_agent.camera.client import CameraStream

        host = config.camera_host()
        port = int(config.camera_port())
        want = "depth" if str(stream).strip().lower() == "depth" else "color"
        try:
            with CameraStream(host, port, timeout=1.5) as cam:
                frame = cam.read()
                for _ in range(2):
                    if frame and frame.get(want) is not None:
                        break
                    nxt = cam.read()
                    if nxt is None:
                        break
                    frame = nxt
        except OSError as exc:
            raise RuntimeError(
                f"camera service {host}:{port} unreachable ({exc}); "
                "start ra-camera-replay or ra-camera"
            ) from exc
        if not frame or frame.get(want) is None:
            raise RuntimeError(f"camera service {host}:{port} returned no {want} frame")
        picture = frame[want] if want == "color" else _depth_preview(frame[want])
        jpeg = _encode_jpeg(picture)
        if jpeg is None:
            raise RuntimeError("no JPEG encoder available; install opencv-python or pillow")
        return Image(data=jpeg, format="jpeg")

    try:
        return body()
    except Exception as exc:  # noqa: BLE001 - tool boundary, reported as text
        return [f"camera unavailable: {exc}"]


@mcp.tool()
def arm_gripper(width_m: float, force_n: float = 1.0, execute: bool = False) -> dict:
    """Set gripper opening in metres (e.g. 0.06) with a force limit in newtons. Preview unless execute=true."""
    def body():
        if not 0.0 <= width_m <= 0.2 or not 0.0 < force_n <= 3.0:
            raise ValueError("width_m must be in [0, 0.2] and force_n in (0, 3]")
        if not execute:
            return {"executed": False, "message": f"preview only: gripper -> {width_m} m at {force_n} N"}
        return {"executed": True, **_ack(_get_transport().gripper(width_m, force_n))}

    return _call(body)


# ---------------------------------------------------------------------------
# safety (always immediate)
# ---------------------------------------------------------------------------
@mcp.tool(meta=UI_META)
def arm_stop() -> dict:
    """Stop motion now and hold the current pose (does not disable the arm)."""
    return _call(lambda: _ack(_get_transport().stop()))


@mcp.tool()
def arm_resume() -> dict:
    """Re-arm after arm_stop / hold so motion commands are accepted again (an e-stop cannot be resumed)."""
    return _call(lambda: _ack(_get_transport().resume()))


@mcp.tool(meta=UI_META)
def arm_estop() -> dict:
    """Emergency stop. Latches; a human must clear it on the arm owner. Use only in an emergency."""
    return _call(lambda: _ack(_get_transport().estop()))


TOOLS = (arm_state, arm_points, arm_predict, arm_move_joints, arm_say, arm_run_blocks,
         arm_home, arm_gripper, arm_stop, arm_resume, arm_estop, arm_motions,
         arm_play_motion, arm_camera_frame, arm_skills, arm_load_skill,
         arm_select_skills, arm_import_skill)


def main() -> None:
    mcp.run()


if __name__ == "__main__":
    main()
