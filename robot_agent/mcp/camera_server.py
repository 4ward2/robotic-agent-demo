"""Depth camera MCP server (stdio).

Tools manage a local camera service child process and expose metadata /
snapshots to an LLM agent.  Live frames for apps should still be read from
the service's TCP port (docs/camera-protocol.md); MCP is not used to ship
full-rate frame payloads.

Two back ends with the same tools:

* real camera: ``robot_agent.camera.capture_service`` (Orbbec SDK v1, DaBai DC1)
* no hardware: ``robot_agent.camera.replay_service`` (synthetic scene or a
  recording) — enable with ``--replay`` / ``RA_CAMERA_REPLAY=1`` or per call
  with ``camera_start(replay=True)``.

Run:
    python -m robot_agent.mcp.camera_server            # real camera
    python -m robot_agent.mcp.camera_server --replay   # synthetic camera
"""
from __future__ import annotations

import argparse
import atexit
import json
import logging
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from mcp.server.mcpserver import MCPServer

from robot_agent import config
from robot_agent.camera.orbbec_api import OrbbecSDK
from robot_agent.camera.protocol import (
    FMT_JPEG,
    FMT_RGB24,
    FMT_U16,
    FMT_U16_MM,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FrameReader,
)
from robot_agent.camera.client import decode_stream

REPO_ROOT = Path(__file__).resolve().parents[2]
TEMP = config.data_dir() / "camera_mcp"
TEMP.mkdir(parents=True, exist_ok=True)
STATE = Path(os.environ.get("RA_CAMERA_MCP_STATE", str(TEMP / "state.json")))
SERVICE_LOG = TEMP / "service.log"
MCP_LOG = TEMP / "mcp.log"

logging.basicConfig(
    filename=str(MCP_LOG),
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(message)s",
)
log = logging.getLogger("camera-mcp")


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


# Default back end; main() may override from the command line.
REPLAY_DEFAULT = _env_flag("RA_CAMERA_REPLAY")
REPLAY_DIR_DEFAULT = os.environ.get("RA_CAMERA_REPLAY_DIR", "").strip()

CREATE_NO_WINDOW = 0x08000000 if os.name == "nt" else 0
_proc: subprocess.Popen | None = None

mcp = MCPServer(
    "robot-camera",
    instructions=(
        "RGB-D camera control (Orbbec DaBai DC1, or a synthetic/replay camera). "
        "Start the camera service with camera_start, then read live frames from "
        "its TCP port (NRC1 protocol: 28-byte header, 12-byte descriptors). Use "
        "camera_snapshot for a one-off aligned RGB-D frame with depth statistics "
        "and an optional PLY point cloud. Stop with camera_stop."
    ),
)


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def _load_state() -> dict:
    try:
        return json.loads(STATE.read_text(encoding="utf-8"))
    except Exception:
        return {}


def _save_state(state: dict) -> None:
    STATE.write_text(json.dumps(state, indent=2), encoding="utf-8")


def _clear_state() -> None:
    try:
        STATE.unlink()
    except FileNotFoundError:
        pass


def _port_open(host: str, port: int, timeout: float = 0.4) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def _read_meta(host: str, port: int, timeout: float = 3.0) -> dict:
    sock = socket.create_connection((host, port), timeout=timeout)
    try:
        sock.settimeout(timeout)
        reader = FrameReader(sock)
        return reader.read_meta()
    finally:
        try:
            sock.close()
        except OSError:
            pass


def _tail(path: Path, n: int = 40) -> str:
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
        return "\n".join(lines[-n:])
    except FileNotFoundError:
        return ""


def _pid_alive(pid: int) -> bool:
    if not pid:
        return False
    if os.name == "nt":
        try:
            out = subprocess.run(
                ["tasklist", "/FI", f"PID eq {pid}", "/NH"],
                capture_output=True,
                text=True,
                timeout=5,
                creationflags=CREATE_NO_WINDOW,
            ).stdout
            return str(pid) in out
        except Exception:
            return False
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _stop_pid(pid: int) -> None:
    global _proc
    if _proc is not None and _proc.poll() is None:
        try:
            _proc.terminate()
            _proc.wait(timeout=5)
            return
        except Exception:
            pass
    if not pid:
        return
    if os.name != "nt":
        try:
            import signal

            os.kill(pid, signal.SIGTERM)
        except OSError as e:
            log.warning("kill %s failed: %s", pid, e)
        return
    try:
        subprocess.run(
            ["taskkill", "/PID", str(pid), "/T", "/F"],
            capture_output=True,
            timeout=10,
            creationflags=CREATE_NO_WINDOW,
        )
    except Exception as e:
        log.warning("taskkill %s failed: %s", pid, e)


def _running_state() -> dict | None:
    state = _load_state()
    host = state.get("host", config.camera_host())
    port = int(state.get("port", config.camera_port()))
    if state and _port_open(host, port):
        return state
    return None


def _service_command(
    index: int,
    host: str,
    port: int,
    record: str,
    record_fps: float,
    color_format: str,
    jpeg_quality: int,
    no_ir: bool,
    no_depth: bool,
    no_color: bool,
    sdk: str,
    replay: bool = False,
    replay_dir: str = "",
) -> list[str]:
    if replay:
        cmd = [
            sys.executable, "-m", "robot_agent.camera.replay_service",
            "--bind", host,
            "--port", str(port),
            "--jpeg-quality", str(jpeg_quality),
        ]
        if replay_dir:
            cmd += ["--dir", str(Path(replay_dir).resolve())]
        return cmd
    cmd = [
        sys.executable, "-m", "robot_agent.camera.capture_service",
        "--index", str(index),
        "--bind", host,
        "--port", str(port),
        "--color-format", color_format,
        "--jpeg-quality", str(jpeg_quality),
        "--stats", "5",
    ]
    if record:
        cmd += ["--record", str(Path(record).resolve()), "--record-fps", str(record_fps)]
    if no_ir:
        cmd.append("--no-ir")
    if no_depth:
        cmd.append("--no-depth")
    if no_color:
        cmd.append("--no-color")
    if sdk:
        cmd += ["--sdk", sdk]
    return cmd


# ---------------------------------------------------------------------------
# tools
# ---------------------------------------------------------------------------
@mcp.tool()
def camera_list_devices(sdk: str = "") -> dict:
    """List connected Orbbec devices (index, name, pid, vid, connection).

    In replay mode this reports the virtual camera instead of touching the SDK.
    """
    if REPLAY_DEFAULT:
        return {"devices": [{"index": 0, "name": "replay camera",
                             "source": REPLAY_DIR_DEFAULT or "synthetic"}], "replay": True}
    s = OrbbecSDK(sdk or None)
    s.set_log_level(5)
    return {"devices": s.list_devices()}


@mcp.tool()
def camera_start(
    index: int = 0,
    host: str = "",
    port: int = 0,
    record: str = "",
    record_fps: float = 10.0,
    color_format: str = "RGB",
    jpeg_quality: int = 0,
    no_ir: bool = False,
    no_depth: bool = False,
    no_color: bool = False,
    sdk: str = "",
    replay: bool | None = None,
    replay_dir: str = "",
) -> dict:
    """Start the camera service in the background. Returns PID, port and metadata.

    index: device index when multiple cameras are connected.
    record: optional directory; writes PNG16 depth/IR + JPG color + meta.
    color_format: RGB (default) or YUYV. MJPEG does not work on DC1/Windows.
    jpeg_quality: 0 = raw RGB24; 1..100 = JPEG color (lower bandwidth).
    sdk: folder containing OrbbecSDK.dll (default: env ORBBEC_SDK_DIR).
    replay: serve a synthetic scene (or replay_dir recording) instead of the real
        camera; default comes from --replay / RA_CAMERA_REPLAY.
    replay_dir: capture_service --record folder to loop in replay mode.
    """
    global _proc
    host = host or config.camera_host()
    port = int(port or config.camera_port())
    if replay is None:
        replay = REPLAY_DEFAULT
    replay_dir = replay_dir or (REPLAY_DIR_DEFAULT if replay else "")
    color_format = color_format.upper()
    if color_format not in ("RGB", "YUYV"):
        return {"ok": False, "error": "color_format must be RGB or YUYV; DC1 MJPEG fails on Windows"}

    existing = _running_state()
    if existing and int(existing.get("port", port)) == port:
        try:
            meta = _read_meta(existing["host"], int(existing["port"]))
        except Exception:
            meta = None
        return {
            "ok": True,
            "already_running": True,
            "pid": existing.get("pid"),
            "host": existing["host"],
            "port": int(existing["port"]),
            "meta": meta,
        }
    if _port_open(host, port):
        return {"ok": False, "error": f"port {host}:{port} is already in use by another process"}

    cmd = _service_command(
        index, host, port, record, record_fps, color_format, jpeg_quality,
        no_ir, no_depth, no_color, sdk, bool(replay), replay_dir,
    )
    log.info("starting: %s", " ".join(cmd))
    SERVICE_LOG.parent.mkdir(parents=True, exist_ok=True)
    logf = SERVICE_LOG.open("a", encoding="utf-8", errors="replace")
    logf.write(f"\n=== {time.strftime('%Y-%m-%d %H:%M:%S')} start ===\n")
    logf.flush()
    env = dict(os.environ)
    env["PYTHONPATH"] = str(REPO_ROOT) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    try:
        _proc = subprocess.Popen(
            cmd,
            cwd=str(REPO_ROOT),
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=logf,
            stderr=subprocess.STDOUT,
            creationflags=CREATE_NO_WINDOW,
        )
        logf.close()
    except Exception as e:
        return {"ok": False, "error": f"failed to start capture service: {e}"}

    deadline = time.time() + 20.0
    meta = None
    while time.time() < deadline:
        if _proc.poll() is not None:
            return {
                "ok": False,
                "error": f"capture service exited with code {_proc.returncode}",
                "log": _tail(SERVICE_LOG),
            }
        if _port_open(host, port):
            try:
                meta = _read_meta(host, port)
                break
            except Exception:
                pass
        time.sleep(0.25)
    if meta is None:
        _stop_pid(_proc.pid)
        return {"ok": False, "error": "capture service did not become ready", "log": _tail(SERVICE_LOG)}

    state = {
        "pid": _proc.pid,
        "host": host,
        "port": port,
        "started": time.time(),
        "record": str(Path(record).resolve()) if record else "",
        "replay": bool(replay),
        "log": str(SERVICE_LOG),
    }
    _save_state(state)
    return {
        "ok": True,
        "pid": _proc.pid,
        "host": host,
        "port": port,
        "record": state["record"],
        "replay": bool(replay),
        "meta": meta,
    }


@mcp.tool()
def camera_stop() -> dict:
    """Stop the capture service started by this MCP server."""
    global _proc
    state = _load_state()
    if not state:
        if _proc is not None and _proc.poll() is None:
            _stop_pid(_proc.pid)
            _proc = None
            return {"ok": True, "stopped": True}
        return {"ok": True, "stopped": False, "note": "no service state"}
    _stop_pid(int(state.get("pid", 0)))
    _proc = None
    _clear_state()
    return {"ok": True, "stopped": True, "pid": state.get("pid")}


@mcp.tool()
def camera_status() -> dict:
    """Return whether the capture service is running, its port and metadata."""
    state = _load_state()
    if not state:
        return {"running": False}
    host = state.get("host", config.camera_host())
    port = int(state.get("port", config.camera_port()))
    alive = _port_open(host, port)
    if not alive:
        _clear_state()
        return {"running": False, "stale_pid": state.get("pid")}
    try:
        meta = _read_meta(host, port)
    except Exception as e:
        return {"running": True, "pid": state.get("pid"), "host": host, "port": port, "meta_error": str(e)}
    return {
        "running": True,
        "pid": state.get("pid"),
        "host": host,
        "port": port,
        "uptime_s": round(time.time() - float(state.get("started", time.time())), 1),
        "record": state.get("record", ""),
        "meta": meta,
    }


@mcp.tool()
def camera_meta(host: str = "", port: int = 0) -> dict:
    """Read the metadata/intrinsics line from a running capture service."""
    state = _load_state()
    if not host:
        host = state.get("host", config.camera_host())
    if not port:
        port = int(state.get("port", config.camera_port()))
    return {"ok": True, "meta": _read_meta(host, port)}


@mcp.tool()
def camera_snapshot(
    out_dir: str = "",
    save_ply: bool = True,
    host: str = "",
    port: int = 0,
) -> dict:
    """Grab one complete depth+IR+color frameset, save files, optionally write a PLY.

    Returns the directory, file paths, depth statistics and intrinsics. The
    service must already be running (camera_start).
    """
    state = _load_state()
    if not host:
        host = state.get("host", config.camera_host())
    if not port:
        port = int(state.get("port", config.camera_port()))

    try:
        sock = socket.create_connection((host, port), timeout=3)
    except OSError as e:
        return {"ok": False, "error": f"capture service not reachable at {host}:{port}: {e}"}
    try:
        sock.settimeout(5)
        reader = FrameReader(sock)
        meta = reader.read_meta()
        wanted = {s["id"] for s in meta.get("streams", [])}
        frame = None
        for _ in range(150):
            f = reader.read_frame()
            if f is None:
                break
            if wanted <= {s.sid for s in f.streams}:
                frame = f
                break
        if frame is None:
            return {"ok": False, "error": "no complete frameset received"}
    finally:
        try:
            sock.close()
        except OSError:
            pass

    out = Path(out_dir).resolve() if out_dir else TEMP / "snapshots" / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=True)
    (out / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    files: dict[str, str] = {}
    depth = ir = rgb = None
    for s in frame.streams:
        if s.sid == SID_COLOR:
            if s.fmt == FMT_JPEG:
                bgr = decode_stream(s)
                rgb = bgr[:, :, ::-1].copy()
            elif s.fmt == FMT_RGB24:
                rgb = np.frombuffer(s.payload, np.uint8).reshape(s.height, s.width, 3).copy()
            else:
                continue
            p = out / "color.png"
            _imwrite_rgb(p, rgb)
            files["color"] = str(p)
        elif s.sid == SID_DEPTH and s.fmt == FMT_U16_MM:
            depth = np.frombuffer(s.payload, np.uint16).reshape(s.height, s.width).copy()
            p = out / "depth.png"
            _imwrite_u16(p, depth)
            files["depth"] = str(p)
            np.save(out / "depth_mm.npy", depth)
            files["depth_npy"] = str(out / "depth_mm.npy")
        elif s.sid == SID_IR and s.fmt == FMT_U16:
            ir = np.frombuffer(s.payload, np.uint16).reshape(s.height, s.width).copy()
            p = out / "ir.png"
            _imwrite_u16(p, ir)
            files["ir"] = str(p)
            np.save(out / "ir.npy", ir)
            files["ir_npy"] = str(out / "ir.npy")

    result: dict = {
        "ok": True,
        "dir": str(out),
        "files": files,
        "seq": frame.seq,
        "ts_ns": frame.ts_ns,
        "intrinsics": meta.get("intrinsics", {}),
    }
    if depth is not None:
        valid = depth[depth > 0]
        result["depth"] = {
            "width": int(depth.shape[1]),
            "height": int(depth.shape[0]),
            "min_mm": int(valid.min()) if valid.size else 0,
            "max_mm": int(valid.max()) if valid.size else 0,
            "median_mm": int(np.median(valid)) if valid.size else 0,
            "valid_pct": round(100.0 * valid.size / depth.size, 1),
        }
    if save_ply and depth is not None and rgb is not None:
        p = _write_ply(out / "pointcloud.ply", depth, rgb, meta["intrinsics"]["depth_intrinsic"])
        files["ply"] = str(p)
        result["files"] = files
    return result


def _imwrite_rgb(path: Path, rgb: np.ndarray) -> None:
    try:
        import cv2

        cv2.imwrite(str(path), rgb[:, :, ::-1])
    except ImportError:
        from PIL import Image

        Image.fromarray(rgb).save(path)


def _imwrite_u16(path: Path, img: np.ndarray) -> None:
    try:
        import cv2

        cv2.imwrite(str(path), img)
    except ImportError:
        from PIL import Image

        Image.fromarray(img.astype(np.uint16)).save(path)


def _write_ply(path: Path, depth_mm: np.ndarray, rgb: np.ndarray, intr: dict) -> Path:
    fx, fy, cx, cy = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
    step = 2
    vv, uu = np.mgrid[0:depth_mm.shape[0]:step, 0:depth_mm.shape[1]:step]
    zz = depth_mm[::step, ::step].astype(np.float32)
    colors = rgb[::step, ::step]
    mask = zz > 0
    z = zz[mask] / 1000.0
    u = uu[mask].astype(np.float32)
    v = vv[mask].astype(np.float32)
    xyz = np.stack([(u - cx) * z / fx, -((v - cy) * z / fy), z], axis=1)
    col = colors[mask]
    rec = np.empty(len(xyz), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                    ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    rec["x"], rec["y"], rec["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    rec["red"], rec["green"], rec["blue"] = col[:, 0], col[:, 1], col[:, 2]
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(rec)}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    path.write_bytes(header + rec.tobytes())
    return path


@atexit.register
def _shutdown() -> None:
    # Only stop a service this process started; leave an externally started one.
    if _proc is not None and _proc.poll() is None:
        try:
            _proc.terminate()
        except Exception:
            pass


def main(argv: list[str] | None = None) -> int:
    global REPLAY_DEFAULT, REPLAY_DIR_DEFAULT
    ap = argparse.ArgumentParser(description="RGB-D camera MCP server (stdio)")
    ap.add_argument("--replay", action="store_true",
                    help="manage the synthetic/replay camera instead of the real one")
    ap.add_argument("--replay-dir", default="", help="recording folder for --replay")
    args = ap.parse_args(argv)
    if args.replay:
        REPLAY_DEFAULT = True
    if args.replay_dir:
        REPLAY_DIR_DEFAULT = args.replay_dir
        REPLAY_DEFAULT = True
    mcp.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
