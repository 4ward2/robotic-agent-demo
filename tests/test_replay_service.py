"""The replay camera serves the same protocol as the real capture service."""

import numpy as np
import pytest

from robot_agent.camera import client
from robot_agent.camera.protocol import SID_COLOR, SID_DEPTH, SID_IR
from robot_agent.camera.replay_service import ReplayService, pack_rgbd


@pytest.fixture()
def replay():
    service = ReplayService("127.0.0.1", 0, fps=30, jpeg_quality=0, source_dir=None)
    port = service.start()
    yield port
    service.stop()


def test_metadata(replay):
    meta = client.read_meta("127.0.0.1", replay)
    assert meta["magic"] == "NERO-CAM" and meta["version"] == 1
    assert meta["depth_aligned_to_color"] is True
    assert {s["id"] for s in meta["streams"]} == {SID_DEPTH, SID_IR, SID_COLOR}
    intr = meta["intrinsics"]["color_intrinsic"]
    assert intr["width"] == 640 and intr["height"] == 480 and intr["fx"] > 0


def test_frames(replay):
    with client.CameraStream("127.0.0.1", replay) as cam:
        seqs = []
        for _ in range(3):
            frame = cam.read()
            seqs.append(frame["seq"])
            assert frame["color"].shape == (480, 640, 3) and frame["color"].dtype == np.uint8
            assert frame["depth"].shape == (480, 640) and frame["depth"].dtype == np.uint16
            assert frame["ir"].dtype == np.uint16
            # table between ~370 and ~660 mm, box raised above it
            assert 300 < int(np.median(frame["depth"])) < 700
        assert seqs == sorted(seqs) and len(set(seqs)) == 3


def test_grab(replay):
    color, depth = client.grab("127.0.0.1", replay)
    assert color is not None and depth is not None
    assert color.shape[:2] == depth.shape


def test_recording_round_trip(tmp_path):
    cv2 = pytest.importorskip("cv2")
    import json

    rgb = np.zeros((48, 64, 3), np.uint8)
    rgb[:, :, 2] = 200  # blue in RGB
    depth = np.full((48, 64), 512, np.uint16)
    for sub in ("color", "depth"):
        (tmp_path / sub).mkdir()
    cv2.imwrite(str(tmp_path / "color/00000001.jpg"), rgb[:, :, ::-1])
    cv2.imwrite(str(tmp_path / "depth/00000001.png"), depth)
    (tmp_path / "meta.jsonl").write_text(
        json.dumps({"seq": 1, "ts_ns": 0, "COLOR": "color/00000001.jpg", "DEPTH": "depth/00000001.png"}) + "\n"
    )
    service = ReplayService("127.0.0.1", 0, fps=30, jpeg_quality=0, source_dir=str(tmp_path))
    port = service.start()
    try:
        color, got_depth = client.grab("127.0.0.1", port)
    finally:
        service.stop()
    assert color.shape == (48, 64, 3)
    assert color[..., 0].mean() > 150  # BGR: blue channel first
    assert np.array_equal(got_depth, depth)


def test_jpeg_packing():
    pytest.importorskip("cv2")
    rgb = np.full((8, 8, 3), 128, np.uint8)
    pkt = pack_rgbd(1, rgb, None, None, jpeg_quality=80)
    assert pkt.streams[0].payload[:2] == b"\xff\xd8"


def test_camera_mcp_server_replay(tmp_path):
    """End to end: MCP stdio server -> replay camera -> snapshot files."""
    pytest.importorskip("mcp")
    import asyncio
    import json
    import os
    import socket
    import sys
    from pathlib import Path

    from mcp import ClientSession
    from mcp.client.stdio import StdioServerParameters, stdio_client

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, PYTHONPATH=str(root), RA_DATA_DIR=str(tmp_path / "data"))

    async def run():
        params = StdioServerParameters(
            command=sys.executable, args=["-m", "robot_agent.mcp.camera_server", "--replay"],
            env=env, cwd=str(root),
        )
        async with stdio_client(params) as (read, write):
            async with ClientSession(read, write) as session:
                await session.initialize()
                names = {t.name for t in (await session.list_tools()).tools}
                assert {"camera_start", "camera_snapshot", "camera_stop"} <= names

                async def call(name, args=None):
                    res = await session.call_tool(name, args or {})
                    return json.loads(res.content[0].text)

                start = await call("camera_start", {"port": port})
                assert start["ok"], start
                assert start["replay"] is True
                snap = await call("camera_snapshot", {"out_dir": str(tmp_path / "snap"), "save_ply": True})
                assert snap["ok"], snap
                assert snap["depth"]["valid_pct"] > 90
                assert Path(snap["files"]["ply"]).is_file()
                stop = await call("camera_stop")
                assert stop["stopped"] is True

    asyncio.run(run())
