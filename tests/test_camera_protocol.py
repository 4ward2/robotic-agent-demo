"""NRC1 wire format: pack -> socket -> FrameReader round trip."""

import json
import socket
import threading

import numpy as np

from robot_agent.camera.protocol import (
    DESC,
    FMT_RGB24,
    FMT_U16_MM,
    FRAME_HDR,
    SID_COLOR,
    SID_DEPTH,
    FramePacket,
    FrameReader,
    StreamPacket,
    meta_line,
)


def _packet():
    depth = (np.arange(12, dtype=np.uint16) * 100).reshape(3, 4)
    color = np.full((3, 4, 3), 7, np.uint8)
    return FramePacket(
        seq=42,
        ts_ns=123456789,
        streams=(
            StreamPacket(SID_DEPTH, FMT_U16_MM, 4, 3, depth.tobytes()),
            StreamPacket(SID_COLOR, FMT_RGB24, 4, 3, color.tobytes()),
        ),
    ), depth, color


def test_pack_layout():
    pkt, depth, color = _packet()
    wire = pkt.pack()
    assert wire[:4] == b"NRC1"
    assert len(wire) == FRAME_HDR.size + 2 * DESC.size + depth.nbytes + color.nbytes
    assert FRAME_HDR.size == 28 and DESC.size == 12


def test_socket_round_trip():
    pkt, depth, color = _packet()
    a, b = socket.socketpair()
    meta = {"magic": "NERO-CAM", "version": 1, "streams": []}

    def send():
        a.sendall(meta_line(meta) + pkt.pack())
        a.close()

    threading.Thread(target=send).start()
    reader = FrameReader(b)
    assert reader.read_meta() == json.loads(json.dumps(meta))
    got = reader.read_frame()
    assert got.seq == 42 and got.ts_ns == 123456789
    d = np.frombuffer(got.streams[0].payload, np.uint16).reshape(3, 4)
    assert np.array_equal(d, depth)
    assert got.streams[1].payload == color.tobytes()
    assert reader.read_frame() is None  # clean EOF
    b.close()
