"""NERO camera wire protocol (v1).

Transport: TCP, little-endian.

On connect the server sends one UTF-8 JSON line terminated by '\\n':

    {"magic":"NERO-CAM","version":1,"seq":0,"streams":[...],
     "depth_scale":1.0,"aligned":true,"intrinsics":{...}}

After that the server streams binary frames:

    FrameHeader  <4sHHQQI   magic=b'NRC1', version, count, seq, ts_ns, payload_bytes
    Descriptor   <BBHHHI    stream_id, format, flags, width, height, size   (x count)
    Payloads     raw bytes in descriptor order

Stream ids:  1=DEPTH, 2=IR, 3=COLOR
Formats:     1=U16_MM (uint16 millimetres), 2=RGB24, 3=JPEG, 4=GRAY8
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from typing import Iterable

FRAME_MAGIC = b"NRC1"
PROTOCOL_VERSION = 1

FRAME_HDR = struct.Struct("<4sHHQQI")
DESC = struct.Struct("<BBHHHI")

SID_DEPTH = 1
SID_IR = 2
SID_COLOR = 3

FMT_U16_MM = 1
FMT_RGB24 = 2
FMT_JPEG = 3
FMT_GRAY8 = 4
FMT_U16 = 5

SID_NAMES = {SID_DEPTH: "DEPTH", SID_IR: "IR", SID_COLOR: "COLOR"}
FMT_NAMES = {
    FMT_U16_MM: "U16_MM",
    FMT_RGB24: "RGB24",
    FMT_JPEG: "JPEG",
    FMT_GRAY8: "GRAY8",
    FMT_U16: "U16",
}


@dataclass(frozen=True)
class StreamPacket:
    sid: int
    fmt: int
    width: int
    height: int
    payload: bytes
    flags: int = 0


@dataclass(frozen=True)
class FramePacket:
    seq: int
    ts_ns: int
    streams: tuple[StreamPacket, ...]

    def pack(self) -> bytes:
        descs = b"".join(
            DESC.pack(s.sid, s.fmt, s.flags, s.width, s.height, len(s.payload))
            for s in self.streams
        )
        total = sum(len(s.payload) for s in self.streams)
        hdr = FRAME_HDR.pack(
            FRAME_MAGIC, PROTOCOL_VERSION, len(self.streams), self.seq, self.ts_ns, total
        )
        return b"".join([hdr, descs, *(s.payload for s in self.streams)])


class FrameReader:
    """Incremental reader for the server stream (used by clients)."""

    def __init__(self, sock):
        self.sock = sock
        self._file = sock.makefile("rb")

    def read_meta(self) -> dict:
        line = self._file.readline()
        if not line:
            raise EOFError("connection closed before metadata")
        return json.loads(line.decode("utf-8"))

    def read_frame(self) -> FramePacket | None:
        hdr = self._read_exact(FRAME_HDR.size)
        if hdr is None:
            return None
        magic, version, count, seq, ts_ns, total = FRAME_HDR.unpack(hdr)
        if magic != FRAME_MAGIC:
            raise ValueError(f"bad frame magic {magic!r}")
        if version != PROTOCOL_VERSION:
            raise ValueError(f"unsupported protocol version {version}")
        descs = []
        for _ in range(count):
            raw = self._read_exact(DESC.size)
            if raw is None:
                return None
            descs.append(DESC.unpack(raw))
        streams = []
        for sid, fmt, flags, w, h, size in descs:
            payload = self._read_exact(size)
            if payload is None:
                return None
            streams.append(StreamPacket(sid, fmt, w, h, payload, flags))
        return FramePacket(seq, ts_ns, tuple(streams))

    def _read_exact(self, n: int) -> bytes | None:
        buf = bytearray(n)
        view = memoryview(buf)
        got = 0
        while got < n:
            k = self._file.readinto(view[got:])
            if not k:
                return None
            got += k
        return bytes(buf)


def meta_line(meta: dict) -> bytes:
    return (json.dumps(meta, separators=(",", ":")) + "\n").encode("utf-8")


def iter_streams(streams: Iterable[StreamPacket]):
    for s in streams:
        yield s
