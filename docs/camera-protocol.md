# Camera wire protocol (NRC1, v1)

Implemented by `robot_agent/camera/protocol.py`. Served by both
`robot_agent.camera.capture_service` (real Orbbec camera) and
`robot_agent.camera.replay_service` (recording or synthetic scene), so every
consumer works the same with or without hardware.

Transport: TCP, little-endian, default `127.0.0.1:7777` (`RA_CAMERA_HOST` / `RA_CAMERA_PORT`).

## Metadata line

The server sends one UTF-8 JSON line terminated by `\n` immediately after a
client connects:

```json
{
  "magic": "NERO-CAM",
  "version": 1,
  "created_ns": 1796300448957198600,
  "depth_aligned_to_color": true,
  "depth_units": "millimetre",
  "rotation_deg": {"depth": 0, "ir": 180},
  "streams": [
    {"id": 1, "name": "DEPTH", "format": "U16_MM", "width": 640, "height": 480, "fps": 30},
    {"id": 2, "name": "IR",    "format": "U16",    "width": 640, "height": 400, "fps": 30},
    {"id": 3, "name": "COLOR", "format": "RGB24",  "width": 640, "height": 480, "fps": 30}
  ],
  "intrinsics": {
    "depth_intrinsic": {"fx": 489.935852, "fy": 489.935852, "cx": 318.520721, "cy": 216.277466, "width": 640, "height": 480},
    "color_intrinsic": {"fx": 489.935852, "fy": 489.935852, "cx": 318.520721, "cy": 216.277466, "width": 640, "height": 480},
    "depth_distortion": {"k1": 0, "k2": 0, "k3": 0, "k4": 0, "k5": 0, "k6": 0, "p1": 0, "p2": 0},
    "color_distortion": {"k1": 0.0759275, "k2": -0.1034004, "k3": 0, "k4": 0, "k5": 0, "k6": 0, "p1": 0.0001412, "p2": 0.0002694},
    "depth_to_color": {"rot": [1,0,0, 0,1,0, 0,0,1], "trans": [0,0,0]},
    "is_mirrored": false
  }
}
```

The `magic` string `NERO-CAM` is kept for wire compatibility. The replay
service adds `"source": "synthetic"` or `"source": "replay:<folder>"`.

`rotation_deg` reports the host rotation already applied to each stream. Depth
is normally 0 because `ALIGN_D2C_SW` already puts it in the colour pixel grid;
rotating it again mirrors it against the colour image. Raw IR is normally 180.
Do not apply another rotation in the consumer.

## Binary frames

```
FrameHeader  <4sHHQQI   magic='NRC1', version, count, seq, ts_ns, payload_bytes
Descriptor   <BBHHHI    stream_id, format, flags, width, height, size   (x count)
Payloads     raw bytes, in descriptor order
```

- `FrameHeader` is 28 bytes, `Descriptor` is 12 bytes.
- `ts_ns` is host receive time (`time.time_ns()`), same clock for all streams.
- `payload_bytes` is the sum of all descriptor `size` fields.
- `seq` starts at 1 and increases per published (complete) frameset.
- `flags` is currently 0.

Stream ids and formats:

| id | name | format id | payload |
|---|---|---|---|
| 1 | DEPTH | 1 (`U16_MM`) | `w*h*2` bytes, uint16 mm, row-major |
| 2 | IR | 5 (`U16`) | `w*h*2` bytes, uint16 raw |
| 3 | COLOR | 2 (`RGB24`) | `w*h*3` bytes, R,G,B |
| 3 | COLOR | 3 (`JPEG`) | complete JPEG bytes (`--jpeg-quality`) |

Depth `0` means invalid / out of range. IR values are raw Y10-unpacked-to-Y16,
not millimetres.

## Python reader

The easiest way is `robot_agent.camera.client`:

```python
from robot_agent.camera.client import CameraStream, grab

color_bgr, depth_mm = grab()              # one frame
with CameraStream() as cam:               # continuous
    frame = cam.read()                    # {"seq", "ts_ns", "color", "depth", "ir"}
```

Raw reader:

```python
import socket
import numpy as np
from robot_agent.camera.protocol import FrameReader

s = socket.create_connection(("127.0.0.1", 7777))
r = FrameReader(s)
meta = r.read_meta()
while True:
    f = r.read_frame()
    if f is None:
        break
    for st in f.streams:
        if st.sid == 1:
            depth = np.frombuffer(st.payload, "<u2").reshape(st.height, st.width)
        elif st.sid == 3 and st.fmt == 2:
            rgb = np.frombuffer(st.payload, np.uint8).reshape(st.height, st.width, 3)
```

## C# reader (Unity-friendly)

See `apps/camera_client_csharp/Program.cs`. Core loop:

```csharp
byte[] h = ReadExact(stream, 28);
ushort count = BinaryPrimitives.ReadUInt16LittleEndian(h.AsSpan(6));
ulong seq = BinaryPrimitives.ReadUInt64LittleEndian(h.AsSpan(8));
for (int i = 0; i < count; i++) {
    byte[] d = ReadExact(stream, 12);
    // id=d[0], fmt=d[1], w=UInt16@4, h=UInt16@6, size=UInt32@8
}
```

In Unity, keep the socket on a background thread, copy the newest payload into
a `ConcurrentQueue`, and call `Texture2D.LoadRawTextureData` from `Update()`.
Use `TextureFormat.RGB24` for color and `TextureFormat.R16` for depth/IR.

## Unprojection

Depth is aligned to the color camera, and the released image is upright, so
use the reported intrinsics on the received depth image directly:

```
X = (u - cx) * z / fx
Y = (v - cy) * z / fy
Z = z
```

- Units are millimetres.
- `(u,v)` is the depth pixel coordinate, `z = depth[u,v]`.
- Camera frame: X right, Y down, Z forward.
- Unity: `new Vector3(X, -Y, Z) * 0.001f`
- Godot: `Vector3(X, -Y, -Z) * 0.001`
- Unreal: `FVector(X, Z, -Y) * 0.1` (cm) — verify handedness in your scene.

For high-quality texturing, undistort color with `color_distortion`
(Brown-Conrady: k1, k2, p1, p2, k3) because aligned depth is in the distorted
color pixel grid. For most games the distortion is small enough to ignore.

## Bandwidth

| Mode | bytes/frame | 30 fps |
|---|---|---|
| RGB24 + depth + IR | 2,048,000 | ~61 MB/s |
| JPEG color q85 + depth + IR | ~1.18 MB | ~35 MB/s |
| no IR | ~1.54 MB | ~46 MB/s |
| depth 320x200 + IR 320x200 + RGB | ~1.36 MB | ~41 MB/s |

The service keeps at most 2 frames per client and drops the oldest if the
client is slow; capture never blocks on a slow consumer.

## Recording layout

`--record DIR --record-fps N` writes:

```
DIR/meta.json                 # same metadata as the TCP hello line
DIR/meta.jsonl                # one line per recorded frame: seq, ts_ns, file names
DIR/color/00000021.jpg
DIR/depth/00000021.png        # 16-bit PNG, millimetres
DIR/ir/00000021.png           # 16-bit PNG
```

Only complete framesets are recorded. `meta.json` is written at service start.

`python -m robot_agent.camera.replay_service --dir DIR` loops such a recording
over TCP with the metadata from `meta.json`.
