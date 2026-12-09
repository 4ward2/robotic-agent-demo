# Orbbec depth camera setup

The camera layer targets the **Orbbec DaBai DC1** through the public C API of
**Orbbec SDK v1.10.x** (`robot_agent/camera/orbbec_api.py`, a ctypes binding
to functions declared in the SDK headers under `third_party/OrbbecSDK`). Other
Orbbec cameras supported by SDK v1 should work with different stream sizes.

No hardware? Skip this page and run `python -m robot_agent.camera.replay_service`.

## 1. Install the SDK runtime (not included here)

The SDK binary is proprietary (Orbbec products only) and is **not** in this
repository. Get Orbbec SDK v1.10.x, or OrbbecViewer v1.10.37 which ships the
same `OrbbecSDK.dll`, from Orbbec's official download pages.

- **Windows 10/11**: also install the Orbbec SensorDriver (v4.3.0.22 is known
  to work) shipped with the SDK/viewer. Close OrbbecViewer before starting the
  service: only one process can own the camera.
- **Linux**: point `ORBBEC_SDK_DIR` at the folder that contains `libOrbbecSDK.so`
  and install the SDK's udev rules. (The demo was developed on Windows; the
  Linux path loads the library the same way but is less tested.)

```bash
# Windows (PowerShell)
$env:ORBBEC_SDK_DIR = "C:\path\to\OrbbecSDK\bin"
# Linux
export ORBBEC_SDK_DIR=/opt/OrbbecSDK/lib
```

> **Do not use Orbbec SDK v2 for the DC1.** SDK v2 does not list the DC1 and
> cannot open its streams. Do not flash a v2/UVC firmware unless you intend to
> migrate the code.

## 2. Check the camera

```bash
pip install -e ".[camera]"
python -m robot_agent.camera.probe devices
python -m robot_agent.camera.probe profiles
python -m robot_agent.camera.probe param
python -m robot_agent.camera.probe grab --seconds 3
```

If `devices` is empty: quit OrbbecViewer, check the driver, try another USB
port. `--log-level 1` prints verbose SDK logs.

## 3. Run the service

```bash
python -m robot_agent.camera.capture_service                # TCP 127.0.0.1:7777
python -m robot_agent.camera.preview                        # 3-pane viewer (q quits, s saves)
python -m robot_agent.camera.capture_service --record recordings/run1 --record-fps 10
python -m robot_agent.camera.capture_service --jpeg-quality 85    # ~35 MB/s instead of ~61 MB/s
python -m robot_agent.camera.capture_service --index 1 --port 7778  # second camera
```

The service watches the camera: if no complete frameset arrives for
`--watchdog-secs` (default 5 s) it reopens the device while TCP clients stay
connected.

## DaBai DC1 facts

| Item | Value |
|---|---|
| USB | VID `0x2BC5`, PID `0x0657`, USB 2.0 |
| Depth | 640x400@30 Y11 (also 1280x800@7, 320x200), unpacked to uint16 mm by the SDK; `0` = invalid |
| IR | 640x400@30 Y10 |
| Colour | 640x480@30 RGB / YUYV (also 1280x720@30) |
| Default capture | depth + IR + colour at 30 fps, `ALIGN_D2C_SW` → depth 640x480 in the colour pixel grid |

Behaviour that matters:

1. **MJPEG colour does not start on Windows** ("Stream profile not found").
   Use RGB (default) or YUYV.
2. **No hardware frame sync.** Depth, IR and colour are near-simultaneous
   (about one frame of skew during fast motion).
3. **Aligned depth is already in colour pixel coordinates — do not rotate it.**
   The raw IR image is upside down relative to colour, so the service rotates
   only IR by 180° by default (`--no-ir-rotate` disables, `--depth-rotate`
   exists for units that need it). `rotation_deg` in the metadata reports what
   was applied; consumers must not rotate again.
4. The device-side rotate properties are not supported on the DC1; leave the
   mirror properties at their defaults.
5. Colour starts about 1 s after depth/IR; the service waits for complete
   framesets (`--allow-partial` to publish incomplete ones).
6. Intrinsics differ per unit. Read them from the metadata line
   (`intrinsics.color_intrinsic`; after alignment the depth intrinsic is the
   same). Typical values: fx ≈ fy ≈ 490, cx ≈ 319, cy ≈ 216 at 640x480, small
   colour distortion (k1 ≈ 0.076, k2 ≈ −0.103).

## Bandwidth

| Mode | per frame | at 30 fps |
|---|---:|---:|
| RGB24 + depth + IR | ~2.05 MB | ~61 MB/s |
| JPEG colour q85 + depth + IR | ~1.18 MB | ~35 MB/s |
| no IR | ~1.5 MB | ~46 MB/s |

Each client queue holds at most 2 frames; slow clients drop old frames and
never slow down capture.

## Clients in this repo

- `robot_agent.camera.client` (`grab`, `CameraStream`) — Python
- `robot_agent.mcp.camera_server` — MCP tools for an LLM agent
- `apps/camera_client_csharp` — .NET / Unity reader
- `apps/bevy_teleop` — Rust reader inside the desktop app
- `apps/object_track`, `tools/*` — tracking and calibration
