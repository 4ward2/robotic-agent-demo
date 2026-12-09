"""DaBai DC1 capture service.

Grabs depth + IR + color at 30 fps, aligns depth to color, and publishes
frames over a small TCP protocol (see protocol.py) and/or records them.

The camera is watched: if no complete frameset arrives for a while, or an SDK
call fails, the pipeline is closed and reopened instead of leaving the service
alive with no images. The TCP server and connected clients stay up across a
camera reopen.

Examples:
    python -m robot_agent.camera.capture_service
    python -m robot_agent.camera.capture_service --record captures/run1 --record-fps 10
    python -m robot_agent.camera.capture_service --no-ir --jpeg-quality 85
    python -m robot_agent.camera.capture_service --log-file logs/capture_service.log
"""
from __future__ import annotations

import argparse
import json
import queue
import socket
import sys
import threading
import time
import traceback
from pathlib import Path

import numpy as np

from robot_agent import config  # noqa: E402
from robot_agent.camera.orbbec_api import (  # noqa: E402
    OB_ALIGN_D2C_SW,
    OB_ALIGN_DISABLE,
    OB_SENSOR_COLOR,
    OB_SENSOR_DEPTH,
    OB_SENSOR_IR,
    OrbbecCamera,
    OrbbecSDK,
    decode_color,
    decode_color_rgb,
)
from robot_agent.camera.protocol import (  # noqa: E402
    FMT_JPEG,
    FMT_RGB24,
    FMT_U16,
    FMT_U16_MM,
    SID_COLOR,
    SID_DEPTH,
    SID_IR,
    FramePacket,
    StreamPacket,
    meta_line,
)

SENSOR_LABEL = {SID_DEPTH: "DEPTH", SID_IR: "IR", SID_COLOR: "COLOR"}

# Reopen the camera after this long without a complete frameset. The DC1 color
# stream lags depth/IR by about a second on startup, so keep some headroom.
DEFAULT_WATCHDOG_SECS = 5.0
# Camera reopen backoff: 0.5, 1, 2, 4, 8, then every 10 s.
REOPEN_MAX_DELAY = 10.0
# Keep a successful open that fails immediately from thrashing the USB device.
REOPEN_COOLDOWN = 0.5


class _Tee:
    """Write to the original stream and to a log file, flushing every line."""

    def __init__(self, *streams):
        self.streams = streams

    def write(self, data):
        for stream in self.streams:
            try:
                stream.write(data)
                stream.flush()
            except Exception:
                pass
        return len(data)

    def flush(self):
        for stream in self.streams:
            try:
                stream.flush()
            except Exception:
                pass

    def isatty(self):
        return False


class ClientSender(threading.Thread):
    def __init__(self, service: "CaptureService", sock: socket.socket, addr):
        super().__init__(daemon=True)
        self.service = service
        self.sock = sock
        self.addr = addr
        self.q: queue.Queue[bytes] = queue.Queue(maxsize=2)
        self.dropped = 0
        self.sent = 0

    def run(self):
        try:
            self.sock.settimeout(5.0)
            self.sock.sendall(self.service.meta_bytes)
            while not self.service.stop_event.is_set():
                try:
                    wire = self.q.get(timeout=0.5)
                except queue.Empty:
                    continue
                self.sock.sendall(wire)
                self.sent += 1
        except OSError:
            pass
        finally:
            try:
                self.sock.close()
            except OSError:
                pass
            self.service.remove_client(self)

    def offer(self, wire: bytes):
        try:
            self.q.put_nowait(wire)
        except queue.Full:
            self.dropped += 1
            try:
                self.q.get_nowait()
            except queue.Empty:
                pass
            try:
                self.q.put_nowait(wire)
            except queue.Full:
                pass


class CaptureService:
    def __init__(self, args):
        self.args = args
        self.stop_event = threading.Event()
        self.clients: list[ClientSender] = []
        self.clients_lock = threading.Lock()
        self.meta_bytes = b""
        self.server_sock: socket.socket | None = None
        self.server_thread: threading.Thread | None = None
        self.record_q: queue.Queue = queue.Queue(maxsize=8)
        self.record_thread: threading.Thread | None = None
        self.record_last = 0.0
        self.frames = 0
        self.counts = {SID_DEPTH: 0, SID_IR: 0, SID_COLOR: 0}
        # ALIGN_D2C_SW already puts depth in the colour pixel grid; rotating it
        # again mirrors it against the colour pane. Only the raw IR needs the
        # 180-degree display rotation.
        self.rotate_depth = bool(args.depth_rotate) and not args.no_rotate
        self.rotate_ir = bool(args.ir_rotate) and not args.no_rotate
        self.cam: OrbbecCamera | None = None
        self.camera_reopens = 0

    def _log(self, message: str) -> None:
        """One timestamped service line, on stdout (and the log file via Tee)."""
        print(f"[cam {time.strftime('%H:%M:%S')}] {message}", flush=True)

    # -- setup ------------------------------------------------------------
    def _configure(self, cam: OrbbecCamera):
        a = self.args
        specs = {}
        if not a.no_depth:
            specs[OB_SENSOR_DEPTH] = {
                "width": a.depth_width,
                "height": a.depth_height,
                "fps": a.fps,
                "format": "Y11",
            }
        if not a.no_ir:
            specs[OB_SENSOR_IR] = {
                "width": a.ir_width,
                "height": a.ir_height,
                "fps": a.fps,
                "format": "Y10",
            }
        if not a.no_color:
            specs[OB_SENSOR_COLOR] = {
                "width": a.color_width,
                "height": a.color_height,
                "fps": a.fps,
                "format": a.color_format,
            }
        align = OB_ALIGN_D2C_SW if (a.align and not a.no_depth and not a.no_color) else OB_ALIGN_DISABLE
        cam.configure(specs, align=align)
        self.aligned = align == OB_ALIGN_D2C_SW

    def _meta(self, cam: OrbbecCamera) -> dict:
        ids = {OB_SENSOR_DEPTH: SID_DEPTH, OB_SENSOR_IR: SID_IR, OB_SENSOR_COLOR: SID_COLOR}
        streams = []
        color_info = cam.profile_info.get(OB_SENSOR_COLOR)
        for sensor, info in cam.profile_info.items():
            sid = ids.get(sensor)
            if sid is None:
                continue
            w, h = info["width"], info["height"]
            if sid == SID_DEPTH and self.aligned and color_info:
                # software D2C re-projects depth into the color image
                w, h = color_info["width"], color_info["height"]
            fmt = "JPEG" if (sid == SID_COLOR and self.args.jpeg_quality > 0) else (
                "RGB24" if sid == SID_COLOR else ("U16_MM" if sid == SID_DEPTH else "U16")
            )
            streams.append(
                {
                    "id": sid,
                    "name": SENSOR_LABEL[sid],
                    "format": fmt,
                    "width": w,
                    "height": h,
                    "fps": info["fps"],
                }
            )
        return {
            "magic": "NERO-CAM",
            "version": 1,
            "created_ns": time.time_ns(),
            "depth_aligned_to_color": self.aligned,
            "depth_units": "millimetre",
            "rotation_deg": {
                "depth": 180 if self.rotate_depth else 0,
                "ir": 180 if self.rotate_ir else 0,
            },
            "streams": streams,
            "intrinsics": cam.camera_param(),
        }

    # -- camera lifecycle -------------------------------------------------
    def _open_camera(self, sdk: OrbbecSDK) -> OrbbecCamera:
        """Open, configure and start one camera; close it again on failure."""
        cam = OrbbecCamera(sdk, self.args.serial, self.args.index)
        try:
            self._configure(cam)
            cam.start()
            label = {OB_SENSOR_DEPTH: "DEPTH", OB_SENSOR_IR: "IR", OB_SENSOR_COLOR: "COLOR"}
            self._log(
                "configured: "
                + ", ".join(
                    f"{label[k]}={v['width']}x{v['height']}@{v['fps']} {v['format']}"
                    for k, v in cam.profile_info.items()
                )
                + f" align={'on' if self.aligned else 'off'}"
                + f" rot(depth={180 if self.rotate_depth else 0},"
                + f" ir={180 if self.rotate_ir else 0})"
            )
            meta = self._meta(cam)
            self.meta_bytes = meta_line(meta)
            if self.args.print_meta:
                print(json.dumps(meta, indent=2), flush=True)
            return cam
        except BaseException:
            try:
                cam.close()
            except Exception:
                pass
            raise

    def _close_camera(self, cam: OrbbecCamera | None):
        if cam is None:
            return
        try:
            cam.stop()
        except Exception as e:
            self._log(f"camera stop failed: {type(e).__name__}: {e}")
        try:
            cam.close()
        except Exception as e:
            self._log(f"camera close failed: {type(e).__name__}: {e}")

    def _sleep_unless_stopped(self, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end and not self.stop_event.is_set():
            time.sleep(0.2)

    def _initial_open(self, sdk: OrbbecSDK) -> bool:
        """Keep trying until the camera opens or the service is stopped."""
        delay = 0.5
        while not self.stop_event.is_set():
            try:
                self._log("opening camera...")
                self.cam = self._open_camera(sdk)
                return True
            except Exception as e:
                self._log(
                    f"camera open failed: {type(e).__name__}: {e}; "
                    f"retry in {delay:.1f}s"
                )
                self._close_camera(self.cam)
                self.cam = None
                self._sleep_unless_stopped(delay)
                delay = min(REOPEN_MAX_DELAY, delay * 2)
        return False

    def _reopen_camera(self, sdk: OrbbecSDK) -> bool:
        """Reopen after a stall or SDK error; retries with backoff."""
        delay = 0.5
        while not self.stop_event.is_set():
            self._log("reopening camera...")
            try:
                self.cam = self._open_camera(sdk)
                self._log("camera reopened")
                return True
            except Exception as e:
                self._log(
                    f"camera reopen failed: {type(e).__name__}: {e}; "
                    f"retry in {delay:.1f}s"
                )
                self._close_camera(self.cam)
                self.cam = None
                self._sleep_unless_stopped(delay)
                delay = min(REOPEN_MAX_DELAY, delay * 2)
        return False

    # -- server -----------------------------------------------------------
    def _start_server(self):
        a = self.args
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((a.bind, a.port))
        srv.listen(8)
        srv.settimeout(0.5)
        self.server_sock = srv
        self.server_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self.server_thread.start()
        self._log(f"TCP listening on {a.bind}:{a.port}")

    def _accept_loop(self):
        assert self.server_sock is not None
        while not self.stop_event.is_set():
            try:
                sock, addr = self.server_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            c = ClientSender(self, sock, addr)
            with self.clients_lock:
                self.clients.append(c)
            c.start()
            self._log(f"client {addr[0]}:{addr[1]} connected")

    def remove_client(self, c: ClientSender):
        with self.clients_lock:
            if c in self.clients:
                self.clients.remove(c)
        self._log(
            f"client {c.addr[0]}:{c.addr[1]} disconnected "
            f"(sent={c.sent}, dropped={c.dropped})"
        )

    # -- recording --------------------------------------------------------
    def _start_recorder(self):
        a = self.args
        if not a.record:
            return
        root = Path(a.record)
        (root / "color").mkdir(parents=True, exist_ok=True)
        (root / "depth").mkdir(parents=True, exist_ok=True)
        (root / "ir").mkdir(parents=True, exist_ok=True)
        self.record_dir = root
        (root / "meta.json").write_bytes(self.meta_bytes)
        self.record_thread = threading.Thread(target=self._record_loop, daemon=True)
        self.record_thread.start()
        self._log(f"recording to {root} at {a.record_fps} fps")

    def _record_loop(self):
        meta_path = self.record_dir / "meta.jsonl"
        with meta_path.open("w", encoding="utf-8") as meta_f:
            while not self.stop_event.is_set() or not self.record_q.empty():
                try:
                    item = self.record_q.get(timeout=0.2)
                except queue.Empty:
                    continue
                seq, ts_ns, streams = item
                names = {}
                for sid, (fmt, payload, w, h) in streams.items():
                    if sid == SID_COLOR:
                        name = f"color/{seq:08d}.jpg"
                        img = decode_color(payload, "MJPG" if fmt == FMT_JPEG else "RGB", w, h)
                        _imwrite(self.record_dir / name, img)
                    elif sid == SID_DEPTH:
                        name = f"depth/{seq:08d}.png"
                        arr = np.frombuffer(payload, np.uint16).reshape(h, w)
                        _imwrite(self.record_dir / name, arr)
                    elif sid == SID_IR:
                        name = f"ir/{seq:08d}.png"
                        arr = np.frombuffer(payload, np.uint16).reshape(h, w)
                        _imwrite(self.record_dir / name, arr)
                    else:
                        continue
                    names[SENSOR_LABEL[sid]] = name
                meta_f.write(json.dumps({"seq": seq, "ts_ns": ts_ns, **names}) + "\n")
                meta_f.flush()

    # -- frame conversion -------------------------------------------------
    def _pack_frame(self, cam_frame: dict, seq: int, ts_ns: int) -> tuple[FramePacket, dict]:
        a = self.args
        streams = []
        record = {}
        if "DEPTH" in cam_frame:
            f = cam_frame["DEPTH"]
            w, h, scale = f["width"], f["height"], f["value_scale"]
            arr = np.frombuffer(f["data"], np.uint16)
            if arr.size != w * h:
                arr = arr[: w * h]
            arr = arr.reshape(h, w)
            if self.rotate_depth:
                arr = arr[::-1, ::-1]
            if scale != 1.0:
                arr = np.clip(arr.astype(np.float32) * scale, 0, 65535).astype(np.uint16)
            payload = arr.tobytes()
            streams.append(StreamPacket(SID_DEPTH, FMT_U16_MM, w, h, payload))
            record[SID_DEPTH] = (FMT_U16_MM, payload, w, h)
        if "IR" in cam_frame:
            f = cam_frame["IR"]
            w, h, scale = f["width"], f["height"], f["value_scale"]
            arr = np.frombuffer(f["data"], np.uint16)
            if arr.size != w * h:
                arr = arr[: w * h]
            arr = arr.reshape(h, w)
            if self.rotate_ir:
                arr = arr[::-1, ::-1]
            if scale != 1.0:
                arr = np.clip(arr.astype(np.float32) * scale, 0, 65535).astype(np.uint16)
            payload = arr.tobytes()
            streams.append(StreamPacket(SID_IR, FMT_U16, w, h, payload))
            record[SID_IR] = (FMT_U16, payload, w, h)
        if "COLOR" in cam_frame:
            f = cam_frame["COLOR"]
            w, h, fmt = f["width"], f["height"], f["format"]
            if a.jpeg_quality > 0:
                img = decode_color(f["data"], fmt, w, h)
                ok, enc = _imencode_jpeg(img, a.jpeg_quality)
                if not ok:
                    raise RuntimeError("JPEG encode failed")
                payload = enc.tobytes()
                streams.append(StreamPacket(SID_COLOR, FMT_JPEG, w, h, payload))
                record[SID_COLOR] = (FMT_JPEG, payload, w, h)
            else:
                rgb = decode_color_rgb(f["data"], fmt, w, h)
                payload = rgb.tobytes()
                streams.append(StreamPacket(SID_COLOR, FMT_RGB24, w, h, payload))
                record[SID_COLOR] = (FMT_RGB24, payload, w, h)
        return FramePacket(seq, ts_ns, tuple(streams)), record

    # -- main -------------------------------------------------------------
    def _capture_loop(self, sdk: OrbbecSDK) -> None:
        a = self.args
        assert self.cam is not None
        t0 = time.time()
        last_stats = t0
        self.frames = 0
        self.skipped = 0
        seq = 0
        required = set()
        if not a.no_depth:
            required.add(SID_DEPTH)
        if not a.no_ir:
            required.add(SID_IR)
        if not a.no_color:
            required.add(SID_COLOR)
        watchdog = max(0.0, float(a.watchdog_secs))
        last_complete = time.time()
        last_missing_log = 0.0
        missing_since: float | None = None
        was_missing = False

        while not self.stop_event.is_set():
            if a.duration and time.time() - t0 >= a.duration:
                break

            # No complete frameset for a while: the pipeline is stuck, even if
            # the process and the socket are still healthy. Reopen the camera.
            quiet = time.time() - last_complete
            if watchdog > 0 and quiet >= watchdog:
                self._log(
                    f"watchdog: no complete frameset for {quiet:.1f}s; "
                    "reopening the camera"
                )
                self._close_camera(self.cam)
                self.cam = None
                self.camera_reopens += 1
                self._sleep_unless_stopped(REOPEN_COOLDOWN)
                if self.stop_event.is_set() or not self._reopen_camera(sdk):
                    break
                last_complete = time.time()
                missing_since = None
                was_missing = False
                continue

            try:
                cam_frame = self.cam.read(1000)
            except Exception as e:
                self._log(f"camera read failed: {type(e).__name__}: {e}; reopening")
                self._close_camera(self.cam)
                self.cam = None
                self.camera_reopens += 1
                self._sleep_unless_stopped(REOPEN_COOLDOWN)
                if self.stop_event.is_set() or not self._reopen_camera(sdk):
                    break
                last_complete = time.time()
                missing_since = None
                was_missing = False
                continue

            pkt = None
            if cam_frame:
                for k in cam_frame:
                    sid = {"DEPTH": SID_DEPTH, "IR": SID_IR, "COLOR": SID_COLOR}[k]
                    self.counts[sid] += 1
                ts_ns = time.time_ns()
                try:
                    pkt, record = self._pack_frame(cam_frame, seq + 1, ts_ns)
                except Exception as e:
                    self.skipped += 1
                    now = time.time()
                    if now - last_missing_log >= 1.0:
                        self._log(f"frame pack failed: {type(e).__name__}: {e}")
                        last_missing_log = now
                    record = {}

                if pkt is not None:
                    have = {s.sid for s in pkt.streams}
                    missing = required - have
                    if not missing:
                        last_complete = time.time()
                        missing_since = None
                        if was_missing:
                            self._log("complete frameset restored")
                            was_missing = False
                    else:
                        self.skipped += 1
                        now = time.time()
                        if missing_since is None:
                            missing_since = now
                        # A single incomplete frameset is normal on this camera
                        # (no hardware frame sync). Only report a sustained gap.
                        if now - missing_since >= 1.0 and now - last_missing_log >= 1.0:
                            names = ",".join(SENSOR_LABEL[sid] for sid in sorted(missing))
                            self._log(
                                f"waiting for complete frameset: missing {names} "
                                f"(skipped={self.skipped})"
                            )
                            last_missing_log = now
                            was_missing = True

                    if not missing or a.allow_partial:
                        seq += 1
                        self.frames += 1
                        with self.clients_lock:
                            clients = list(self.clients)
                        if clients:
                            wire = pkt.pack()
                            for c in clients:
                                c.offer(wire)
                        if a.record and a.record_fps > 0:
                            now = time.time()
                            if now - self.record_last >= 1.0 / a.record_fps:
                                self.record_last = now
                                try:
                                    self.record_q.put_nowait((seq, ts_ns, record))
                                except queue.Full:
                                    pass

            now = time.time()
            if a.stats and now - last_stats >= a.stats:
                dt = now - last_stats
                with self.clients_lock:
                    nclients = len(self.clients)
                parts = " ".join(
                    f"{SENSOR_LABEL[sid]}={self.counts[sid] / dt:.1f}"
                    for sid in (SID_DEPTH, SID_IR, SID_COLOR)
                    if self.counts[sid]
                )
                extra = f" skipped={self.skipped}" if self.skipped else ""
                if self.camera_reopens:
                    extra += f" reopens={self.camera_reopens}"
                self._log(
                    f"{self.frames / dt:.1f} fps | {parts or 'no streams'} | "
                    f"clients={nclients}{extra}"
                )
                self.frames = 0
                self.skipped = 0
                self.counts = {SID_DEPTH: 0, SID_IR: 0, SID_COLOR: 0}
                last_stats = now

    def run(self) -> int:
        a = self.args
        sdk = OrbbecSDK(a.sdk)
        sdk.set_log_level(a.log_level)
        try:
            if not self._initial_open(sdk):
                return 0
            self._log(
                "watchdog: off"
                if a.watchdog_secs <= 0
                else f"watchdog: {a.watchdog_secs:.1f}s"
            )
            if not a.no_tcp:
                self._start_server()
            self._start_recorder()
            self._capture_loop(sdk)
        except KeyboardInterrupt:
            return 0
        finally:
            self.stop_event.set()
            if self.server_sock:
                try:
                    self.server_sock.close()
                except OSError:
                    pass
            if self.record_thread:
                self.record_thread.join(timeout=3)
            self._close_camera(self.cam)
            self.cam = None
            self._log("service stopped")
        return 0


def _imwrite(path: Path, img: np.ndarray) -> None:
    try:
        import cv2

        cv2.imwrite(str(path), img)
    except ImportError:
        from PIL import Image

        Image.fromarray(img).save(path)


def _imencode_jpeg(img: np.ndarray, quality: int):
    try:
        import cv2

        return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    except ImportError:
        from io import BytesIO

        from PIL import Image

        buf = BytesIO()
        Image.fromarray(img[:, :, ::-1]).save(buf, format="JPEG", quality=quality)
        return True, np.frombuffer(buf.getvalue(), np.uint8)


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="DaBai DC1 depth/IR/color capture service")
    ap.add_argument("--sdk", default=None, help="folder containing OrbbecSDK.dll")
    ap.add_argument("--serial", default=None)
    ap.add_argument("--index", type=int, default=0, help="device index when multiple cameras are connected")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=config.camera_port())
    ap.add_argument("--no-tcp", action="store_true")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--depth-width", type=int, default=640)
    ap.add_argument("--depth-height", type=int, default=400)
    ap.add_argument("--ir-width", type=int, default=640)
    ap.add_argument("--ir-height", type=int, default=400)
    ap.add_argument("--color-width", type=int, default=640)
    ap.add_argument("--color-height", type=int, default=480)
    ap.add_argument("--color-format", default="RGB", choices=["RGB", "YUYV", "MJPG"])
    ap.add_argument("--no-depth", action="store_true")
    ap.add_argument("--no-ir", action="store_true")
    ap.add_argument("--no-color", action="store_true")
    ap.add_argument("--no-align", dest="align", action="store_false", default=True)
    ap.add_argument(
        "--no-rotate",
        action="store_true",
        help="disable every depth/IR rotation (compatibility alias)",
    )
    ap.add_argument(
        "--depth-rotate",
        action="store_true",
        help="rotate the D2C-aligned depth 180 degrees (normally not needed; "
        "the SDK already aligns it to colour)",
    )
    ap.add_argument(
        "--ir-rotate",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="rotate the raw IR image 180 degrees for display (default: on)",
    )
    ap.add_argument("--jpeg-quality", type=int, default=0, help="0 = raw RGB24, 1..100 = JPEG")
    ap.add_argument(
        "--watchdog-secs",
        type=float,
        default=DEFAULT_WATCHDOG_SECS,
        help="reopen the camera after this long without a complete frameset; 0 disables",
    )
    ap.add_argument("--record", default=None, help="record directory")
    ap.add_argument("--record-fps", type=float, default=10.0)
    ap.add_argument("--duration", type=float, default=0.0, help="stop after N seconds (0 = forever)")
    ap.add_argument("--stats", type=float, default=2.0)
    ap.add_argument("--allow-partial", action="store_true", help="also publish framesets that miss a stream")
    ap.add_argument("--log-level", type=int, default=3, help="0=debug 1=info 2=warn 3=error 5=off")
    ap.add_argument("--log-file", default=None, help="append service output to this file (UTF-8)")
    ap.add_argument("--print-meta", action="store_true")
    return ap


def main() -> int:
    args = build_parser().parse_args()
    log_stream = None
    if args.log_file:
        path = Path(args.log_file)
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            log_stream = path.open("a", encoding="utf-8", buffering=1)
            sys.stdout = _Tee(sys.stdout, log_stream)
            sys.stderr = _Tee(sys.stderr, log_stream)
            print(f"\n=== {time.strftime('%Y-%m-%d %H:%M:%S')} start ===", flush=True)
        except OSError as e:
            print(f"[cam] cannot open log file {path}: {e}", file=sys.stderr)
            log_stream = None
    try:
        return CaptureService(args).run()
    except Exception as e:
        traceback.print_exc()
        print(f"[cam] fatal: {type(e).__name__}: {e}", file=sys.stderr)
        return 1
    finally:
        if log_stream:
            try:
                log_stream.flush()
                log_stream.close()
            except OSError:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
