"""Feed the bevy_teleop algorithm interface: newline-delimited JSON on 127.0.0.1.

Examples:
    python scripts\\algo_demo.py ping
    python scripts\\algo_demo.py overlay-demo --seconds 10
    python scripts\\algo_demo.py propose --dx 20 --dy 0 --dz -20 --wait
    python scripts\\algo_demo.py detect --cam 127.0.0.1:7777 --hz 5
    python scripts\\algo_demo.py --selftest

Each request is one JSON object on one line; the app replies with exactly one
line. Overlay coordinates are pixels of the 640x480 colour image. See
src/algo.rs for the protocol. Ctrl+C stops `detect` and clears the overlay.
"""
import argparse, contextlib, io, json, math, socketserver
import socket, sys, threading, time
from pathlib import Path

DEFAULT_PORT = 7790
TIMEOUT_S = 3.0
IMAGE_W, IMAGE_H = 640, 480
COLORS = ("green", "yellow", "cyan", "orange", "magenta")
CONNECT_HINT = "the bevy_teleop app must be running (start_nero.cmd); NERO_ALGO_PORT may be off or set to another port"

class LinkError(Exception):
    """A connection or protocol problem worth showing to the user."""

def compact(obj) -> str:
    return json.dumps(obj, separators=(",", ":"))

def read_reply(sock_file) -> dict:
    try:
        line = sock_file.readline()
    except socket.timeout:
        raise LinkError(f"timed out after {TIMEOUT_S:.0f} s waiting for a reply") from None
    except OSError as e:
        raise LinkError(f"connection lost: {e}") from None
    if not line:
        raise LinkError("the app closed the connection (is it shutting down?)")
    try:
        value = json.loads(line)
    except ValueError as e:
        raise LinkError(f"reply is not JSON: {e}") from None
    if not isinstance(value, dict): raise LinkError("reply is not a JSON object")
    return value

def rpc(sock_file, obj) -> dict:
    """Send one request line and read exactly one reply line."""
    try:
        sock_file.write(compact(obj) + "\n")
        sock_file.flush()
    except OSError:
        raise LinkError("the app closed the connection before the request was sent") from None
    return read_reply(sock_file)

class Link:
    def __init__(self, port: int):
        try:
            self.sock = socket.create_connection(("127.0.0.1", port), TIMEOUT_S)
        except ConnectionRefusedError:
            raise LinkError(f"cannot connect to 127.0.0.1:{port}: {CONNECT_HINT}") from None
        except OSError as e:
            raise LinkError(f"cannot connect to 127.0.0.1:{port}: {e}. {CONNECT_HINT}") from None
        self.sock.settimeout(TIMEOUT_S)
        self.f = self.sock.makefile("rw", encoding="utf-8", newline="\n")
        self.hello = read_reply(self.f)

    def rpc(self, obj) -> dict:
        return rpc(self.f, obj)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        for f in (self.f, self.sock):
            with contextlib.suppress(OSError): f.close()

def print_reply(reply: dict, prefix: str = "") -> bool:
    if not reply.get("ok"):
        print("error: " + str(reply.get("error", "unknown error")))
        return False
    print(prefix + compact(reply))
    return True

def hello_line(hello: dict) -> str:
    img = hello.get("image") or {}
    return (f"hello: protocol={hello.get('protocol')} plan_mode={hello.get('plan_mode')} max_speed_mm_s={hello.get('max_speed_mm_s')} "
            f"max_travel_mm={hello.get('max_travel_mm')} image={img.get('w')}x{img.get('h')}")

# -- commands ---------------------------------------------------------------

def run_overlay(link, seconds: float) -> None:
    img = link.hello.get("image") or {}
    w, h = int(img.get("w") or IMAGE_W), int(img.get("h") or IMAGE_H)
    sent = ok = errors = 0
    start = nxt = time.monotonic()
    while time.monotonic() - start < seconds:
        now = time.monotonic()
        if now < nxt:
            time.sleep(min(nxt - now, 0.02))
            continue
        t = now - start
        bx, by = int(40 + (t / seconds if seconds > 0 else 0) * (w - 180)), int(h * 0.3)
        ang = t * 1.2 * math.pi
        reply = link.rpc({
            "type": "overlay", "source": "demo", "ttl": 0.5,
            "boxes": [{"x0": bx, "y0": by, "x1": bx + 120, "y1": by + 90, "label": "sliding box", "color": "green"}],
            "points": [{"x": int(w / 2 + 70 * math.cos(ang)), "y": int(h / 2 + 55 * math.sin(ang)), "label": "circle", "color": "yellow"}],
            "texts": [{"x": 12, "y": 24, "text": "demo", "color": "cyan"}],
        })
        sent += 1
        ok += bool(reply.get("ok"))
        if not reply.get("ok") and not errors:
            errors = 1
            print("overlay rejected: " + str(reply.get("error", "unknown error")))
        nxt = max(nxt + 0.1, now)  # 10 Hz, well under the 20 messages/s limit
    clear_ok = bool(link.rpc({"type": "clear"}).get("ok"))
    print(f"overlay-demo: {ok}/{sent} replies ok; clear ok={clear_ok}")

def wait_for_plan(link, last):
    deadline = time.monotonic() + 45.0
    while time.monotonic() < deadline:
        time.sleep(1.0)
        state = link.rpc({"type": "state"})
        if not state.get("ok"):
            print("state failed while waiting: " + str(state.get("error", "unknown")))
            return
        if state.get("last_plan") != last:
            last = state.get("last_plan")
            print(f"last_plan: {last}")
        if not state.get("proposal_pending") and state.get("playing_plan") is None:
            return
    print("still waiting after 45 s (proposal may have expired)")

def run_propose(link, args) -> int:
    state = link.rpc({"type": "state"})
    if not state.get("ok"):
        print_reply(state)
        return 1
    pose = state.get("pose")
    try:
        p0 = [float(pose["x"]), float(pose["y"]), float(pose["z"])] if pose else None
    except (TypeError, ValueError, KeyError):
        p0 = None
    if p0 is None:
        print("no pose: the state reply has pose=null, so the arm is not armed or has no fresh pose.")
        print("The app is probably in video-only mode; arm the robot with a live pose, then retry.")
        return 2
    p1 = [p0[0] + args.dx, p0[1] + args.dy, p0[2] + args.dz]
    reply = link.rpc({"type": "propose", "id": args.id, "label": args.label,
                      "speed": args.speed, "waypoints": [p0, p1]})
    print(json.dumps(reply, indent=2))
    if not reply.get("ok"):
        print("propose failed: " + str(reply.get("error", "unknown error")))
        return 1
    print(f"needs_operator_accept={reply.get('needs_operator_accept')} "
          f"plan_mode={reply.get('plan_mode')}")
    if args.wait:
        wait_for_plan(link, state.get("last_plan"))
    return 0

# -- toy object detector ----------------------------------------------------

def detect(bgr) -> list[dict]:
    """Return boxes in pixels of the 640x480 colour image.

    Placeholder for a real recogniser: a model would replace the HSV threshold
    below and return its own boxes, classes and scores. See the FastSAM proposer
    in ../../vision/proposals.py or the object memory in ../../vision/memory.py,
    fed the same BGR frame. The app only needs x0/y0/x1/y1 in colour-image
    pixels, so map coordinates here if the model runs at another resolution.
    Keep labels short (the app truncates them).
    """
    import cv2

    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 120, 60), (180, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = [c for c in contours if cv2.contourArea(c) > 1500.0]
    found.sort(key=cv2.contourArea, reverse=True)
    boxes = []
    for i, contour in enumerate(found[:5]):
        x, y, w, h = cv2.boundingRect(contour)
        boxes.append({"x0": int(x), "y0": int(y), "x1": int(x + w), "y1": int(y + h),
                      "label": f"blob {i + 1}", "color": COLORS[i % len(COLORS)]})
    return boxes

def frame_bgr(frame, proto):
    """Newest colour stream as BGR, or None when it is not RGB24/JPEG."""
    import cv2
    import numpy as np

    color = next((s for s in frame.streams if s.sid == proto.SID_COLOR), None)
    if color is None:
        return None
    if color.fmt == proto.FMT_RGB24:
        need = color.width * color.height * 3
        if len(color.payload) < need:
            return None
        rgb = np.frombuffer(color.payload[:need], np.uint8).reshape(color.height, color.width, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if color.fmt == proto.FMT_JPEG:
        return cv2.imdecode(np.frombuffer(color.payload, np.uint8), cv2.IMREAD_COLOR)
    return None

def run_detect(app_port: int, cam: str, hz: float) -> int:
    repo = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(repo))
    from robot_agent.camera import protocol as cam_proto  # noqa: E402

    host, sep, port_text = cam.rpartition(":")
    if not sep or not port_text.isdigit():
        print("--cam must be HOST:PORT, for example 127.0.0.1:7777")
        return 2
    with Link(app_port) as link:
        try:
            sock = socket.create_connection((host, int(port_text)), timeout=5.0)
        except OSError as e:
            print(f"cannot connect to camera service at {cam}: {e} (start capture_service.py first)")
            return 1
        try:
            reader = cam_proto.FrameReader(sock)
            reader.read_meta()
            interval = 1.0 / min(max(float(hz), 0.1), 20.0)
            t0 = last_detect = last_status = time.monotonic()
            frames = runs = sent = blobs = 0
            while True:
                frame = reader.read_frame()
                if frame is None:
                    print("camera closed the stream")
                    break
                frames += 1
                now = time.monotonic()
                if now - last_detect >= interval:
                    last_detect = now
                    bgr = frame_bgr(frame, cam_proto)
                    if bgr is not None:
                        boxes = detect(bgr)
                        runs += 1
                        blobs = len(boxes)
                        reply = link.rpc({
                            "type": "overlay", "source": "demo-detect", "ttl": 0.6,
                            "boxes": boxes,
                            "texts": [{"x": 12, "y": 24, "color": "cyan", "text": f"{blobs} objects"}],
                        })
                        if reply.get("ok"):
                            sent += 1
                        elif runs == 1:
                            print("overlay rejected: " + str(reply.get("error", "unknown")))
                if now - last_status >= 1.0:
                    last_status = now
                    print(f"[detect] frames={frames} fps={frames / max(1e-6, now - t0):.1f} "
                          f"runs={runs} blobs={blobs} overlays_ok={sent}")
            return 0
        except KeyboardInterrupt:
            print("stopped by Ctrl+C")
            return 0
        except (OSError, EOFError, ValueError) as e:
            print(f"camera stream stopped: {e}")
            return 1
        finally:
            with contextlib.suppress(OSError):
                sock.close()
            try:
                reply = link.rpc({"type": "clear"})
                if not reply.get("ok"):
                    print("clear failed: " + str(reply.get("error", "unknown")))
            except LinkError as e:
                print(f"clear failed: {e}")

# -- self test --------------------------------------------------------------

HELLO = {"ok": True, "type": "hello", "protocol": 1, "plan_mode": "ghost",
         "max_speed_mm_s": 30.0, "max_travel_mm": 300.0, "proposal_ttl_s": 30.0,
         "image": {"w": IMAGE_W, "h": IMAGE_H}, "overlay_max_items": 24}

def fake_answer(m):
    n = sum(len(m.get(k, [])) for k in ("boxes", "points", "texts"))
    replies = {
        "ping": {"ok": True, "type": "pong", "protocol": 1},
        "state": {"ok": True, "type": "state", "armed": True, "mode": "idle",
                  "pose": {"x": 100.0, "y": 0.0, "z": 200.0}, "proposal_pending": False,
                  "playing_plan": None, "last_plan": "idle", "plan_mode": "ghost"},
        "overlay": {"ok": True, "type": "overlay", "items": n, "truncated": 0, "ttl": m.get("ttl")},
        "propose": {"ok": True, "type": "propose", "id": m.get("id", "p"),
                    "points": len(m.get("waypoints", [])), "speed_mm_s": m.get("speed", 20),
                    "speed_clamped": False, "pending": True, "needs_operator_accept": True,
                    "plan_mode": "ghost", "replaced": False},
        "cancel": {"ok": True, "type": "cancel", "cancelled": True},
        "clear": {"ok": True, "type": "clear"},
        "bogus": {"ok": False, "error": "x"},
    }
    return replies.get(m.get("type"), {"ok": False, "error": "unknown type"})

class FakeHandler(socketserver.StreamRequestHandler):
    def handle(self):
        self.wfile.write((compact(HELLO) + "\n").encode())
        for line in self.rfile:
            try:
                msg = json.loads(line)
            except ValueError:
                msg = None
            self.server.msgs.append(msg)
            reply = fake_answer(msg) if isinstance(msg, dict) else {"ok": False, "error": "bad JSON"}
            self.wfile.write((compact(reply) + "\n").encode())

class FakeServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self):
        super().__init__(("127.0.0.1", 0), FakeHandler)
        self.msgs = []

    def snapshot(self):
        return list(self.msgs)

def selftest() -> int:
    import numpy as np

    results = []

    def check(name, ok):
        results.append(bool(ok))
        print(("PASS " if ok else "FAIL ") + name)

    server = FakeServer()
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def cli(*args):
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            return main(["--port", str(port), *args]), buf.getvalue()

    def sent(kind):
        found = [m for m in server.snapshot() if m.get("type") == kind]
        return found[-1] if found else {}

    try:
        code, out = cli("overlay-demo", "--seconds", "1")
        overlays = [m for m in server.snapshot() if m.get("type") == "overlay"]
        check("overlay-demo 1s", code == 0 and len(overlays) >= 8 and sent("clear") and
              sent("overlay").get("ttl") == 0.5 and sent("overlay").get("boxes") and
              sent("overlay").get("points") and sent("overlay").get("texts"))
        code, out = cli("ping")
        check("ping", code == 0 and "protocol=1" in out and '"type":"pong"' in out)
        code, out = cli("state")
        check("state", code == 0 and '"pose"' in out and '"x": 100.0' in out)
        code, out = cli("propose", "--dx", "5", "--dy", "-4", "--dz", "-20", "--speed", "15",
                        "--id", "demo1", "--label", "demo move")
        check("propose", code == 0 and sent("propose").get("waypoints") ==
              [[100.0, 0.0, 200.0], [105.0, -4.0, 180.0]] and
              "needs_operator_accept" in out and "plan_mode" in out)
        code, out = cli("cancel", "--id", "demo1")
        check("cancel", code == 0 and sent("cancel").get("id") == "demo1")
        code, out = cli("clear")
        check("clear", code == 0 and '"type":"clear"' in out)
        with Link(port) as link:
            reply = link.rpc({"type": "bogus"})
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                shown = print_reply(reply)
        check("error reply", reply.get("ok") is False and reply.get("error") == "x" and
              shown is False and "x" in buf.getvalue())
        image = np.full((IMAGE_H, IMAGE_W, 3), 128, np.uint8)
        image[60:160, 50:150] = (0, 0, 255)      # red rectangle
        image[300:400, 420:540] = (255, 0, 0)    # blue rectangle
        boxes = detect(image)
        near = lambda b, x0, y0, x1, y1: (abs(b["x0"] - x0) <= 15 and abs(b["y0"] - y0) <= 15
                                          and abs(b["x1"] - x1) <= 15 and abs(b["y1"] - y1) <= 15)
        check("detect synthetic", len(boxes) == 2 and
              any(near(b, 50, 60, 150, 160) for b in boxes) and
              any(near(b, 420, 300, 540, 400) for b in boxes) and
              all({"x0", "y0", "x1", "y1", "label", "color"} <= set(b) for b in boxes))
    finally:
        server.shutdown()
        server.server_close()
    return 0 if all(results) else 1

def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Demo client for the NERO algorithm interface")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT,
                    help=f"app port (default {DEFAULT_PORT})")
    ap.add_argument("--selftest", action="store_true", help="run against a fake in-process server")
    sub = ap.add_subparsers(dest="command")
    sub.add_parser("ping", help="print the hello line and send ping")
    sub.add_parser("state", help="print the current state JSON")
    p = sub.add_parser("overlay-demo", help="animate a box, point and text overlay")
    p.add_argument("--seconds", type=float, default=10.0)
    p = sub.add_parser("propose", help="propose a short move from the live pose")
    p.add_argument("--dx", type=float, default=0.0, help="X offset in mm")
    p.add_argument("--dy", type=float, default=0.0, help="Y offset in mm")
    p.add_argument("--dz", type=float, default=-20.0, help="Z offset in mm")
    p.add_argument("--speed", type=float, default=15.0, help="mm/s")
    p.add_argument("--id", default="demo1")
    p.add_argument("--label", default="demo move")
    p.add_argument("--wait", action="store_true", help="poll state until the plan ends")
    p = sub.add_parser("cancel", help="cancel a waiting proposal")
    p.add_argument("--id", default=None)
    sub.add_parser("clear", help="clear the overlay")
    p = sub.add_parser("detect", help="toy colour-blob detector feeding overlays")
    p.add_argument("--cam", default="127.0.0.1:7777", help="capture_service HOST:PORT")
    p.add_argument("--hz", type=float, default=5.0, help="detector rate")
    return ap

def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.command:
        print("no command: use ping, state, overlay-demo, propose, cancel, clear,")
        print("detect, or --selftest")
        return 2
    try:
        if args.command == "detect":
            return run_detect(args.port, args.cam, args.hz)
        with Link(args.port) as link:
            if args.command == "ping":
                print(hello_line(link.hello))
                return 0 if print_reply(link.rpc({"type": "ping"}), "ping reply: ") else 1
            if args.command == "state":
                reply = link.rpc({"type": "state"})
                if not reply.get("ok"):
                    return 0 if print_reply(reply) else 1
                print(json.dumps(reply, indent=2))
                return 0
            if args.command == "overlay-demo":
                run_overlay(link, args.seconds)
                return 0
            if args.command == "propose":
                return run_propose(link, args)
            if args.command == "cancel":
                request = {"type": "cancel"}
                if args.id:
                    request["id"] = args.id
                return 0 if print_reply(link.rpc(request)) else 1
            if args.command == "clear":
                return 0 if print_reply(link.rpc({"type": "clear"})) else 1
            print(f"unknown command: {args.command}")
            return 2
    except LinkError as e:
        print(f"error: {e}")
        return 1
    except KeyboardInterrupt:
        print("\ninterrupted")
        return 130

if __name__ == "__main__":
    raise SystemExit(main())
