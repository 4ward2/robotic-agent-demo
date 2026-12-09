"""FastAPI frontend for the training-free object memory demo.

Run:
    python -m robot_agent.vision.server                      # webcam 0
    RA_VISION_CAMERA=service python -m robot_agent.vision.server   # RGB-D camera service / replay

Open http://127.0.0.1:8000.  Object memory, thumbnails and snapshots are stored
under RA_DATA_DIR (default ~/.robot_agent/vision); model weights are read from
RA_MODELS_DIR (default ./models, see models/README.md).
"""

from __future__ import annotations

import argparse
import os
import time
from contextlib import asynccontextmanager
from pathlib import Path

import uvicorn
from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from robot_agent import config
from robot_agent.vision.engine import VisionEngine

BASE = Path(__file__).resolve().parent
WEB_DIR = BASE / "web"
MODEL_PATH = config.models_dir() / "dinov3-vits16"
DATA_DIR = config.data_dir() / "vision"
MEMORY_DIR = DATA_DIR / "memory"
CAPTURES_DIR = DATA_DIR / "captures"
CAMERA_SOURCE = os.environ.get("RA_VISION_CAMERA", "0").strip() or "0"

engine = VisionEngine(
    camera_index=CAMERA_SOURCE,
    model_path=MODEL_PATH,
    memory_dir=MEMORY_DIR,
    captures_dir=CAPTURES_DIR,
    width=1280,
    height=720,
)


@asynccontextmanager
async def lifespan(app: FastAPI):
    ok = engine.start()
    if not ok:
        print(f"[vision] camera start failed: {engine.error}")
    else:
        cam = engine.camera.info()
        print(f"[vision] camera {cam['index']} {cam['width']}x{cam['height']} @ {cam['fps']} fps")
    print(f"[vision] segmenter: {engine.state()['segmenter']}, memory: {len(engine.memory.records)} objects")
    yield
    engine.stop()


app = FastAPI(title="Robot agent object memory", lifespan=lifespan)
app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


class EnrollRequest(BaseModel):
    name: str = "object"
    box: list[float]


class TrackRequest(BaseModel):
    object_id: str


class AutoRequest(BaseModel):
    enabled: bool


def _mjpeg():
    while True:
        jpeg = engine.get_jpeg()
        if jpeg is None:
            time.sleep(0.03)
            continue
        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n"
            b"Content-Length: "
            + str(len(jpeg)).encode()
            + b"\r\n\r\n"
            + jpeg
            + b"\r\n"
        )
        time.sleep(1.0 / 25.0)


@app.get("/")
def index():
    return FileResponse(WEB_DIR / "index.html")


@app.get("/video")
def video():
    return StreamingResponse(
        _mjpeg(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-cache"},
    )


@app.get("/api/state")
def state():
    return engine.state()


@app.post("/api/enroll")
def enroll(req: EnrollRequest):
    if len(req.box) != 4:
        raise HTTPException(400, "box must be [x0, y0, x1, y1]")
    try:
        obj = engine.enroll(req.name, req.box)
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return {"ok": True, "object": obj, "state": engine.state()}


@app.post("/api/track")
def track(req: TrackRequest):
    try:
        return {"ok": True, "state": engine.start_tracking(req.object_id)}
    except KeyError as exc:
        raise HTTPException(404, f"object not found: {req.object_id}") from exc
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc


@app.post("/api/stop")
def stop():
    return {"ok": True, "state": engine.stop_tracking()}


@app.post("/api/auto")
def auto(req: AutoRequest):
    return {"ok": True, "state": engine.set_auto(req.enabled)}


@app.post("/api/redetect")
def redetect():
    ok = engine.redetect()
    return {"ok": ok, "state": engine.state()}


@app.post("/api/clear")
def clear():
    return {"ok": True, "state": engine.clear()}


@app.delete("/api/objects/{obj_id}")
def delete_object(obj_id: str):
    ok = engine.memory.remove(obj_id)
    if engine.tracking_id == obj_id:
        engine.stop_tracking()
    return {"ok": ok, "state": engine.state()}


@app.get("/api/thumb/{obj_id}")
def thumb(obj_id: str):
    rec = engine.memory.get(obj_id)
    if rec is None:
        raise HTTPException(404, "object not found")
    path = Path(rec.thumb_path)
    if not path.exists():
        raise HTTPException(404, "thumbnail not found")
    return FileResponse(path, media_type="image/jpeg")


@app.post("/api/snapshot")
def snapshot():
    try:
        path = engine.snapshot()
    except Exception as exc:
        raise HTTPException(400, str(exc)) from exc
    return {"ok": True, "path": path}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Training-free object memory web demo")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args(argv)
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
