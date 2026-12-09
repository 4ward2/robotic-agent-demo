"""Probe DaBai DC1: devices, stream profiles, and a short frame grab."""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from robot_agent import config  # noqa: E402
from robot_agent.camera.orbbec_api import (  # noqa: E402
    OB_ALIGN_D2C_SW,
    OB_ALIGN_DISABLE,
    OB_SENSOR_COLOR,
    OB_SENSOR_DEPTH,
    OB_SENSOR_IR,
    SENSOR_NAMES,
    OrbbecCamera,
    OrbbecSDK,
    decode_color,
    depth_to_mm,
)


def cmd_devices(sdk: OrbbecSDK):
    devs = sdk.list_devices()
    print(json.dumps(devs, indent=2, ensure_ascii=False))
    return 0


def cmd_profiles(sdk: OrbbecSDK, serial: str | None, index: int = 0):
    cam = OrbbecCamera(sdk, serial, index)
    try:
        for sensor in (OB_SENSOR_DEPTH, OB_SENSOR_IR, OB_SENSOR_COLOR):
            print(f"\n[{SENSOR_NAMES[sensor]}]")
            rows = cam.list_profiles(sensor)
            if not rows:
                print("  (no profiles / sensor missing)")
                continue
            for r in rows:
                print(
                    "  #{index:02d}  {width}x{height}@{fps}  {format}".format(**r)
                )
    finally:
        cam.close()
    return 0


def cmd_grab(
    sdk: OrbbecSDK,
    serial: str | None,
    out: Path,
    align: bool,
    seconds: float,
    color_format: str,
    use_depth: bool,
    use_ir: bool,
    use_color: bool,
    index: int = 0,
):
    cam = OrbbecCamera(sdk, serial, index)
    try:
        specs = {}
        if use_depth:
            specs[OB_SENSOR_DEPTH] = {"width": 640, "height": 400, "fps": 30, "format": "Y11"}
        if use_ir:
            specs[OB_SENSOR_IR] = {"width": 640, "height": 400, "fps": 30, "format": "Y10"}
        if use_color:
            specs[OB_SENSOR_COLOR] = {
                "width": 640,
                "height": 480,
                "fps": 30,
                "format": color_format,
            }
        cam.configure(specs, align=OB_ALIGN_D2C_SW if (align and use_depth and use_color) else OB_ALIGN_DISABLE)
        print("configured:", {SENSOR_NAMES[k]: v for k, v in cam.profile_info.items()})
        cam.start()
        out.mkdir(parents=True, exist_ok=True)
        saved = set()
        stats = {}
        t0 = time.time()
        frames = 0
        while time.time() - t0 < seconds:
            fs = cam.read(1000)
            if not fs:
                print("timeout")
                continue
            frames += 1
            for name, f in fs.items():
                st = stats.setdefault(name, {"n": 0, "last": None})
                st["n"] += 1
                st["last"] = {k: f[k] for k in ("format", "width", "height", "timestamp")}
                if name not in saved:
                    if name == "COLOR":
                        img = decode_color(f["data"], f["format"], f["width"], f["height"])
                        _save_png(out / "color.png", img)
                    elif name == "DEPTH":
                        d = depth_to_mm(f["data"], f["width"], f["height"], f["value_scale"])
                        np.save(out / "depth_mm.npy", d)
                        _save_png(out / "depth.png", _depth_vis(d))
                    elif name == "IR":
                        ir = np.frombuffer(f["data"], dtype=np.uint16).reshape(
                            f["height"], f["width"]
                        )
                        np.save(out / "ir.npy", ir)
                        _save_png(out / "ir.png", _gray_vis(ir))
                    saved.add(name)
        cam.stop()
        print(f"frames={frames} in {seconds:.1f}s")
        for k, v in stats.items():
            print(k, v)
        print("saved:", sorted(saved))
    finally:
        cam.close()
    return 0


def cmd_param(sdk: OrbbecSDK, serial: str | None, index: int = 0):
    cam = OrbbecCamera(sdk, serial, index)
    try:
        cam.configure(
            {
                OB_SENSOR_DEPTH: {"width": 640, "height": 400, "fps": 30, "format": "Y11"},
                OB_SENSOR_COLOR: {"width": 640, "height": 480, "fps": 30, "format": "YUYV"},
            },
            align=OB_ALIGN_D2C_SW,
        )
        cam.start()
        print(json.dumps(cam.camera_param(), indent=2))
    finally:
        cam.close()
    return 0


def _save_png(path: Path, img: np.ndarray):
    try:
        import cv2

        cv2.imwrite(str(path), img)
    except ImportError:
        from PIL import Image

        Image.fromarray(img).save(path)


def _gray_vis(a: np.ndarray) -> np.ndarray:
    a = a.astype(np.float32)
    lo, hi = np.percentile(a, [1, 99])
    if hi <= lo:
        hi = lo + 1
    return np.clip((a - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)


def _depth_vis(d: np.ndarray, max_mm: float = 5000.0) -> np.ndarray:
    v = np.clip(d, 0, max_mm) / max_mm
    return (v * 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["devices", "profiles", "grab", "param"])
    ap.add_argument("--sdk", default=None, help="folder containing OrbbecSDK.dll")
    ap.add_argument("--serial", default=None)
    ap.add_argument("--index", type=int, default=0, help="device index when multiple cameras are connected")
    ap.add_argument("--out", default=str(config.data_dir() / "camera_probe"))
    ap.add_argument("--no-align", action="store_true")
    ap.add_argument("--seconds", type=float, default=3.0)
    ap.add_argument("--color-format", default="YUYV", choices=["YUYV", "RGB", "MJPG"])
    ap.add_argument("--no-depth", action="store_true")
    ap.add_argument("--no-ir", action="store_true")
    ap.add_argument("--no-color", action="store_true")
    args = ap.parse_args()

    sdk = OrbbecSDK(args.sdk)
    if args.cmd == "devices":
        return cmd_devices(sdk)
    if args.cmd == "profiles":
        return cmd_profiles(sdk, args.serial, args.index)
    if args.cmd == "param":
        return cmd_param(sdk, args.serial, args.index)
    return cmd_grab(
        sdk,
        args.serial,
        Path(args.out),
        not args.no_align,
        args.seconds,
        args.color_format,
        not args.no_depth,
        not args.no_ir,
        not args.no_color,
        args.index,
    )


if __name__ == "__main__":
    raise SystemExit(main())
