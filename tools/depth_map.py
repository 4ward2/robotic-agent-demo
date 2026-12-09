#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Depth-based camera -> NERO base mapping (single pose, table plane anchored).

At the 3/4 pre-grasp the Orbbec depth stream is valid.  The table plane is fit
from the depth cloud, which gives the camera pitch/roll.  The gripper closing
axis gives the camera yaw (image right = gripper -Y).  The TCP pixel gives the
camera position relative to the known TCP pose.  The result is a full 3D
camera-to-base transform:

    p_base = R_base_cam * p_cam + t_base_cam

This is the depth counterpart of ``visible_map.py`` (which handles the close
range where depth is black).  It needs no marker and no extra arm motion.

    python tools/depth_map.py calibrate
    python tools/depth_map.py pixel --uv=320,240
    python tools/depth_map.py validate
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)
import plane_check as P  # noqa: E402
import workspace_map as W  # noqa: E402

DEFAULT_OUT = CALIB_DIR / "depth_map.json"
DEFAULT_STATE = config.data_dir() / "arm-state.json"
DEFAULT_TABLE_Z = -0.0259
DEFAULT_TCP_PIXEL = (285.0, 385.0)


def current_q() -> list[float]:
    q = C.current_q()
    if q is not None and len(q) == 7:
        return [float(v) for v in q]
    try:
        data = json.loads(DEFAULT_STATE.read_text(encoding="utf-8"))
        q = data.get("joints_deg") or data.get("q_deg")
        if isinstance(q, list) and len(q) == 7:
            return [float(v) for v in q]
    except Exception:
        pass
    raise SystemExit("no live 7-joint pose; pass --q")


def close_axis(base_from_gripper: np.ndarray) -> np.ndarray:
    """Gripper closing axis, horizontal, chosen as image right = gripper -Y."""
    c = -base_from_gripper[:3, 1].astype(float)
    c[2] = 0.0
    n = np.linalg.norm(c)
    if n < 1e-9:
        raise SystemExit("degenerate gripper closing axis")
    return c / n


def camera_rotation(normal_camera: np.ndarray, base_from_gripper: np.ndarray) -> np.ndarray:
    """Map camera coords to base using the table normal and gripper yaw."""
    n = np.asarray(normal_camera, dtype=float)
    n /= np.linalg.norm(n)
    x_cam = np.array([1.0, 0.0, 0.0])  # image right
    x1 = x_cam - float(x_cam @ n) * n
    nx = np.linalg.norm(x1)
    if nx < 1e-9:
        raise SystemExit("camera x axis is parallel to the table normal")
    x1 /= nx
    z1 = n
    y1 = np.cross(z1, x1)
    x1 = np.cross(y1, z1)
    x1 /= np.linalg.norm(x1)

    X1 = close_axis(base_from_gripper)
    Z1 = np.array([0.0, 0.0, 1.0])
    Y1 = np.cross(Z1, X1)
    Y1 /= np.linalg.norm(Y1)
    X1 = np.cross(Y1, Z1)
    X1 /= np.linalg.norm(X1)

    camera_level = np.column_stack([x1, y1, z1])
    base_level = np.column_stack([X1, Y1, Z1])
    return base_level @ camera_level.T


def solve(
    q: list[float],
    normal_camera: np.ndarray,
    plane_distance_m: float,
    *,
    table_z: float,
    tcp_pixel: tuple[float, float],
    fx: float,
    fy: float,
    cx: float,
    cy: float,
) -> dict:
    base_from_gripper = W.fk(q, "gripper_base")
    base_from_finger = W.fk(q, "finger")
    tcp = base_from_finger[:3, 3].astype(float)
    r_base_cam = camera_rotation(normal_camera, base_from_gripper)
    # The table normal points from the table back to the camera; the camera
    # looks the other way.  Verify the camera Z axis maps downwards.
    z_base = r_base_cam @ np.array([0.0, 0.0, 1.0])
    if z_base[2] >= -0.5:
        raise SystemExit(f"camera Z does not point down: {z_base}")

    u_t, v_t = tcp_pixel
    d_cam = np.array([(u_t - cx) / fx, (v_t - cy) / fy, 1.0])
    d_cam /= np.linalg.norm(d_cam)
    d_base = r_base_cam @ d_cam
    if d_base[2] >= -1e-3:
        raise SystemExit(f"TCP ray does not point down: {d_base}")
    h_cam = float(plane_distance_m)
    h_tcp = float(tcp[2] - table_z)
    vertical_drop = h_cam - h_tcp
    if vertical_drop <= 1e-4:
        raise SystemExit(
            f"camera is not above the TCP (camera {h_cam*1000:.1f} mm, "
            f"TCP {h_tcp*1000:.1f} mm)"
        )
    s = -vertical_drop / float(d_base[2])
    if s <= 0:
        raise SystemExit("invalid TCP ray distance")
    cam_base = tcp - s * d_base
    expected_cam_z = table_z + h_cam
    if abs(cam_base[2] - expected_cam_z) > 0.02:
        raise SystemExit(
            f"camera z check failed: {cam_base[2]:.4f} vs {expected_cam_z:.4f}"
        )
    t_base_cam = np.eye(4)
    t_base_cam[:3, :3] = r_base_cam
    t_base_cam[:3, 3] = cam_base
    t_gripper_cam = np.linalg.inv(base_from_gripper) @ t_base_cam
    tcp_in_cam = np.linalg.inv(t_base_cam) @ np.append(tcp, 1.0)
    return {
        "version": 1,
        "kind": "nero_depth_map",
        "method": "single-pose depth table plane + gripper yaw + TCP pixel",
        "q_deg": [round(float(v), 4) for v in q],
        "table_z_m": round(float(table_z), 6),
        "table_normal_camera": [round(float(v), 6) for v in normal_camera],
        "camera_height_m": round(h_cam, 6),
        "tcp_m": [round(float(v), 6) for v in tcp],
        "tcp_height_m": round(h_tcp, 6),
        "tcp_pixel": [round(float(u_t), 2), round(float(v_t), 2)],
        "camera_base_m": [round(float(v), 6) for v in cam_base],
        "tcp_in_cam_m": [round(float(v), 6) for v in tcp_in_cam[:3]],
        "T_base_cam": t_base_cam.tolist(),
        "T_gripper_cam": t_gripper_cam.tolist(),
        "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "width": 640, "height": 480},
        "notes": [
            "depth active; table plane fit gives camera pitch/roll",
            "image right = gripper -Y gives camera yaw",
            "single pose; T_gripper_cam is constant for other poses",
        ],
    }


def fresh_plane() -> tuple[np.ndarray, float, float]:
    frame, depth = C.grab()
    if frame is None or depth is None:
        raise SystemExit("no colour/depth frame")
    points = P.depth_points(depth, step=6)
    normal, d, _inliers, rms, _ratio = P.fit_plane_ransac(points)
    return normal, d, rms


def with_q(calib: dict, q: list[float]) -> dict:
    """Recompute T_base_cam for another pose using the constant T_gripper_cam."""
    if len(q) != 7 or not calib.get("T_gripper_cam"):
        return calib
    t_base_cam = W.fk(q, "gripper_base") @ np.asarray(
        calib["T_gripper_cam"], dtype=float
    )
    out = dict(calib)
    out["T_base_cam"] = t_base_cam.tolist()
    out["q_deg"] = [round(float(v), 4) for v in q]
    return out


def map_pixel(calib: dict, u: float, v: float, z_m: float) -> dict:
    k = calib["intrinsics"]
    r = np.asarray(calib["T_base_cam"], dtype=float)[:3, :3]
    t = np.asarray(calib["T_base_cam"], dtype=float)[:3, 3]
    p_cam = np.array(
        [(float(u) - k["cx"]) * float(z_m) / k["fx"],
         (float(v) - k["cy"]) * float(z_m) / k["fy"],
         float(z_m)]
    )
    p_base = r @ p_cam + t
    return {
        "uv": [round(float(u), 2), round(float(v), 2)],
        "depth_m": round(float(z_m), 5),
        "p_cam_m": [round(float(x), 5) for x in p_cam],
        "p_base_m": [round(float(x), 6) for x in p_base],
        "p_base_mm": [round(float(x) * 1000.0, 1) for x in p_base],
    }


def cmd_calibrate(args: argparse.Namespace) -> int:
    q = [float(v) for v in args.q.split(",")] if args.q else current_q()
    if len(q) != 7:
        raise SystemExit("--q needs 7 comma-separated degrees")
    normal, d, rms = fresh_plane()
    calib = solve(
        q,
        normal,
        d,
        table_z=args.table_z,
        tcp_pixel=(args.tcp_pixel_u, args.tcp_pixel_v),
        fx=args.fx,
        fy=args.fy,
        cx=args.cx,
        cy=args.cy,
    )
    calib["plane_flatness_rms_mm"] = round(rms, 3)
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(calib, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"q: {calib['q_deg']}")
    print(f"table z: {calib['table_z_m']:.4f} m  plane RMS: {rms:.2f} mm")
    print(f"camera height: {calib['camera_height_m']*1000:.1f} mm")
    print(f"camera base: {[round(v, 4) for v in calib['camera_base_m']]}")
    print(f"TCP in camera: {[round(v*1000, 1) for v in calib['tcp_in_cam_m']]} mm")
    print(f"saved: {out}")
    return 0


def cmd_pixel(args: argparse.Namespace) -> int:
    calib = json.loads(Path(args.calib).read_text(encoding="utf-8"))
    q = [float(v) for v in args.q.split(",")] if args.q else C.current_q()
    if q:
        calib = with_q(calib, list(q))
    parts = [p.strip() for p in args.uv.split(",")]
    if len(parts) != 2:
        raise SystemExit("--uv needs u,v")
    u, v = float(parts[0]), float(parts[1])
    if args.depth_mm is not None:
        z_m = float(args.depth_mm) / 1000.0
    else:
        _frame, depth = C.grab()
        if depth is None:
            raise SystemExit("no depth frame; pass --depth-mm")
        ui, vi = int(round(u)), int(round(v))
        if not (0 <= ui < depth.shape[1] and 0 <= vi < depth.shape[0]):
            raise SystemExit("pixel outside the frame")
        z_mm = int(depth[vi, ui])
        if z_mm <= 0:
            raise SystemExit(f"invalid depth at ({u},{v}); pass --depth-mm")
        z_m = z_mm / 1000.0
    print(json.dumps(map_pixel(calib, u, v, z_m), ensure_ascii=False, indent=2))
    return 0


def cmd_validate(args: argparse.Namespace) -> int:
    calib = json.loads(Path(args.calib).read_text(encoding="utf-8"))
    q = [float(v) for v in args.q.split(",")] if args.q else C.current_q()
    if q:
        calib = with_q(calib, list(q))
    frame, depth = C.grab()
    if frame is None or depth is None:
        raise SystemExit("no colour/depth frame")
    print(f"calibration: {args.calib}")
    print(f"q: {calib['q_deg']}")
    print(f"table z: {calib['table_z_m']:.4f} m")
    print(f"camera height: {calib['camera_height_m']*1000:.1f} mm")
    print(f"camera base: {[round(v, 4) for v in calib['camera_base_m']]}")
    print(f"TCP in camera: {[round(v*1000, 1) for v in calib['tcp_in_cam_m']]} mm")
    for u, v in ((320, 300), (400, 300), (200, 300), (500, 300)):
        z = int(depth[v, u])
        if z > 0:
            rec = map_pixel(calib, u, v, z / 1000.0)
            print(f"table pixel ({u},{v}) z={z}mm -> base {rec['p_base_mm']} mm")
    # Ruler width: the guide band is +/-25 px at the TCP row.
    width_pts = []
    for u in (int(round(calib["tcp_pixel"][0] - 25)), int(round(calib["tcp_pixel"][0] + 25))):
        v = int(round(calib["tcp_pixel"][1]))
        z = int(depth[v, u])
        if z > 0:
            width_pts.append(map_pixel(calib, u, v, z / 1000.0)["p_base_mm"])
    if len(width_pts) == 2:
        dist = math.dist(width_pts[0], width_pts[1])
        print(f"ruler band width ({width_pts[0]} <-> {width_pts[1]}): {dist:.1f} mm")
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=["calibrate", "pixel", "validate"])
    ap.add_argument("--calib", default=str(DEFAULT_OUT))
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--q", default="")
    ap.add_argument("--table-z", type=float, default=DEFAULT_TABLE_Z)
    ap.add_argument("--tcp-pixel-u", type=float, default=DEFAULT_TCP_PIXEL[0])
    ap.add_argument("--tcp-pixel-v", type=float, default=DEFAULT_TCP_PIXEL[1])
    ap.add_argument("--fx", type=float, default=P.FX)
    ap.add_argument("--fy", type=float, default=P.FY)
    ap.add_argument("--cx", type=float, default=P.CX)
    ap.add_argument("--cy", type=float, default=P.CY)
    ap.add_argument("--uv", default="320,240")
    ap.add_argument("--depth-mm", type=float, default=None)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "calibrate":
        return cmd_calibrate(args)
    if args.command == "pixel":
        return cmd_pixel(args)
    return cmd_validate(args)


if __name__ == "__main__":
    raise SystemExit(main())
