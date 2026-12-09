#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Vertical takeoff/landing in the YOZ (radial) plane using J2/J4/J7.

The NERO vertical posture is planar: J1 sets the azimuth, J3/J5/J6 stay at
their nominal values, and J2 (shoulder), J4 (elbow), J7 (wrist pitch) place
the TCP at a radial distance r and height z while keeping the gripper axis
vertical.  Three joints, three constraints:

    r(J2,J4,J7)  = r_target
    z(J2,J4,J7)  = z_target
    tool +Z      = -Z (vertical down)

This script solves that IK numerically, checks joint limits / table / object
clearance, and writes a coordinated J2/J4/J7 path.  It never moves the arm.

    python tools/vertical_ik.py solve --xy=-0.361,-0.006 --z 0.10
    python tools/vertical_ik.py path --xy=-0.361,-0.006 --z-end 0.099 --step-mm 5
    python tools/vertical_ik.py jacobian --q "6.67,8.04,-6.10,100.83,-0.33,-2.51,69.95"
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)
import workspace_map as W  # noqa: E402

import gripper_base_reach as G  # noqa: E402

J2_BOUNDS = (-150.0, 100.0)
J4_BOUNDS = (-58.0, 123.0)
J7_BOUNDS = (-90.0, 90.0)
DEFAULT_TABLE_Z = -0.0259
DEFAULT_STATE = config.data_dir() / "arm-state.json"


def q_from_args(text: str) -> list[float]:
    if text:
        values = [float(v) for v in text.split(",")]
        if len(values) != 7:
            raise SystemExit("--q needs 7 comma-separated degrees")
        return values
    q = C.current_q()
    if q is not None and len(q) == 7:
        return [float(v) for v in q]
    data = json.loads(DEFAULT_STATE.read_text(encoding="utf-8"))
    q = data.get("joints_deg") or data.get("q_deg")
    if isinstance(q, list) and len(q) == 7:
        return [float(v) for v in q]
    raise SystemExit("no live q; pass --q")


def tcp_r_z(q: list[float]) -> tuple[float, float, np.ndarray]:
    p = W.tcp(q)
    return float(math.hypot(p[0], p[1])), float(p[2]), W.tool_axis(q)


def solve_q(
    seed: list[float],
    radius: float,
    z: float,
    *,
    tool_down: bool = True,
) -> tuple[list[float], dict]:
    """Solve J2/J4/J7 with J1/J3/J5/J6 fixed."""
    base = np.asarray(seed, dtype=float)
    tool_target = -1.0 if tool_down else 1.0

    def residual(x: np.ndarray) -> np.ndarray:
        q = base.copy()
        q[1], q[3], q[6] = x
        r, zz, tool = tcp_r_z([float(v) for v in q])
        return np.array(
            [
                (r - radius) * 100.0,
                (zz - z) * 100.0,
                (tool[2] - tool_target) * 10.0,
                math.hypot(float(tool[0]), float(tool[1])) * 10.0,
            ]
        )

    start = np.array([base[1], base[3], base[6]], dtype=float)
    start = np.clip(
        start,
        [J2_BOUNDS[0], J4_BOUNDS[0], J7_BOUNDS[0]],
        [J2_BOUNDS[1], J4_BOUNDS[1], J7_BOUNDS[1]],
    )
    out = least_squares(
        residual,
        start,
        bounds=(
            [J2_BOUNDS[0], J4_BOUNDS[0], J7_BOUNDS[0]],
            [J2_BOUNDS[1], J4_BOUNDS[1], J7_BOUNDS[1]],
        ),
        max_nfev=4000,
        xtol=1e-12,
        ftol=1e-12,
        gtol=1e-12,
    )
    q = base.copy()
    q[1], q[3], q[6] = out.x
    r, zz, tool = tcp_r_z([float(v) for v in q])
    return [float(v) for v in q], {
        "r_error_mm": round((r - radius) * 1000.0, 4),
        "z_error_mm": round((zz - z) * 1000.0, 4),
        "tool_z": round(float(tool[2]), 6),
        "tool_radial": round(float(math.hypot(tool[0], tool[1])), 6),
        "cost": round(float(out.cost), 8),
        "success": bool(out.success),
    }


def jacobian(q: list[float], step_deg: float = 0.01) -> np.ndarray:
    """d(r,z,tool_z)/d(J2,J4,J7), rows r/z/tool, cols J2/J4/J7."""
    base = np.asarray(q, dtype=float)
    j = np.zeros((3, 3))
    r0, z0, t0 = tcp_r_z(q)
    for col, idx in enumerate((1, 3, 6)):
        qp = base.copy()
        qm = base.copy()
        qp[idx] += step_deg
        qm[idx] -= step_deg
        rp, zp, tp = tcp_r_z([float(v) for v in qp])
        rm, zm, tm = tcp_r_z([float(v) for v in qm])
        j[0, col] = (rp - rm) / (2.0 * step_deg)
        j[1, col] = (zp - zm) / (2.0 * step_deg)
        j[2, col] = (tp[2] - tm[2]) / (2.0 * step_deg)
    return j


def cmd_solve(args: argparse.Namespace) -> int:
    seed = q_from_args(args.q)
    r_cur, z_cur, _ = tcp_r_z(seed)
    if args.xy:
        parts = [float(v) for v in args.xy.split(",")]
        if len(parts) != 2:
            raise SystemExit("--xy needs x,y")
        r_target = math.hypot(parts[0], parts[1])
        az_t = math.atan2(parts[1], parts[0])
        p = W.tcp(seed)
        az_cur = math.atan2(float(p[1]), float(p[0]))
        seed = list(seed)
        seed[0] += math.degrees(az_t - az_cur)
    else:
        r_target = args.radius if args.radius is not None else r_cur
    z_target = args.z if args.z is not None else z_cur
    q, info = solve_q(seed, r_target, z_target)
    r, z, tool = tcp_r_z(q)
    print(f"seed q: {[round(v, 3) for v in seed]}")
    print(f"target: r={r_target:.4f} m  z={z_target:.4f} m  tool_down=True")
    print(f"solved q: {[round(v, 3) for v in q]}")
    print(f"actual: r={r:.4f} m  z={z:.4f} m  tool={np.round(tool, 4)}")
    print(f"errors: r={info['r_error_mm']} mm  z={info['z_error_mm']} mm  "
          f"tool_z={info['tool_z']}  radial={info['tool_radial']}")
    j = jacobian(q)
    print("jacobian rows r,z,tool_z; cols J2,J4,J7:")
    print(np.round(j, 6))
    return 0


def cmd_jacobian(args: argparse.Namespace) -> int:
    q = q_from_args(args.q)
    j = jacobian(q)
    print(f"q: {[round(v, 3) for v in q]}")
    print("jacobian rows r,z,tool_z; cols J2,J4,J7:")
    print(np.round(j, 6))
    j_rz = j[:2, :]
    dq, _res, _rank, _sv = np.linalg.lstsq(
        j_rz, np.array([0.0, 0.01]), rcond=None
    )
    print(
        "min-norm vertical 10 mm: dJ2=%+.4f  dJ4=%+.4f  dJ7=%+.4f deg"
        % (dq[0], dq[1], dq[2])
    )
    predicted = j @ dq
    print(
        "predicted dr=%+.3f mm  dz=%+.3f mm  dtool_z=%+.5f"
        % (predicted[0] * 1000.0, predicted[1] * 1000.0, predicted[2])
    )
    print(f"rank(r,z)={int(np.linalg.matrix_rank(j_rz))}  "
          f"cond(r,z)={np.linalg.cond(j_rz):.1f}  "
          f"cond(full)={np.linalg.cond(j):.1f}")
    print(
        "note: the tool row is near-singular at vertical posture; use the "
        "path solver, not a raw 3x3 inverse, for coordinated motion."
    )
    return 0


def cmd_path(args: argparse.Namespace) -> int:
    seed = q_from_args(args.q)
    r_cur, z_cur, _ = tcp_r_z(seed)
    if args.xy:
        parts = [float(v) for v in args.xy.split(",")]
        r_target = math.hypot(parts[0], parts[1])
        az_t = math.atan2(parts[1], parts[0])
        p = W.tcp(seed)
        az_cur = math.atan2(float(p[1]), float(p[0]))
        seed = list(seed)
        seed[0] += math.degrees(az_t - az_cur)
    elif args.radius is not None:
        r_target = float(args.radius)
    else:
        r_target = r_cur
    z_start = args.z_start if args.z_start is not None else z_cur
    z_end = args.z_end if args.z_end is not None else z_start
    step = abs(float(args.step_mm)) / 1000.0
    if step <= 0:
        raise SystemExit("--step-mm must be > 0")
    table_z = float(args.table_z)
    object_top = args.object_top_z
    margin = float(args.margin_mm) / 1000.0
    if object_top is not None and z_end < object_top + margin:
        print(
            f"target z={z_end*1000:.1f} mm is below object top+margin "
            f"({object_top*1000:.1f}+{margin*1000:.1f} mm); clamping"
        )
        z_end = object_top + margin

    def to_z(z: float, seed_q: list[float]) -> tuple[list[float], dict]:
        return solve_q(seed_q, r_target, z)

    # Lateral align at the start height, then vertical.
    q_align, info_align = to_z(z_start, seed)
    r_align, z_align, _ = tcp_r_z(q_align)
    waypoints = [
        {
            "phase": "align",
            "z": round(z_align, 5),
            "q_deg": [round(v, 3) for v in q_align],
            "r_m": round(r_align, 5),
            "errors": info_align,
            "zmin_mm": round(G.evaluate(q_align).zmin * 1000.0, 2),
        }
    ]
    current = q_align
    direction = 1.0 if z_end > z_start else -1.0
    z = z_start
    i = 0
    while (direction > 0 and z < z_end - 1e-9) or (direction < 0 and z > z_end + 1e-9):
        i += 1
        z = z_start + direction * step * i
        if direction > 0:
            z = min(z, z_end)
        else:
            z = max(z, z_end)
        q, info = solve_q(current, r_target, z)
        r, zz, tool = tcp_r_z(q)
        zmin = G.evaluate(q).zmin
        waypoints.append(
            {
                "phase": "vertical",
                "z": round(zz, 5),
                "q_deg": [round(v, 3) for v in q],
                "r_m": round(r, 5),
                "errors": info,
                "zmin_mm": round(zmin * 1000.0, 2),
            }
        )
        current = q
        if not info["success"]:
            print(f"WARNING: IK not successful at z={zz:.4f}")
            break
        if zmin < table_z + 0.005:
            print(f"WARNING: gripper zmin {zmin*1000:.1f} mm near table at z={zz:.4f}")
            break
        if object_top is not None and zmin < object_top + margin:
            print(f"WARNING: gripper zmin enters object margin at z={zz:.4f}")
            break
    print("phase     z_m       J2       J4       J7      r_m     zmin_mm")
    for w in waypoints:
        q = w["q_deg"]
        print(
            f"{w['phase']:<8} {w['z']:+.4f}  {q[1]:+7.2f}  {q[3]:+7.2f}  "
            f"{q[6]:+7.2f}  {w['r_m']:.4f}  {w['zmin_mm']:8.2f}"
        )
    if len(waypoints) > 1:
        q0 = waypoints[0]["q_deg"]
        q1 = waypoints[-1]["q_deg"]
        print(
            "total delta: dJ2=%+.2f  dJ4=%+.2f  dJ7=%+.2f deg"
            % (q1[1] - q0[1], q1[3] - q0[3], q1[6] - q0[6])
        )
    payload = {
        "version": 1,
        "kind": "nero_vertical_path",
        "radius_m": round(r_target, 5),
        "z_start": round(z_start, 5),
        "z_end": round(z_end, 5),
        "table_z": table_z,
        "object_top_z": object_top,
        "waypoints": waypoints,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"saved: {out}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        zs = [w["z"] * 1000 for w in waypoints]
        fig, ax = plt.subplots(1, 2, figsize=(10, 4))
        for idx, label in ((1, "J2"), (3, "J4"), (6, "J7")):
            ax[0].plot(zs, [w["q_deg"][idx] for w in waypoints], label=label)
        ax[0].set_xlabel("TCP z (mm)")
        ax[0].set_ylabel("joint (deg)")
        ax[0].legend()
        ax[0].grid(True, alpha=0.3)
        ax[1].plot(zs, [w["r_m"] * 1000 for w in waypoints], label="TCP radius")
        ax[1].set_xlabel("TCP z (mm)")
        ax[1].set_ylabel("radial distance (mm)")
        ax[1].grid(True, alpha=0.3)
        fig.tight_layout()
        plot = CAPTURES_DIR / "vertical_path.png"
        plot.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(plot, dpi=140)
        plt.close(fig)
        print(f"saved: {plot}")
    except Exception as exc:  # noqa: BLE001
        print(f"plot skipped: {type(exc).__name__}: {exc}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("command", choices=["solve", "path", "jacobian"])
    ap.add_argument("--q", default="")
    ap.add_argument("--xy", default="", help="target base x,y metres")
    ap.add_argument("--radius", type=float, default=None)
    ap.add_argument("--z", type=float, default=None)
    ap.add_argument("--z-start", type=float, default=None)
    ap.add_argument("--z-end", type=float, default=None)
    ap.add_argument("--step-mm", type=float, default=5.0)
    ap.add_argument("--table-z", type=float, default=DEFAULT_TABLE_Z)
    ap.add_argument("--object-top-z", type=float, default=None)
    ap.add_argument("--margin-mm", type=float, default=10.0)
    ap.add_argument("--out", default=str(CALIB_DIR / "vertical_path.json"))
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "solve":
        return cmd_solve(args)
    if args.command == "jacobian":
        return cmd_jacobian(args)
    return cmd_path(args)


if __name__ == "__main__":
    raise SystemExit(main())
