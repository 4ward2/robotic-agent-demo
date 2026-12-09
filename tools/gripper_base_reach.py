#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NERO gripper reach to its own base, with real lengths only.

Offline kinematics, no hardware.

**This version removes the earlier invented capsule radii and 0.10 m / 0.14 m
base cylinder.**  Only real, locally verified dimensions are used:

* Arm chain: ``robot_agent/arm/kinematics.py``
  (URDF): J1 z=0.138, J3 0.31, J5 0.27001, J7 0.0235; flange from link7
  (0.031, 0, -0.0235) rpy(-pi/2, 0, -pi/2); gripper base from flange
  (0, 0, 0.006); finger joint from gripper base (0, 0, 0.138).
* Gripper: ``agx_gripper_description.urdf`` from AgileX agx_arm_urdf and the STL
  meshes.  ``gripper_base.stl`` 75 x 164.1 x 65 mm; each finger STL
  56 x 76.5 x 26.5 mm; finger joints prismatic at z=0.138, rpy (pi/2,0,0) and
  (pi/2,0,pi), axis +/-z, travel 0..0.05 / -0.05..0 (100 mm opening).
* Finger mesh geometry: in the link frame the mesh spans y in [-0.0765, 0] m.
  With rpy (pi/2, 0, 0) the link +y maps to gripper-base +z, so the mesh runs
  from z = 0.0615 (proximal, at the body face) to z = 0.138 (distal tip).  The
  joint origin sits on the distal face; the two distal faces meet on the
  jaw centreline.  **Grasp point = midpoint of the two fingertips = the finger
  frame origin = (0, 0, 0.138) m in the gripper_base frame.**
* Approach axis = gripper_base local +Z (towards the fingertips).  Closing
  axis = gripper_base +/-Y (the joint axes map to +/-Y; verified numerically).

What is *not* modelled
----------------------
The NERO arm-link and base visual/collision meshes are not in the project, so
no real link-link or link-base clearance can be computed.  The results below
are therefore **kinematic unobstructed** minima: joint limits + real lengths +
tool orientation + a table plane (z >= 0), with no obstacles.  For the final
solutions a *measured* clearance of the known meshes (gripper base, fingers,
flange) to the base axis / J1 pivot is reported; the real base housing radius
is unknown, so the physical horizontal limit is that clearance minus the
housing radius.

J1 = +90 deg is the due-left setup: the level-1 local +X heading is 90 deg in
the real base XY plane (verified and printed).

Usage
-----
    python tools/gripper_base_reach.py --quick
    python tools/gripper_base_reach.py --json out.json
    python tools/gripper_base_reach.py --variants vertical_down,horizontal_in
"""

from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
from robot_agent.arm import kinematics as K  # noqa: E402

# --------------------------------------------------------------------------- #
# URDF frames
# --------------------------------------------------------------------------- #
def T(x, y, z):
    m = np.eye(4)
    m[:3, 3] = (x, y, z)
    return m


def Rz(a):
    c, s = math.cos(a), math.sin(a)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[1, 0], m[1, 1] = c, -s, s, c
    return m


def RPY(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    m = np.eye(4)
    m[0, 0], m[0, 1], m[0, 2] = cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr
    m[1, 0], m[1, 1], m[1, 2] = sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr
    m[2, 0], m[2, 1], m[2, 2] = -sp, cp * sr, cp * cr
    return m


FIXED = [T(*o) @ RPY(*r) for o, r in K.JOINTS]
FLANGE_M = T(*K.FLANGE_FROM_LINK7[0]) @ RPY(*K.FLANGE_FROM_LINK7[1])
GRIP_M = T(*K.GRIPPER_BASE_FROM_FLANGE[0]) @ RPY(*K.GRIPPER_BASE_FROM_FLANGE[1])
FING_M = T(*K.FINGER_FROM_GRIPPER_BASE[0]) @ RPY(*K.FINGER_FROM_GRIPPER_BASE[1])
F1_M = T(0, 0, 0.138) @ RPY(math.pi / 2, 0, 0)
F2_M = T(0, 0, 0.138) @ RPY(math.pi / 2, 0, math.pi)


def chain(q_deg):
    q = np.radians(np.asarray(q_deg, dtype=float))
    m = np.eye(4)
    joints = []
    for i in range(7):
        pre = m @ FIXED[i]
        joints.append(pre[:3, 3].copy())
        m = pre @ Rz(q[i])
    link7 = m
    flange = link7 @ FLANGE_M
    grip = flange @ GRIP_M
    finger = grip @ FING_M
    return joints, link7, flange, grip, finger


# --------------------------------------------------------------------------- #
# measured gripper meshes (STL) and bounding boxes
# --------------------------------------------------------------------------- #
def read_stl_vertices(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        raw = np.frombuffer(f.read(n * 50), dtype=np.uint8).reshape(n, 50)
    tri = raw[:, 12:48].copy().view("<f4").reshape(n, 3, 3)
    return tri.reshape(-1, 3).astype(float)


# Gripper STL meshes from AgileX's agx_arm_urdf (MIT, github.com/agilexrobotics);
# not vendored here.  Point RA_GRIPPER_MESH_DIR at its gripper "meshes" folder;
# without it the script falls back to the measured bounding boxes below.
MESH_DIR = Path(os.environ.get("RA_GRIPPER_MESH_DIR", str(REPO / "assets" / "agx_gripper" / "meshes")))
FLANGE_STL = Path(os.environ.get("RA_FLANGE_STL", str(MESH_DIR.parent / "nero_flange" / "flange.stl")))

MESH_SPECS = []
try:
    MESH_SPECS = [
        ("gripper_base", MESH_DIR / "gripper_base.stl", "grip"),
        ("gripper_link1", MESH_DIR / "gripper_link1.stl", "f1"),
        ("gripper_link2", MESH_DIR / "gripper_link2.stl", "f2"),
    ]
    if FLANGE_STL.exists():
        MESH_SPECS.append(("flange", FLANGE_STL, "flange"))
    _verts = {name: read_stl_vertices(path)[::3] for name, path, _ in MESH_SPECS}
except Exception as exc:  # noqa: BLE001
    _verts = {}
    if os.environ.get("RA_GRIPPER_MESH_DIR"):
        print(f"warning: STL meshes not usable ({exc}); using bounding boxes only", file=sys.stderr)

# boxes from the measured STL bounds (gripper_base frame / finger link frame)
BODY_C = np.array([-0.0045, 0.0, 0.0325])
BODY_H = np.array([0.0375, 0.08205, 0.0325])
FING_C = np.array([0.0, -0.03825, 0.01325])
FING_H = np.array([0.0280, 0.03825, 0.01325])
_CORNERS = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)], float)


def box_corners(m, c, h):
    return (c + _CORNERS * h) @ m[:3, :3].T + m[:3, 3]


def gripper_frames(q_deg):
    joints, link7, flange, grip, finger = chain(q_deg)
    return {
        "joints": joints,
        "link7": link7,
        "flange": flange,
        "grip": grip,
        "finger": finger,
        "f1": grip @ F1_M,
        "f2": grip @ F2_M,
    }


def gripper_corner_points(fr):
    return np.vstack([
        box_corners(fr["grip"], BODY_C, BODY_H),
        box_corners(fr["f1"], FING_C, FING_H),
        box_corners(fr["f2"], FING_C, FING_H),
    ])


def gripper_mesh_points(fr):
    """All known gripper/flange mesh vertices in the world frame."""
    if not _verts:
        return gripper_corner_points(fr)
    out = []
    for name, _path, key in MESH_SPECS:
        m = fr[key]
        out.append(_verts[name] @ m[:3, :3].T + m[:3, 3])
    return np.vstack(out)


# --------------------------------------------------------------------------- #
# evaluation
# --------------------------------------------------------------------------- #
@dataclass
class Eval:
    grasp: np.ndarray
    tool: np.ndarray
    jaw: np.ndarray
    zmin: float
    frames: dict = field(default_factory=dict)


def evaluate(q_deg):
    fr = gripper_frames(q_deg)
    grasp = fr["finger"][:3, 3].copy()
    tool = fr["grip"][:3, 2].copy()
    jaw = fr["grip"][:3, 1].copy()
    zmin = float(min(gripper_corner_points(fr)[:, 2].min(), grasp[2]))
    return Eval(grasp, tool, jaw, zmin, fr)


# --------------------------------------------------------------------------- #
# constraints
# --------------------------------------------------------------------------- #
BOUNDS_DEG = [
    (-150.0, 100.0),   # J2
    (-158.0, 158.0),   # J3
    (-58.0, 123.0),    # J4
    (-158.0, 158.0),   # J5
    (-42.0, 55.0),     # J6
    (-90.0, 90.0),     # J7
]
Q1_DEG = 90.0
COS5 = math.cos(math.radians(5.0))
Z_MAX_LOW = 0.08
TABLE_Z = 0.0


def full_q(x):
    return [Q1_DEG] + [float(v) for v in x]


def orientation(q, variant, ev=None):
    ev = ev or evaluate(q)
    t = ev.tool
    if variant.startswith("vertical_down"):
        d = float(-t[2])
        return d >= COS5, max(0.0, COS5 - d), {"down_dot": d}
    if variant.startswith("vertical_up"):
        d = float(t[2])
        return d >= COS5, max(0.0, COS5 - d), {"up_dot": d}
    if variant.startswith("horizontal_in"):
        hz = abs(float(t[2]))
        r = math.hypot(ev.grasp[0], ev.grasp[1])
        if r < 1e-9:
            return False, 1.0, {"hz": hz, "inward": -1.0}
        inward = float(-(t[0] * ev.grasp[0] + t[1] * ev.grasp[1]) / r)
        return (hz <= 0.05 and inward >= 0.9), max(0.0, hz - 0.05) + max(0.0, 0.9 - inward), {
            "hz": hz,
            "inward": inward,
        }
    return True, 0.0, {}


def objective(x, variant, feasibility_only=False):
    q = full_q(x)
    ev = evaluate(q)
    pen = 0.0
    if ev.zmin < TABLE_Z:
        pen += 5.0 + 10.0 * (TABLE_Z - ev.zmin)
    ok, viol, _ = orientation(q, variant, ev)
    pen += 5.0 * viol
    if variant.endswith("_low"):
        pen += 10.0 * max(0.0, ev.grasp[2] - Z_MAX_LOW)
    r = math.hypot(ev.grasp[0], ev.grasp[1])
    return (0.02 * r + pen) if feasibility_only else (r + pen)


# --------------------------------------------------------------------------- #
# optimisation
# --------------------------------------------------------------------------- #
def local_refine(x0, variant):
    from scipy.optimize import minimize

    cons = []
    if variant.startswith("vertical_down"):
        cons.append({"type": "ineq", "fun": lambda x: -evaluate(full_q(x)).tool[2] - COS5})
    elif variant.startswith("vertical_up"):
        cons.append({"type": "ineq", "fun": lambda x: evaluate(full_q(x)).tool[2] - COS5})
    elif variant.startswith("horizontal_in"):
        def hz1(x):
            return 0.05 - abs(float(evaluate(full_q(x)).tool[2]))

        def inw(x):
            ev = evaluate(full_q(x))
            r = math.hypot(ev.grasp[0], ev.grasp[1])
            if r < 1e-9:
                return -1.0
            return -(ev.tool[0] * ev.grasp[0] + ev.tool[1] * ev.grasp[1]) / r - 0.9

        cons += [{"type": "ineq", "fun": hz1}, {"type": "ineq", "fun": inw}]
    if variant.endswith("_low"):
        cons.append({"type": "ineq", "fun": lambda x: Z_MAX_LOW - evaluate(full_q(x)).grasp[2]})
    cons.append({"type": "ineq", "fun": lambda x: evaluate(full_q(x)).zmin - TABLE_Z})

    try:
        res = minimize(
            lambda x: math.hypot(*evaluate(full_q(x)).grasp[:2]),
            np.asarray(x0, float), method="SLSQP", bounds=BOUNDS_DEG, constraints=cons,
            options={"maxiter": 300, "ftol": 1e-12},
        )
    except Exception:  # noqa: BLE001
        return None
    if not res.success:
        return None
    q = full_q(res.x)
    ev = evaluate(q)
    ok, _, _ = orientation(q, variant, ev)
    if not ok or (variant.endswith("_low") and ev.grasp[2] > Z_MAX_LOW + 1e-6) or ev.zmin < TABLE_Z - 1e-9:
        return None
    return q, ev


def optimize_variant(variant, seeds=3, popsize=18, maxiter=300, quick=False):
    from scipy.optimize import differential_evolution

    if quick:
        popsize, maxiter, seeds = 12, 120, 1
    sols = []
    runs = []
    for s in range(seeds):
        runs.append((True, 7000 + 37 * s))    # feasibility phase
        runs.append((False, 9000 + 37 * s))   # radial phase
    for feas, seed in runs:
        res = differential_evolution(
            objective, BOUNDS_DEG, args=(variant, feas), seed=seed,
            popsize=popsize, maxiter=maxiter, tol=1e-10, mutation=(0.4, 1.0),
            recombination=0.7, polish=False, init="sobol", workers=1,
        )
        for x in [res.x] + list(getattr(res, "population", [])):
            q = full_q(x)
            ev = evaluate(q)
            ok, _, _ = orientation(q, variant, ev)
            if ok and ev.zmin >= TABLE_Z - 1e-9 and (not variant.endswith("_low") or ev.grasp[2] <= Z_MAX_LOW):
                sols.append((float(math.hypot(*ev.grasp[:2])), q))
    sols.sort(key=lambda t: t[0])
    seeds_q = []
    for _r, q in sols:
        if any(max(abs(a - b) for a, b in zip(q[1:], qq[1:])) < 2.0 for qq in seeds_q):
            continue
        seeds_q.append(q)
        if len(seeds_q) >= 8:
            break
    for q in seeds_q:
        ref = local_refine(np.array(q[1:]), variant)
        if ref:
            sols.append((float(math.hypot(*ref[1].grasp[:2])), ref[0]))
    sols.sort(key=lambda t: t[0])
    out = []
    for r, q in sols:
        if any(max(abs(a - b) for a, b in zip(q[1:], qq[1:])) < 3.0 for _, qq in out):
            continue
        out.append((r, q))
        if len(out) >= 5:
            break
    return out


# --------------------------------------------------------------------------- #
# real-geometry clearance of the known meshes
# --------------------------------------------------------------------------- #
def known_mesh_clearance(q_deg):
    fr = gripper_frames(q_deg)
    pts = gripper_mesh_points(fr)
    grasp = fr["finger"][:3, 3]
    below = pts[pts[:, 2] <= 0.138 + 1e-9]
    axis_seg = float(np.hypot(below[:, 0], below[:, 1]).min()) if len(below) else None
    return {
        "mesh_min_z_mm": round(float(pts[:, 2].min()) * 1000, 2),
        "mesh_min_axis_line_mm": round(float(np.hypot(pts[:, 0], pts[:, 1]).min()) * 1000, 2),
        "mesh_min_axis_below_138_mm": None if axis_seg is None else round(axis_seg * 1000, 2),
        "mesh_min_pivot_dist_mm": round(float(np.linalg.norm(pts - np.array([0.0, 0.0, 0.138]), axis=1).min()) * 1000, 2),
        "grasp_point_mm": [round(float(v * 1000), 2) for v in grasp],
    }


def describe(q):
    ev = evaluate(q)
    r = float(math.hypot(ev.grasp[0], ev.grasp[1]))
    gz = float(ev.grasp[2])
    active = [f"J{i + 2}" for i, (v, (lo, hi)) in enumerate(zip(q[1:], BOUNDS_DEG))
              if min(abs(v - lo), abs(v - hi)) < 0.5]
    d = {
        "q_deg": [round(float(x), 3) for x in q],
        "radial_mm": round(r * 1000, 2),
        "z_mm": round(gz * 1000, 2),
        "grasp_mm": [round(float(x * 1000), 2) for x in ev.grasp],
        "tool_axis": [round(float(x), 5) for x in ev.tool],
        "jaw_axis": [round(float(x), 5) for x in ev.jaw],
        "down_dot": round(float(-ev.tool[2]), 5),
        "inward_dot": round(float(-(ev.tool[0] * ev.grasp[0] + ev.tool[1] * ev.grasp[1]) / max(r, 1e-9)), 5),
        "dist_base_top_mm": round(float(np.linalg.norm(ev.grasp - np.array([0.0, 0.0, 0.138]))) * 1000, 2),
        "dist_axis_segment_mm": round(float(math.hypot(r, max(0.0, gz - 0.138, -gz))) * 1000, 2),
        "joints_near_limit": active,
        "mesh_floor_mm": round(ev.zmin * 1000, 2),
        "known_mesh_clearance": known_mesh_clearance(q),
    }
    return d


def classify(sol, variant):
    reasons = []
    if sol["joints_near_limit"]:
        reasons.append("joint-limit")
    if variant.startswith("vertical_down"):
        if sol["down_dot"] - COS5 < 0.02:
            reasons.append("orientation")
    elif variant.startswith("vertical_up"):
        if sol["tool_axis"][2] - COS5 < 0.02:
            reasons.append("orientation")
    elif variant.startswith("horizontal_in"):
        if min(0.05 - abs(sol["tool_axis"][2]), sol["inward_dot"] - 0.9) < 0.02:
            reasons.append("orientation")
    if variant.endswith("_low") and abs(sol["z_mm"] / 1000 - Z_MAX_LOW) < 0.002:
        reasons.append("height")
    if abs(sol["mesh_floor_mm"]) < 1.0:
        reasons.append("table")
    return "+".join(reasons) if reasons else "interior"


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--json", default="")
    ap.add_argument("--variants", default="")
    args = ap.parse_args(argv)

    fr0 = gripper_frames([90, 0, 0, 0, 0, 0, 0])
    heading = math.degrees(math.atan2(fr0["grip"][1, 0], fr0["grip"][0, 0]))
    print(f"q1=90: gripper_base X heading {heading:.3f} deg (real XY); tool axis {np.round(fr0['grip'][:3,2],3)}")
    print(f"finger mesh tip in gripper_base: z = {K.FINGER_FROM_GRIPPER_BASE[0][2]*1000:.1f} mm; "
          f"mesh extent 61.5..138.0 mm; grasp point = fingertip midpoint")
    print(f"known mesh vertices loaded: {sum(len(v) for v in _verts.values())}")

    variants = ["vertical_down", "vertical_down_low",
                "horizontal_in", "horizontal_in_low",
                "free", "free_low",
                "vertical_up"]
    if args.variants:
        variants = [v.strip() for v in args.variants.split(",") if v.strip()]
    results = {}
    for v in variants:
        t0 = time.time()
        sols = optimize_variant(v, seeds=args.seeds, quick=args.quick)
        results[v] = []
        for _, q in sols:
            s = describe(q)
            s["binding"] = classify(s, v)
            results[v].append(s)
        print(f"\n== {v}  ({len(sols)} solutions, {time.time()-t0:.1f}s)")
        for i, s in enumerate(results[v][:5]):
            print("  #%d radial=%7.2f mm z=%7.2f top=%7.2f bind=%-22s q=%s" % (
                i + 1, s["radial_mm"], s["z_mm"], s["dist_base_top_mm"], s["binding"],
                "[" + ", ".join("%.2f" % x for x in s["q_deg"]) + "]"))
            print("       mesh: min axis(line)=%s mm, axis(z<=138)=%s mm, pivot=%s mm, zmin=%.1f mm" % (
                s["known_mesh_clearance"]["mesh_min_axis_line_mm"],
                s["known_mesh_clearance"]["mesh_min_axis_below_138_mm"],
                s["known_mesh_clearance"]["mesh_min_pivot_dist_mm"],
                s["known_mesh_clearance"]["mesh_min_z_mm"]))

    if args.json:
        Path(args.json).write_text(json.dumps(results, indent=2), encoding="utf-8")
        print(f"\nwrote {args.json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
