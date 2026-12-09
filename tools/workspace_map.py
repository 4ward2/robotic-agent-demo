"""Verified Cartesian workspace map for the NERO vertical grasp stage.

Saves only the verified poses and the J1 left/right boundary arc, prunes the
intermediate probe/descent points, and writes a JSON + PNG map in the NERO
base URDF frame.

    python tools/workspace_map.py

The largest arc is the far vertical posture swept through the previously
measured J1 contact boundaries (+65.773 deg / -69.319 deg).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)

from robot_agent.arm import kinematics as K  # noqa: E402  (NERO URDF forward kinematics)

DEFAULT_JSON = CALIB_DIR / "workspace_map.json"
DEFAULT_PNG = CALIB_DIR / "workspace_map.png"
J1_FORWARD_FILE = config.data_dir() / "nero-j1-forward-max.json"
J1_REVERSE_FILE = config.data_dir() / "nero-j1-reverse-min.json"
POSE_FILE = config.data_dir() / "arm-pose.json"


def fk(q_deg: list[float], frame: str = "finger") -> np.ndarray:
    return np.asarray(
        K.fk_frame([math.radians(float(v)) for v in q_deg[:7]], frame),
        dtype=float,
    )


def tcp(q_deg: list[float]) -> np.ndarray:
    return fk(q_deg, "finger")[:3, 3].copy()


def tool_axis(q_deg: list[float]) -> np.ndarray:
    return fk(q_deg, "gripper_base")[:3, 2].copy()


def _read_json(path: Path) -> dict[str, Any] | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None
    return value if isinstance(value, dict) else None


def j1_limits() -> dict[str, float]:
    forward = _read_json(J1_FORWARD_FILE) or {}
    reverse = _read_json(J1_REVERSE_FILE) or {}
    return {
        "forward_contact_deg": round(
            float(forward.get("contact_deg", 65.773)), 3
        ),
        "forward_safe_deg": round(
            float(forward.get("j1_forward_max_deg", 64.273)), 3
        ),
        "reverse_contact_deg": round(
            float(reverse.get("contact_deg", -69.319)), 3
        ),
        "reverse_safe_deg": round(
            float(reverse.get("j1_reverse_min_deg", -67.819)), 3
        ),
    }


def pose_record(
    name: str,
    q_deg: list[float],
    note: str = "",
    *,
    path_fraction: float | None = None,
    pre_q_deg: list[float] | None = None,
) -> dict[str, Any]:
    p = tcp(q_deg)
    t = tool_axis(q_deg)
    down_deg = math.degrees(math.acos(max(-1.0, min(1.0, -float(t[2])))))
    record = {
        "name": name,
        "q_deg": [round(float(v), 3) for v in q_deg],
        "tcp_m": [round(float(v), 4) for v in p],
        "tcp_xy_m": [round(float(p[0]), 4), round(float(p[1]), 4)],
        "tcp_radius_m": round(float(math.hypot(p[0], p[1])), 4),
        "tool_axis": [round(float(v), 4) for v in t],
        "vertical_down_deg": round(down_deg, 2),
    }
    if path_fraction is not None:
        record["path_fraction"] = round(float(path_fraction), 4)
    if pre_q_deg is not None:
        record["pre_q_deg"] = [round(float(v), 3) for v in pre_q_deg]
    if note:
        record["note"] = note
    return record


def j1_arc(
    name: str,
    posture: list[float],
    start_deg: float,
    end_deg: float,
    samples: int = 73,
) -> dict[str, Any]:
    angles = np.linspace(start_deg, end_deg, samples)
    points = []
    for angle in angles:
        q = list(posture)
        q[0] = float(angle)
        p = tcp(q)
        points.append(
            {
                "j1_deg": round(float(angle), 3),
                "x_m": round(float(p[0]), 4),
                "y_m": round(float(p[1]), 4),
                "z_m": round(float(p[2]), 4),
            }
        )
    radius = float(
        np.mean([math.hypot(p["x_m"], p["y_m"]) for p in points])
    )
    z = float(np.mean([p["z_m"] for p in points]))
    span = abs(math.radians(end_deg - start_deg))
    return {
        "name": name,
        "posture_q_deg": [round(float(v), 3) for v in posture],
        "start_deg": round(float(start_deg), 3),
        "end_deg": round(float(end_deg), 3),
        "span_deg": round(abs(float(end_deg - start_deg)), 3),
        "radius_m": round(radius, 4),
        "z_m": round(z, 4),
        "arc_length_m": round(radius * span, 4),
        "start_point": points[0],
        "end_point": points[-1],
        "points": points,
    }


def build_map() -> dict[str, Any]:
    limits = j1_limits()
    near = list(C.VERTICAL_GRASP_NEAR_DEG)
    far = list(C.VERTICAL_GRASP_FAR_DEG)
    mid = list(C.VERTICAL_GRASP_MID_DEG)
    three_q = list(C.VERTICAL_GRASP_3Q_DEG)
    near_pre = list(C.VERTICAL_PREGRASP_DEG)
    far_pre = list(C.VERTICAL_PREGRASP_FAR_DEG)
    mid_pre = list(C.VERTICAL_PREGRASP_MID_DEG)
    three_q_pre = list(C.VERTICAL_PREGRASP_3Q_DEG)
    current = _read_json(POSE_FILE) or {}
    current_q = current.get("q_deg")

    poses = {
        "near_grasp": pose_record(
            "near_grasp",
            near,
            "nearest calibrated vertical grasp",
            path_fraction=0.0,
            pre_q_deg=near_pre,
        ),
        "far_grasp": pose_record(
            "far_grasp",
            far,
            "farthest calibrated vertical grasp",
            path_fraction=1.0,
            pre_q_deg=far_pre,
        ),
        "mid_grasp": pose_record(
            "mid_grasp",
            mid,
            "Cartesian midpoint on the near->far joint path (s=0.32)",
            path_fraction=0.32,
            pre_q_deg=mid_pre,
        ),
        "three_quarter_grasp": pose_record(
            "three_quarter_grasp",
            three_q,
            "Cartesian 3/4 point on the near->far joint path (s=0.54)",
            path_fraction=0.54,
            pre_q_deg=three_q_pre,
        ),
        "near_pregrasp": pose_record("near_pregrasp", near_pre),
        "far_pregrasp": pose_record("far_pregrasp", far_pre),
        "mid_pregrasp": pose_record("mid_pregrasp", mid_pre),
        "three_quarter_pregrasp": pose_record(
            "three_quarter_pregrasp", three_q_pre
        ),
    }
    if isinstance(current_q, list) and len(current_q) >= 7:
        poses["last_verified_pose"] = pose_record(
            "last_verified_pose",
            [float(v) for v in current_q[:7]],
            "current arm pose at map generation",
        )

    arcs = {
        "far_posture": j1_arc(
            "far_posture",
            far,
            limits["reverse_contact_deg"],
            limits["forward_contact_deg"],
        ),
        "near_posture": j1_arc(
            "near_posture",
            near,
            limits["reverse_contact_deg"],
            limits["forward_contact_deg"],
        ),
        "mid_posture": j1_arc(
            "mid_posture",
            mid,
            limits["reverse_contact_deg"],
            limits["forward_contact_deg"],
        ),
        "three_quarter_posture": j1_arc(
            "three_quarter_posture",
            three_q,
            limits["reverse_contact_deg"],
            limits["forward_contact_deg"],
        ),
    }
    largest = max(arcs, key=lambda key: arcs[key]["arc_length_m"])
    return {
        "version": 1,
        "kind": "nero_workspace_map",
        "frame": {
            "name": "nero_base",
            "origin": "NERO URDF base, installSite=1",
            "axes": "URDF base: +x/+y/+z; metres",
        },
        "stage": "vertical_grasp",
        "j1": {
            **limits,
            "span_deg": round(
                limits["forward_contact_deg"] - limits["reverse_contact_deg"], 3
            ),
            "note": "left/right physical boundaries measured by J1 exploration",
        },
        "poses": poses,
        "arcs": arcs,
        "largest_arc": largest,
        "largest_arc_note": (
            "The largest swept arc is the far vertical posture rotated between "
            "the previous J1 contact boundaries (+65.773 / -69.319 deg)."
        ),
        "prune": {
            "kept": [
                "near_grasp",
                "far_grasp",
                "mid_grasp",
                "three_quarter_grasp",
                "near_pregrasp",
                "far_pregrasp",
                "mid_pregrasp",
                "three_quarter_pregrasp",
                "j1_boundaries",
                "far_posture_arc",
                "near_posture_arc",
                "mid_posture_arc",
                "three_quarter_posture_arc",
            ],
            "dropped": [
                "depth_stop_intermediate",
                "blind_descent_steps",
                "rebound_intermediate",
                "earlier J1 exploration bursts",
            ],
        },
        "verified_events": {
            "near_depth_stop_mm": 218.0,
            "far_depth_stop_mm": 209.0,
            "far_rebound_target_mm": 15.0,
            "far_rebound_measured_mm": 12.0,
            "far_depth_black": True,
            "mid_depth_stop_mm": 218.0,
            "mid_rebound_target_mm": 15.0,
            "mid_rebound_measured_mm": 14.3,
            "mid_contact_tcp_z_mm": -18.4,
            "three_quarter_depth_black": True,
            "three_quarter_contact_tcp_z_mm": -19.5,
            "three_quarter_rebound_target_mm": 15.0,
        },
        "notes": (
            "Only verified poses and the J1 boundary arc are kept.  J1 contact "
            "limits are physical; safe caps are 64.273 / -67.819 deg.  The far "
            "arc is the largest and uses the arm horizontal + gripper vertical "
            "posture."
        ),
    }


def plot_map(data: dict[str, Any], path: Path) -> bool:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:  # noqa: BLE001
        return False

    fig, ax = plt.subplots(figsize=(8.2, 8.2))
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.6, alpha=0.6)
    ax.axhline(0, color="#888", linewidth=0.8)
    ax.axvline(0, color="#888", linewidth=0.8)
    ax.scatter([0], [0], marker="s", s=70, color="#222", label="NERO base")
    ax.annotate("base", (0, 0), xytext=(6, 6), textcoords="offset points")

    colors = {
        "far_posture": "#1f77b4",
        "near_posture": "#2ca02c",
        "mid_posture": "#ff7f0e",
        "three_quarter_posture": "#9467bd",
    }
    for key, arc in data["arcs"].items():
        pts = arc["points"]
        xs = [p["x_m"] for p in pts]
        ys = [p["y_m"] for p in pts]
        color = colors.get(key, "#666")
        ax.plot(xs, ys, color=color, linewidth=2.0, label=f"{key} arc")
        for _end_name, end in (("start", arc["start_point"]), ("end", arc["end_point"])):
            ax.plot([0, end["x_m"]], [0, end["y_m"]], color=color, linestyle="--", linewidth=0.8)
            ax.scatter([end["x_m"]], [end["y_m"]], color=color, s=28)

    label_offsets = {
        "near_grasp": (8, 14),
        "far_grasp": (-18, 14),
        "mid_grasp": (8, -20),
        "three_quarter_grasp": (-28, -22),
    }
    short_names = {
        "near_grasp": "near",
        "mid_grasp": "mid",
        "three_quarter_grasp": "3/4",
        "far_grasp": "far",
    }
    table_rows = ["grasp      x       y       z       r"]
    for key in ("near_grasp", "mid_grasp", "three_quarter_grasp", "far_grasp"):
        pose = data["poses"].get(key)
        if pose is None:
            continue
        x, y = pose["tcp_xy_m"]
        ax.scatter([x], [y], color="#d62728", marker="*", s=130, zorder=5)
        ax.annotate(
            short_names[key],
            (x, y),
            xytext=label_offsets.get(key, (8, -22)),
            textcoords="offset points",
            fontsize=8.5,
            color="#d62728",
        )
        z = pose["tcp_m"][2]
        r = pose["tcp_radius_m"]
        table_rows.append(
            f"{short_names[key]:4s} {x:+7.3f} {y:+7.3f} {z:+7.3f} {r:7.3f}"
        )
    ax.text(
        0.40,
        0.60,
        "\n".join(table_rows),
        transform=ax.transAxes,
        family="monospace",
        fontsize=8,
        va="top",
        bbox={"boxstyle": "round,pad=0.4", "facecolor": "#fffdf5", "edgecolor": "#d9c98a"},
    )
    ax.text(
        0.02,
        0.02,
        "pre-grasp poses are in workspace_map.json",
        transform=ax.transAxes,
        fontsize=7.5,
        color="#666",
    )

    j1 = data["j1"]
    ax.text(
        0.98,
        0.02,
        "J1 left/right boundaries (contact): "
        f"{j1['reverse_contact_deg']:.3f}° / +{j1['forward_contact_deg']:.3f}°\n"
        f"safe caps: {j1['reverse_safe_deg']:.3f}° / +{j1['forward_safe_deg']:.3f}°\n"
        f"span: {j1['span_deg']:.3f}°  largest arc: "
        f"{data['arcs'][data['largest_arc']]['arc_length_m']:.3f} m",
        transform=ax.transAxes,
        ha="right",
        va="bottom",
        fontsize=8.5,
        bbox={"boxstyle": "round,pad=0.4", "facecolor": "#f7f7f7", "edgecolor": "#bbb"},
    )

    largest = data["arcs"][data["largest_arc"]]
    ax.set_title(
        "NERO verified workspace map — largest arc: "
        f"{data['largest_arc']} ({largest['arc_length_m']:.2f} m, "
        f"{largest['span_deg']:.1f}°)"
    )
    ax.set_xlabel("base X (m)")
    ax.set_ylabel("base Y (m)")
    ax.legend(loc="upper right", fontsize=8)
    ax.set_xlim(-0.75, 0.75)
    ax.set_ylim(-0.75, 0.75)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)
    return True


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--json", default=str(DEFAULT_JSON))
    ap.add_argument("--png", default=str(DEFAULT_PNG))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)

    data = build_map()
    json_path = Path(args.json)
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"workspace map JSON: {json_path}")
    for key, arc in data["arcs"].items():
        print(
            f"  {key}: r={arc['radius_m']:.3f} m z={arc['z_m']:.3f} m "
            f"span={arc['span_deg']:.1f} deg arc={arc['arc_length_m']:.3f} m"
        )
    near = data["poses"]["near_grasp"]["tcp_m"]
    far = data["poses"]["far_grasp"]["tcp_m"]
    print(f"  near grasp TCP: ({near[0]:.3f}, {near[1]:.3f}, {near[2]:.3f})")
    print(f"  far grasp TCP:  ({far[0]:.3f}, {far[1]:.3f}, {far[2]:.3f})")
    print(f"  largest arc: {data['largest_arc']}")
    if not args.no_plot:
        png_path = Path(args.png)
        if plot_map(data, png_path):
            print(f"workspace map PNG:  {png_path}")
        else:
            print("matplotlib unavailable; PNG skipped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
