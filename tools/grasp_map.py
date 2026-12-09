"""Semantic, data-driven NERO grasp-map resolver.

All verified poses, fractions and arcs live in
``calibration/workspace_map.json``.  Extra operator points can be added in
``calibration/grasp_points_user.json``; neither requires editing this module.

Commands:
    grasp.cmd list
    grasp.cmd resolve 3/4
    grasp.cmd resolve 0.75
    grasp.cmd resolve -0.50,0.01,-0.02
    grasp.cmd move 3/4 --pre --execute
    grasp.cmd probe 3/4 --execute
    grasp.cmd capture my_point --fraction 0.7

The map-constrained inverse mapping resolves a Cartesian x,y,z to the closest
verified joint-path pose (with its FK error), not a free 6-DoF IK.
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
import depth_probe as P  # noqa: E402
import workspace_map as W  # noqa: E402

DEFAULT_MAP = CALIB_DIR / "workspace_map.json"
DEFAULT_USER = CALIB_DIR / "grasp_points_user.json"
J1_MIN_DEG = -67.819
J1_MAX_DEG = 64.273
ALIASES = {
    "near": "near",
    "mid": "mid",
    "middle": "mid",
    "3/4": "three_quarter",
    "three_quarter": "three_quarter",
    "three-quarter": "three_quarter",
    "far": "far",
}


def _read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return {}
    return value if isinstance(value, dict) else {}


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def load_points(
    map_path: Path = DEFAULT_MAP,
    user_path: Path = DEFAULT_USER,
) -> dict[str, dict[str, Any]]:
    """Merge the generated map and the optional user overlay into named poses."""
    data = _read_json(map_path)
    if not data:
        raise SystemExit(f"grasp map not found or empty: {map_path}")
    points: dict[str, dict[str, Any]] = {}
    for key, rec in (data.get("poses") or {}).items():
        if not isinstance(rec, dict) or not key.endswith("_grasp"):
            continue
        base = key[: -len("_grasp")]
        if base not in ("near", "mid", "three_quarter", "far"):
            continue
        points[base] = dict(rec)
    # The generated map stores pre_q_deg on each grasp record; older maps may
    # only have a separate <base>_pregrasp record.
    for base, rec in points.items():
        if "pre_q_deg" not in rec:
            pre = (data.get("poses") or {}).get(f"{base}_pregrasp")
            if isinstance(pre, dict) and pre.get("q_deg"):
                rec["pre_q_deg"] = list(pre["q_deg"])
    user = _read_json(user_path)
    for name, rec in (user.get("poses") or {}).items():
        if isinstance(rec, dict) and rec.get("q_deg"):
            points[str(name)] = dict(rec)
    for name, rec in points.items():
        rec["name"] = name
        if "tcp_m" not in rec and rec.get("q_deg"):
            p = W.tcp([float(v) for v in rec["q_deg"]])
            rec["tcp_m"] = [round(float(v), 4) for v in p]
        if "tool_axis" not in rec and rec.get("q_deg"):
            rec["tool_axis"] = [
                round(float(v), 4) for v in W.tool_axis([float(v) for v in rec["q_deg"]])
            ]
    return points


def _lerp(a: list[float], b: list[float], u: float) -> list[float]:
    return [float(x) + (float(y) - float(x)) * u for x, y in zip(a, b)]


def _path_points(points: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
    ordered = [
        rec
        for rec in points.values()
        if rec.get("path_fraction") is not None and rec.get("q_deg")
    ]
    ordered.sort(key=lambda rec: float(rec["path_fraction"]))
    return ordered


def resolve_fraction(
    t: float,
    points: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    t = max(0.0, min(1.0, float(t)))
    ordered = _path_points(points)
    if not ordered:
        raise SystemExit("no points with path_fraction in the grasp map")
    if t <= float(ordered[0]["path_fraction"]):
        return dict(ordered[0], resolved_from="fraction", requested_fraction=t)
    if t >= float(ordered[-1]["path_fraction"]):
        return dict(ordered[-1], resolved_from="fraction", requested_fraction=t)
    for left, right in zip(ordered, ordered[1:]):
        f0 = float(left["path_fraction"])
        f1 = float(right["path_fraction"])
        if f0 <= t <= f1:
            u = 0.0 if f1 <= f0 else (t - f0) / (f1 - f0)
            q = _lerp(left["q_deg"], right["q_deg"], u)
            pre = (
                _lerp(left["pre_q_deg"], right["pre_q_deg"], u)
                if left.get("pre_q_deg") and right.get("pre_q_deg")
                else list(left.get("pre_q_deg") or right.get("pre_q_deg") or [])
            )
            p = W.tcp(q)
            tool = W.tool_axis(q)
            return {
                "name": f"fraction_{t:.4f}",
                "q_deg": [round(float(v), 3) for v in q],
                "pre_q_deg": [round(float(v), 3) for v in pre] if pre else [],
                "path_fraction": round(t, 4),
                "tcp_m": [round(float(v), 4) for v in p],
                "tool_axis": [round(float(v), 4) for v in tool],
                "resolved_from": "fraction",
                "requested_fraction": t,
            }
    raise SystemExit(f"cannot bracket fraction {t}")


def resolve_span_fraction(
    t: float,
    points: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    """Semantic fraction: 0 = near TCP, 0.5 = Cartesian midpoint, 1 = far TCP."""
    t = max(0.0, min(1.0, float(t)))
    near = points.get("near")
    far = points.get("far")
    if not near or not far or not near.get("tcp_m") or not far.get("tcp_m"):
        raise SystemExit("span fraction needs near and far points with tcp_m")
    a = np.asarray(near["tcp_m"], dtype=float)
    b = np.asarray(far["tcp_m"], dtype=float)
    target = a + (b - a) * t
    rec = resolve_cartesian([float(v) for v in target], points)
    rec["resolved_from"] = "span_fraction"
    rec["requested_fraction"] = t
    rec["span_fraction"] = round(t, 4)
    return rec


def resolve_cartesian(
    target: list[float],
    points: dict[str, dict[str, Any]],
    samples: int = 801,
) -> dict[str, Any]:
    """Polar map-constrained inverse: match radius on the near->far path,
    then rotate J1 to the requested azimuth.

    The request is a base-frame x,y,z.  The near->far joint path fixes the
    radius; J1 sets the azimuth.  The returned q/pre_q already contain that J1,
    so move/probe must use ``--no-preserve-j1`` for a Cartesian target.
    """
    target_arr = np.asarray(target, dtype=float)
    radius_t = float(math.hypot(target_arr[0], target_arr[1]))
    azimuth_t = math.atan2(float(target_arr[1]), float(target_arr[0]))
    best: tuple[float, float, dict[str, Any], float, float] | None = None
    for i in range(samples):
        s = i / float(samples - 1)
        rec = resolve_fraction(s, points)
        p = np.asarray(rec["tcp_m"], dtype=float)
        radius = float(math.hypot(p[0], p[1]))
        err = abs(radius - radius_t)
        if best is None or err < best[0]:
            best = (err, s, rec, radius, math.atan2(float(p[1]), float(p[0])))
    if best is None:
        raise SystemExit("no resolvable path")
    err, s, rec, radius, azimuth_s = best
    j1 = math.degrees(azimuth_t - azimuth_s)
    while j1 > 180.0:
        j1 -= 360.0
    while j1 < -180.0:
        j1 += 360.0
    j1_raw = j1
    j1 = max(J1_MIN_DEG, min(J1_MAX_DEG, j1))
    clamped = abs(j1 - j1_raw) > 1e-6
    q = [float(v) for v in rec["q_deg"]]
    pre = [float(v) for v in rec.get("pre_q_deg") or []]
    if q:
        q[0] = j1
    if pre:
        pre[0] = j1
    # Rotate the map TCP by the applied J1 (positive J1 rotates +azimuth).
    ang = math.radians(j1)
    p = np.asarray(rec["tcp_m"], dtype=float)
    xr = p[0] * math.cos(ang) - p[1] * math.sin(ang)
    yr = p[0] * math.sin(ang) + p[1] * math.cos(ang)
    p_rot = np.array([xr, yr, p[2]])
    out = dict(rec)
    out["q_deg"] = [round(float(v), 3) for v in q]
    out["pre_q_deg"] = [round(float(v), 3) for v in pre] if pre else []
    out["tcp_m"] = [round(float(v), 4) for v in p_rot]
    out["tool_axis"] = (
        [round(float(v), 4) for v in W.tool_axis(q)] if q else []
    )
    out["resolved_from"] = "polar_cartesian"
    out["requested_tcp_m"] = [round(float(v), 4) for v in target_arr]
    out["requested_fraction"] = round(s, 4)
    out["path_fraction"] = round(float(rec.get("path_fraction", s)), 4)
    out["radius_m"] = round(radius, 4)
    out["requested_radius_m"] = round(radius_t, 4)
    out["radius_error_mm"] = round(err * 1000.0, 2)
    out["azimuth_deg"] = round(math.degrees(azimuth_t), 3)
    out["j1_deg"] = round(j1, 3)
    out["j1_requested_deg"] = round(j1_raw, 3)
    out["j1_clamped"] = clamped
    out["error_mm"] = round(
        float(math.hypot(float(p_rot[0]) - target_arr[0], float(p_rot[1]) - target_arr[1]))
        * 1000.0,
        2,
    )
    out["vertical_error_mm"] = round(
        float(target_arr[2] - p_rot[2]) * 1000.0, 2
    )
    return out


def resolve_spec(
    spec: str,
    points: dict[str, dict[str, Any]],
) -> dict[str, Any]:
    text = str(spec).strip()
    alias = ALIASES.get(text.lower())
    if alias is not None and alias in points:
        return dict(points[alias], resolved_from="name")
    if text in points:
        return dict(points[text], resolved_from="name")
    try:
        value = float(text)
        return resolve_span_fraction(value, points)
    except ValueError:
        pass
    parts = [part.strip() for part in text.split(",")]
    if len(parts) == 3:
        try:
            target = [float(part) for part in parts]
        except ValueError as exc:
            raise SystemExit("cartesian target must be x,y,z metres") from exc
        return resolve_cartesian(target, points)
    raise SystemExit(f"unknown grasp point/fraction/cartesian spec: {spec!r}")


def print_resolved(rec: dict[str, Any], as_json: bool = False) -> None:
    if as_json:
        print(json.dumps(rec, ensure_ascii=False, indent=2))
        return
    q = rec.get("q_deg") or []
    pre = rec.get("pre_q_deg") or []
    tcp_m = rec.get("tcp_m") or []
    tool = rec.get("tool_axis") or []
    down = (
        math.degrees(math.acos(max(-1.0, min(1.0, -float(tool[2])))))
        if len(tool) >= 3
        else None
    )
    print(f"point: {rec.get('name')}  from={rec.get('resolved_from')}")
    print(f"  path_fraction: {rec.get('path_fraction')}")
    print(f"  q_deg:  {[round(float(v), 2) for v in q]}")
    print(f"  pre_q:  {[round(float(v), 2) for v in pre]}")
    print(f"  tcp_m:  {[round(float(v), 4) for v in tcp_m]}")
    if down is not None:
        print(f"  tool_down_deg: {down:.2f}")
    if "error_mm" in rec:
        print(f"  cartesian_error_mm: {rec['error_mm']}")
    if "j1_deg" in rec:
        print(
            f"  polar: radius={rec.get('radius_m')} m  az={rec.get('azimuth_deg')} deg  "
            f"J1={rec.get('j1_deg')} deg  radius_err={rec.get('radius_error_mm')} mm"
        )
        if rec.get("j1_clamped"):
            print(
                f"  WARNING: J1 requested {rec.get('j1_requested_deg')} deg, "
                f"clamped to {rec.get('j1_deg')} deg"
            )
        print(
            f"  vertical_error_mm: {rec.get('vertical_error_mm')} "
            f"(vertical probe handles contact)"
        )


def cmd_list(points: dict[str, dict[str, Any]], as_json: bool = False) -> int:
    rows = []
    for name in sorted(points, key=lambda n: (points[n].get("path_fraction") is None, points[n].get("path_fraction", 0.0))):
        rec = points[name]
        rows.append(
            {
                "name": name,
                "path_fraction": rec.get("path_fraction"),
                "tcp_m": rec.get("tcp_m"),
                "has_pre": bool(rec.get("pre_q_deg")),
            }
        )
    if as_json:
        print(json.dumps(rows, ensure_ascii=False, indent=2))
        return 0
    near = points.get("near")
    far = points.get("far")
    span_dir = (
        np.asarray(far["tcp_m"], dtype=float) - np.asarray(near["tcp_m"], dtype=float)
        if near and far and near.get("tcp_m") and far.get("tcp_m")
        else None
    )
    span_den = float(np.dot(span_dir, span_dir)) if span_dir is not None else 0.0

    def span_of(rec: dict[str, Any]) -> str:
        if span_dir is None or span_den <= 1e-12 or not rec.get("tcp_m"):
            return "?"
        u = float(
            np.dot(
                np.asarray(rec["tcp_m"], dtype=float)
                - np.asarray(near["tcp_m"], dtype=float),
                span_dir,
            )
            / span_den
        )
        return f"{max(0.0, min(1.0, u)):.3f}"

    print("NERO semantic grasp map")
    print("name             span    path    tcp_m                        pre")
    for row in rows:
        tcp = row["tcp_m"] or [None, None, None]
        tcp_text = (
            f"({tcp[0]:+.3f},{tcp[1]:+.3f},{tcp[2]:+.3f})"
            if all(isinstance(v, (int, float)) for v in tcp)
            else "?"
        )
        rec = points.get(row["name"], {})
        span = span_of(rec)
        frac = "" if row["path_fraction"] is None else f"{row['path_fraction']:.3f}"
        print(
            f"{row['name']:<16} {span:<7} {frac:<7} {tcp_text:<28} "
            f"{'yes' if row['has_pre'] else 'no'}"
        )
    return 0


def cmd_move(
    points: dict[str, dict[str, Any]],
    spec: str,
    *,
    pre: bool,
    execute: bool,
    speed: int,
    timeout: float,
    preserve_j1: bool = True,
) -> int:
    rec = resolve_spec(spec, points)
    target = rec.get("pre_q_deg") if pre else rec.get("q_deg")
    if not target:
        print(f"ABORT: {spec} has no {'pre_q_deg' if pre else 'q_deg'}")
        return 1
    target = [float(v) for v in target]
    if preserve_j1:
        current = C.current_q()
        if current is None:
            print("ABORT: no broker q for --preserve-j1")
            return 1
        target[0] = float(current[0])
    print_resolved(rec)
    print(f"target={'pre' if pre else 'grasp'} q={[round(float(v),2) for v in target]}")
    if not execute:
        print("DRY RUN: add --execute")
        return 0
    ok, error = C.move_pose_stepped(
        list(target), speed=speed, timeout=timeout, preserve_j1=preserve_j1
    )
    print(f"move: {ok} {error or ''}")
    if not ok:
        q = C.current_q()
        if q is not None:
            C.send_joint_target(q, speed=speed, fast=False)
    return 0 if ok else 1


def cmd_probe(
    points: dict[str, dict[str, Any]],
    spec: str,
    *,
    execute: bool,
    move_to_pre: bool,
    speed: int,
    move_timeout: float,
    rebound_mm: float,
    rebound_speed: int,
    min_depth: float,
    max_black: float,
    min_valid: float,
    stop_at_black: bool,
    depth_poll: float,
    preserve_j1: bool = True,
) -> int:
    rec = resolve_spec(spec, points)
    q = rec.get("q_deg")
    pre = rec.get("pre_q_deg")
    if not q or not pre:
        print(f"ABORT: {spec} needs q_deg and pre_q_deg")
        return 1
    q = [float(v) for v in q]
    pre = [float(v) for v in pre]
    current = C.current_q()
    if preserve_j1:
        if current is None:
            print("ABORT: no broker q for --preserve-j1")
            return 1
        q[0] = float(current[0])
        pre[0] = float(current[0])
        print(
            f"J1 preserved at {current[0]:+.3f} deg; "
            f"effective pre={[round(v, 2) for v in pre]} "
            f"grasp={[round(v, 2) for v in q]}"
        )
    print_resolved(rec)
    if not execute:
        print("DRY RUN: add --execute to move/probe")
        return 0
    if move_to_pre:
        if current is None:
            print("ABORT: no broker q")
            return 1
        if max(abs(a - b) for a, b in zip(current, pre)) > 6.0:
            ok, error = C.move_pose_stepped(
                list(pre), speed=speed, timeout=move_timeout, preserve_j1=preserve_j1
            )
            print(f"move-to-pre: {ok} {error or ''}")
            if not ok:
                return 1
    cfg = P.ProbeConfig(
        pre_pose=[float(v) for v in pre],
        grasp_pose=[float(v) for v in q],
        speed=speed,
        continuous=True,
        blind_after_black=not stop_at_black,
        depth_poll_s=depth_poll,
        rebound_mm=rebound_mm,
        rebound_speed=rebound_speed,
        guard=P.DepthGuardConfig(
            min_depth_mm=min_depth,
            max_center_black_ratio=max_black,
            min_valid_ratio=min_valid,
        ),
    )
    result = P.probe_descent(cfg)
    print(json.dumps(result.as_dict(), ensure_ascii=False, indent=2))
    return 0 if result.ok or result.state in ("depth_stop", "stopped") else 1


def cmd_capture(
    points: dict[str, dict[str, Any]],
    name: str,
    *,
    fraction: float | None,
    pre_q: str,
    user_path: Path,
) -> int:
    current = C.current_q()
    if current is None:
        print("ABORT: no broker q")
        return 1
    rec = {
        "q_deg": [round(float(v), 3) for v in current],
        "tcp_m": [round(float(v), 4) for v in W.tcp(current)],
        "tool_axis": [round(float(v), 4) for v in W.tool_axis(current)],
    }
    if pre_q:
        values = [float(v) for v in pre_q.split(",")]
        if len(values) != 7:
            print("ABORT: --pre-q needs 7 comma-separated degrees")
            return 1
        rec["pre_q_deg"] = [round(float(v), 3) for v in values]
    if fraction is not None:
        rec["path_fraction"] = round(float(fraction), 4)
    else:
        best = min(
            (
                abs(
                    float(np.linalg.norm(np.asarray(rec["tcp_m"]) - np.asarray(p.get("tcp_m"))))
                ),
                p,
            )
            for p in points.values()
            if p.get("tcp_m")
        )
        if best[1].get("path_fraction") is not None:
            rec["path_fraction"] = best[1]["path_fraction"]
    user = _read_json(user_path)
    user.setdefault("version", 1)
    user.setdefault("kind", "nero_grasp_points_user")
    user.setdefault("poses", {})
    user["poses"][name] = rec
    _write_json(user_path, user)
    print(f"captured {name} -> {user_path}")
    print(json.dumps(rec, ensure_ascii=False, indent=2))
    return 0


def cmd_camera_check() -> int:
    import camera_gripper_calibrate as CG
    return CG.cmd_check(CG.load_calibration())


def cmd_pixel(uv_text: str, args: argparse.Namespace) -> int:
    import camera_gripper_calibrate as CG
    parts = [part.strip() for part in uv_text.split(",")]
    if len(parts) != 2:
        print("ABORT: --uv needs u,v")
        return 1
    try:
        u, v = float(parts[0]), float(parts[1])
    except ValueError:
        print("ABORT: --uv must be numeric u,v")
        return 1
    if args.depth_mm is not None:
        depth_m = float(args.depth_mm) / 1000.0
    elif args.depth_m is not None:
        depth_m = float(args.depth_m)
    else:
        print("ABORT: provide --depth-mm or --depth-m")
        return 1
    q = None
    if args.q:
        values = [float(val) for val in args.q.split(",")]
        if len(values) != 7:
            print("ABORT: --q needs 7 comma-separated degrees")
            return 1
        q = values
    calib = CG.load_calibration()
    print(
        json.dumps(
            CG.map_pixel(u, v, depth_m, q, calib),
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "command",
        choices=[
            "list",
            "resolve",
            "move",
            "probe",
            "capture",
            "pixel",
            "camera-check",
        ],
    )
    ap.add_argument("spec", nargs="?", default="", help="name, span fraction 0..1, or x,y,z")
    ap.add_argument(
        "--tcp",
        default="",
        help="resolve: x,y,z metres; use --tcp=-0.50,0.01,-0.02",
    )
    ap.add_argument("--map", default=str(DEFAULT_MAP))
    ap.add_argument("--user", default=str(DEFAULT_USER))
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--pre", action="store_true", help="move: target the pre-grasp")
    ap.add_argument(
        "--preserve-j1",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="keep the current J1 azimuth (default) instead of snapping to J1=0",
    )
    ap.add_argument("--speed", type=int, default=6)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--move-to-pre", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--rebound-mm", type=float, default=15.0)
    ap.add_argument("--rebound-speed", type=int, default=4)
    ap.add_argument("--min-depth", type=float, default=150.0)
    ap.add_argument("--max-black", type=float, default=0.50)
    ap.add_argument("--min-valid", type=float, default=0.20)
    ap.add_argument("--stop-at-black", action="store_true")
    ap.add_argument("--depth-poll", type=float, default=0.10)
    ap.add_argument("--fraction", type=float, default=None, help="capture: path fraction")
    ap.add_argument("--pre-q", default="", help="capture: 7 comma-separated pre-grasp degrees")
    ap.add_argument("--uv", default="", help="pixel: u,v")
    ap.add_argument("--depth-mm", type=float, default=None, help="pixel: depth in mm")
    ap.add_argument("--depth-m", type=float, default=None, help="pixel: depth in m")
    ap.add_argument("--q", default="", help="pixel: 7 comma-separated degrees")
    args = ap.parse_args(argv)

    if args.command == "camera-check":
        return cmd_camera_check()
    if args.command == "pixel":
        return cmd_pixel(args.uv, args)

    if args.tcp:
        args.spec = args.tcp
    points = load_points(Path(args.map), Path(args.user))
    if args.command == "list":
        return cmd_list(points, as_json=args.json)
    if not args.spec:
        print("ABORT: resolve/move/probe needs a name, fraction, or x,y,z")
        return 1
    if args.command == "resolve":
        rec = resolve_spec(args.spec, points)
        print_resolved(rec, as_json=args.json)
        return 0
    if args.command == "move":
        return cmd_move(
            points,
            args.spec,
            pre=args.pre,
            execute=args.execute,
            speed=args.speed,
            timeout=args.timeout,
            preserve_j1=args.preserve_j1,
        )
    if args.command == "probe":
        return cmd_probe(
            points,
            args.spec,
            execute=args.execute,
            move_to_pre=args.move_to_pre,
            speed=args.speed,
            move_timeout=args.timeout,
            rebound_mm=args.rebound_mm,
            rebound_speed=args.rebound_speed,
            min_depth=args.min_depth,
            max_black=args.max_black,
            min_valid=args.min_valid,
            stop_at_black=args.stop_at_black,
            depth_poll=args.depth_poll,
            preserve_j1=args.preserve_j1,
        )
    return cmd_capture(
        points,
        args.spec,
        fraction=args.fraction,
        pre_q=args.pre_q,
        user_path=Path(args.user),
    )


if __name__ == "__main__":
    raise SystemExit(main())
