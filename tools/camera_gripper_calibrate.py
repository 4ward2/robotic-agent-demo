"""Camera-to-gripper (eye-in-hand) calibration for the NERO wrist Orbbec.

The wrist camera sees an ArUco target fixed on the table while the arm moves.
``cv2.calibrateHandEye`` solves the constant transform from the camera frame to
the TCP/finger frame.  The result is written to
``calibration/camera_gripper.json`` and can map a detected pixel + depth to the
NERO base frame.

Quick start:
    python tools/camera_gripper_calibrate.py generate-marker
    python tools/camera_gripper_calibrate.py collect --interactive --marker-size-mm 80
    python tools/camera_gripper_calibrate.py solve
    python tools/camera_gripper_calibrate.py check
    python tools/camera_gripper_calibrate.py pixel 320 240 350 --depth-mm

The marker must be printed at 1:1 or displayed at a measured size.  The black
square side is the value passed to ``--marker-size-mm``.
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from robot_agent import config  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = config.data_dir() / "calibration"
CAPTURES_DIR = config.data_dir() / "captures"
CALIB_DIR.mkdir(parents=True, exist_ok=True)

import rig as C  # noqa: E402  shared camera + broker helpers (tools/rig.py)
import workspace_map as W  # noqa: E402

CALIB_PATH = CALIB_DIR / "camera_gripper.json"
SAMPLES_PATH = CALIB_DIR / "camera_gripper_samples.json"
TARGET_DIR = ROOT / "examples" / "calibration"
MARKER_PNG = TARGET_DIR / "aruco_4x4_50_id0_80mm.png"
MARKER_PDF = TARGET_DIR / "aruco_4x4_50_id0_80mm.pdf"
DEFAULT_MARKER_MM = 80.0
MARKER_ID = 0
DICTIONARY_ID = cv2.aruco.DICT_4X4_50
FRAME_W, FRAME_H = 640, 480
# Orbbec DaBai DC1 color intrinsics at 640x480.
K_BASE = np.array(
    [
        [489.935852, 0.0, 318.520721],
        [0.0, 489.935852, 216.277466],
        [0.0, 0.0, 1.0],
    ],
    dtype=float,
)
DIST_BASE = np.zeros((5, 1), dtype=float)


def dictionary() -> Any:
    return cv2.aruco.getPredefinedDictionary(DICTIONARY_ID)


def detector() -> Any:
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary(), params)


def object_points(size_m: float) -> np.ndarray:
    h = float(size_m) / 2.0
    return np.array(
        [[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]],
        dtype=np.float32,
    )


def intrinsics_for(frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    h, w = frame.shape[:2]
    k = K_BASE.copy()
    if w != FRAME_W or h != FRAME_H:
        sx, sy = w / float(FRAME_W), h / float(FRAME_H)
        k[0, 0] *= sx
        k[1, 1] *= sy
        k[0, 2] *= sx
        k[1, 2] *= sy
    return k, DIST_BASE.copy()


def detect_marker(
    frame: np.ndarray,
    marker_size_m: float,
    marker_id: int = MARKER_ID,
) -> dict[str, Any] | None:
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector().detectMarkers(gray)
    if ids is None or len(ids) == 0:
        return None
    flat = [int(v[0]) for v in ids]
    if marker_id not in flat:
        return None
    idx = flat.index(marker_id)
    image_points = corners[idx][0].astype(np.float32)
    k, dist = intrinsics_for(frame)
    objp = object_points(marker_size_m)
    ok, rvec, tvec = cv2.solvePnP(
        objp, image_points, k, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    if not ok:
        ok, rvec, tvec = cv2.solvePnP(
            objp, image_points, k, dist, flags=cv2.SOLVEPNP_ITERATIVE
        )
    if not ok:
        return None
    r, _ = cv2.Rodrigues(rvec)
    t = np.eye(4)
    t[:3, :3] = r
    t[:3, 3] = tvec.reshape(3)
    return {
        "T_cam_marker": t,
        "corners": image_points.reshape(-1, 2).tolist(),
        "marker_id": marker_id,
        "marker_size_m": float(marker_size_m),
    }


def sample_at_current(marker_size_m: float) -> dict[str, Any] | None:
    q = C.current_q()
    if q is None:
        print("no broker q")
        return None
    frame, _depth = C.grab()
    if frame is None:
        print("no camera frame")
        return None
    found = detect_marker(frame, marker_size_m)
    if found is None:
        print("marker not detected in the current view")
        return None
    t_base_tcp = W.fk(q, "finger")
    return {
        "q_deg": [round(float(v), 4) for v in q],
        "T_base_tcp": t_base_tcp.tolist(),
        "T_cam_marker": found["T_cam_marker"].tolist(),
        "corners": found["corners"],
        "marker_id": found["marker_id"],
        "marker_size_m": found["marker_size_m"],
        "created_at": time.time(),
    }


def _read_json(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return {}
    return value if isinstance(value, dict) else {}


def _write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(path)


def load_map_points() -> dict[str, dict[str, Any]]:
    import grasp_map as G
    return G.load_points()


def pose_for_name(name: str, points: dict[str, dict[str, Any]]) -> list[float] | None:
    if name == "home":
        return [float(v) for v in C.RESTORE_POSE]
    if name.endswith("_pre"):
        rec = points.get(name[: -len("_pre")])
        if rec is None or not rec.get("pre_q_deg"):
            return None
        return [float(v) for v in rec["pre_q_deg"]]
    rec = points.get(name)
    if rec is None:
        return None
    return [float(v) for v in (rec.get("pre_q_deg") or rec.get("q_deg") or [])] or None


def collect_poses(
    names: list[str],
    marker_size_m: float,
    *,
    speed: int,
    settle: float,
    timeout: float,
) -> list[dict[str, Any]]:
    points = load_map_points()
    samples: list[dict[str, Any]] = []
    for name in names:
        target = pose_for_name(name, points)
        if not target:
            print(f"skip {name}: no pose")
            continue
        print(f"pose {name}: q={[round(v,1) for v in target]}")
        ok, error = C.move_pose_stepped(
            target, speed=speed, timeout=timeout, preserve_j1=False
        )
        print(f"  move: {ok} {error or ''}")
        if not ok:
            continue
        time.sleep(max(0.2, settle))
        sample = sample_at_current(marker_size_m)
        if sample is None:
            print(f"  {name}: no marker; skipped")
            continue
        sample["pose_name"] = name
        samples.append(sample)
        print(f"  {name}: marker captured")
    return samples


def collect_interactive(
    marker_size_m: float,
    samples: int,
) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    print(
        "Interactive hand-eye capture. Keep the marker fixed on the table and "
        "move the arm to varied poses with the marker visible."
    )
    while len(out) < max(1, samples):
        text = input(
            f"[{len(out)}/{samples}] Move to a new pose, Enter to capture, q to finish: "
        ).strip().lower()
        if text == "q":
            break
        sample = sample_at_current(marker_size_m)
        if sample is None:
            continue
        sample["pose_name"] = f"manual_{len(out)+1}"
        out.append(sample)
        print(f"captured {len(out)}")
    return out


def rotation_angle_deg(r_a: np.ndarray, r_b: np.ndarray) -> float:
    r = r_a @ r_b.T
    value = (float(np.trace(r)) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, value))))


def solve_samples(samples: list[dict[str, Any]]) -> dict[str, Any]:
    if len(samples) < 4:
        raise SystemExit("need at least 4 samples for a stable hand-eye solve")
    r_g2b, t_g2b, r_t2c, t_t2c = [], [], [], []
    for sample in samples:
        t_base = np.asarray(sample["T_base_tcp"], dtype=float)
        t_cam = np.asarray(sample["T_cam_marker"], dtype=float)
        r_g2b.append(t_base[:3, :3])
        t_g2b.append(t_base[:3, 3].reshape(3, 1))
        r_t2c.append(t_cam[:3, :3])
        t_t2c.append(t_cam[:3, 3].reshape(3, 1))
    methods = [
        ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
        ("PARK", cv2.CALIB_HAND_EYE_PARK),
        ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ("ANDREFF", cv2.CALIB_HAND_EYE_ANDREFF),
        ("DANIILIDIS", cv2.CALIB_HAND_EYE_DANIILIDIS),
    ]
    best: dict[str, Any] | None = None
    for label, method in methods:
        try:
            r_c2g, t_c2g = cv2.calibrateHandEye(
                r_g2b, t_g2b, r_t2c, t_t2c, method=method
            )
        except Exception as exc:  # noqa: BLE001
            print(f"{label}: failed ({type(exc).__name__}: {exc})")
            continue
        t_cam_tcp = np.eye(4)
        t_cam_tcp[:3, :3] = r_c2g
        t_cam_tcp[:3, 3] = t_c2g.reshape(3)
        # Marker base poses should be identical for all samples.
        marker_base = []
        for sample in samples:
            t_base = np.asarray(sample["T_base_tcp"], dtype=float)
            t_cam = np.asarray(sample["T_cam_marker"], dtype=float)
            marker_base.append(t_base @ t_cam_tcp @ t_cam)
        translations = np.array([m[:3, 3] for m in marker_base])
        mean_t = translations.mean(axis=0)
        trans_std = float(np.sqrt(np.mean(np.sum((translations - mean_t) ** 2, axis=1))) * 1000.0)
        rotations = [m[:3, :3] for m in marker_base]
        # SVD mean rotation
        u, _s, vt = np.linalg.svd(sum(rotations))
        mean_r = u @ vt
        rot_std = float(
            np.mean([rotation_angle_deg(r, mean_r) for r in rotations])
        )
        result = {
            "method": label,
            "T_cam_tcp": t_cam_tcp,
            "mean_marker_base": np.eye(4),
            "translation_std_mm": trans_std,
            "rotation_std_deg": rot_std,
            "marker_base": marker_base,
        }
        result["mean_marker_base"][:3, :3] = mean_r
        result["mean_marker_base"][:3, 3] = mean_t
        print(
            f"{label}: residual {trans_std:.1f} mm / {rot_std:.2f} deg "
            f"({len(samples)} samples)"
        )
        if best is None or (trans_std, rot_std) < (
            best["translation_std_mm"],
            best["rotation_std_deg"],
        ):
            best = result
    if best is None:
        raise SystemExit("all hand-eye methods failed")
    return best


def camera_tool_axis_deg(t_cam_tcp: np.ndarray, samples: list[dict[str, Any]]) -> float:
    """Angle between camera +Z and the tool +Z expressed in the TCP frame."""
    if not samples:
        return 0.0
    q = samples[0]["q_deg"]
    t_base_tcp = W.fk(q, "finger")
    t_base_grip = W.fk(q, "gripper_base")
    r_base_tcp = t_base_tcp[:3, :3]
    tool_base = t_base_grip[:3, 2]
    tool_tcp = r_base_tcp.T @ tool_base
    camera_z_tcp = t_cam_tcp[:3, :3][:, 2]
    value = float(np.dot(camera_z_tcp, tool_tcp))
    return math.degrees(math.acos(max(-1.0, min(1.0, value))))


def save_calibration(
    best: dict[str, Any],
    samples: list[dict[str, Any]],
    marker_size_m: float,
) -> dict[str, Any]:
    t_cam_tcp = np.asarray(best["T_cam_tcp"], dtype=float)
    t_tcp_cam = np.linalg.inv(t_cam_tcp)
    axis_deg = camera_tool_axis_deg(t_cam_tcp, samples)
    payload = {
        "version": 1,
        "kind": "nero_camera_gripper",
        "camera_frame": "orbbec_color",
        "gripper_frame": "tcp_finger",
        "T_cam_tcp": t_cam_tcp.tolist(),
        "T_tcp_cam": t_tcp_cam.tolist(),
        "method": best["method"],
        "sample_count": len(samples),
        "translation_std_mm": round(best["translation_std_mm"], 2),
        "rotation_std_deg": round(best["rotation_std_deg"], 2),
        "camera_axis_vs_tool_axis_deg": round(axis_deg, 2),
        "marker_size_m": round(marker_size_m, 5),
        "intrinsics": {
            "fx": float(K_BASE[0, 0]),
            "fy": float(K_BASE[1, 1]),
            "cx": float(K_BASE[0, 2]),
            "cy": float(K_BASE[1, 2]),
            "width": FRAME_W,
            "height": FRAME_H,
        },
        "mean_marker_base": np.asarray(best["mean_marker_base"]).tolist(),
        "created_at": time.time(),
    }
    _write_json(CALIB_PATH, payload)
    return payload


def load_calibration() -> dict[str, Any]:
    data = _read_json(CALIB_PATH)
    if not data or "T_cam_tcp" not in data:
        raise SystemExit(
            f"camera-gripper calibration not found: {CALIB_PATH}; "
            "run collect + solve first"
        )
    return data


def map_pixel(
    u: float,
    v: float,
    z_m: float,
    q_deg: list[float] | None = None,
    calib: dict[str, Any] | None = None,
) -> dict[str, Any]:
    calib = calib or load_calibration()
    q = q_deg or C.current_q()
    if q is None:
        raise SystemExit("no broker q and no --q")
    k = np.asarray(calib["intrinsics"], dtype=float) if isinstance(calib.get("intrinsics"), list) else None
    if k is None:
        intr = calib["intrinsics"]
        k = np.array(
            [
                [intr["fx"], 0, intr["cx"]],
                [0, intr["fy"], intr["cy"]],
                [0, 0, 1],
            ],
            dtype=float,
        )
    fx, fy = float(k[0, 0]), float(k[1, 1])
    cx, cy = float(k[0, 2]), float(k[1, 2])
    p_cam = np.array(
        [(float(u) - cx) * float(z_m) / fx, (float(v) - cy) * float(z_m) / fy, float(z_m)]
    )
    t_cam_tcp = np.asarray(calib["T_cam_tcp"], dtype=float)
    p_tcp = t_cam_tcp[:3, :3] @ p_cam + t_cam_tcp[:3, 3]
    t_base_tcp = W.fk(q, "finger")
    p_base = t_base_tcp[:3, :3] @ p_tcp + t_base_tcp[:3, 3]
    return {
        "u": float(u),
        "v": float(v),
        "depth_m": float(z_m),
        "p_cam_m": [round(float(x), 5) for x in p_cam],
        "p_tcp_m": [round(float(x), 5) for x in p_tcp],
        "p_base_m": [round(float(x), 5) for x in p_base],
        "q_deg": [round(float(x), 3) for x in q],
        "camera_axis_vs_tool_axis_deg": calib.get("camera_axis_vs_tool_axis_deg"),
    }


def generate_marker(size_mm: float = DEFAULT_MARKER_MM) -> None:
    TARGET_DIR.mkdir(parents=True, exist_ok=True)
    marker = cv2.aruco.generateImageMarker(
        dictionary(), MARKER_ID, 600
    )
    # Outer white quiet zone.
    border = 120
    page = cv2.copyMakeBorder(
        marker, border, border, border, border, cv2.BORDER_CONSTANT, value=255
    )
    cv2.imwrite(str(MARKER_PNG), page)
    # Black square bounds in the generated marker (for exact scaling).
    ys, xs = np.where(marker < 128)
    if len(xs) == 0:
        raise SystemExit("generated marker has no black pixels")
    black_px = max(int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1))
    total_mm = float(size_mm) * page.shape[1] / float(black_px)
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig = plt.figure(figsize=(210.0 / 25.4, 297.0 / 25.4))
        ax = fig.add_axes([0, 0, 1, 1])
        ax.set_xlim(0, 210)
        ax.set_ylim(0, 297)
        ax.set_aspect("equal")
        ax.axis("off")
        x0 = (210.0 - total_mm) / 2.0
        y0 = 170.0
        ax.imshow(
            page,
            cmap="gray",
            vmin=0,
            vmax=255,
            extent=[x0, x0 + total_mm, y0, y0 + total_mm],
            origin="upper",
        )
        ax.plot([x0, x0 + size_mm], [y0 - 8, y0 - 8], color="black", linewidth=1.2)
        ax.text(
            x0,
            y0 - 13,
            f"black square = {size_mm:.0f} mm; measure it and pass "
            f"--marker-size-mm",
            fontsize=7,
            ha="left",
            va="top",
        )
        ax.text(
            105,
            285,
            "NERO hand-eye target — print at 100% (A4)",
            fontsize=11,
            ha="center",
            va="center",
        )
        fig.savefig(MARKER_PDF, format="pdf")
        plt.close(fig)
    except Exception as exc:  # noqa: BLE001
        print(f"PDF generation skipped: {type(exc).__name__}: {exc}")
    print(f"marker PNG: {MARKER_PNG}")
    if MARKER_PDF.is_file():
        print(f"marker PDF: {MARKER_PDF}")
    print(
        f"black square is {size_mm:.1f} mm on the PDF; if you print/display it "
        "at another size, measure the black square and pass that value."
    )


def cmd_check(calib: dict[str, Any]) -> int:
    print(f"calibration: {CALIB_PATH}")
    print(f"method={calib.get('method')} samples={calib.get('sample_count')}")
    print(
        f"residual: {calib.get('translation_std_mm')} mm / "
        f"{calib.get('rotation_std_deg')} deg"
    )
    print(
        "camera +Z vs tool +Z: "
        f"{calib.get('camera_axis_vs_tool_axis_deg')} deg"
    )
    print("T_cam_tcp:")
    print(np.round(np.asarray(calib["T_cam_tcp"], dtype=float), 5))
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "command",
        choices=["generate-marker", "collect", "solve", "check", "pixel"],
    )
    ap.add_argument("u", nargs="?", type=float, help="pixel: u")
    ap.add_argument("v", nargs="?", type=float, help="pixel: v")
    ap.add_argument("depth", nargs="?", type=float, help="pixel: depth (m or mm)")
    ap.add_argument("--depth-mm", action="store_true", help="pixel: depth is mm")
    ap.add_argument("--marker-size-mm", type=float, default=DEFAULT_MARKER_MM)
    ap.add_argument("--samples", type=int, default=8)
    ap.add_argument(
        "--poses",
        default="home,near_pre,mid_pre,three_quarter_pre,far_pre",
        help="collect: comma-separated semantic pre-grasp names",
    )
    ap.add_argument("--interactive", action="store_true")
    ap.add_argument("--speed", type=int, default=6)
    ap.add_argument("--settle", type=float, default=0.5)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--q", default="", help="pixel: 7 comma-separated degrees")
    args = ap.parse_args(argv)

    if args.command == "generate-marker":
        generate_marker(args.marker_size_mm)
        return 0
    if args.command == "check":
        return cmd_check(load_calibration())
    if args.command == "pixel":
        if args.u is None or args.v is None or args.depth is None:
            print("ABORT: pixel needs u v depth")
            return 1
        z_m = args.depth / 1000.0 if args.depth_mm else args.depth
        q = None
        if args.q:
            values = [float(v) for v in args.q.split(",")]
            if len(values) != 7:
                print("ABORT: --q needs 7 comma-separated degrees")
                return 1
            q = values
        print(json.dumps(map_pixel(args.u, args.v, z_m, q), ensure_ascii=False, indent=2))
        return 0

    marker_size_m = float(args.marker_size_mm) / 1000.0
    existing = _read_json(SAMPLES_PATH)
    samples: list[dict[str, Any]] = list(existing.get("samples") or [])
    if args.command == "collect":
        if args.interactive:
            new = collect_interactive(marker_size_m, args.samples)
        else:
            names = [name.strip() for name in args.poses.split(",") if name.strip()]
            new = collect_poses(
                names,
                marker_size_m,
                speed=args.speed,
                settle=args.settle,
                timeout=args.timeout,
            )
        samples.extend(new)
        _write_json(
            SAMPLES_PATH,
            {
                "version": 1,
                "kind": "nero_camera_gripper_samples",
                "marker_id": MARKER_ID,
                "marker_size_m": marker_size_m,
                "samples": samples,
                "updated_at": time.time(),
            },
        )
        print(f"samples: {len(samples)} -> {SAMPLES_PATH}")
        return 0
    if args.command == "solve":
        if not samples:
            print(f"ABORT: no samples in {SAMPLES_PATH}")
            return 1
        best = solve_samples(samples)
        payload = save_calibration(best, samples, marker_size_m)
        print(f"calibration: {CALIB_PATH}")
        print(
            f"residual: {payload['translation_std_mm']} mm / "
            f"{payload['rotation_std_deg']} deg; "
            f"camera/tool axis {payload['camera_axis_vs_tool_axis_deg']} deg"
        )
        return 0
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
