"""Per-controller raw rest baseline for NERO gamepad auto-start.

A Switch Pro can rest at a stable non-zero stick value (observed -0.29 on
right_y).  The safe answer is not a wider absolute deadzone; it is to learn
the *raw* rest for this controller, then require the pad to still be at that
same rest before auto-start.

This module is deliberately dependency-free so both the isolated SDL probe and
the teleop child use the exact same schema and comparison.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any, Iterable

STICK_AXES = ("left_x", "left_y", "right_x", "right_y")
TRIGGER_AXES = ("zl", "zr")
STABILITY_TOL = 0.04
# The bench Switch Pro's left stick drifts by ~0.13-0.20 while still stable.
# Keep the raw-rail runaway guard as the hard stop, but allow a wider startup
# match so a drifted-but-still pad can start with the heavier left deadzone.
MATCH_TOL = float(os.environ.get("NERO_REST_MATCH_TOL", "0.20"))
TRIGGER_MATCH_TOL = 0.12
TRIGGER_STABILITY_TOL = 0.06
STICK_RAIL = float(os.environ.get("NERO_STICK_RAIL", "0.88"))


def _data_dir() -> Path:
    from _paths import data_dir

    return data_dir()


def rest_path() -> Path:
    raw = os.environ.get("ARM_GAMEPAD_REST", "").strip()
    return Path(raw).expanduser() if raw else _data_dir() / "gamepad-rest.json"


def controller_key(name: str | None, guid: str | None = None) -> str:
    key = str(guid or "").strip() or str(name or "").strip()
    return key or "unknown-controller"


def _read(path: Path) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return {"version": 1, "controllers": {}}
    if not isinstance(value, dict):
        return {"version": 1, "controllers": {}}
    controllers = value.get("controllers")
    if not isinstance(controllers, dict):
        value["controllers"] = {}
    value.setdefault("version", 1)
    return value


def load_baselines(path: str | Path | None = None) -> dict[str, Any]:
    return _read(Path(path) if path else rest_path())


def get_baseline(
    name: str | None,
    guid: str | None = None,
    path: str | Path | None = None,
) -> dict[str, Any] | None:
    data = load_baselines(path)
    controllers = data.get("controllers") or {}
    for key in (str(guid or "").strip(), str(name or "").strip()):
        if key and isinstance(controllers.get(key), dict):
            row = dict(controllers[key])
            row["key"] = key
            return row
    return None


def _write(path: Path, payload: dict[str, Any]) -> bool:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        os.replace(tmp, path)
        return True
    except Exception:
        return False


def save_baseline(
    *,
    name: str,
    guid: str | None,
    centers: dict[str, float],
    triggers: dict[str, float] | None = None,
    spread: dict[str, float] | None = None,
    samples: int = 0,
    source: str = "manual",
    path: str | Path | None = None,
) -> dict[str, Any] | None:
    target = Path(path) if path else rest_path()
    data = load_baselines(target)
    key = controller_key(name, guid)
    row = {
        "name": str(name),
        "guid": str(guid or ""),
        "centers": {axis: float(value) for axis, value in centers.items()},
        "triggers": {
            axis: float(value) for axis, value in (triggers or {}).items()
        },
        "spread": {axis: float(value) for axis, value in (spread or {}).items()},
        "samples": int(samples),
        "source": str(source),
        "learned_at": time.time(),
    }
    data.setdefault("controllers", {})[key] = row
    if str(guid or "").strip() and str(name or "").strip():
        # Keep the name alias current for pads whose GUID changes across
        # reconnect modes.  GUID lookup still wins when both exist.
        data["controllers"][str(name)] = dict(row)
    if not _write(target, data):
        return None
    result = dict(row)
    result["key"] = key
    return result


def compare_centers(
    observed: dict[str, Any] | None,
    expected: dict[str, Any] | None,
    *,
    axes: Iterable[str] = STICK_AXES,
) -> dict[str, Any]:
    """Return max absolute delta and per-axis deltas; missing data is infinite."""
    observed = observed or {}
    expected = expected or {}
    deltas: dict[str, float] = {}
    missing: list[str] = []
    for axis in axes:
        try:
            value = float(observed[axis])
            target = float(expected[axis])
        except (KeyError, TypeError, ValueError):
            missing.append(axis)
            continue
        deltas[axis] = abs(value - target)
    if missing:
        return {
            "ok": False,
            "max_delta": float("inf"),
            "deltas": deltas,
            "missing": missing,
        }
    return {
        "ok": True,
        "max_delta": max(deltas.values()) if deltas else 0.0,
        "deltas": deltas,
        "missing": [],
    }


def evaluate_rest(
    *,
    centers: dict[str, Any] | None,
    triggers: dict[str, Any] | None,
    spread: dict[str, Any] | None,
    buttons: Iterable[str] | None,
    baseline: dict[str, Any] | None,
    stability_tol: float = STABILITY_TOL,
    match_tol: float = MATCH_TOL,
    trigger_match_tol: float = TRIGGER_MATCH_TOL,
    trigger_stability_tol: float = TRIGGER_STABILITY_TOL,
) -> dict[str, Any]:
    """Decide whether the pad is at the learned rest, not at absolute zero.

    Returns ``neutral`` plus a human-readable ``reason`` and the measured
    deltas.  No baseline is an explicit calibration-required result.
    """
    centers = centers or {}
    triggers = triggers or {}
    spread = spread or {}
    buttons = [str(item) for item in (buttons or []) if item]
    stable = all(
        float(spread.get(axis, 0.0)) <= stability_tol for axis in STICK_AXES
    )
    trigger_stable = all(
        float(spread.get(axis, 0.0)) <= trigger_stability_tol
        for axis in triggers
    )
    if buttons:
        return {
            "neutral": False,
            "reason": "buttons held during rest check: " + ",".join(buttons),
            "stable": stable and trigger_stable,
            "max_delta": None,
            "deltas": {},
        }
    railed = [
        f"{axis}={float(value):+.3f}"
        for axis, value in centers.items()
        if abs(float(value)) >= STICK_RAIL
    ]
    if railed:
        return {
            "neutral": False,
            "reason": "stick at rail during rest check: " + ",".join(railed),
            "stable": stable and trigger_stable,
            "max_delta": None,
            "deltas": {},
        }
    if not (stable and trigger_stable):
        worst = max(
            [float(spread.get(axis, 0.0)) for axis in STICK_AXES]
            + [float(spread.get(axis, 0.0)) for axis in triggers]
            or [0.0]
        )
        return {
            "neutral": False,
            "reason": f"stick/trigger not stable during probe (max deviation {worst:.3f})",
            "stable": False,
            "max_delta": None,
            "deltas": {},
        }
    if not isinstance(baseline, dict) or not baseline.get("centers"):
        return {
            "neutral": False,
            "reason": "rest calibration required (no learned baseline for this controller)",
            "stable": True,
            "max_delta": None,
            "deltas": {},
        }
    stick_cmp = compare_centers(centers, baseline.get("centers"))
    if not stick_cmp["ok"]:
        return {
            "neutral": False,
            "reason": "baseline missing stick axes: " + ",".join(stick_cmp["missing"]),
            "stable": True,
            "max_delta": None,
            "deltas": {},
        }
    if float(stick_cmp["max_delta"]) > match_tol:
        return {
            "neutral": False,
            "reason": (
                "sticks differ from learned rest by "
                f"{stick_cmp['max_delta']:.3f} (limit {match_tol:.3f})"
            ),
            "stable": True,
            "max_delta": float(stick_cmp["max_delta"]),
            "deltas": stick_cmp["deltas"],
        }
    base_triggers = baseline.get("triggers") or {}
    trigger_cmp = compare_centers(triggers, base_triggers, axes=TRIGGER_AXES)
    if base_triggers and trigger_cmp["ok"] and float(trigger_cmp["max_delta"]) > trigger_match_tol:
        return {
            "neutral": False,
            "reason": (
                "triggers differ from learned rest by "
                f"{trigger_cmp['max_delta']:.3f} (limit {trigger_match_tol:.3f})"
            ),
            "stable": True,
            "max_delta": float(trigger_cmp["max_delta"]),
            "deltas": trigger_cmp["deltas"],
        }
    return {
        "neutral": True,
        "reason": None,
        "stable": True,
        "max_delta": float(stick_cmp["max_delta"]),
        "deltas": stick_cmp["deltas"],
        "trigger_max_delta": (
            float(trigger_cmp["max_delta"]) if trigger_cmp["ok"] else None
        ),
    }


def evaluate_calibration(
    *,
    centers: dict[str, Any] | None,
    spread: dict[str, Any] | None,
    buttons: Iterable[str] | None,
    prior: dict[str, Any] | None,
    force: bool = False,
    stability_tol: float = STABILITY_TOL,
    match_tol: float = MATCH_TOL,
) -> dict[str, Any]:
    """Validate a manual learn-rest sample before writing it."""
    buttons = [str(item) for item in (buttons or []) if item]
    if buttons:
        return {
            "ok": False,
            "reason": "release buttons before calibration: " + ",".join(buttons),
        }
    spread = spread or {}
    worst = max([float(spread.get(axis, 0.0)) for axis in STICK_AXES] or [0.0])
    if worst > stability_tol:
        return {
            "ok": False,
            "reason": f"sticks are not still during calibration (deviation {worst:.3f})",
        }
    railed = [
        f"{axis}={float(value):+.3f}"
        for axis, value in (centers or {}).items()
        if abs(float(value)) >= STICK_RAIL
    ]
    if railed:
        return {
            "ok": False,
            "reason": "cannot learn a rail as rest: " + ",".join(railed),
        }
    if isinstance(prior, dict) and prior.get("centers") and not force:
        cmp = compare_centers(centers, prior.get("centers"))
        if cmp["ok"] and float(cmp["max_delta"]) > match_tol:
            return {
                "ok": False,
                "reason": (
                    "current rest differs from the saved baseline by "
                    f"{cmp['max_delta']:.3f}; if the pad really changed, pass "
                    "force=true after confirming the sticks are untouched"
                ),
            }
    return {"ok": True, "reason": None, "max_deviation": worst}
