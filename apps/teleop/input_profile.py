#!/usr/bin/env python3
"""Highest-priority runtime profile for the Piper gamepad input path.

The source carries sane defaults, but the operator's tested input
conditioning lives outside the repository so it survives updates and
re-installs:

  <RA_DATA_DIR>/piper-input-profile.json
  or PIPER_INPUT_PROFILE=<path>

Missing values fall back to the source defaults.  The file never contains a
fixed stick centre: the reader re-learns the resting centre on every open (and
again after the pad settles) so a controller swap or USB re-enumeration cannot
inject a stale offset.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any


def profile_path() -> Path:
    raw = os.environ.get("PIPER_INPUT_PROFILE", "").strip()
    if raw:
        return Path(raw).expanduser()
    from _paths import data_dir

    return data_dir() / "piper-input-profile.json"


def load(path: Path | None = None) -> dict[str, Any]:
    """Read the profile; invalid/missing files deliberately fall back."""
    target = path or profile_path()
    try:
        value = json.loads(target.read_text(encoding="utf-8"))
    except Exception:
        return {}
    return value if isinstance(value, dict) else {}


def section(profile: dict[str, Any], name: str) -> dict[str, Any]:
    value = profile.get(name)
    return value if isinstance(value, dict) else {}


def number(values: dict[str, Any], key: str, default: float) -> float:
    try:
        return float(values.get(key, default))
    except (TypeError, ValueError):
        return float(default)
