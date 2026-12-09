"""Block programs for the workbench Scratch editor.

Two sources, one namespace:

* ``examples/blocks/*.json`` (shipped, read-only, ``*-scene.json`` files are
  scenes and never listed as programs);
* ``$RA_DATA_DIR/programs/*.json`` (saved from the editor, overwrite examples
  with the same name).

A user file keeps the program and the Blockly workspace side by side::

    {"format": "robot-agent-program/1",
     "name": "pick-once",
     "program": {"version": 1, "blocks": [...]},
     "workspace": {...Blockly serialization...} | null,
     "updated": 1765000000.0}

Files written by an older editor (a bare block program) still load.
"""

from __future__ import annotations

import json
import os
import re
import tempfile
import time
from pathlib import Path
from typing import Any

from robot_agent import config

FORMAT = "robot-agent-program/1"
NAME_PATTERN = re.compile(r"^[\w\-]{1,64}$")
MAX_PROGRAM_BYTES = 512 * 1024
REPO = Path(__file__).resolve().parents[2]
EXAMPLES = REPO / "examples" / "blocks"


def check_name(name: Any) -> str:
    """Validate a program name (``^[\\w-]{1,64}$``); returns it unchanged."""
    name = str(name or "").strip()
    if not NAME_PATTERN.fullmatch(name):
        raise ValueError("program name must be 1-64 characters of letters, digits, '_' or '-'")
    return name


def user_dir() -> Path:
    return config.data_dir() / "programs"


def _example_files() -> list[Path]:
    if not EXAMPLES.is_dir():
        return []
    return [p for p in sorted(EXAMPLES.glob("*.json")) if not p.stem.endswith("-scene")]


def _read_json(path: Path) -> Any:
    if path.stat().st_size > MAX_PROGRAM_BYTES:
        raise ValueError(f"program file is larger than {MAX_PROGRAM_BYTES} bytes")
    return json.loads(path.read_text(encoding="utf-8-sig"))


def _from_file(path: Path, name: str, source: str) -> dict[str, Any]:
    raw = _read_json(path)
    if isinstance(raw, dict) and isinstance(raw.get("program"), dict):
        program = raw["program"]
        workspace = raw.get("workspace")
    else:
        program, workspace = raw, None
    return {
        "name": name,
        "source": source,
        "program": program,
        "workspace": workspace if isinstance(workspace, dict) else None,
        "updated": round(path.stat().st_mtime, 3),
    }


def list_programs() -> list[dict[str, Any]]:
    """Example and user programs, user versions winning on a name collision."""
    found: dict[str, dict[str, Any]] = {}
    for path in _example_files():
        try:
            entry = _from_file(path, path.stem, "example")
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            found[path.stem] = {"name": path.stem, "source": "example", "updated": None,
                                "error": str(exc)}
            continue
        found[path.stem] = {"name": path.stem, "source": "example", "updated": entry["updated"]}
        scene = EXAMPLES / f"{path.stem}-scene.json"
        found[path.stem]["has_scene"] = scene.is_file()
    folder = user_dir()
    if folder.is_dir():
        for path in sorted(folder.glob("*.json")):
            if path.stem.endswith(".tmp"):
                continue
            try:
                entry = _from_file(path, path.stem, "user")
            except (OSError, ValueError, json.JSONDecodeError) as exc:
                found[path.stem] = {"name": path.stem, "source": "user", "updated": None,
                                    "error": str(exc)}
                continue
            found[path.stem] = {"name": path.stem, "source": "user", "updated": entry["updated"]}
    return sorted(found.values(), key=lambda item: (item["source"] != "example", item["name"]))


def load_program(name: Any) -> dict[str, Any]:
    """One program by name (user file first); ``KeyError`` when unknown."""
    name = check_name(name)
    candidate = user_dir() / f"{name}.json"
    if candidate.is_file():
        return _from_file(candidate, name, "user")
    example = EXAMPLES / f"{name}.json"
    if example.is_file() and not name.endswith("-scene"):
        return _from_file(example, name, "example")
    raise KeyError(f"program {name!r} does not exist")


def scene_for(name: Any) -> dict[str, Any] | None:
    """The example scene that belongs to a program, if there is one."""
    name = check_name(name)
    for folder in (user_dir(), EXAMPLES):
        scene = folder / f"{name}-scene.json"
        if scene.is_file():
            try:
                data = _read_json(scene)
            except (OSError, ValueError, json.JSONDecodeError):
                return None
            return data if isinstance(data, dict) else None
    return None


def validate_program(program: Any) -> None:
    """Reject anything the block executor would refuse before saving it."""
    from robot_agent.agent import blocks

    if not isinstance(program, dict):
        raise ValueError("program must be a JSON object")
    blocks.validate(program)


def save_program(name: Any, program: Any, workspace: Any = None) -> dict[str, Any]:
    """Validate and write ``$RA_DATA_DIR/programs/<name>.json`` atomically."""
    name = check_name(name)
    validate_program(program)
    if workspace is not None and not isinstance(workspace, dict):
        raise ValueError("workspace must be a Blockly serialization object or null")
    folder = user_dir()
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{name}.json"
    payload = {
        "format": FORMAT,
        "name": name,
        "program": program,
        "workspace": workspace,
        "updated": round(time.time(), 3),
    }
    body = json.dumps(payload, ensure_ascii=False, indent=2) + "\n"
    if len(body.encode("utf-8")) > MAX_PROGRAM_BYTES:
        raise ValueError(f"saved program would be larger than {MAX_PROGRAM_BYTES} bytes")
    handle = tempfile.NamedTemporaryFile("w", encoding="utf-8", suffix=".tmp",
                                         dir=folder, delete=False)
    try:
        with handle:
            handle.write(body)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(handle.name, path)
    except BaseException:
        try:
            os.unlink(handle.name)
        except OSError:
            pass
        raise
    return load_program(name)
