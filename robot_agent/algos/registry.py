"""Registry of algorithm packages (built-in and user-imported).

Each algorithm is a self-contained package directory named by its id::

    <id>/algo.json    machine-readable description (format robot-agent-algo/1)
    <id>/SKILL.md     operating guide for an LLM, YAML frontmatter name/description
    <id>/icon.svg     line-art glyph (any of png/webp/jpg/svg)

Nothing from a package is injected into the agent's global context; the agent
lists algorithms and loads one SKILL.md on demand.  Nothing is enabled until
the user selects it, exactly like the arm skill registry.
"""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shutil
import stat
import tempfile
import zipfile
from pathlib import Path, PurePosixPath, PureWindowsPath
from typing import Any

from robot_agent import config

FORMAT = "robot-agent-algo/1"
ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9._-]{0,40}$")
ALLOWED_KINDS = frozenset({"vision", "policy", "builtin"})
ALLOWED_RUNTIME = frozenset({"ready", "interface-only"})
MAX_ZIP_FILES = 200
MAX_ZIP_BYTES = 20 * 1024 * 1024
REPO_ROOT = Path(__file__).resolve().parents[2]
ICON_SUFFIXES = ("png", "webp", "jpg", "jpeg", "svg")
ICON_MIME = {
    ".png": "image/png",
    ".webp": "image/webp",
    ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg",
    ".svg": "image/svg+xml",
}


def icon_mime(path: str | Path) -> str:
    return ICON_MIME.get(Path(path).suffix.lower(), "application/octet-stream")


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _module_available(name: str) -> bool:
    """True when ``importlib.util.find_spec`` resolves the module."""
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, AttributeError, ValueError):
        return False


def _parse_frontmatter(text: str) -> dict[str, str] | None:
    """Minimal YAML frontmatter reader: ``key: value`` lines between --- markers."""
    lines = text.splitlines()
    if not lines or lines[0].strip() != "---":
        return None
    meta: dict[str, str] = {}
    for line in lines[1:]:
        if line.strip() == "---":
            return meta
        stripped = line.strip()
        if not stripped:
            continue
        key, sep, value = stripped.partition(":")
        if not sep:
            return None
        meta[key.strip()] = value.strip().strip("'\"")
    return None


def validate_package(pkg_dir: str | Path) -> dict[str, Any]:
    """Validate one package directory; return the parsed ``algo.json``.

    Raises ``ValueError`` with a human-readable message on any problem.
    """
    pkg = Path(pkg_dir)
    algo_path = pkg / "algo.json"
    if not algo_path.is_file():
        raise ValueError("missing algo.json")
    try:
        data = json.loads(algo_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"algo.json is not readable JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("algo.json must contain a JSON object")
    if data.get("format") != FORMAT:
        raise ValueError(
            f"algo.json format must be {FORMAT!r}, got {data.get('format')!r}"
        )
    pkg_id = data.get("id")
    if not isinstance(pkg_id, str) or not ID_PATTERN.fullmatch(pkg_id):
        raise ValueError(
            f"algo.json id must match ^[a-z0-9][a-z0-9._-]{{0,40}}$, got {pkg_id!r}"
        )
    for key in ("name", "vendor", "version", "license"):
        value = data.get(key)
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"algo.json {key} must be a non-empty string")
    kind = data.get("kind")
    if not isinstance(kind, str) or kind not in ALLOWED_KINDS:
        raise ValueError(
            f"algo.json kind must be one of {sorted(ALLOWED_KINDS)}, got {kind!r}"
        )
    runtime = data.get("runtime")
    if not isinstance(runtime, str) or runtime not in ALLOWED_RUNTIME:
        raise ValueError(
            f"algo.json runtime must be one of {sorted(ALLOWED_RUNTIME)}, got {runtime!r}"
        )
    summary = data.get("summary")
    if not isinstance(summary, dict):
        raise ValueError("algo.json summary must be an object with zh and en")
    for lang in ("zh", "en"):
        text = summary.get(lang)
        if not isinstance(text, str) or not text.strip():
            raise ValueError(f"algo.json summary.{lang} must be a non-empty string")
    tags = data.get("tags")
    if not isinstance(tags, list) or not all(
        isinstance(tag, str) and tag.strip() for tag in tags
    ):
        raise ValueError("algo.json tags must be a list of non-empty strings")
    requires = data.get("requires")
    if not isinstance(requires, list) or not all(
        isinstance(name, str) and name.strip() for name in requires
    ):
        raise ValueError("algo.json requires must be a list of python module names")
    weights = data.get("weights")
    if weights is not None:
        if not isinstance(weights, dict):
            raise ValueError("algo.json weights must be null or an object")
        wpath = weights.get("path")
        if not isinstance(wpath, str) or not wpath.strip():
            raise ValueError("algo.json weights.path must be a non-empty string")
        if (
            wpath.startswith(("/", "\\"))
            or Path(wpath).is_absolute()
            or PureWindowsPath(wpath).is_absolute()
            or re.match(r"^[A-Za-z]:", wpath)
            or ".." in PurePosixPath(wpath.replace("\\", "/")).parts
        ):
            raise ValueError(
                f"algo.json weights.path must be relative to the models dir, got {wpath!r}"
            )
        if not _is_number(weights.get("size_mb")) or weights["size_mb"] <= 0:
            raise ValueError("algo.json weights.size_mb must be a positive number")
        source = weights.get("source")
        if not isinstance(source, str) or not source.strip():
            raise ValueError("algo.json weights.source must be a non-empty string")
    entrypoint = data.get("entrypoint")
    if entrypoint is not None and (not isinstance(entrypoint, str) or not entrypoint.strip()):
        raise ValueError("algo.json entrypoint must be a non-empty string or null")
    icon_name = data.get("icon")
    if not isinstance(icon_name, str) or not icon_name.strip():
        raise ValueError("algo.json icon must be a non-empty string")
    if not (pkg / icon_name).is_file():
        raise ValueError(f"algo.json icon {icon_name!r} does not exist in the package")
    skill_path = pkg / "SKILL.md"
    if not skill_path.is_file():
        raise ValueError("missing SKILL.md")
    try:
        meta = _parse_frontmatter(skill_path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ValueError(f"SKILL.md is not readable: {exc}") from exc
    if meta is None:
        raise ValueError(
            "SKILL.md must start with YAML frontmatter between '---' lines"
        )
    for key in ("name", "description"):
        if not meta.get(key):
            raise ValueError(f"SKILL.md frontmatter must set {key!r}")
    return data


class AlgoRegistry:
    """List, enable and import algorithm packages."""

    def __init__(
        self,
        builtin_dir: str | Path | None = None,
        user_dir: str | Path | None = None,
        state_file: str | Path | None = None,
        icons_dir: str | Path | None = None,
    ) -> None:
        self.builtin_dir = (
            Path(builtin_dir)
            if builtin_dir is not None
            else REPO_ROOT / "examples" / "algos"
        )
        data = config.data_dir()
        self.user_dir = Path(user_dir) if user_dir is not None else data / "algos"
        self.state_file = (
            Path(state_file)
            if state_file is not None
            else data / "algos-enabled.json"
        )
        self.icons_dir = (
            Path(icons_dir) if icons_dir is not None else data / "algo-icons"
        )
        self._enabled = self._load_enabled()

    # -- scanning -----------------------------------------------------------
    @staticmethod
    def _package_dirs(root: Path) -> list[Path]:
        if not root.is_dir():
            return []
        return sorted(p for p in root.iterdir() if p.is_dir())

    def _raw_algo_json(self, pkg_dir: Path) -> dict[str, Any] | None:
        try:
            data = json.loads((pkg_dir / "algo.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    def _resolve_icon(
        self, pkg_dir: Path, algo_id: str, raw: dict[str, Any] | None
    ) -> Path | None:
        """Override icon in ``$RA_DATA_DIR/algo-icons`` wins over the package icon."""
        for suffix in ICON_SUFFIXES:
            override = self.icons_dir / f"{algo_id}.{suffix}"
            if override.is_file():
                return override.resolve()
        icon_name = raw.get("icon") if raw else None
        if isinstance(icon_name, str) and icon_name:
            icon_path = pkg_dir / icon_name
            if icon_path.is_file():
                return icon_path.resolve()
        return None

    def _status(self, raw: dict[str, Any]) -> tuple[str, str]:
        """``(status, status_detail)`` for one parsed ``algo.json``."""
        if raw.get("runtime") == "interface-only":
            return "interface-only", ""
        missing = [
            name for name in raw.get("requires") or [] if not _module_available(name)
        ]
        if missing:
            return "missing-deps", "missing Python module(s): " + ", ".join(missing)
        weights = raw.get("weights")
        if isinstance(weights, dict) and isinstance(weights.get("path"), str):
            target = config.models_dir() / weights["path"]
            if not target.exists():
                return "missing-weights", f"weights not found; put them at: {target}"
        return "ready", ""

    def _entry(self, pkg_dir: Path, source: str) -> dict[str, Any]:
        raw = self._raw_algo_json(pkg_dir)
        entry: dict[str, Any] = {
            "id": pkg_dir.name,
            "name": pkg_dir.name,
            "kind": "",
            "vendor": "",
            "version": "",
            "license": "",
            "summary": {"zh": "", "en": ""},
            "tags": [],
            "status": "error",
            "status_detail": "",
            "enabled": False,
            "source": source,
            "has_icon": False,
        }
        if raw is not None:
            if isinstance(raw.get("id"), str):
                entry["id"] = raw["id"]
            for key in ("name", "kind", "vendor", "version", "license"):
                if isinstance(raw.get(key), str):
                    entry[key] = raw[key]
            if isinstance(raw.get("summary"), dict):
                entry["summary"] = raw["summary"]
            if isinstance(raw.get("tags"), list):
                entry["tags"] = [t for t in raw["tags"] if isinstance(t, str)]
            if raw.get("runtime") in ALLOWED_RUNTIME:
                entry["status"], entry["status_detail"] = self._status(raw)
        icon_path = self._resolve_icon(pkg_dir, entry["id"], raw)
        if icon_path is not None:
            entry["has_icon"] = True
        try:
            validate_package(pkg_dir)
        except ValueError as exc:
            entry["status"] = "error"
            entry["status_detail"] = str(exc)
            entry["error"] = str(exc)
        return entry

    def _iter_entries(self) -> list[tuple[dict[str, Any], Path]]:
        pairs: list[tuple[dict[str, Any], Path]] = []
        for pkg_dir in self._package_dirs(self.builtin_dir):
            pairs.append((self._entry(pkg_dir, "builtin"), pkg_dir))
        for pkg_dir in self._package_dirs(self.user_dir):
            pairs.append((self._entry(pkg_dir, "imported"), pkg_dir))
        enabled = set(self._enabled)
        for entry, _ in pairs:
            entry["enabled"] = entry["id"] in enabled
        pairs.sort(
            key=lambda item: (item[0]["source"] != "builtin", item[0]["name"].casefold())
        )
        return pairs

    def list(self) -> list[dict[str, Any]]:
        """All packages, built-in first then by name; invalid ones carry ``error``."""
        return [entry for entry, _ in self._iter_entries()]

    def _find(self, algo_id: str) -> tuple[dict[str, Any], Path]:
        for entry, pkg_dir in self._iter_entries():
            if entry["id"] == algo_id:
                return entry, pkg_dir
        raise KeyError(algo_id)

    def get(self, algo_id: str) -> dict[str, Any]:
        """Full description of one package (list entry + package details).

        Raises ``KeyError`` for an unknown id.
        """
        entry, pkg_dir = self._find(algo_id)
        full = dict(entry)
        full["path"] = str(pkg_dir.resolve())
        raw = self._raw_algo_json(pkg_dir) or {}
        full["requires"] = raw.get("requires")
        full["weights"] = raw.get("weights")
        full["entrypoint"] = raw.get("entrypoint")
        full["runtime"] = raw.get("runtime")
        full["icon"] = raw.get("icon")
        return full

    def doc_text(self, algo_id: str) -> str:
        """The package's SKILL.md text (raises ``KeyError`` for unknown ids)."""
        entry = self.get(algo_id)
        skill_path = Path(entry["path"]) / "SKILL.md"
        try:
            return skill_path.read_text(encoding="utf-8")
        except OSError as exc:
            raise KeyError(f"algo skill {algo_id!r} has no readable SKILL.md") from exc

    def icon_path(self, algo_id: str) -> tuple[Path, str] | None:
        """``(path, mime)`` of the icon to show, or ``None`` (raises ``KeyError``)."""
        _, pkg_dir = self._find(algo_id)
        raw = self._raw_algo_json(pkg_dir)
        icon = self._resolve_icon(pkg_dir, algo_id, raw)
        if icon is None:
            return None
        return icon, icon_mime(icon)

    # -- enabled set --------------------------------------------------------
    def _load_enabled(self) -> list[str]:
        try:
            raw = json.loads(self.state_file.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return []
        if isinstance(raw, dict):
            raw = raw.get("enabled", [])
        if not isinstance(raw, list):
            return []
        seen: list[str] = []
        for item in raw:
            if isinstance(item, str) and item not in seen:
                seen.append(item)
        return seen

    def _persist_enabled(self) -> None:
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        payload = json.dumps({"enabled": self._enabled}, indent=2) + "\n"
        tmp = self.state_file.with_name(self.state_file.name + ".tmp")
        tmp.write_text(payload, encoding="utf-8")
        os.replace(tmp, self.state_file)

    def enabled_ids(self) -> list[str]:
        known = {entry["id"] for entry in self.list()}
        return sorted(i for i in self._enabled if i in known)

    def _known_ids(self) -> set[str]:
        return {entry["id"] for entry in self.list()}

    def _check_known(self, ids: list[str]) -> list[str]:
        wanted = list(dict.fromkeys(ids))
        unknown = [i for i in wanted if i not in self._known_ids()]
        if unknown:
            raise ValueError(f"unknown algo id(s): {', '.join(sorted(unknown))}")
        return wanted

    def set_enabled(self, ids: list[str]) -> list[str]:
        """Replace the enabled set (unknown ids raise ``ValueError``)."""
        wanted = self._check_known(ids)
        self._enabled = sorted(wanted)
        self._persist_enabled()
        return self.enabled_ids()

    def enable(self, ids: list[str]) -> list[str]:
        wanted = self._check_known(ids)
        self._enabled = sorted(set(self._enabled) | set(wanted))
        self._persist_enabled()
        return self.enabled_ids()

    def disable(self, ids: list[str]) -> list[str]:
        wanted = self._check_known(ids)
        self._enabled = sorted(set(self._enabled) - set(wanted))
        self._persist_enabled()
        return self.enabled_ids()

    def select_all(self) -> list[str]:
        return self.set_enabled(sorted(self._known_ids()))

    def deselect_all(self) -> list[str]:
        return self.set_enabled([])

    def invert(self) -> list[str]:
        enabled = set(self.enabled_ids())
        return self.set_enabled(sorted(self._known_ids() - enabled))

    # -- import / remove ----------------------------------------------------
    def import_package(self, path: str | Path, overwrite: bool = False) -> dict[str, Any]:
        """Import a package directory or .zip; returns its list() entry."""
        src = Path(path)
        if src.is_dir():
            return self._import_tree(src, overwrite)
        if src.is_file() and src.suffix.lower() == ".zip":
            return self._import_zip(src, overwrite)
        raise ValueError(f"not a package directory or .zip archive: {src}")

    def _import_tree(self, src: Path, overwrite: bool) -> dict[str, Any]:
        data = validate_package(src)
        pkg_id = data["id"]
        builtin = self.builtin_dir / pkg_id
        if builtin.is_dir() or any(
            entry["id"] == pkg_id and entry["source"] == "builtin"
            for entry in self.list()
        ):
            raise ValueError(f"algo id {pkg_id!r} collides with a built-in package")
        dest = self.user_dir / pkg_id
        if dest.exists() and not overwrite:
            raise ValueError(
                f"imported algo {pkg_id!r} already exists (pass overwrite=True)"
            )
        self.user_dir.mkdir(parents=True, exist_ok=True)
        if dest.exists():
            shutil.rmtree(dest)
        shutil.copytree(src, dest)
        return self.get(pkg_id)

    def _import_zip(self, zip_path: Path, overwrite: bool) -> dict[str, Any]:
        try:
            zf = zipfile.ZipFile(zip_path)
        except (OSError, zipfile.BadZipFile) as exc:
            raise ValueError(f"not a readable .zip archive: {exc}") from exc
        with zf:
            infos = zf.infolist()
            if len(infos) > MAX_ZIP_FILES:
                raise ValueError(
                    f"zip has more than {MAX_ZIP_FILES} entries ({len(infos)})"
                )
            total = sum(info.file_size for info in infos)
            if total > MAX_ZIP_BYTES:
                raise ValueError(
                    f"zip uncompressed size exceeds {MAX_ZIP_BYTES} bytes ({total})"
                )
            for info in infos:
                name = info.filename
                posix_parts = PurePosixPath(name.replace("\\", "/")).parts
                if (
                    name.startswith(("/", "\\"))
                    or PureWindowsPath(name).is_absolute()
                    or re.match(r"^[A-Za-z]:", name)
                ):
                    raise ValueError(f"unsafe absolute path in zip: {name!r}")
                if ".." in posix_parts:
                    raise ValueError(f"unsafe path segment '..' in zip entry {name!r}")
                mode = (info.external_attr >> 16) & 0o170000
                if mode == stat.S_IFLNK:
                    raise ValueError(f"symlink entries are not allowed in zip: {name!r}")
            with tempfile.TemporaryDirectory() as tmp:
                zf.extractall(tmp)
                root = self._find_package_root(Path(tmp))
                return self._import_tree(root, overwrite)

    @staticmethod
    def _find_package_root(extracted: Path) -> Path:
        if (extracted / "algo.json").is_file():
            return extracted
        candidates = [
            p
            for p in sorted(extracted.iterdir())
            if p.is_dir() and (p / "algo.json").is_file()
        ]
        if len(candidates) == 1:
            return candidates[0]
        raise ValueError("zip must contain exactly one package (directory with algo.json)")

    def remove(self, algo_id: str) -> None:
        """Delete an imported package (built-ins cannot be removed)."""
        entry = self.get(algo_id)
        if entry["source"] == "builtin":
            raise ValueError(f"built-in algo {algo_id!r} cannot be removed")
        shutil.rmtree(entry["path"])
        if algo_id in self._enabled:
            self._enabled = [i for i in self._enabled if i != algo_id]
            self._persist_enabled()
