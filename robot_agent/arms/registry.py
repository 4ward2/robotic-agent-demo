"""Registry of robot-arm skill packages (built-in and user-imported).

Each arm type is a self-contained package directory named by its id::

    <id>/arm.json    machine-readable description (format robot-agent-arm/1)
    <id>/SKILL.md    operating guide for an LLM, YAML frontmatter name/description
    <id>/icon.svg    optional line-art glyph

Nothing from a package is injected into the agent's global context; the agent
lists enabled skills and loads one SKILL.md on demand.
"""

from __future__ import annotations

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

FORMAT = "robot-agent-arm/1"
ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9-]{0,40}$")
ALLOWED_BACKENDS = frozenset({"sim", "nero", "piper"})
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
_DOF_ZH = {1: "一", 2: "二", 3: "三", 4: "四", 5: "五", 6: "六",
           7: "七", 8: "八", 9: "九", 10: "十"}


def dof_label(joints: int) -> dict[str, str]:
    """Short joint-count label for the skills sidebar, e.g. ``七轴`` / ``7-DoF``."""
    count = joints if isinstance(joints, int) and joints > 0 else 0
    zh = f"{_DOF_ZH.get(count, str(count))}轴" if count else "轴数未知"
    en = f"{count}-DoF" if count else "unknown DoF"
    return {"zh": zh, "en": en}


def icon_mime(path: str | Path) -> str:
    return ICON_MIME.get(Path(path).suffix.lower(), "application/octet-stream")


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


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
    """Validate one package directory; return the parsed ``arm.json``.

    Raises ``ValueError`` with a human-readable message on any problem.
    """
    pkg = Path(pkg_dir)
    arm_path = pkg / "arm.json"
    if not arm_path.is_file():
        raise ValueError("missing arm.json")
    try:
        data = json.loads(arm_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"arm.json is not readable JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("arm.json must contain a JSON object")
    if data.get("format") != FORMAT:
        raise ValueError(
            f"arm.json format must be {FORMAT!r}, got {data.get('format')!r}"
        )
    pkg_id = data.get("id")
    if not isinstance(pkg_id, str) or not ID_PATTERN.fullmatch(pkg_id):
        raise ValueError(
            f"arm.json id must match ^[a-z0-9][a-z0-9-]{{0,40}}$, got {pkg_id!r}"
        )
    joints = data.get("joints")
    if not isinstance(joints, int) or isinstance(joints, bool) or joints < 1:
        raise ValueError(f"arm.json joints must be a positive integer, got {joints!r}")
    limits = data.get("limits_deg")
    home = data.get("home_deg")
    vel = data.get("max_vel_deg_s")
    for label, values in (
        ("limits_deg", limits),
        ("home_deg", home),
        ("max_vel_deg_s", vel),
    ):
        if not isinstance(values, list) or len(values) != joints:
            raise ValueError(f"arm.json {label} must be a list of {joints} entries")
    for index, pair in enumerate(limits):
        if not isinstance(pair, list) or len(pair) != 2:
            raise ValueError(f"arm.json limits_deg[{index}] must be [lo, hi]")
        lo, hi = pair
        if not _is_number(lo) or not _is_number(hi):
            raise ValueError(f"arm.json limits_deg[{index}] must be numeric")
        if not lo < hi:
            raise ValueError(
                f"arm.json limits_deg[{index}] must satisfy lo < hi, got [{lo}, {hi}]"
            )
        h = home[index]
        if not _is_number(h) or not (lo <= h <= hi):
            raise ValueError(
                f"arm.json home_deg[{index}] {h!r} outside limits [{lo}, {hi}]"
            )
    if not all(_is_number(v) for v in vel):
        raise ValueError("arm.json max_vel_deg_s entries must be numeric")
    backend = data.get("backend")
    if not isinstance(backend, str) or backend not in ALLOWED_BACKENDS:
        raise ValueError(
            f"arm.json backend must be one of {sorted(ALLOWED_BACKENDS)}, got {backend!r}"
        )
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


class ArmRegistry:
    """List, enable and import arm skill packages."""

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
            else REPO_ROOT / "examples" / "arms"
        )
        data = config.data_dir()
        self.user_dir = Path(user_dir) if user_dir is not None else data / "arms"
        self.state_file = (
            Path(state_file)
            if state_file is not None
            else data / "arms-enabled.json"
        )
        self.icons_dir = (
            Path(icons_dir) if icons_dir is not None else data / "arm-icons"
        )
        self._enabled = self._load_enabled()

    # -- scanning -----------------------------------------------------------
    @staticmethod
    def _package_dirs(root: Path) -> list[Path]:
        if not root.is_dir():
            return []
        return sorted(p for p in root.iterdir() if p.is_dir())

    def _raw_arm_json(self, pkg_dir: Path) -> dict[str, Any] | None:
        try:
            data = json.loads((pkg_dir / "arm.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    def _entry(self, pkg_dir: Path, source: str) -> dict[str, Any]:
        raw = self._raw_arm_json(pkg_dir)
        entry: dict[str, Any] = {
            "id": pkg_dir.name,
            "name": pkg_dir.name,
            "vendor": "",
            "vendor_zh": "",
            "version": "",
            "model": "",
            "backend": "",
            "joints": 0,
            "dof_label": dof_label(0),
            "cartesian": False,
            "summary": {},
            "description": {},
            "icon": None,
            "icon_mime": None,
            "model3d": None,
            "source": source,
            "enabled": False,
            "motions": [],
        }
        if raw is not None:
            if isinstance(raw.get("id"), str):
                entry["id"] = raw["id"]
            for key in ("name", "vendor", "vendor_zh", "version", "model", "backend", "model3d"):
                if isinstance(raw.get(key), str):
                    entry[key] = raw[key]
            if isinstance(raw.get("joints"), int) and not isinstance(
                raw.get("joints"), bool
            ):
                entry["joints"] = raw["joints"]
            entry["dof_label"] = dof_label(entry["joints"])
            if isinstance(raw.get("cartesian"), bool):
                entry["cartesian"] = raw["cartesian"]
            if isinstance(raw.get("summary"), dict):
                entry["summary"] = raw["summary"]
            if isinstance(raw.get("description"), dict):
                entry["description"] = raw["description"]
            if isinstance(raw.get("motions"), list):
                entry["motions"] = [m for m in raw["motions"] if isinstance(m, str)]
        icon_path = self._resolve_icon(pkg_dir, entry["id"], raw)
        if icon_path is not None:
            entry["icon"] = icon_path
            entry["icon_mime"] = icon_mime(icon_path)
        # Photo-textured local override (never shipped in the repo tree).
        local_model = self.local_model_path(entry["id"])
        entry["model_source"] = "local" if local_model is not None else "repo"
        if local_model is not None:
            entry["model3d_local"] = str(local_model)
        try:
            validate_package(pkg_dir)
        except ValueError as exc:
            entry["error"] = str(exc)
        return entry

    def local_model_path(self, package_id: str) -> Path | None:
        """``$RA_DATA_DIR/arm-models/<id>.glb`` when present, else ``None``."""
        candidate = config.data_dir() / "arm-models" / f"{package_id}.glb"
        try:
            if candidate.is_file() and candidate.stat().st_size > 0:
                return candidate
        except OSError:
            return None
        return None

    def _resolve_icon(
        self, pkg_dir: Path, package_id: str, raw: dict[str, Any] | None
    ) -> str | None:
        """Override icon in ``$RA_DATA_DIR/arm-icons`` wins over the package icon."""
        for suffix in ICON_SUFFIXES:
            override = self.icons_dir / f"{package_id}.{suffix}"
            if override.is_file():
                return str(override.resolve())
        icon_name = raw.get("icon") if raw else None
        if isinstance(icon_name, str) and icon_name:
            icon_path = pkg_dir / icon_name
            if icon_path.is_file():
                return str(icon_path.resolve())
        return None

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

    def get(self, package_id: str) -> dict[str, Any]:
        """Full description of one package (list entry + numeric details).

        Raises ``KeyError`` for an unknown id.
        """
        for entry, pkg_dir in self._iter_entries():
            if entry["id"] == package_id:
                full = dict(entry)
                full["path"] = str(pkg_dir.resolve())
                raw = self._raw_arm_json(pkg_dir) or {}
                full["limits_deg"] = raw.get("limits_deg")
                full["home_deg"] = raw.get("home_deg")
                full["max_vel_deg_s"] = raw.get("max_vel_deg_s")
                full["gripper"] = raw.get("gripper")
                return full
        raise KeyError(package_id)

    def skill_text(self, package_id: str) -> str:
        """The package's SKILL.md text (raises ``KeyError`` for unknown ids)."""
        entry = self.get(package_id)
        skill_path = Path(entry["path"]) / "SKILL.md"
        try:
            return skill_path.read_text(encoding="utf-8")
        except OSError as exc:
            raise KeyError(f"arm skill {package_id!r} has no readable SKILL.md") from exc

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
            raise ValueError(f"unknown arm skill id(s): {', '.join(sorted(unknown))}")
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
            raise ValueError(f"arm skill id {pkg_id!r} collides with a built-in package")
        dest = self.user_dir / pkg_id
        if dest.exists() and not overwrite:
            raise ValueError(
                f"imported arm skill {pkg_id!r} already exists (pass overwrite=True)"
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
        if (extracted / "arm.json").is_file():
            return extracted
        candidates = [
            p
            for p in sorted(extracted.iterdir())
            if p.is_dir() and (p / "arm.json").is_file()
        ]
        if len(candidates) == 1:
            return candidates[0]
        raise ValueError("zip must contain exactly one package (directory with arm.json)")

    def remove(self, package_id: str) -> None:
        """Delete an imported package (built-ins cannot be removed)."""
        entry = self.get(package_id)
        if entry["source"] == "builtin":
            raise ValueError(f"built-in arm skill {package_id!r} cannot be removed")
        shutil.rmtree(entry["path"])
        if package_id in self._enabled:
            self._enabled = [i for i in self._enabled if i != package_id]
            self._persist_enabled()

    def active_arm_for(self, model_name: str) -> dict[str, Any] | None:
        """The enabled skill matching a connected broker's model, or None."""
        for entry in self.list():
            if (
                entry["enabled"]
                and not entry.get("error")
                and entry["model"] == model_name
            ):
                return self.get(entry["id"])
        return None
