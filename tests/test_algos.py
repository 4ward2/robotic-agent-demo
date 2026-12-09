"""Tests for the algorithm registry (robot_agent.algos)."""

from __future__ import annotations

import importlib.util
import json
import zipfile
from pathlib import Path

import pytest

from robot_agent.algos.registry import AlgoRegistry, validate_package

ROOT = Path(__file__).resolve().parents[1]

BUILTIN_IDS = {
    "vision": {
        "dinov3-vits16",
        "fastsam-s",
        "sam2.1-hiera-tiny",
        "depth-anything-v2-metric-indoor-small",
    },
    "policy": {"act", "smolvla", "diffusion-policy"},
    "builtin": {
        "csrt-tracker",
        "grabcut-segmenter",
        "object-memory",
        "hand-eye-calibration",
        "table-plane-fit",
        "vertical-ik",
    },
}


@pytest.fixture()
def data_dir(tmp_path, monkeypatch):
    d = tmp_path / "ra-data"
    monkeypatch.setenv("RA_DATA_DIR", str(d))
    return d


@pytest.fixture()
def registry(data_dir):
    return AlgoRegistry()


def _write_package(root: Path, pkg_id: str = "demo-algo", **overrides) -> Path:
    pkg = root / pkg_id
    pkg.mkdir(parents=True, exist_ok=True)
    algo = {
        "format": "robot-agent-algo/1",
        "id": pkg_id,
        "name": "Demo Algo",
        "kind": "builtin",
        "vendor": "Demo Vendor",
        "version": "0.1.0",
        "license": "MIT",
        "summary": {"zh": "演示算法", "en": "demo algorithm"},
        "tags": ["demo"],
        "requires": [],
        "weights": None,
        "entrypoint": None,
        "runtime": "ready",
        "icon": "icon.svg",
    }
    algo.update(overrides)
    (pkg / "algo.json").write_text(json.dumps(algo), encoding="utf-8")
    (pkg / "SKILL.md").write_text(
        "---\nname: demo-algo\ndescription: Demo algorithm for tests.\n---\n\n# Demo algo\n",
        encoding="utf-8",
    )
    (pkg / "icon.svg").write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"/>',
        encoding="utf-8",
    )
    return pkg


def _fake_find_spec(available: set[str]):
    """find_spec stand-in that resolves exactly the given module names."""

    def fake(name, package=None):
        if name in available:
            return object()
        return None

    return fake


# -- built-ins ---------------------------------------------------------------
def test_builtin_packages_load_and_validate(registry):
    entries = {e["id"]: e for e in registry.list()}
    expected = set().union(*BUILTIN_IDS.values())
    assert set(entries) == expected
    assert all(e["source"] == "builtin" for e in entries.values())
    for entry in entries.values():
        assert entry.get("error") is None
        assert entry["status"] != "error"
        assert entry["status_detail"] == "" or entry["status"].startswith("missing")
        assert entry["enabled"] is False
        assert entry["has_icon"] is True
        assert entry["summary"]["zh"] and entry["summary"]["en"]
        assert entry["license"]
        pkg = ROOT / "examples" / "algos" / entry["id"]
        assert (pkg / "algo.json").is_file()
        assert (pkg / "SKILL.md").is_file()
        assert (pkg / "icon.svg").is_file()
        assert validate_package(pkg)["id"] == entry["id"]


def test_builtin_kinds_and_metadata(registry):
    entries = {e["id"]: e for e in registry.list()}
    for kind, ids in BUILTIN_IDS.items():
        for algo_id in ids:
            assert entries[algo_id]["kind"] == kind
    assert entries["sam2.1-hiera-tiny"]["id"] == "sam2.1-hiera-tiny"
    assert entries["dinov3-vits16"]["vendor"] == "Meta"
    assert entries["fastsam-s"]["license"] == "AGPL-3.0"
    assert entries["csrt-tracker"]["license"] == "MIT"

    vision = {e["id"]: e for e in registry.list() if e["kind"] == "vision"}
    policy = {e["id"]: e for e in registry.list() if e["kind"] == "policy"}
    builtin = {e["id"]: e for e in registry.list() if e["kind"] == "builtin"}
    assert set(vision) == BUILTIN_IDS["vision"]
    assert set(policy) == BUILTIN_IDS["policy"]
    assert set(builtin) == BUILTIN_IDS["builtin"]

    full = registry.get("object-memory")
    assert full["requires"] == ["torch", "transformers", "cv2"]
    assert full["weights"]["path"] == "dinov3-vits16"
    assert full["entrypoint"] == "robot_agent/vision/memory.py"
    assert full["runtime"] == "ready"
    assert registry.get("csrt-tracker")["entrypoint"] == "robot_agent/vision/tracker.py"
    assert (
        registry.get("hand-eye-calibration")["entrypoint"]
        == "tools/camera_gripper_calibrate.py"
    )
    assert registry.get("table-plane-fit")["entrypoint"] == "tools/plane_check.py"
    assert registry.get("vertical-ik")["entrypoint"] == "tools/vertical_ik.py"
    for algo_id in BUILTIN_IDS["policy"]:
        assert registry.get(algo_id)["entrypoint"] is None
        assert registry.get(algo_id)["runtime"] == "interface-only"
        assert registry.get(algo_id)["weights"] is None
    assert registry.get("sam2.1-hiera-tiny")["runtime"] == "interface-only"
    assert registry.get("depth-anything-v2-metric-indoor-small")["runtime"] == "interface-only"

    icon = registry.icon_path("csrt-tracker")
    assert icon is not None
    path, mime = icon
    assert path.is_file() and mime == "image/svg+xml"
    with pytest.raises(KeyError):
        registry.icon_path("no-such-algo")


def test_nothing_enabled_by_default(registry):
    assert registry.enabled_ids() == []
    assert all(not e["enabled"] for e in registry.list())


# -- status computation ------------------------------------------------------
def test_status_missing_deps_with_find_spec(registry, monkeypatch):
    monkeypatch.setattr(importlib.util, "find_spec", _fake_find_spec(set()))
    entries = {e["id"]: e for e in registry.list()}
    assert entries["csrt-tracker"]["status"] == "missing-deps"
    assert "cv2" in entries["csrt-tracker"]["status_detail"]
    assert entries["object-memory"]["status"] == "missing-deps"
    detail = entries["object-memory"]["status_detail"]
    for name in ("torch", "transformers", "cv2"):
        assert name in detail
    assert entries["vertical-ik"]["status"] == "missing-deps"
    assert "numpy" in entries["vertical-ik"]["status_detail"]


def test_status_missing_weights_with_models_dir(registry, monkeypatch, tmp_path):
    monkeypatch.setattr(
        importlib.util,
        "find_spec",
        _fake_find_spec({"torch", "transformers", "cv2", "ultralytics", "numpy"}),
    )
    models = tmp_path / "empty-models"
    models.mkdir()
    monkeypatch.setattr("robot_agent.config.models_dir", lambda: models)
    entries = {e["id"]: e for e in registry.list()}
    assert entries["dinov3-vits16"]["status"] == "missing-weights"
    assert str(models / "dinov3-vits16") in entries["dinov3-vits16"]["status_detail"]
    assert entries["fastsam-s"]["status"] == "missing-weights"
    assert str(models / "FastSAM-s.pt") in entries["fastsam-s"]["status_detail"]
    assert entries["object-memory"]["status"] == "missing-weights"
    assert entries["csrt-tracker"]["status"] == "ready"
    assert entries["grabcut-segmenter"]["status"] == "ready"
    assert entries["table-plane-fit"]["status"] == "ready"


def test_status_ready_when_deps_and_weights_present(registry, monkeypatch, tmp_path):
    monkeypatch.setattr(
        importlib.util,
        "find_spec",
        _fake_find_spec({"torch", "transformers", "cv2", "ultralytics", "numpy"}),
    )
    models = tmp_path / "models"
    (models / "dinov3-vits16").mkdir(parents=True)
    (models / "FastSAM-s.pt").write_bytes(b"weights")
    monkeypatch.setattr("robot_agent.config.models_dir", lambda: models)
    entries = {e["id"]: e for e in registry.list()}
    assert entries["dinov3-vits16"]["status"] == "ready"
    assert entries["fastsam-s"]["status"] == "ready"
    assert entries["object-memory"]["status"] == "ready"
    assert entries["csrt-tracker"]["status"] == "ready"
    for entry in entries.values():
        assert entry["status_detail"] == ""


def test_status_deps_beat_missing_weights(registry, monkeypatch, tmp_path):
    monkeypatch.setattr(importlib.util, "find_spec", _fake_find_spec(set()))
    models = tmp_path / "empty-models"
    models.mkdir()
    monkeypatch.setattr("robot_agent.config.models_dir", lambda: models)
    entries = {e["id"]: e for e in registry.list()}
    assert entries["object-memory"]["status"] == "missing-deps"


def test_status_interface_only_wins(registry, monkeypatch):
    monkeypatch.setattr(importlib.util, "find_spec", _fake_find_spec(set()))
    entries = {e["id"]: e for e in registry.list()}
    for algo_id in list(BUILTIN_IDS["policy"]) + [
        "sam2.1-hiera-tiny",
        "depth-anything-v2-metric-indoor-small",
    ]:
        assert entries[algo_id]["status"] == "interface-only"
        assert entries[algo_id]["status_detail"] == ""


def test_status_error_for_invalid_user_package(data_dir, registry):
    broken = data_dir / "algos" / "broken"
    broken.mkdir(parents=True)
    (broken / "algo.json").write_text("{not json", encoding="utf-8")
    entries = registry.list()
    by_id = {e["id"]: e for e in entries}
    assert by_id["broken"]["status"] == "error"
    assert by_id["broken"]["error"]
    assert by_id["broken"]["status_detail"] == by_id["broken"]["error"]
    assert [e["source"] for e in entries][:2] == ["builtin", "builtin"]


def test_icon_override_in_data_dir_wins(data_dir, registry):
    icons = data_dir / "algo-icons"
    icons.mkdir(parents=True, exist_ok=True)
    (icons / "csrt-tracker.png").write_bytes(b"\x89PNG\r\n\x1a\n")
    entries = {e["id"]: e for e in registry.list()}
    assert entries["csrt-tracker"]["has_icon"] is True
    path, mime = registry.icon_path("csrt-tracker")
    assert path == (icons / "csrt-tracker.png").resolve()
    assert mime == "image/png"
    path, mime = registry.icon_path("grabcut-segmenter")
    assert path.name == "icon.svg" and mime == "image/svg+xml"


# -- doc_text ----------------------------------------------------------------
def test_doc_text_returns_skill_md(registry):
    text = registry.doc_text("csrt-tracker")
    assert text == (
        ROOT / "examples" / "algos" / "csrt-tracker" / "SKILL.md"
    ).read_text(encoding="utf-8")
    assert text.startswith("---")
    assert "name: csrt-tracker" in text
    act_text = registry.doc_text("act")
    assert "name: act" in act_text
    with pytest.raises(KeyError):
        registry.doc_text("no-such-algo")


# -- enable / disable --------------------------------------------------------
def test_enable_disable_and_persistence(data_dir):
    reg = AlgoRegistry()
    assert reg.enabled_ids() == []
    assert AlgoRegistry().enabled_ids() == []

    assert reg.enable(["csrt-tracker"]) == ["csrt-tracker"]
    assert AlgoRegistry().enabled_ids() == ["csrt-tracker"]

    assert reg.select_all() == sorted(
        set().union(*BUILTIN_IDS.values())
    )
    assert AlgoRegistry().enabled_ids() == reg.enabled_ids()
    assert len(reg.enabled_ids()) == 13

    assert reg.deselect_all() == []
    assert AlgoRegistry().enabled_ids() == []

    assert reg.enable(["csrt-tracker", "act"]) == ["act", "csrt-tracker"]
    assert reg.disable(["act"]) == ["csrt-tracker"]
    assert reg.invert() == sorted(set().union(*BUILTIN_IDS.values()) - {"csrt-tracker"})

    assert reg.set_enabled(["object-memory"]) == ["object-memory"]
    assert AlgoRegistry().enabled_ids() == ["object-memory"]

    with pytest.raises(ValueError, match="unknown"):
        reg.set_enabled(["nope"])
    with pytest.raises(ValueError, match="unknown"):
        reg.enable(["ghost"])
    with pytest.raises(ValueError, match="unknown"):
        reg.disable(["ghost"])
    assert reg.enabled_ids() == ["object-memory"]


# -- import ------------------------------------------------------------------
def test_import_from_directory(data_dir, registry):
    src = _write_package(data_dir / "src", "demo-algo")
    entry = registry.import_package(src)
    assert entry["id"] == "demo-algo"
    assert entry["source"] == "imported"
    assert entry["name"] == "Demo Algo"
    assert entry["kind"] == "builtin"
    assert not entry.get("error")

    dest = data_dir / "algos" / "demo-algo"
    assert (dest / "algo.json").is_file()
    assert (dest / "SKILL.md").is_file()
    assert (dest / "icon.svg").is_file()
    assert {e["id"] for e in registry.list()} == set().union(
        *BUILTIN_IDS.values(), {"demo-algo"}
    )
    assert registry.doc_text("demo-algo") == (dest / "SKILL.md").read_text(
        encoding="utf-8"
    )

    with pytest.raises(ValueError, match="exists"):
        registry.import_package(src)
    reimported = registry.import_package(src, overwrite=True)
    assert reimported["id"] == "demo-algo"


def test_import_from_zip(data_dir, registry, tmp_path):
    src = _write_package(tmp_path / "pkgs", "zip-algo")
    zip_path = tmp_path / "zip-algo.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        for name in ("algo.json", "SKILL.md", "icon.svg"):
            zf.write(src / name, f"zip-algo/{name}")
    entry = registry.import_package(zip_path)
    assert entry["id"] == "zip-algo"
    assert entry["source"] == "imported"
    assert (data_dir / "algos" / "zip-algo" / "algo.json").is_file()


def test_zip_slip_and_absolute_paths_rejected(registry, tmp_path):
    zip_path = tmp_path / "evil.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        zf.writestr("pkg/algo.json", "{}")
        zf.writestr("../evil.txt", "pwned")
    with pytest.raises(ValueError, match=r"\.\."):
        registry.import_package(zip_path)

    zip_path2 = tmp_path / "evil-abs.zip"
    with zipfile.ZipFile(zip_path2, "w") as zf:
        zf.writestr("pkg/algo.json", "{}")
        zf.writestr("/etc/evil.txt", "pwned")
    with pytest.raises(ValueError, match="absolute"):
        registry.import_package(zip_path2)


def test_oversized_zip_rejected(registry, tmp_path):
    zip_path = tmp_path / "many.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        zf.writestr("pkg/algo.json", "{}")
        for i in range(200):
            zf.writestr(f"pkg/f{i}.txt", "x")
    with pytest.raises(ValueError, match="entries"):
        registry.import_package(zip_path)

    zip_path2 = tmp_path / "fat.zip"
    with zipfile.ZipFile(zip_path2, "w") as zf:
        zf.writestr("pkg/algo.json", "{}")
        zf.writestr("pkg/blob.bin", b"\0" * (20 * 1024 * 1024 + 1))
    with pytest.raises(ValueError, match="size"):
        registry.import_package(zip_path2)


def test_invalid_algo_json_rejected_with_message(registry, tmp_path):
    src = _write_package(tmp_path / "bad", "bad-algo")
    algo_path = src / "algo.json"
    algo = json.loads(algo_path.read_text(encoding="utf-8"))

    algo["format"] = "robot-agent-algo/9"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="format"):
        registry.import_package(src)

    algo["format"] = "robot-agent-algo/1"
    algo["id"] = "Bad_ID"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="id"):
        registry.import_package(src)

    algo["id"] = "bad-algo"
    algo["kind"] = "sprocket"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="kind"):
        registry.import_package(src)

    algo["kind"] = "vision"
    algo["runtime"] = "half-baked"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="runtime"):
        registry.import_package(src)

    algo["runtime"] = "ready"
    algo["summary"] = {"zh": "只有中文"}
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="summary.en"):
        registry.import_package(src)

    algo["summary"] = {"zh": "演示", "en": "demo"}
    algo["weights"] = {"path": "/abs/weights", "size_mb": 1, "source": "https://x"}
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="relative"):
        registry.import_package(src)

    algo["weights"] = {"path": "w", "size_mb": 0, "source": "https://x"}
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="size_mb"):
        registry.import_package(src)

    algo["weights"] = {"path": "w", "size_mb": 1, "source": "https://x"}
    algo["entrypoint"] = 42
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="entrypoint"):
        registry.import_package(src)

    algo["entrypoint"] = None
    algo["license"] = ""
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="license"):
        registry.import_package(src)

    algo["license"] = "MIT"
    algo["icon"] = "missing.svg"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    with pytest.raises(ValueError, match="icon"):
        registry.import_package(src)

    algo["icon"] = "icon.svg"
    algo_path.write_text(json.dumps(algo), encoding="utf-8")
    (src / "SKILL.md").write_text("# no frontmatter\n", encoding="utf-8")
    with pytest.raises(ValueError, match="frontmatter"):
        registry.import_package(src)

    (src / "SKILL.md").write_text("---\nname: demo\n---\n", encoding="utf-8")
    with pytest.raises(ValueError, match="description"):
        registry.import_package(src)


def test_builtin_id_collision_rejected(registry, tmp_path):
    src = _write_package(tmp_path / "collide", "csrt-tracker")
    with pytest.raises(ValueError, match="built-in"):
        registry.import_package(src)


def test_remove_imported_only(data_dir, registry, tmp_path):
    src = _write_package(tmp_path / "src", "demo-algo")
    registry.import_package(src)
    registry.enable(["demo-algo"])
    registry.remove("demo-algo")
    assert "demo-algo" not in {e["id"] for e in registry.list()}
    assert registry.enabled_ids() == []
    assert not (data_dir / "algos" / "demo-algo").exists()

    with pytest.raises(ValueError, match="built-in"):
        registry.remove("csrt-tracker")
    with pytest.raises(KeyError):
        registry.remove("missing")
