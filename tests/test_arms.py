"""Tests for the arm-skill registry (robot_agent.arms)."""

from __future__ import annotations

import json
import zipfile
from pathlib import Path

import pytest

from robot_agent.arm.base import NERO, PIPER
from robot_agent.arms.registry import ArmRegistry

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture()
def data_dir(tmp_path, monkeypatch):
    d = tmp_path / "ra-data"
    monkeypatch.setenv("RA_DATA_DIR", str(d))
    return d


@pytest.fixture()
def registry(data_dir):
    return ArmRegistry()


def _write_package(root: Path, pkg_id: str = "demo-arm", **overrides) -> Path:
    pkg = root / pkg_id
    pkg.mkdir(parents=True, exist_ok=True)
    arm = {
        "format": "robot-agent-arm/1",
        "id": pkg_id,
        "name": "Demo Arm",
        "vendor": "Demo Vendor",
        "version": "0.1.0",
        "model": "demo",
        "backend": "sim",
        "joints": 2,
        "limits_deg": [[-90.0, 90.0], [-45.0, 45.0]],
        "home_deg": [0.0, 0.0],
        "max_vel_deg_s": [30.0, 30.0],
        "gripper": None,
        "cartesian": False,
        "motions": [],
        "description": {"zh": "演示臂", "en": "demo arm"},
        "icon": "icon.svg",
    }
    arm.update(overrides)
    (pkg / "arm.json").write_text(json.dumps(arm), encoding="utf-8")
    (pkg / "SKILL.md").write_text(
        "---\nname: demo-arm\ndescription: Demo arm skill for tests.\n---\n\n# Demo arm\n",
        encoding="utf-8",
    )
    (pkg / "icon.svg").write_text(
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"/>',
        encoding="utf-8",
    )
    return pkg


# -- built-ins ---------------------------------------------------------------
def test_builtin_packages_match_base_models(registry):
    entries = {e["id"]: e for e in registry.list()}
    assert set(entries) == {"nero", "piper"}
    assert [e["id"] for e in registry.list()] == ["nero", "piper"]

    nero = registry.get("nero")
    piper = registry.get("piper")

    assert entries["nero"]["source"] == "builtin"
    assert entries["piper"]["source"] == "builtin"
    assert "error" not in entries["nero"]
    assert "error" not in entries["piper"]

    assert nero["model"] == NERO.name == "nero"
    assert piper["model"] == PIPER.name == "piper"
    assert nero["joints"] == NERO.joints == 7
    assert piper["joints"] == PIPER.joints == 6
    assert nero["limits_deg"] == [list(pair) for pair in NERO.limits_deg]
    assert piper["limits_deg"] == [list(pair) for pair in PIPER.limits_deg]
    assert nero["home_deg"] == list(NERO.home_deg)
    assert piper["home_deg"] == list(PIPER.home_deg)
    assert nero["max_vel_deg_s"] == list(NERO.max_vel_deg_s)
    assert piper["max_vel_deg_s"] == list(PIPER.max_vel_deg_s)
    assert nero["gripper"] == {"max_width_m": NERO.gripper_max_m}
    assert piper["gripper"] == {"max_width_m": PIPER.gripper_max_m}

    assert nero["cartesian"] is True
    assert piper["cartesian"] is False
    assert nero["motions"] == ["nero-pick-demo", "nero-pick-demo-smooth"]
    assert "piper-short-3s" in piper["motions"]

    for entry in (nero, piper):
        assert entry["icon"] is not None and entry["icon"].endswith("icon.svg")
        assert Path(entry["icon"]).is_file()
        assert entry["enabled"] is False


def test_list_exposes_vendor_zh_dof_and_summary(registry):
    entries = {entry["id"]: entry for entry in registry.list()}
    assert entries["nero"]["vendor"] == "AgileX Robotics"
    assert entries["nero"]["vendor_zh"] == "松灵"
    assert entries["piper"]["vendor_zh"] == "松灵"
    assert entries["nero"]["dof_label"] == {"zh": "七轴", "en": "7-DoF"}
    assert entries["piper"]["dof_label"] == {"zh": "六轴", "en": "6-DoF"}
    assert entries["nero"]["summary"]["zh"].startswith("七轴")
    assert "Cartesian" in entries["nero"]["summary"]["en"]
    assert entries["piper"]["summary"]["en"].startswith("6-DoF")
    assert entries["nero"]["icon_mime"] == "image/svg+xml"


def test_icon_override_in_data_dir_wins(data_dir, registry):
    icons = data_dir / "arm-icons"
    icons.mkdir(parents=True, exist_ok=True)
    (icons / "nero.png").write_bytes(b"\x89PNG\r\n\x1a\n")
    entries = {entry["id"]: entry for entry in registry.list()}
    assert entries["nero"]["icon"] == str((icons / "nero.png").resolve())
    assert entries["nero"]["icon_mime"] == "image/png"
    assert entries["piper"]["icon"].endswith("icon.svg")
    assert registry.get("nero")["icon_mime"] == "image/png"


def test_skill_text_returns_skill_md(registry):
    text = registry.skill_text("nero")
    assert text == (ROOT / "examples" / "arms" / "nero" / "SKILL.md").read_text(
        encoding="utf-8"
    )
    assert text.startswith("---")
    assert "name: nero-arm" in text
    piper_text = registry.skill_text("piper")
    assert "name: piper-arm" in piper_text
    with pytest.raises(KeyError):
        registry.skill_text("no-such-arm")


# -- enable / disable --------------------------------------------------------
def test_enable_disable_and_persistence(data_dir):
    reg = ArmRegistry()
    assert reg.enabled_ids() == []
    assert ArmRegistry().enabled_ids() == []

    assert reg.enable(["nero"]) == ["nero"]
    assert ArmRegistry().enabled_ids() == ["nero"]

    assert reg.select_all() == ["nero", "piper"]
    assert ArmRegistry().enabled_ids() == ["nero", "piper"]

    assert reg.deselect_all() == []
    assert ArmRegistry().enabled_ids() == []

    assert reg.enable(["nero", "piper"]) == ["nero", "piper"]
    assert reg.disable(["nero"]) == ["piper"]
    assert reg.invert() == ["nero"]

    assert reg.set_enabled(["piper"]) == ["piper"]
    assert ArmRegistry().enabled_ids() == ["piper"]

    with pytest.raises(ValueError):
        reg.set_enabled(["nope"])
    with pytest.raises(ValueError):
        reg.enable(["ghost"])
    with pytest.raises(ValueError):
        reg.disable(["ghost"])
    assert reg.enabled_ids() == ["piper"]


def test_active_arm_for_model(registry):
    assert registry.active_arm_for("nero") is None
    registry.select_all()
    active = registry.active_arm_for("nero")
    assert active is not None and active["id"] == "nero"
    assert registry.active_arm_for("piper")["id"] == "piper"
    registry.disable(["piper"])
    assert registry.active_arm_for("piper") is None
    assert registry.active_arm_for("unknown-model") is None


# -- import ------------------------------------------------------------------
def test_import_from_directory(data_dir, registry):
    src = _write_package(data_dir / "src", "demo-arm")
    entry = registry.import_package(src)
    assert entry["id"] == "demo-arm"
    assert entry["source"] == "imported"
    assert entry["name"] == "Demo Arm"
    assert entry["joints"] == 2
    assert not entry.get("error")

    dest = data_dir / "arms" / "demo-arm"
    assert (dest / "arm.json").is_file()
    assert (dest / "SKILL.md").is_file()
    assert {e["id"] for e in registry.list()} == {"nero", "piper", "demo-arm"}
    assert registry.skill_text("demo-arm") == (dest / "SKILL.md").read_text(
        encoding="utf-8"
    )

    with pytest.raises(ValueError, match="exists"):
        registry.import_package(src)
    reimported = registry.import_package(src, overwrite=True)
    assert reimported["id"] == "demo-arm"


def test_import_from_zip(data_dir, registry, tmp_path):
    src = _write_package(tmp_path / "pkgs", "zip-arm")
    zip_path = tmp_path / "zip-arm.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        for name in ("arm.json", "SKILL.md", "icon.svg"):
            zf.write(src / name, f"zip-arm/{name}")
    entry = registry.import_package(zip_path)
    assert entry["id"] == "zip-arm"
    assert entry["source"] == "imported"
    assert (data_dir / "arms" / "zip-arm" / "arm.json").is_file()


def test_zip_slip_and_absolute_paths_rejected(registry, tmp_path):
    zip_path = tmp_path / "evil.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        zf.writestr("pkg/arm.json", "{}")
        zf.writestr("../evil.txt", "pwned")
    with pytest.raises(ValueError, match=r"\.\."):
        registry.import_package(zip_path)

    zip_path2 = tmp_path / "evil-abs.zip"
    with zipfile.ZipFile(zip_path2, "w") as zf:
        zf.writestr("pkg/arm.json", "{}")
        zf.writestr("/etc/evil.txt", "pwned")
    with pytest.raises(ValueError, match="absolute"):
        registry.import_package(zip_path2)


def test_oversized_zip_rejected(registry, tmp_path):
    zip_path = tmp_path / "many.zip"
    with zipfile.ZipFile(zip_path, "w") as zf:
        zf.writestr("pkg/arm.json", "{}")
        for i in range(200):
            zf.writestr(f"pkg/f{i}.txt", "x")
    with pytest.raises(ValueError, match="entries"):
        registry.import_package(zip_path)

    zip_path2 = tmp_path / "fat.zip"
    with zipfile.ZipFile(zip_path2, "w") as zf:
        zf.writestr("pkg/arm.json", "{}")
        zf.writestr("pkg/blob.bin", b"\0" * (20 * 1024 * 1024 + 1))
    with pytest.raises(ValueError, match="size"):
        registry.import_package(zip_path2)


def test_invalid_arm_json_rejected_with_message(registry, tmp_path):
    src = _write_package(tmp_path / "bad", "bad-arm")
    arm_path = src / "arm.json"
    arm = json.loads(arm_path.read_text(encoding="utf-8"))

    arm["format"] = "robot-agent-arm/9"
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="format"):
        registry.import_package(src)

    arm["format"] = "robot-agent-arm/1"
    arm["joints"] = 3
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="limits_deg"):
        registry.import_package(src)

    arm["joints"] = 2
    arm["limits_deg"] = [[90.0, -90.0], [-45.0, 45.0]]
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="lo < hi"):
        registry.import_package(src)

    arm["limits_deg"] = [[-90.0, 90.0], [-45.0, 45.0]]
    arm["home_deg"] = [0.0, 99.0]
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="home_deg"):
        registry.import_package(src)

    arm["home_deg"] = [0.0, 0.0]
    arm["id"] = "Bad_ID"
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="id"):
        registry.import_package(src)

    arm["id"] = "bad-arm"
    arm["backend"] = "spacely-sprockets"
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    with pytest.raises(ValueError, match="backend"):
        registry.import_package(src)

    arm["backend"] = "sim"
    arm_path.write_text(json.dumps(arm), encoding="utf-8")
    (src / "SKILL.md").write_text("# no frontmatter\n", encoding="utf-8")
    with pytest.raises(ValueError, match="frontmatter"):
        registry.import_package(src)

    (src / "SKILL.md").write_text("---\nname: demo\n---\n", encoding="utf-8")
    with pytest.raises(ValueError, match="description"):
        registry.import_package(src)


def test_builtin_id_collision_rejected(registry, tmp_path):
    src = _write_package(tmp_path / "collide", "nero")
    with pytest.raises(ValueError, match="built-in"):
        registry.import_package(src)


def test_remove_imported_only(data_dir, registry, tmp_path):
    src = _write_package(tmp_path / "src", "demo-arm")
    registry.import_package(src)
    registry.enable(["demo-arm"])
    registry.remove("demo-arm")
    assert "demo-arm" not in {e["id"] for e in registry.list()}
    assert registry.enabled_ids() == []
    assert not (data_dir / "arms" / "demo-arm").exists()

    with pytest.raises(ValueError, match="built-in"):
        registry.remove("nero")
    with pytest.raises(KeyError):
        registry.remove("missing")


def test_invalid_user_package_listed_with_error(data_dir, registry):
    broken = data_dir / "arms" / "broken"
    broken.mkdir(parents=True)
    (broken / "arm.json").write_text("{not json", encoding="utf-8")
    entries = registry.list()
    by_id = {e["id"]: e for e in entries}
    assert "broken" in by_id
    assert "error" in by_id["broken"]
    assert [e["source"] for e in entries][:2] == ["builtin", "builtin"]
