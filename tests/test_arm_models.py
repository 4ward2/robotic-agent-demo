"""Asset checks for the textured NERO / Piper arm GLBs (tools/arm_models).

Skipped when trimesh is not installed (the models are built with dev-only
mesh dependencies).
"""

from __future__ import annotations

import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

trimesh = pytest.importorskip("trimesh")

ROOT = Path(__file__).resolve().parents[1]
ARMS_DIR = ROOT / "integrations" / "ui" / "assets" / "arms"
EXAMPLES_DIR = ROOT / "examples" / "arms"
URDF_DIR = ROOT / ".venv" / "delegate" / "agx_arm_urdf"

MAX_GLB_BYTES = 3 * 1024 * 1024
ARMS = ("nero", "piper")


def _load_glb_json(path: Path) -> dict:
    data = path.read_bytes()
    assert data[:4] == b"glTF", f"{path} is not a GLB"
    json_len = struct.unpack_from("<I", data, 12)[0]
    return json.loads(data[20 : 20 + json_len].decode("utf-8"))


def _urdf_joint_limits(arm_id: str) -> list[tuple[float, float]]:
    urdf = URDF_DIR / arm_id / "urdf" / f"{arm_id}_description.urdf"
    assert urdf.is_file(), f"missing source URDF {urdf}"
    root = ET.parse(urdf).getroot()
    indexed: list[tuple[int, float, float]] = []
    for joint in root.findall("joint"):
        if (joint.get("type") or "") != "revolute":
            continue
        name = joint.get("name") or ""
        suffix = name[len("joint") :] if name.startswith("joint") else ""
        if not suffix.isdigit():
            continue
        limit = joint.find("limit")
        assert limit is not None, name
        indexed.append((int(suffix), float(limit.get("lower", "0")), float(limit.get("upper", "0"))))
    indexed.sort()
    return [(lo, hi) for _, lo, hi in indexed]


def _arm_json(arm_id: str) -> dict:
    path = EXAMPLES_DIR / arm_id / "arm.json"
    assert path.is_file(), f"missing {path}"
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("arm_id", ARMS)
def test_glb_exists_and_within_size_cap(arm_id: str) -> None:
    path = ARMS_DIR / f"{arm_id}.glb"
    assert path.is_file(), f"missing model {path} (run tools/arm_models/build_arm_models.py)"
    size = path.stat().st_size
    assert size > 10_000, f"{path} is suspiciously small ({size} bytes)"
    assert size <= MAX_GLB_BYTES, f"{path} is {size} bytes > 3 MB cap"


@pytest.mark.parametrize("arm_id", ARMS)
def test_glb_loads_with_joint_hierarchy_and_extras(arm_id: str) -> None:
    path = ARMS_DIR / f"{arm_id}.glb"
    if not path.is_file():
        pytest.skip(f"{path} not built")
    scene = trimesh.load(path, force="scene")
    assert isinstance(scene, trimesh.Scene)

    arm = _arm_json(arm_id)
    n_joints = int(arm["joints"])
    expected = [f"joint{i}" for i in range(1, n_joints + 1)]
    nodes = {str(n) for n in scene.graph.nodes}
    for name in expected:
        assert name in nodes, f"{arm_id}: missing node {name} in {sorted(nodes)}"

    # Raw extras from the GLB JSON (trimesh does not always surface them)
    js = _load_glb_json(path)
    by_name = {n.get("name"): n for n in js.get("nodes", [])}
    for i, name in enumerate(expected, start=1):
        node = by_name.get(name)
        assert node is not None, name
        extras = node.get("extras") or {}
        axis = extras.get("axis")
        assert isinstance(axis, list) and len(axis) == 3, (name, extras)
        assert all(isinstance(v, (int, float)) for v in axis)
        assert abs(math.hypot(*[float(v) for v in axis]) - 1.0) < 0.05
        assert "lower" in extras and "upper" in extras
        assert float(extras["lower"]) < float(extras["upper"])
        assert int(extras.get("joint_index", i)) == i

    # Scene extras record Z-up
    scenes = js.get("scenes") or []
    assert scenes, "GLB has no scene"
    extras = (scenes[0] or {}).get("extras") or {}
    assert extras.get("up_axis") == "Z"


@pytest.mark.parametrize("arm_id", ARMS)
def test_mesh_primitives_have_uv_and_base_color_texture(arm_id: str) -> None:
    path = ARMS_DIR / f"{arm_id}.glb"
    if not path.is_file():
        pytest.skip(f"{path} not built")
    js = _load_glb_json(path)
    meshes = js.get("meshes") or []
    assert meshes, "no meshes"
    materials = js.get("materials") or []
    images = js.get("images") or []
    textures = js.get("textures") or []
    assert images, "no embedded textures"
    assert textures, "no textures"

    for mesh in meshes:
        prims = mesh.get("primitives") or []
        assert prims, mesh.get("name")
        for prim in prims:
            attrs = prim.get("attributes") or {}
            assert "TEXCOORD_0" in attrs, f"{mesh.get('name')} missing TEXCOORD_0"
            assert "POSITION" in attrs
            mat_index = prim.get("material")
            assert mat_index is not None
            mat = materials[mat_index]
            pbr = mat.get("pbrMetallicRoughness") or {}
            assert "baseColorTexture" in pbr, mat
            tex_index = pbr["baseColorTexture"]["index"]
            assert 0 <= tex_index < len(textures)
            assert "metallicFactor" in pbr and "roughnessFactor" in pbr


@pytest.mark.parametrize("arm_id", ARMS)
def test_joint_count_matches_arm_json(arm_id: str) -> None:
    path = ARMS_DIR / f"{arm_id}.glb"
    if not path.is_file():
        pytest.skip(f"{path} not built")
    arm = _arm_json(arm_id)
    n_joints = int(arm["joints"])
    js = _load_glb_json(path)
    joint_nodes = [
        n for n in js.get("nodes", []) if str(n.get("name", "")).startswith("joint")
    ]
    # Exactly joint1..jointN, no extras
    names = sorted(n["name"] for n in joint_nodes)
    assert names == [f"joint{i}" for i in range(1, n_joints + 1)]
    assert int(arm["joints"]) in (6, 7)


@pytest.mark.parametrize("arm_id", ARMS)
def test_joint_limits_match_urdf_and_base_model(arm_id: str) -> None:
    path = ARMS_DIR / f"{arm_id}.glb"
    if not path.is_file():
        pytest.skip(f"{path} not built")
    from robot_agent.arm.base import MODELS

    urdf_limits = _urdf_joint_limits(arm_id)
    js = _load_glb_json(path)
    by_name = {n.get("name"): n for n in js.get("nodes", [])}
    n = len(urdf_limits)
    extras_limits: list[tuple[float, float]] = []
    for i in range(1, n + 1):
        extras = by_name[f"joint{i}"].get("extras") or {}
        extras_limits.append((float(extras["lower"]), float(extras["upper"])))

    # extras must match the URDF (radians)
    for i, (urdf_pair, extra_pair) in enumerate(zip(urdf_limits, extras_limits), start=1):
        assert extra_pair[0] == pytest.approx(urdf_pair[0], abs=1e-6)
        assert extra_pair[1] == pytest.approx(urdf_pair[1], abs=1e-6)

    # hard limits in robot_agent.arm.base, degrees
    model = MODELS[arm_id]
    assert model.joints == n
    for i, ((lo, hi), (ulo, uhi)) in enumerate(zip(model.limits_deg, urdf_limits), start=1):
        lo_deg = math.degrees(ulo)
        hi_deg = math.degrees(uhi)
        hard_lo, hard_hi = lo, hi
        # Either match within 0.5 deg, or the URDF/model limit is tighter than
        # the hard limit (controller may publish a subset of the mechanical range).
        lo_ok = abs(lo_deg - hard_lo) <= 0.5 or lo_deg >= hard_lo - 1e-6
        hi_ok = abs(hi_deg - hard_hi) <= 0.5 or hi_deg <= hard_hi + 1e-6
        assert lo_ok, f"{arm_id} joint{i}: urdf lower {lo_deg:.3f} vs hard {hard_lo}"
        assert hi_ok, f"{arm_id} joint{i}: urdf upper {hi_deg:.3f} vs hard {hard_hi}"


@pytest.mark.parametrize("arm_id", ARMS)
def test_license_and_readme_present(arm_id: str) -> None:
    assert (ARMS_DIR / "LICENSE-agx_arm_urdf.txt").is_file()
    readme = ARMS_DIR / "README.md"
    assert readme.is_file()
    text = readme.read_text(encoding="utf-8")
    assert "agilexrobotics/agx_arm_urdf" in text
    assert "MIT" in text
    assert "alicecc" in text
