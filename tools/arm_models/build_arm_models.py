#!/usr/bin/env python3
"""Build textured, UV-unwrapped GLB models of the AgileX NERO and Piper arms.

Reads the MIT-licensed agx_arm_urdf package (URDF + STL meshes), decimates and
UV-unwraps each link, bakes procedural PBR base-color textures, and writes one
GLB per arm with a joint-node hierarchy for the web viewer.

Hierarchy (Z-up, metres)::

    base_link
      joint1   extras: {axis, axis_local, lower, upper, type}
        link1
          joint2
            link2
              ...

The viewer applies ``node.quaternion = setFromAxisAngle(axis, q) * rest`` where
``rest`` is the joint origin rotation loaded from the GLB.  ``extras.axis`` is
therefore the URDF joint axis expressed in the joint-node parent frame
(``R_rpy @ axis_urdf``) so that formula matches URDF kinematics.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

try:
    import trimesh
    import xatlas
    import fast_simplification
    from PIL import Image, ImageFilter
except ImportError as exc:  # pragma: no cover
    raise SystemExit(
        "build_arm_models.py requires trimesh, xatlas, fast-simplification and "
        "pillow.  Install with: pip install -r tools/arm_models/requirements.txt"
    ) from exc


# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

TRIANGLE_BUDGET = 60_000
CREASE_DEG = 35.0
BIG_ATLAS = 1024
SMALL_ATLAS = 512
PAD_PX = 4
MAX_GLB_BYTES = 3 * 1024 * 1024

# Base colours (sRGB 0-255)
NERO_SHELL = (232, 232, 230)  # #E8E8E6 off-white matte shell
NERO_JOINT = (43, 45, 48)  # #2B2D30 dark graphite
PIPER_SHELL = (58, 60, 64)  # #3A3C40 dark grey
PIPER_JOINT = (28, 29, 31)  # #1C1D1F black

# Per-link role: "shell" (large painted cover) or "joint" (housing / base / tip)
ARM_ROLES: dict[str, dict[str, str]] = {
    "nero": {
        "base_link": "joint",
        "link1": "joint",
        "link2": "shell",
        "link3": "shell",
        "link4": "shell",
        "link5": "shell",
        "link6": "joint",
        "link7": "joint",
    },
    "piper": {
        "base_link": "joint",
        "link1": "joint",
        "link2": "shell",
        "link3": "shell",
        "link4": "shell",
        "link5": "shell",
        "link6": "joint",
    },
}

ARM_COLORS: dict[str, dict[str, tuple[int, int, int]]] = {
    "nero": {"shell": NERO_SHELL, "joint": NERO_JOINT},
    "piper": {"shell": PIPER_SHELL, "joint": PIPER_JOINT},
}

ARM_ROUGHNESS = {"shell": 0.55, "joint": 0.4}
METALLIC = 0.1

# Triangle budget share per link role (relative weights, renormalised per arm)
ROLE_WEIGHT = {"shell": 3.0, "joint": 1.2, "small": 0.5}
ROLE_MIN_FACES = {"shell": 2500, "joint": 1200, "small": 400}
ROLE_MAX_FACES = {"shell": 14000, "joint": 6000, "small": 1500}


# ---------------------------------------------------------------------------
# URDF parsing
# ---------------------------------------------------------------------------


@dataclass
class JointSpec:
    name: str
    index: int  # 1-based joint1..jointN
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float
    upper: float
    jtype: str


@dataclass
class LinkSpec:
    name: str
    mesh_path: Path | None
    visual_xyz: np.ndarray
    visual_rpy: np.ndarray


@dataclass
class ArmSpec:
    arm_id: str
    urdf_path: Path
    meshes_dir: Path
    links: dict[str, LinkSpec] = field(default_factory=dict)
    joints: list[JointSpec] = field(default_factory=list)  # revolute arm joints
    root_link: str = "base_link"


def _parse_xyz(text: str | None) -> np.ndarray:
    if not text:
        return np.zeros(3, dtype=np.float64)
    return np.array([float(x) for x in text.split()], dtype=np.float64)


def _rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    """URDF rpy = fixed-axis X(yaw? no) roll-pitch-yaw: R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    roll, pitch, yaw = (float(v) for v in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return rz @ ry @ rx


def _origin_matrix(xyz: np.ndarray, rpy: np.ndarray) -> np.ndarray:
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = _rpy_matrix(rpy)
    mat[:3, 3] = xyz
    return mat


def _mesh_filename_to_path(filename: str, meshes_dir: Path) -> Path | None:
    """Resolve package://... or relative mesh filenames to a local STL if present."""
    name = filename.replace("\\", "/").split("/")[-1]
    # Prefer the collision STL sitting next to meshes_dir
    candidate = meshes_dir / name
    if candidate.is_file() and candidate.suffix.lower() == ".stl":
        return candidate
    # Visuals often reference .dae; use the sibling .stl
    if candidate.suffix.lower() == ".dae":
        stl = meshes_dir / (name[:-4] + ".stl")
        if stl.is_file():
            return stl
    # Search one level (meshes/ subdirs)
    for path in meshes_dir.rglob(name):
        if path.is_file():
            return path
    stem = Path(name).stem
    for path in meshes_dir.glob(stem + ".stl"):
        return path
    return None


def parse_urdf(arm_id: str, urdf_path: Path) -> ArmSpec:
    meshes_dir = urdf_path.resolve().parent.parent / "meshes"
    spec = ArmSpec(arm_id=arm_id, urdf_path=urdf_path, meshes_dir=meshes_dir)
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    for link_el in root.findall("link"):
        name = link_el.get("name") or ""
        mesh_path = None
        v_xyz = np.zeros(3)
        v_rpy = np.zeros(3)
        # Prefer collision STL (always .stl), fall back to visual
        for tag in ("collision", "visual"):
            geom = link_el.find(f"{tag}/geometry/mesh")
            if geom is None:
                continue
            filename = geom.get("filename") or ""
            path = _mesh_filename_to_path(filename, meshes_dir)
            if path is not None:
                mesh_path = path
                origin = link_el.find(f"{tag}/origin")
                if origin is not None:
                    v_xyz = _parse_xyz(origin.get("xyz"))
                    v_rpy = _parse_xyz(origin.get("rpy"))
                break
        spec.links[name] = LinkSpec(name=name, mesh_path=mesh_path, visual_xyz=v_xyz, visual_rpy=v_rpy)

    for joint_el in root.findall("joint"):
        jtype = (joint_el.get("type") or "").lower()
        name = joint_el.get("name") or ""
        if jtype != "revolute":
            continue
        # Only numbered arm joints joint1..jointN
        if not name.startswith("joint"):
            continue
        suffix = name[len("joint") :]
        if not suffix.isdigit():
            continue
        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        axis_el = joint_el.find("axis")
        limit_el = joint_el.find("limit")
        origin_el = joint_el.find("origin")
        axis = _parse_xyz(axis_el.get("xyz") if axis_el is not None else None)
        if not np.any(axis):
            axis = np.array([0.0, 0.0, 1.0])
        spec.joints.append(
            JointSpec(
                name=name,
                index=int(suffix),
                parent=(parent_el.get("link") if parent_el is not None else ""),
                child=(child_el.get("link") if child_el is not None else ""),
                xyz=_parse_xyz(origin_el.get("xyz") if origin_el is not None else None),
                rpy=_parse_xyz(origin_el.get("rpy") if origin_el is not None else None),
                axis=axis / (np.linalg.norm(axis) or 1.0),
                lower=float(limit_el.get("lower", "0") if limit_el is not None else 0),
                upper=float(limit_el.get("upper", "0") if limit_el is not None else 0),
                jtype=jtype,
            )
        )
    spec.joints.sort(key=lambda j: j.index)
    return spec


# ---------------------------------------------------------------------------
# Mesh processing
# ---------------------------------------------------------------------------


def _triangle_budget(arm_id: str, link_names: list[str], raw_faces: dict[str, int]) -> dict[str, int]:
    roles = ARM_ROLES.get(arm_id, {})
    weights: dict[str, float] = {}
    for name in link_names:
        role = roles.get(name, "joint")
        w = ROLE_WEIGHT.get(role, 1.0)
        # Slightly favour larger source meshes inside a role
        w *= math.sqrt(max(raw_faces.get(name, 1), 1))
        weights[name] = w
    total_w = sum(weights.values()) or 1.0
    budget: dict[str, int] = {}
    for name, w in weights.items():
        role = roles.get(name, "joint")
        share = TRIANGLE_BUDGET * (w / total_w)
        lo = ROLE_MIN_FACES.get(role, 400)
        hi = ROLE_MAX_FACES.get(role, 8000)
        budget[name] = int(min(hi, max(lo, round(share))))
    # Renormalise if we overshot the budget
    total = sum(budget.values())
    if total > TRIANGLE_BUDGET * 1.15:
        scale = TRIANGLE_BUDGET / total
        for name in budget:
            role = roles.get(name, "joint")
            budget[name] = int(max(ROLE_MIN_FACES.get(role, 300), round(budget[name] * scale)))
    return budget


def load_and_decimate(path: Path, target_faces: int) -> trimesh.Trimesh:
    mesh = trimesh.load(path, force="mesh")
    if not isinstance(mesh, trimesh.Trimesh):
        mesh = mesh.dump(concatenate=True)
    mesh.merge_vertices()
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.remove_unreferenced_vertices()
    faces = len(mesh.faces)
    if faces <= target_faces:
        return mesh
    reduction = 1.0 - (target_faces / float(faces))
    reduction = min(0.95, max(0.05, reduction))
    v = np.asarray(mesh.vertices, dtype=np.float32)
    f = np.asarray(mesh.faces, dtype=np.int32)
    nv, nf = fast_simplification.simplify(v, f, target_reduction=reduction)
    out = trimesh.Trimesh(vertices=np.asarray(nv, dtype=np.float64), faces=np.asarray(nf, dtype=np.int64), process=False)
    out.merge_vertices()
    out.update_faces(out.nondegenerate_faces())
    out.remove_unreferenced_vertices()
    # If we still overshoot (simplifier can be conservative), cut again
    if len(out.faces) > int(target_faces * 1.15):
        reduction2 = 1.0 - (target_faces / float(len(out.faces)))
        nv, nf = fast_simplification.simplify(
            np.asarray(out.vertices, dtype=np.float32),
            np.asarray(out.faces, dtype=np.int32),
            target_reduction=min(0.9, max(0.05, reduction2)),
        )
        out = trimesh.Trimesh(vertices=np.asarray(nv, dtype=np.float64), faces=np.asarray(nf, dtype=np.int64), process=False)
        out.merge_vertices()
        out.update_faces(out.nondegenerate_faces())
        out.remove_unreferenced_vertices()
    return out


def crease_split_normals(mesh: trimesh.Trimesh, crease_deg: float = CREASE_DEG) -> trimesh.Trimesh:
    """Split vertices along edges sharper than ``crease_deg`` and write smooth normals."""
    crease = math.radians(crease_deg)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    if len(faces) == 0:
        return mesh
    face_normals = np.asarray(mesh.face_normals, dtype=np.float64)

    # Union faces across soft edges (dihedral angle < crease)
    parent = np.arange(len(faces), dtype=np.int64)

    def find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = int(parent[a])
        return a

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    adj = mesh.face_adjacency
    adj_angles = mesh.face_adjacency_angles
    for (a, b), ang in zip(adj, adj_angles):
        if float(ang) < crease:
            union(int(a), int(b))

    cluster = np.array([find(i) for i in range(len(faces))], dtype=np.int64)

    # New vertex id per (orig_vertex, cluster) corner
    corners_v = faces.reshape(-1)  # 3 * n_faces
    corners_c = np.repeat(cluster, 3)
    keys = np.stack([corners_v, corners_c], axis=1)
    # Unique rows
    uniq, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    new_faces = inverse.reshape(-1, 3).astype(np.int64)

    # Accumulate area-weighted face normals per new vertex
    areas = np.asarray(mesh.area_faces, dtype=np.float64)
    acc = np.zeros((len(uniq), 3), dtype=np.float64)
    for local_corner, (orig_v, _) in enumerate(uniq):
        # filled below via vectorised add
        pass
    # Vectorised accumulation: for each face-corner
    flat_face_idx = np.repeat(np.arange(len(faces)), 3)
    np.add.at(acc, inverse, face_normals[flat_face_idx] * areas[flat_face_idx][:, None])

    norms = np.linalg.norm(acc, axis=1, keepdims=True)
    norms[norms < 1e-12] = 1.0
    new_normals = acc / norms

    new_verts = verts[uniq[:, 0]]
    out = trimesh.Trimesh(vertices=new_verts, faces=new_faces, process=False)
    out.vertex_normals = new_normals
    # Keep face normals consistent
    return out


def unwrap_uvs(mesh: trimesh.Trimesh, resolution: int, padding: int = PAD_PX) -> tuple[trimesh.Trimesh, np.ndarray, float]:
    """Run xatlas and return a new mesh with UVs, plus the raw uv array and utilisation."""
    v = np.asarray(mesh.vertices, dtype=np.float32)
    f = np.asarray(mesh.faces, dtype=np.uint32)
    atlas = xatlas.Atlas()
    atlas.add_mesh(v, f)
    chart = xatlas.ChartOptions()
    pack = xatlas.PackOptions()
    pack.padding = int(padding)
    pack.resolution = int(resolution)
    pack.rotate_charts = True
    pack.rotate_charts_to_axis = True
    atlas.generate(chart_options=chart, pack_options=pack)
    vmapping, indices, uvs = atlas[0]
    vmapping = np.asarray(vmapping, dtype=np.int64)
    indices = np.asarray(indices, dtype=np.int64)
    uvs = np.asarray(uvs, dtype=np.float64)
    new_verts = v[vmapping]
    normals = np.asarray(mesh.vertex_normals, dtype=np.float64)[vmapping]
    out = trimesh.Trimesh(vertices=new_verts.astype(np.float64), faces=indices, process=False)
    out.vertex_normals = normals
    util = float(getattr(atlas, "utilization", 0.0) or 0.0)
    return out, uvs, util


# ---------------------------------------------------------------------------
# Texture baking
# ---------------------------------------------------------------------------


def _value_noise_3d(points: np.ndarray, scale: float, seed: int = 0) -> np.ndarray:
    """Cheap deterministic value noise in [-1, 1] evaluated at 3D points."""
    p = points * float(scale)
    i = np.floor(p).astype(np.int64)
    f = p - i
    # Smoothstep
    u = f * f * (3.0 - 2.0 * f)
    # Hash corners
    def hash3(ix: np.ndarray, iy: np.ndarray, iz: np.ndarray) -> np.ndarray:
        n = (ix * 374761393 + iy * 668265263 + iz * 2147483647 + seed * 972893)
        n = (n ^ (n >> 13)) * 1274126177
        n = n ^ (n >> 16)
        return (n & 0x7FFFFFFF) / float(0x7FFFFFFF) * 2.0 - 1.0

    i0, i1 = i, i + 1
    x0, y0, z0 = i0[:, 0], i0[:, 1], i0[:, 2]
    x1, y1, z1 = i1[:, 0], i1[:, 1], i1[:, 2]
    c000 = hash3(x0, y0, z0)
    c100 = hash3(x1, y0, z0)
    c010 = hash3(x0, y1, z0)
    c110 = hash3(x1, y1, z0)
    c001 = hash3(x0, y0, z1)
    c101 = hash3(x1, y0, z1)
    c011 = hash3(x0, y1, z1)
    c111 = hash3(x1, y1, z1)
    ux, uy, uz = u[:, 0], u[:, 1], u[:, 2]
    c00 = c000 * (1 - ux) + c100 * ux
    c10 = c010 * (1 - ux) + c110 * ux
    c01 = c001 * (1 - ux) + c101 * ux
    c11 = c011 * (1 - ux) + c111 * ux
    c0 = c00 * (1 - uy) + c10 * uy
    c1 = c01 * (1 - uy) + c11 * uy
    return c0 * (1 - uz) + c1 * uz


def vertex_shading(mesh: trimesh.Trimesh) -> np.ndarray:
    """Return per-vertex multiplicative shading in ~[0.75, 1.15] (noise + AO + edge)."""
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    normals = np.asarray(mesh.vertex_normals, dtype=np.float64)

    # Curvature proxy: absolute angle defect, normalised
    try:
        defect = np.abs(np.asarray(mesh.vertex_defects, dtype=np.float64))
    except Exception:
        defect = np.zeros(len(verts))
    if defect.max() > 1e-9:
        d = defect / (defect.max() + 1e-12)
    else:
        d = np.zeros(len(verts))
    ao = 1.0 - 0.22 * np.clip(d, 0.0, 1.0)

    # Hemisphere openness: up-facing verts slightly brighter (fake sky light)
    up = 0.5 * (normals[:, 2] + 1.0)  # 0..1
    ao = ao * (0.92 + 0.10 * up)

    # Sparse ray occlusion (cheap AO refinement) for medium meshes
    if 100 <= len(verts) <= 12000:
        try:
            ao = ao * _ray_ao(mesh, samples=6)
        except Exception:
            pass

    # Edge highlight: verts on sharp edges (face cluster boundaries after split)
    # Approximate with high |defect| or normal variance among adjacent faces
    edge = np.clip(d * 2.2, 0.0, 1.0)
    highlight = 1.0 + 0.08 * edge

    # Low-amplitude procedural noise
    noise = _value_noise_3d(verts, scale=28.0, seed=7) * 0.035
    shade = ao * highlight * (1.0 + noise)
    return np.clip(shade, 0.55, 1.25)


def _ray_ao(mesh: trimesh.Trimesh, samples: int = 6) -> np.ndarray:
    """Cheap ambient-occlusion factor from random hemisphere ray hits."""
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    normals = np.asarray(mesh.vertex_normals, dtype=np.float64)
    n = len(verts)
    # Deterministic pseudo-random directions
    rng = np.random.default_rng(12345)
    occ = np.zeros(n, dtype=np.float64)
    # Build intersector once
    try:
        intersector = trimesh.ray.ray_triangle.RayMeshIntersector(mesh)
    except Exception:
        return np.ones(n, dtype=np.float64)

    # Limit ray budget for speed
    step = max(1, n // 2500)
    idx = np.arange(0, n, step)
    directions = []
    for s in range(samples):
        # Cosine-ish hemisphere around +Z then rotate to normal
        u = rng.random(len(idx))
        v = rng.random(len(idx))
        r = np.sqrt(u)
        theta = 2.0 * np.pi * v
        local = np.stack([r * np.cos(theta), r * np.sin(theta), np.sqrt(np.clip(1.0 - u, 0, 1))], axis=1)
        directions.append(local)

    origins = verts[idx]
    ns = normals[idx]
    # Build an orthonormal basis per normal
    up = np.tile(np.array([0.0, 0.0, 1.0]), (len(idx), 1))
    flip = np.abs(ns[:, 2]) > 0.9
    up[flip] = np.array([1.0, 0.0, 0.0])
    tangent = np.cross(up, ns)
    tn = np.linalg.norm(tangent, axis=1, keepdims=True)
    tn[tn < 1e-12] = 1.0
    tangent = tangent / tn
    bitangent = np.cross(ns, tangent)

    hits = np.zeros(len(idx), dtype=np.float64)
    for local in directions:
        world = (
            tangent * local[:, 0:1]
            + bitangent * local[:, 1:2]
            + ns * local[:, 2:3]
        )
        try:
            hit = intersector.intersects_any(origins + ns * 1e-4, world)
        except Exception:
            continue
        hits += hit.astype(np.float64)
    factor = 1.0 - 0.35 * (hits / float(samples))
    out = np.ones(n, dtype=np.float64)
    out[idx] = factor
    return out


def bake_texture(
    mesh: trimesh.Trimesh,
    uvs: np.ndarray,
    base_rgb: tuple[int, int, int],
    resolution: int,
    roughness: float,
    seed: int = 0,
) -> Image.Image:
    """Bake a PBR baseColor atlas from vertex shading into the UV layout."""
    shade = vertex_shading(mesh)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    img = np.zeros((resolution, resolution, 3), dtype=np.float32)
    filled = np.zeros((resolution, resolution), dtype=np.float32)
    base = np.array(base_rgb, dtype=np.float32) / 255.0

    # Vertex colours
    vcol = np.clip(base[None, :] * shade[:, None], 0.0, 1.0)

    # Rasterise UV triangles with barycentric interpolation (vectorised per tri)
    uv_px = uvs * np.array([resolution - 1, resolution - 1], dtype=np.float64)
    # trimesh/xatlas uvs: v=0 bottom.  Numpy image is [y, x], so y = (res-1) - v.
    xs = uv_px[:, 0]
    ys = (resolution - 1) - uv_px[:, 1]

    for tri in faces:
        x0, x1, x2 = float(xs[tri[0]]), float(xs[tri[1]]), float(xs[tri[2]])
        y0, y1, y2 = float(ys[tri[0]]), float(ys[tri[1]]), float(ys[tri[2]])
        min_x = int(max(0, math.floor(min(x0, x1, x2))))
        max_x = int(min(resolution - 1, math.ceil(max(x0, x1, x2))))
        min_y = int(max(0, math.floor(min(y0, y1, y2))))
        max_y = int(min(resolution - 1, math.ceil(max(y0, y1, y2))))
        if max_x < min_x or max_y < min_y:
            continue
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-12:
            continue
        yy, xx = np.mgrid[min_y : max_y + 1, min_x : max_x + 1]
        xx = xx.astype(np.float64)
        yy = yy.astype(np.float64)
        w0 = ((x1 - xx) * (y2 - yy) - (x2 - xx) * (y1 - yy)) / area
        w1 = ((x2 - xx) * (y0 - yy) - (x0 - xx) * (y2 - yy)) / area
        w2 = 1.0 - w0 - w1
        mask = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
        if not mask.any():
            continue
        col = (
            w0[:, :, None] * vcol[tri[0]]
            + w1[:, :, None] * vcol[tri[1]]
            + w2[:, :, None] * vcol[tri[2]]
        )
        sub_y = yy.astype(np.int32)
        sub_x = xx.astype(np.int32)
        img[sub_y[mask], sub_x[mask]] = col[mask]
        filled[sub_y[mask], sub_x[mask]] = 1.0

    # Dilate into empty texels (padding / bilinear bleed)
    img = _dilate_unpainted(img, filled, iters=4)

    # Soften slightly so dilation + noise reads as a smooth surface
    pil = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8), mode="RGB")
    pil = pil.filter(ImageFilter.SMOOTH)
    # Re-encode as JPEG so trimesh embeds a compact image (not PNG) in the GLB
    import io

    buf = io.BytesIO()
    pil.save(buf, format="JPEG", quality=80, optimize=True)
    buf.seek(0)
    out = Image.open(buf)
    out.load()
    return out


def _dilate_unpainted(img: np.ndarray, filled: np.ndarray, iters: int = 4) -> np.ndarray:
    out = img.copy()
    known = filled > 0
    for _ in range(iters):
        if known.all():
            break
        # 4-neighbourhood average of known pixels
        acc = np.zeros_like(out)
        cnt = np.zeros(known.shape, dtype=np.float32)
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            src = np.roll(np.roll(out, dy, axis=0), dx, axis=1)
            src_k = np.roll(np.roll(known, dy, axis=0), dx, axis=1)
            acc += src * src_k[:, :, None]
            cnt += src_k.astype(np.float32)
        fill_now = (cnt > 0) & (~known)
        out[fill_now] = acc[fill_now] / cnt[fill_now][:, None]
        known = known | fill_now
    # Anything still unknown -> mid grey
    out[~known] = 0.2
    return out


# ---------------------------------------------------------------------------
# GLB export helpers
# ---------------------------------------------------------------------------


def _pack_glb_accessors(glb_bytes: bytes) -> bytes:
    """Repack common float32/uint32 accessors into tighter component types."""
    if glb_bytes[:4] != b"glTF":
        return glb_bytes
    json_len = struct.unpack_from("<I", glb_bytes, 12)[0]
    json_start = 20
    json_end = json_start + json_len
    js = json.loads(glb_bytes[json_start:json_end].decode("utf-8"))
    bin_header = glb_bytes[json_end : json_end + 8]
    if len(bin_header) < 8 or bin_header[4:8] != b"BIN\x00":
        # Some writers omit the chunk type; treat rest as bin
        bin_body = glb_bytes[json_end + 8 :] if len(glb_bytes) > json_end + 8 else b""
        bin_chunk_len = struct.unpack_from("<I", glb_bytes, json_end)[0] if len(glb_bytes) >= json_end + 4 else len(bin_body)
    else:
        bin_chunk_len = struct.unpack_from("<I", glb_bytes, json_end)[0]
        bin_body = glb_bytes[json_end + 8 : json_end + 8 + bin_chunk_len]

    buffer_views = js.get("bufferViews", [])
    accessors = js.get("accessors", [])
    meshes = js.get("meshes", [])

    # Which bufferViews are referenced as image sources (do not rewrite those)
    image_bvs = {img.get("bufferView") for img in js.get("images", []) if "bufferView" in img}

    # Classify accessors by glTF usage so we never quantise POSITION.
    position_accs: set[int] = set()
    normal_accs: set[int] = set()
    uv_accs: set[int] = set()
    index_accs: set[int] = set()
    for mesh in meshes:
        for prim in mesh.get("primitives", []):
            attrs = prim.get("attributes", {})
            if "POSITION" in attrs:
                position_accs.add(int(attrs["POSITION"]))
            if "NORMAL" in attrs:
                normal_accs.add(int(attrs["NORMAL"]))
            if "TEXCOORD_0" in attrs:
                uv_accs.add(int(attrs["TEXCOORD_0"]))
            if "indices" in prim and prim["indices"] is not None:
                index_accs.add(int(prim["indices"]))

    new_blobs: list[bytes] = []
    new_views: list[dict[str, Any]] = []
    view_remap: dict[int, int] = {}

    def append_view(blob: bytes, target: int | None = None) -> int:
        # 4-byte align
        pad = (4 - (len(blob) % 4)) % 4
        blob = blob + b"\x00" * pad
        offset = sum(len(b) for b in new_blobs)
        new_blobs.append(blob)
        view: dict[str, Any] = {"buffer": 0, "byteOffset": offset, "byteLength": len(blob) - pad}
        if target is not None:
            view["target"] = target
        new_views.append(view)
        return len(new_views) - 1

    def read_view_bytes(view_index: int) -> bytes:
        bv = buffer_views[view_index]
        start = bv.get("byteOffset", 0)
        length = bv.get("byteLength", 0)
        return bin_body[start : start + length]

    # Rebuild every accessor into its own tightly packed bufferView
    packed_accessor: list[dict[str, Any]] = []
    for ai, acc in enumerate(accessors):
        bv_index = acc.get("bufferView")
        if bv_index is None or bv_index in image_bvs:
            packed_accessor.append(dict(acc))
            continue
        count = int(acc.get("count", 0))
        atype = acc.get("type", "SCALAR")
        comp = int(acc.get("componentType", 5126))
        raw = read_view_bytes(bv_index)
        if atype == "SCALAR":
            ncomp = 1
        elif atype == "VEC2":
            ncomp = 2
        elif atype == "VEC3":
            ncomp = 3
        elif atype == "VEC4":
            ncomp = 4
        else:
            packed_accessor.append(dict(acc))
            continue

        if ai in index_accs and comp == 5125 and atype == "SCALAR":
            arr = np.frombuffer(raw, dtype=np.uint32)[:count]
            if arr.max(initial=0) < 65536:
                out = arr.astype(np.uint16)
                blob = out.tobytes()
                ni = append_view(blob, target=34963)
                acc2 = dict(acc)
                acc2["componentType"] = 5123
                acc2["bufferView"] = ni
                acc2.pop("byteOffset", None)
                packed_accessor.append(acc2)
                continue
            blob = arr.astype(np.uint32).tobytes()
            ni = append_view(blob, target=34963)
            acc2 = dict(acc)
            acc2["bufferView"] = ni
            acc2.pop("byteOffset", None)
            packed_accessor.append(acc2)
            continue

        if ai in normal_accs and comp == 5126 and atype == "VEC3":
            arr = np.frombuffer(raw, dtype=np.float32).reshape(-1, ncomp)[:count]
            packed = np.clip(arr, -1.0, 1.0)
            packed = np.round(packed * 127.0).astype(np.int8)
            blob = packed.tobytes()
            ni = append_view(blob, target=34962)
            acc2 = dict(acc)
            acc2["componentType"] = 5120
            acc2["normalized"] = True
            acc2["bufferView"] = ni
            acc2.pop("byteOffset", None)
            packed_accessor.append(acc2)
            continue

        if ai in uv_accs and comp == 5126 and atype == "VEC2":
            arr = np.frombuffer(raw, dtype=np.float32).reshape(-1, ncomp)[:count]
            if arr.min() >= -0.001 and arr.max() <= 1.001:
                packed = np.clip(arr, 0.0, 1.0)
                out = np.round(packed * 65535.0).astype(np.uint16)
                blob = out.tobytes()
                ni = append_view(blob, target=34962)
                acc2 = dict(acc)
                acc2["componentType"] = 5123
                acc2["normalized"] = True
                acc2["bufferView"] = ni
                acc2.pop("byteOffset", None)
                packed_accessor.append(acc2)
                continue

        # Default (including POSITION): copy float32 as-is
        if comp == 5126:
            arr = np.frombuffer(raw, dtype=np.float32).reshape(-1, ncomp)[:count]
            blob = arr.astype(np.float32).tobytes()
        elif comp == 5125:
            arr = np.frombuffer(raw, dtype=np.uint32)[:count]
            blob = arr.astype(np.uint32).tobytes()
        elif comp == 5123:
            arr = np.frombuffer(raw, dtype=np.uint16)[:count]
            blob = arr.astype(np.uint16).tobytes()
        else:
            packed_accessor.append(dict(acc))
            continue
        ni = append_view(blob, target=34962)
        acc2 = dict(acc)
        acc2["bufferView"] = ni
        acc2.pop("byteOffset", None)
        packed_accessor.append(acc2)

    # Re-append image bufferViews after mesh data (keep order)
    image_view_remap: dict[int, int] = {}
    for i, bv in enumerate(buffer_views):
        if i not in image_bvs:
            continue
        raw = read_view_bytes(i)
        ni = append_view(raw)
        image_view_remap[i] = ni

    js["accessors"] = packed_accessor
    js["bufferViews"] = new_views
    for img in js.get("images", []):
        if "bufferView" in img and img["bufferView"] in image_view_remap:
            img["bufferView"] = image_view_remap[img["bufferView"]]

    # Single buffer
    bin_out = b"".join(new_blobs)
    js["buffers"] = [{"byteLength": len(bin_out)}]

    payload = json.dumps(js, separators=(",", ":")).encode("utf-8")
    pad = (4 - (len(payload) % 4)) % 4
    payload += b" " * pad
    bin_padded = bin_out + b"\x00" * ((4 - (len(bin_out) % 4)) % 4)
    bin_chunk = struct.pack("<I", len(bin_padded)) + b"BIN\x00" + bin_padded
    out = bytearray()
    out += b"glTF"
    out += struct.pack("<I", 2)
    total = 12 + 8 + len(payload) + len(bin_chunk)
    out += struct.pack("<I", total)
    out += struct.pack("<I", len(payload))
    out += b"JSON"
    out += payload
    out += bin_chunk
    return bytes(out)


def _set_scene_extras_glb(glb_bytes: bytes, extras: dict[str, Any]) -> bytes:
    """Rewrite a GLB's JSON chunk to add scene-level extras (up_axis etc.)."""
    if glb_bytes[:4] != b"glTF":
        return glb_bytes
    json_len = struct.unpack_from("<I", glb_bytes, 12)[0]
    json_start = 20
    json_end = json_start + json_len
    js = json.loads(glb_bytes[json_start:json_end].decode("utf-8"))
    scenes = js.setdefault("scenes", [{"nodes": []}])
    if not scenes:
        scenes.append({"nodes": []})
    for scene in scenes:
        scene.setdefault("extras", {}).update(extras)
    payload = json.dumps(js, separators=(",", ":")).encode("utf-8")
    # Pad JSON chunk to 4-byte boundary with spaces
    pad = (4 - (len(payload) % 4)) % 4
    payload += b" " * pad
    bin_chunk = glb_bytes[json_end:]
    # bin chunk starts with its own length header; keep as-is
    out = bytearray()
    out += b"glTF"
    out += struct.pack("<I", 2)
    total = 12 + 8 + len(payload) + len(bin_chunk)
    out += struct.pack("<I", total)
    out += struct.pack("<I", len(payload))
    out += b"JSON"
    out += payload
    out += bin_chunk
    return bytes(out)


def _write_glb(scene: trimesh.Scene, path: Path, extras: dict[str, Any]) -> int:
    data = scene.export(file_type="glb")
    data = _set_scene_extras_glb(data, extras)
    data = _pack_glb_accessors(data)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return len(data)


# ---------------------------------------------------------------------------
# Preview images
# ---------------------------------------------------------------------------


def save_uv_atlas_png(images: list[tuple[str, Image.Image]], path: Path) -> None:
    """Contact sheet of per-link UV atlases for visual review."""
    if not images:
        return
    thumb = 256
    cols = min(4, len(images))
    rows = (len(images) + cols - 1) // cols
    sheet = Image.new("RGB", (cols * thumb, rows * thumb), (24, 24, 26))
    for i, (name, im) in enumerate(images):
        t = im.copy()
        t.thumbnail((thumb, thumb))
        x = (i % cols) * thumb + (thumb - t.width) // 2
        y = (i // cols) * thumb + (thumb - t.height) // 2
        sheet.paste(t, (x, y))
    path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(path)


def save_preview_png(scene: trimesh.Scene, path: Path) -> bool:
    """Best-effort offscreen render; returns False when no GL backend is available."""
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        png = scene.save_image(resolution=(960, 720), visible=True)
        if png:
            path.write_bytes(png)
            return True
    except Exception:
        pass
    try:
        png = _software_preview_png(scene)
        if png:
            path.write_bytes(png)
            return True
    except Exception:
        pass
    return False


def _software_preview_png(scene: trimesh.Scene) -> bytes | None:
    """Orthographic raster preview without OpenGL (slow but portable)."""
    import io

    bounds = scene.bounds
    if bounds is None:
        return None
    extent = bounds[1] - bounds[0]
    scale = 420.0 / max(float(np.max(extent)), 1e-6)
    w, h = 640, 480
    pixels = np.zeros((h, w, 3), dtype=np.float32)
    zbuf = np.full((h, w), np.inf, dtype=np.float32)

    combined = scene.to_geometry() if hasattr(scene, "to_geometry") else scene.dump(concatenate=True)
    verts = np.asarray(combined.vertices, dtype=np.float64)
    faces = np.asarray(combined.faces, dtype=np.int64)
    fn = np.asarray(combined.face_normals, dtype=np.float64)
    center = (bounds[0] + bounds[1]) * 0.5

    for i in range(len(faces)):
        tri = verts[faces[i]]
        n = fn[i]
        if n[1] > 0.2:
            continue
        shade = 0.35 + 0.65 * max(0.0, float(-n[1] * 0.7 + n[2] * 0.5))
        pts = tri - center
        px = pts[:, 0] * scale + w * 0.5
        py = h * 0.5 - pts[:, 2] * scale
        pz = pts[:, 1]
        min_x = int(max(0, math.floor(px.min())))
        max_x = int(min(w - 1, math.ceil(px.max())))
        min_y = int(max(0, math.floor(py.min())))
        max_y = int(min(h - 1, math.ceil(py.max())))
        if max_x < min_x or max_y < min_y:
            continue
        x0, y0, x1, y1, x2, y2 = float(px[0]), float(py[0]), float(px[1]), float(py[1]), float(px[2]), float(py[2])
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        if abs(area) < 1e-9:
            continue
        yy, xx = np.mgrid[min_y : max_y + 1, min_x : max_x + 1]
        xx = xx.astype(np.float64)
        yy = yy.astype(np.float64)
        w0 = ((x1 - xx) * (y2 - yy) - (x2 - xx) * (y1 - yy)) / area
        w1 = ((x2 - xx) * (y0 - yy) - (x0 - xx) * (y2 - yy)) / area
        w2 = 1.0 - w0 - w1
        mask = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        if not mask.any():
            continue
        z = w0 * pz[0] + w1 * pz[1] + w2 * pz[2]
        sub_y = yy.astype(np.int32)
        sub_x = xx.astype(np.int32)
        closer = mask & (z < zbuf[sub_y, sub_x])
        if not closer.any():
            continue
        zbuf[sub_y[closer], sub_x[closer]] = z[closer]
        pixels[sub_y[closer], sub_x[closer]] = np.array([220, 222, 226], dtype=np.float32) * shade

    out = Image.fromarray(np.clip(pixels, 0, 255).astype(np.uint8), mode="RGB")
    buf = io.BytesIO()
    out.save(buf, format="PNG")
    return buf.getvalue()


# ---------------------------------------------------------------------------
# Arm build
# ---------------------------------------------------------------------------


@dataclass
class LinkBuildResult:
    name: str
    faces: int
    verts: int
    atlas_size: int
    role: str


def build_arm(
    spec: ArmSpec,
    out_dir: Path,
    preview_dir: Path | None,
) -> dict[str, Any]:
    arm_id = spec.arm_id
    roles = ARM_ROLES.get(arm_id, {})
    colors = ARM_COLORS.get(arm_id, {"shell": NERO_SHELL, "joint": NERO_JOINT})

    # Ordered chain: base_link -> joint1 -> link1 -> joint2 -> link2 ...
    # Confirm joint sequence
    joints = spec.joints
    if not joints:
        raise RuntimeError(f"{arm_id}: no revolute joints found in {spec.urdf_path}")

    # Collect meshes we will emit (base_link + each joint child)
    link_order: list[str] = [spec.root_link]
    for j in joints:
        link_order.append(j.child)

    raw_faces: dict[str, int] = {}
    loaded: dict[str, trimesh.Trimesh] = {}
    for name in link_order:
        link = spec.links.get(name)
        if link is None or link.mesh_path is None:
            raise RuntimeError(f"{arm_id}: missing mesh for link {name}")
        m = trimesh.load(link.mesh_path, force="mesh")
        if not isinstance(m, trimesh.Trimesh):
            m = m.dump(concatenate=True)
        m.merge_vertices()
        raw_faces[name] = len(m.faces)
        loaded[name] = m

    budget = _triangle_budget(arm_id, link_order, raw_faces)

    scene = trimesh.Scene()
    scene.graph.update(frame_from=scene.graph.base_frame, frame_to="base_link", matrix=np.eye(4))

    stats: list[LinkBuildResult] = []
    atlas_images: list[tuple[str, Image.Image]] = []
    total_faces = 0

    parent_frame = "base_link"
    # base_link mesh
    for li, name in enumerate(link_order):
        role = roles.get(name, "joint")
        rgb = colors.get(role, NERO_JOINT)
        rough = ARM_ROUGHNESS.get(role, 0.5)
        target = budget[name]

        mesh = loaded[name]
        # Apply visual origin from URDF (usually identity)
        link = spec.links[name]
        vis_t = _origin_matrix(link.visual_xyz, link.visual_rpy)

        mesh = load_and_decimate(link.mesh_path, target)
        if not np.allclose(vis_t, np.eye(4)):
            mesh.apply_transform(vis_t)

        mesh = crease_split_normals(mesh, CREASE_DEG)

        is_big = role == "shell"
        res = BIG_ATLAS if is_big else SMALL_ATLAS
        mesh, uvs, util = unwrap_uvs(mesh, resolution=res, padding=PAD_PX)

        tex = bake_texture(mesh, uvs, rgb, res, rough, seed=li)
        atlas_images.append((name, tex))

        material = trimesh.visual.material.PBRMaterial(
            baseColorTexture=tex,
            metallicFactor=METALLIC,
            roughnessFactor=rough,
            name=f"{arm_id}_{role}_{name}",
        )
        mesh.visual = trimesh.visual.TextureVisuals(uv=uvs, material=material)

        geom_name = f"mesh_{name}"
        node_name = name  # base_link / link1 / ...
        scene.geometry[geom_name] = mesh

        if name == spec.root_link:
            scene.graph.update(
                frame_from=scene.graph.base_frame,
                frame_to="base_link",
                geometry=geom_name,
                matrix=np.eye(4),
            )
        else:
            # link node is a direct child of the joint node (identity)
            scene.graph.update(
                frame_from=parent_frame,
                frame_to=node_name,
                geometry=geom_name,
                matrix=np.eye(4),
            )

        total_faces += len(mesh.faces)
        stats.append(
            LinkBuildResult(
                name=name,
                faces=len(mesh.faces),
                verts=len(mesh.vertices),
                atlas_size=res,
                role=role,
            )
        )

        # Attach the next joint under this link (joint i parents link_order[i])
        if li < len(joints):
            joint = joints[li]
            j_matrix = _origin_matrix(joint.xyz, joint.rpy)
            axis_local = joint.axis.astype(np.float64)
            axis_parent = _rpy_matrix(joint.rpy) @ axis_local
            extras = {
                "axis": [float(axis_parent[0]), float(axis_parent[1]), float(axis_parent[2])],
                "axis_local": [float(axis_local[0]), float(axis_local[1]), float(axis_local[2])],
                "lower": float(joint.lower),
                "upper": float(joint.upper),
                "type": joint.jtype,
                "joint_index": int(joint.index),
            }
            scene.graph.update(
                frame_from=node_name,
                frame_to=joint.name,
                matrix=j_matrix,
                metadata=extras,
            )
            parent_frame = joint.name

    glb_path = out_dir / f"{arm_id}.glb"
    glb_bytes = _write_glb(scene, glb_path, extras={"up_axis": "Z", "units": "meters", "arm": arm_id})

    # Reload verification
    reloaded = trimesh.load(glb_path, force="scene")
    joint_names = []
    if isinstance(reloaded, trimesh.Scene):
        for node in reloaded.graph.nodes_geometry:
            pass
        # graph.nodes includes all frames
        for node_id in list(getattr(reloaded.graph, "nodes", [])) or list(reloaded.graph.nodes):
            name = str(node_id)
            if name.startswith("joint"):
                joint_names.append(name)
    joint_names = sorted(set(joint_names), key=lambda s: int("".join(ch for ch in s if ch.isdigit()) or "0"))

    if preview_dir is not None:
        preview_dir.mkdir(parents=True, exist_ok=True)
        save_uv_atlas_png(atlas_images, preview_dir / f"{arm_id}_uv_atlas.png")
        ok = save_preview_png(scene, preview_dir / f"{arm_id}_preview.png")
        if not ok:
            # software fallback
            try:
                png = _software_preview_png(scene)
                if png:
                    (preview_dir / f"{arm_id}_preview.png").write_bytes(png)
                    ok = True
            except Exception:
                ok = False
    else:
        ok = False

    return {
        "arm": arm_id,
        "glb": str(glb_path),
        "glb_bytes": glb_bytes,
        "glb_mb": round(glb_bytes / (1024 * 1024), 3),
        "total_faces": total_faces,
        "joints": [j.name for j in joints],
        "joint_names_found": joint_names,
        "links": [
            {
                "name": s.name,
                "faces": s.faces,
                "verts": s.verts,
                "atlas": s.atlas_size,
                "role": s.role,
            }
            for s in stats
        ],
        "preview_ok": ok,
    }


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def discover_default_src() -> Path:
    here = Path(__file__).resolve()
    root = here.parents[2]
    return root / ".venv" / "delegate" / "agx_arm_urdf"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--src", type=Path, default=None, help="agx_arm_urdf directory")
    parser.add_argument("--out", type=Path, default=None, help="output directory for GLBs")
    parser.add_argument("--arms", nargs="*", default=["nero", "piper"], help="arm ids to build")
    parser.add_argument("--no-preview", action="store_true", help="skip preview PNGs")
    args = parser.parse_args(argv)

    root = Path(__file__).resolve().parents[2]
    src = args.src or discover_default_src()
    out = args.out or (root / "integrations" / "ui" / "assets" / "arms")
    preview = None if args.no_preview else (root / "tools" / "arm_models" / "preview")

    if not src.is_dir():
        print(f"error: source directory not found: {src}", file=sys.stderr)
        return 2

    urdf_map = {
        "nero": src / "nero" / "urdf" / "nero_description.urdf",
        "piper": src / "piper" / "urdf" / "piper_description.urdf",
    }

    out.mkdir(parents=True, exist_ok=True)
    reports = []
    for arm_id in args.arms:
        urdf = urdf_map.get(arm_id)
        if urdf is None or not urdf.is_file():
            print(f"error: no URDF for arm {arm_id} under {src}", file=sys.stderr)
            return 2
        print(f"== building {arm_id} from {urdf}")
        spec = parse_urdf(arm_id, urdf)
        report = build_arm(spec, out, preview)
        reports.append(report)
        print(
            f"   joints={report['joints']}  faces={report['total_faces']}  "
            f"glb={report['glb_mb']} MB  -> {report['glb']}"
        )
        for link in report["links"]:
            print(
                f"     {link['name']:10s} faces={link['faces']:5d} verts={link['verts']:5d} "
                f"atlas={link['atlas']} role={link['role']}"
            )

    summary_path = (preview or out) / "build_report.json"
    # Also copy LICENSE into assets
    license_src = src / "LICENSE"
    license_dst = out / "LICENSE-agx_arm_urdf.txt"
    if license_src.is_file():
        license_dst.write_bytes(license_src.read_bytes())

    summary_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.write_text(json.dumps(reports, indent=2), encoding="utf-8")
    print(f"wrote {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
