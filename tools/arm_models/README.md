# tools/arm_models

Build pipeline for the textured, UV-unwrapped AgileX NERO / Piper GLB models
consumed by the web viewer (`integrations/ui`).

## What it does

`build_arm_models.py` reads the MIT-licensed `agx_arm_urdf` package
(URDF + STL meshes) and writes one GLB per arm:

1. **URDF parse** (`xml.etree`) — links (visual/collision mesh + origin),
   revolute joints (`parent`, `child`, `origin xyz/rpy`, `axis`, `limits`).
2. **Decimation** — each STL is merged and simplified with
   `fast_simplification` so the whole arm stays under ~60k triangles
   (curved shells keep more, small parts fewer).
3. **Normals** — smooth vertex normals with a ~35° crease angle so mechanical
   edges stay sharp (vertices are split along creases).
4. **UV unwrap** — `xatlas` charts with 4 px padding; 1024² atlas for large
   shells, 512² for small parts.
5. **Texture bake** — procedural PBR base color per link (no external images):
   - NERO: off-white `#E8E8E6` shells, graphite `#2B2D30` joints/base
   - Piper: dark grey `#3A3C40` shells, black `#1C1D1F` joints/base
   - low-amplitude 3D noise, curvature/ray ambient-occlusion approximation,
     slight edge highlight
   - metallic 0.1, roughness 0.55 (shell) / 0.4 (joint)
   - embedded JPEG baseColorTexture
6. **GLB export** — `trimesh.Scene` hierarchy
   `base_link → joint1 → link1 → joint2 → …` with joint `extras`
   (`axis`, `axis_local`, `lower`, `upper` in radians).  Scene extras record
   `"up_axis": "Z"` and metres.  Accessors are packed (uint16 indices,
   int8 normals, uint16 UVs) and the file is kept under 3 MB.
7. **Previews** — `tools/arm_models/preview/<arm>_preview.png` (offscreen or
   software raster) and `<arm>_uv_atlas.png` (contact sheet of link atlases).

## Dependencies (dev only)

```bash
pip install -r tools/arm_models/requirements.txt
```

`numpy` / `scipy` come from the project environment; `pillow` is also listed
here because the bake path needs it.

## Rebuild

From the repository root:

```bash
python tools/arm_models/build_arm_models.py \
  --src .venv/delegate/agx_arm_urdf \
  --out integrations/ui/assets/arms
```

Useful flags:

- `--arms nero` / `--arms piper` — build a subset
- `--no-preview` — skip preview PNGs
- `--src` / `--out` — override source package and output directory

The script also copies `LICENSE` to
`integrations/ui/assets/arms/LICENSE-agx_arm_urdf.txt` and writes a machine
readable `preview/build_report.json`.

## Tests

```bash
PYTHONPATH=. RA_DATA_DIR=.venv/ra-test-data python -m pytest tests/test_arm_models.py -q
```

Tests skip automatically when `trimesh` is not installed.

## Attribution

Meshes derived from agilexrobotics/agx_arm_urdf
(MIT, Copyright (c) 2026 aalicecc).
See `integrations/ui/assets/arms/README.md` and
`integrations/ui/assets/arms/LICENSE-agx_arm_urdf.txt`.
