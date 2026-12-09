# AgileX NERO / Piper web-viewer arm models

Textured, UV-unwrapped GLB meshes for the workbench 3D arm tab.

## Files

| File | Description |
| --- | --- |
| `nero.glb` | AgileX NERO 7-DoF arm (joint nodes `joint1`..`joint7`) |
| `piper.glb` | AgileX Piper 6-DoF arm (joint nodes `joint1`..`joint6`) |
| `LICENSE-agx_arm_urdf.txt` | MIT license of the source mesh package |

## Attribution

Meshes derived from [agilexrobotics/agx_arm_urdf](https://github.com/agilexrobotics/agx_arm_urdf)
(MIT, Copyright (c) 2026 aalicecc).

What was changed relative to the source package:

- Decimated the source STL meshes (whole arm kept under ~60k triangles).
- UV-unwrapped each link with xatlas (charts, 4 px padding, 1024² large shells /
  512² small parts).
- Recomputed smooth vertex normals with a ~35° crease angle so mechanical edges
  stay sharp.
- Baked procedural PBR base-color textures (per-part palette, low-amplitude noise,
  curvature/ray ambient-occlusion approximation, slight edge highlight). No
  external image files are referenced; textures are embedded JPEG atlases.
- Built a `base_link → joint1 → link1 → joint2 → …` node hierarchy for the
  web viewer, with joint limits and rotation axes stored in node `extras`.
- Units are metres, up-axis is Z (see scene `extras.up_axis`). The viewer
  rotates the model to Y-up.

## Rebuild

From the repository root (dev-only dependencies, not required at runtime):

```bash
pip install -r tools/arm_models/requirements.txt
python tools/arm_models/build_arm_models.py \
  --src .venv/delegate/agx_arm_urdf \
  --out integrations/ui/assets/arms
```

Outputs also land in `tools/arm_models/preview/` (`*_preview.png`, `*_uv_atlas.png`)
for visual review.  See `tools/arm_models/README.md` for the full pipeline notes
and `tests/test_arm_models.py` for the asset checks.

## Viewer contract

`integrations/ui` loads `arm.json`'s `model3d` field via
`GET /api/arms/<id>/model`.  Joint nodes are named `jointN` and expose:

```json
{
  "axis": [x, y, z],
  "axis_local": [x, y, z],
  "lower": -2.7,
  "upper": 2.7,
  "type": "revolute",
  "joint_index": 1
}
```

`lower` / `upper` are radians.  `axis` is the rotation axis in the joint-node
parent frame, matching the viewer’s
`node.quaternion = setFromAxisAngle(axis, q).multiply(rest)` update
(`rest` is the joint-origin rotation baked into the GLB node).
`axis_local` is the raw URDF axis (typically `[0, 0, 1]`).
