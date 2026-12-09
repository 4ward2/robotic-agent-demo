# Algorithms

Each algorithm (vision model, policy or built-in tool) ships as a self-contained
**algorithm package** that the user enables or disables in a list. Nothing from
a package is injected into the agent's global context: the agent lists enabled
algorithms and loads exactly one `SKILL.md` on demand. Nothing is enabled until
the user selects it — same rule as the arm skills (`docs/arm-skills.md`).

## Package format

A package is a directory named by its id (lowercase, `^[a-z0-9][a-z0-9._-]{0,40}$`,
dots allowed so model names like `sam2.1-hiera-tiny` work):

```
<id>/
  algo.json    machine-readable description
  SKILL.md     operating guide for an LLM (YAML frontmatter + prose)
  icon.svg     line-art glyph (24x24, currentColor stroke)
```

### `algo.json`

```json
{
  "format": "robot-agent-algo/1",
  "id": "csrt-tracker",
  "name": "CSRT Tracker",
  "kind": "builtin",
  "vendor": "robot-agent-demo",
  "version": "1.0.0",
  "license": "MIT",
  "summary": {
    "zh": "CSRT 短期跟踪与模板重检测",
    "en": "CSRT short-term tracking with template re-detection"
  },
  "tags": ["vision", "tracking"],
  "requires": ["cv2"],
  "weights": null,
  "entrypoint": "robot_agent/vision/tracker.py",
  "runtime": "ready",
  "icon": "icon.svg"
}
```

- `format` must be `robot-agent-algo/1`.
- `kind` is `vision`, `policy` or `builtin`.
- `license` is the upstream license string; if you cannot determine it, write
  `see upstream` rather than guessing.
- `summary` is a one-line bilingual description (`zh` / `en`).
- `requires` lists **python module names** (e.g. `cv2`, not `opencv-python`)
  checked with `importlib.util.find_spec`.
- `weights` is `null` or `{"path", "size_mb", "source"}`. `path` is relative to
  `robot_agent.config.models_dir()` (default `./models`, override with
  `RA_MODELS_DIR`) and must not escape it; `source` is the upstream page URL.
- `entrypoint` is a module or script path in this repo (`robot_agent/…` or
  `tools/…`), or `null` for interface-only packages.
- `runtime` is `ready` (wired into the repo) or `interface-only` (contract
  declared, not connected yet).

### `SKILL.md`

YAML frontmatter with exactly `name` (e.g. `csrt-tracker`) and `description`
(one sentence saying when to load it), then a short guide for an LLM: what the
algorithm does, inputs/outputs, how to run it in this repo, and known limits.

## Status

`list()` computes a status per package, in this order of precedence:

| status | meaning |
|--------|---------|
| `error` | invalid package; `error` / `status_detail` carry the reason |
| `interface-only` | `runtime` says the contract is declared but not wired in |
| `missing-deps` | a module in `requires` is missing; `status_detail` lists them |
| `missing-weights` | `weights.path` does not exist; `status_detail` says where to put it |
| `ready` | everything needed is present |

An icon override in `$RA_DATA_DIR/algo-icons/<id>.(png|webp|jpg|jpeg|svg)` wins
over the package icon. `icon_path(id)` returns `(path, mime)` or `None`.

## Built-in packages

| id | kind | vendor | license | entrypoint | runtime |
|----|------|--------|---------|------------|---------|
| `dinov3-vits16` | vision | Meta | DINOv3 License | `robot_agent/vision/features.py` | ready |
| `fastsam-s` | vision | Ultralytics | AGPL-3.0 | `robot_agent/vision/proposals.py` | ready |
| `sam2.1-hiera-tiny` | vision | Meta | Apache-2.0 | — | interface-only |
| `depth-anything-v2-metric-indoor-small` | vision | Depth Anything | see upstream | `robot_agent/vision/distance.py` | interface-only |
| `act` | policy | Tony Zhao et al. | see upstream | — | interface-only |
| `smolvla` | policy | Hugging Face | see upstream | — | interface-only |
| `diffusion-policy` | policy | Chi et al. | see upstream | — | interface-only |
| `csrt-tracker` | builtin | robot-agent-demo | MIT | `robot_agent/vision/tracker.py` | ready |
| `grabcut-segmenter` | builtin | robot-agent-demo | MIT | `robot_agent/vision/segmenter.py` | ready |
| `object-memory` | builtin | robot-agent-demo | MIT | `robot_agent/vision/memory.py` | ready |
| `hand-eye-calibration` | builtin | robot-agent-demo | MIT | `tools/camera_gripper_calibrate.py` | ready |
| `table-plane-fit` | builtin | robot-agent-demo | MIT | `tools/plane_check.py` | ready |
| `vertical-ik` | builtin | robot-agent-demo | MIT | `tools/vertical_ik.py` | ready |

They live in `examples/algos/<id>/`. Weight paths and download commands are in
`models/README.md`; the vision pipeline behind them is documented in
`docs/vision.md`. The three policy packages describe imitation-learning / VLA
policies that are to be connected via LeRobot — their entrypoint is `null`
today. `object-memory` needs the `dinov3-vits16` weights.

## Importing a package

```python
from robot_agent.algos import AlgoRegistry

reg = AlgoRegistry()

reg.import_package("path/to/my-algo")          # directory
reg.import_package("my-algo.zip", overwrite=True)
reg.list()             # built-ins first, then by name
reg.get("my-algo")     # full description incl. requires/weights/entrypoint
reg.doc_text("my-algo")
reg.icon_path("my-algo")
reg.enable(["csrt-tracker"])                   # persisted atomically
```

Import accepts a directory or a `.zip`, validates `algo.json` and the
`SKILL.md` frontmatter, and copies the package into `$RA_DATA_DIR/algos/<id>`.
Ids that collide with a built-in are rejected; an existing imported id needs
`overwrite=True`. Zip import refuses absolute paths, `..` segments, symlinks,
more than 200 entries or more than 20 MB uncompressed. `remove(id)` deletes
imported packages only.

Invalid packages never crash `list()`; they appear with status `error` and an
`error` field so a broken import is visible instead of fatal.

## Enabled set

State lives in `$RA_DATA_DIR/algos-enabled.json` (written atomically). The
default is **nothing enabled**, including built-ins that are `ready` on this
machine. `set_enabled` / `enable` / `disable` / `select_all` / `deselect_all` /
`invert` mirror the arm registry exactly.
