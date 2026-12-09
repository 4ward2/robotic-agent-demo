# Arm skills

Each robot-arm type ships as a self-contained **skill package** that the user
enables or disables in a list (like an editor's extension sidebar). Nothing
from a package is injected into the agent's global context: the agent lists
enabled arm skills and loads exactly one `SKILL.md` on demand when it starts
working with that arm.

## Package format

A package is a directory named by its id (lowercase, `^[a-z0-9][a-z0-9-]{0,40}$`):

```
<id>/
  arm.json    machine-readable description
  SKILL.md    operating guide for an LLM (YAML frontmatter + prose)
  icon.svg    optional line-art glyph (24x24, currentColor stroke)
  motions/    optional extra motion JSON (built-ins use examples/motions)
```

### `arm.json`

```json
{
  "format": "robot-agent-arm/1",
  "id": "nero",
  "name": "AgileX NERO",
  "vendor": "AgileX Robotics",
  "vendor_zh": "松灵",
  "version": "1.0.0",
  "model": "nero",
  "backend": "nero",
  "joints": 7,
  "limits_deg": [[-155.0, 155.0], "..."],
  "home_deg": [0.0, "..."],
  "max_vel_deg_s": [20.0, "..."],
  "gripper": {"max_width_m": 0.10},
  "cartesian": true,
  "motions": ["nero-pick-demo", "nero-pick-demo-smooth"],
  "summary": {"zh": "七轴协作机械臂，支持笛卡尔指令与示教点", "en": "7-DoF arm, Cartesian commands and taught points"},
  "description": {"zh": "…", "en": "…"},
  "icon": "icon.svg"
}
```

- `format` must be `robot-agent-arm/1`.
- `backend` is the armd backend: `sim`, `nero` or `piper`.
- `joints` must equal the length of `limits_deg`, `home_deg` and
  `max_vel_deg_s`; each limit pair must satisfy `lo < hi` and `home_deg` must
  stay inside the limits. All angles are degrees.
- `gripper` is `{"max_width_m": …}` or `null`.
- `cartesian` marks arms whose agent supports Cartesian `arm_say` / IK.
- `motions` lists motion names from `examples/motions/` (or the package's own
  `motions/` folder) that fit this arm.
- `vendor_zh` is the Chinese vendor name; `summary` is a one-line bilingual
  description for the skills sidebar.
- `description` is bilingual (`zh` / `en`).

`list()` adds `dof_label` (`{"zh": "七轴", "en": "7-DoF"}`) derived from
`joints`, plus the resolved `icon` path and `icon_mime`. An icon override in
`$RA_DATA_DIR/arm-icons/<id>.(png|webp|jpg|svg)` wins over the package icon.


### `SKILL.md`

YAML frontmatter with exactly `name` (e.g. `nero-arm`) and `description` (one
sentence saying when to load it), then a concise operating guide: what the arm
is, joint count and units, a soft-limits table (hard limits minus the 3° soft
margin), the safe workflow, which MCP tools apply, and known caveats.

## Built-in packages

| id | name | model | joints | cartesian | location |
|----|------|-------|--------|-----------|----------|
| `nero` | AgileX NERO | nero | 7 | yes | `examples/arms/nero/` |
| `piper` | AgileX Piper | piper | 6 | no | `examples/arms/piper/` |

Their `arm.json` numbers mirror `robot_agent/arm/base.py` (`NERO`, `PIPER`).

## Importing a package

The registry API, the console HTTP API and the MCP tools all use the same
implementation:

```python
from robot_agent.arms import ArmRegistry

reg = ArmRegistry()

reg.import_package("path/to/my-arm")          # directory
reg.import_package("my-arm.zip", overwrite=True)
reg.list()            # built-ins first, then by name
reg.get("my-arm")     # full description incl. limits
reg.skill_text("my-arm")
reg.enable(["nero"])  # persisted to <data_dir>/arms-enabled.json
```

Console (`robot_agent.console.server`):

| route | purpose |
|-------|---------|
| `GET /api/arms` | `{arms: [...], enabled: [...]}` (rows include `vendor_zh`, `dof_label`, `summary`, `icon`, `icon_mime`) |
| `GET /api/arms/<id>/icon` | icon bytes with the resolved content type |
| `GET /api/arms/<id>/skill` | `SKILL.md` as `text/markdown` |
| `POST /api/arms/select` | `{action: set|enable|disable|all|none|invert, ids?}` |
| `POST /api/arms/import` | raw body, `Content-Type: application/zip`, max 20 MB |
| `POST /api/arms/<id>/remove` | delete an imported package |

MCP (`robot_agent.mcp.arm_server`): `arm_skills`, `arm_load_skill`,
`arm_select_skills`, `arm_import_skill`. `arm_skills` returns compact rows and
never the guide text; `arm_load_skill` is the only path that puts a `SKILL.md`
into the model context and refuses when that skill is not enabled.


Import accepts a directory or a `.zip`, validates `arm.json` and the
`SKILL.md` frontmatter, and copies the package into
`$RA_DATA_DIR/arms/<id>`. Ids that collide with a built-in are rejected; an
existing imported id needs `overwrite=True`. Zip import refuses absolute
paths, `..` segments, symlinks, more than 200 entries or more than 20 MB
uncompressed. `remove(id)` deletes imported packages only.

Invalid packages never crash `list()`; they appear with an `error` field so a
broken import is visible instead of fatal.

## Enabled set vs. global context

State lives in `$RA_DATA_DIR/arms-enabled.json` (written atomically). The
default is: nothing enabled. Enabling a skill only makes it *visible* — the
agent still does not receive its content up front. To work with a connected
arm the agent:

1. lists enabled skills (`list()` filtered by `enabled`),
2. picks the one whose `model` matches the broker (`active_arm_for(model)`),
3. loads its `SKILL.md` with `skill_text(id)` at the moment of use.

So arm documentation, limits and caveats enter the conversation exactly when
needed, and switching arms never mixes one arm's rules into another's session.
