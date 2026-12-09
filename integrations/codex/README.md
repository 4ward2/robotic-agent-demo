# Robot Agent — Codex 本地插件 / Codex local plugin

## 中文

把本仓库的机械臂 MCP 服务器接进 Codex 桌面版：面板、机械臂技能侧栏和工具卡片都
复用共享界面核心，动作先预览、再经宿主批准后执行。

### 前置条件

1. Python 环境安装本仓库（含 MCP 与相机依赖），保证下面的命令可用：

   ```bash
   pip install -e ".[mcp,camera]"
   python -m robot_agent.mcp.arm_server   # 能作为 stdio MCP 服务器启动
   ```

2. 机械臂服务已在本机运行：

   ```bash
   ra-armd --backend sim     # 或接真机；默认 127.0.0.1:7789
   ra-camera-replay          # 或 ra-camera；默认 127.0.0.1:7777
   ra-console              # 可选：浏览器里看同一套面板
   ```

3. 至少启用一个机械臂技能（NERO 或 Piper）。可以在控制台/DSH 的
   “机械臂技能 / Arm skills” 里勾选，或调用 MCP 工具
   `arm_select_skills(action="enable", ids=["nero"])`。

### 安装

```bash
codex plugin marketplace add ./integrations/codex
codex plugin add robot-agent@robot-agent-local
```

安装后可用的内容：

- **面板**（MCP App，`ui://robot-agent/panel`）：实时关节、软限位、相机、动作库与
  “机械臂技能”侧栏。
- **技能**：`skills/robot-agent/`（工作流程）、`skills/nero-arm/`、
  `skills/piper-arm/`。机械臂手册只在 `arm_load_skill` 时才进入上下文。
- **工具**：`arm_state`、`arm_motions`、`arm_skills`、`arm_load_skill`、
  `arm_select_skills` 等；动作类工具默认只预览。

### 批准与安全

`.mcp.json` 里 `default_tools_approval_mode` 是 `approve`，下列会动机器的工具改成
`prompt`，每次执行都要人工确认：

`arm_say`、`arm_play_motion`、`arm_run_blocks`、`arm_move_joints`、`arm_home`、
`arm_gripper`、`arm_import_skill`。

`arm_stop`、`arm_estop`、`arm_resume` 以及只读工具保持 `approve`，急停永远不询问。
真机默认 dry-run，`ra-armd --execute` 才会真正动作。

### 卸载

```bash
codex plugin remove robot-agent
codex plugin marketplace remove robot-agent-local
```

---

## English

Connect this repository's robot-arm MCP server to the Codex desktop app. The
panel, the arm-skill sidebar and the tool cards all use the shared UI core:
motions are previewed first and executed only after the host's approval.

### Prerequisites

1. Install this repository into the Python environment (MCP + camera extras) so
   the server below starts:

   ```bash
   pip install -e ".[mcp,camera]"
   python -m robot_agent.mcp.arm_server
   ```

2. Run the arm services locally:

   ```bash
   ra-armd --backend sim     # or real hardware; default 127.0.0.1:7789
   ra-camera-replay          # or ra-camera; default 127.0.0.1:7777
   ra-console              # optional: the same panel in a browser
   ```

3. Enable at least one arm skill (NERO or Piper), either from the
   “机械臂技能 / Arm skills” sidebar or with
   `arm_select_skills(action="enable", ids=["nero"])`.

### Install

```bash
codex plugin marketplace add ./integrations/codex
codex plugin add robot-agent@robot-agent-local
```

### What you get

- **Panel** (MCP App, `ui://robot-agent/panel`): live joints, soft limits,
  camera, motion library and the arm-skill sidebar with import/select actions.
- **Skills**: `skills/robot-agent/` (workflow), `skills/nero-arm/`,
  `skills/piper-arm/`. The arm guide enters the model context only through
  `arm_load_skill`.
- **Tools**: `arm_state`, `arm_motions`, `arm_skills`, `arm_load_skill`,
  `arm_select_skills`, plus the motion tools (preview by default).

### Approvals and safety

`default_tools_approval_mode` is `approve`; every motion-capable tool is
switched to `prompt`:

`arm_say`, `arm_play_motion`, `arm_run_blocks`, `arm_move_joints`, `arm_home`,
`arm_gripper`, `arm_import_skill`.

`arm_stop`, `arm_estop`, `arm_resume` and the read-only tools stay `approve`;
an emergency stop never waits for a prompt. Real arms start in dry run and only
move after `ra-armd --execute`.

### Uninstall

```bash
codex plugin remove robot-agent
codex plugin marketplace remove robot-agent-local
```

---

Generated arm skills come from `examples/arms/*/SKILL.md`; refresh them with:

```bash
node integrations/codex/sync.mjs
```
