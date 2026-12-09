# 工作台 / Workbench

中文在前，English follows.

---

## 概述

工作台是 `ra-console` 默认打开的浏览器页面（<http://127.0.0.1:8080>），一套
VS Code 风格的操作台：活动栏、侧边栏视图、编辑器组、底部面板、次侧边栏对话和
状态栏。它和模拟臂、回放相机说的是同一套协议（见
[architecture.md](architecture.md)、[broker-protocol.md](broker-protocol.md)、
[camera-protocol.md](camera-protocol.md)），因此不接机械臂也能完整体验。

## 打开方式

三个终端（与 README 快速上手相同）：

```bash
# 终端 1 —— 模拟机械臂 owner
ra-armd --backend sim

# 终端 2 —— 合成深度相机
ra-camera-replay

# 终端 3 —— 工作台服务
ra-console
```

浏览器打开 <http://127.0.0.1:8080>（端口由 `RA_CONSOLE_PORT` / `--port`
决定，见 [console.md](console.md)）。第一次打开时编辑器区是相机标签页；
以前保存过的标签页、分栏和主题会自动恢复。

## 界面布局

### 活动栏（Activity bar）

从上到下：**机械臂 / Arms**、**模型算法 / Algorithms**、**程序 / Programs**、
（空隙）、**Agent 对话 / Chat**、**设置 / Settings**。前三个和设置切换侧边栏
视图；对话按钮开关次侧边栏。再点一次当前视图会收起侧边栏。

### 侧边栏视图（Side bar）

| 视图 | 内容 |
|---|---|
| 机械臂 / Arms | 技能包列表：搜索筛选、导入 .zip、全选 / 取消选择 / 反选、启用复选框；行上显示名称、厂商 · 轴数、简介，导入的包带「导入 / Imported」徽标。点一行打开该型号的 `SKILL.md` 文档标签页。标题旁显示「启用数 / 总数」。 |
| 模型算法 / Algorithms | 按 **视觉模型 / Vision**、**控制策略 / Policies**、**内置算法 / Built-in**（其余归「其他 / Other」）分组；每行有状态徽标（见下文「算法状态」）和启用复选框，支持导入 .zip 与全选 / 取消选择 / 反选。点一行打开算法文档。 |
| 程序 / Programs | 分「示例 / Examples」（`examples/blocks/`）和「我的 / Mine」（`$RA_DATA_DIR/programs/`）两组；「新建程序」创建空白积木程序，点一行在编辑器组里打开。 |
| 设置 / Settings | Agent 对话配置（Base URL / 模型 / API Key）、外观（跟随系统 / 深色 / 浅色）、本机服务链接（broker、相机等，来自 `/api/config`）。 |

侧边栏宽度可拖拽，双击复位；标题栏有刷新按钮（仅当视图支持刷新时显示）和
收起按钮。

### 编辑器组（Editor groups）

中央是两个编辑器组（A / B）加一条可拖拽的分隔条（`Ctrl+\` 拆分 / 合并）。
标签页可以在两个组之间拖动，中键点击或 `Ctrl+W` 关闭。三种编辑器：

- **相机 / Camera** —— 逐帧拉取 `/camera.jpg`，彩色 / 深度切换，适应 / 填充，
  保存快照，画面角上是紧凑的关节 + 末端读数；相机不可用时显示离线占位。
- **Scratch 积木程序** —— Blockly（zelos 渲染）的积木编辑器。工具栏：
  程序名、**校验 / Validate**、仿真场景下拉、**仿真 / Simulate**、
  **执行 / Execute**（主按钮，先校验再弹确认框）、**保存 / Save**、
  **导出 JSON / Export**、缩放到全部积木。未保存的修改会留本地草稿，
  重新打开时恢复；保存后写入 `$RA_DATA_DIR/programs/<name>.json`
  （程序名限 1..64 个字母、数字、下划线或短横线）。
- **文档 / Document** —— 机械臂技能或算法的 Markdown 说明（渲染器不执行 HTML）。

### 底部面板（Bottom panel）

两个标签：

- **日志 / Log** —— 服务端日志环形缓冲（`GET /api/logs`）加 SSE `log` 事件；
  按级别（全部 / 信息 / 警告 / 错误）和来源（全部 / broker / job / chat /
  camera / ui）筛选，自动滚动、复制、清空。
- **输出 / Output** —— 校验、仿真、执行、保存、对话等操作的结果卡片
  （完成 / 失败 / 警告 / 信息徽标，含事实、警告和 JSON）。有结果时面板自动
  打开并切到输出标签。

面板高度可拖拽，双击复位。

### 次侧边栏：Agent 对话（Chat）

右侧是 DeepSeek 对话面板：消息列表（轻量 Markdown）、可折叠的工具调用行、
运动确认卡片，回答通过 SSE 流式返回。头部有「新对话」和「停止」按钮；
输入框 `Enter` 发送、`Shift+Enter` 换行。没有 API Key 时顶部横幅提示会
退回规则解析器，并提供「设置」按钮。

### 状态栏（Status bar）

从左到右：broker 连接状态、机械臂型号（点击打开机械臂视图）、运行状态
（**就绪 / Ready**、**只读 / Dry run**、**已停止 / Stopped**、**急停 /
E-stop**、**未连接 / Offline**）、运行中的任务进度（步骤数或事件数）、
相机状态、主题切换按钮，以及最右侧的 **急停 / E-stop** 按钮（无确认步骤，
直接下发）。`?mock=1` 时状态栏多一个 `mock` 标记。

布局、可见性、分栏、主题和已打开的相机 / 积木标签页都保存在浏览器
`localStorage`（`ra.wb.*`）里，刷新后恢复。

## 快捷键

`Ctrl` 在 macOS 上对应 `Cmd`。

| 快捷键 | 作用 |
|---|---|
| `Ctrl+B` | 显示 / 隐藏侧边栏 |
| `Ctrl+Alt+B` | 显示 / 隐藏次侧边栏（Agent 对话） |
| `Ctrl+J` | 显示 / 隐藏底部面板 |
| `Ctrl+\` | 拆分 / 合并编辑器组 |
| `Ctrl+S` | 保存当前积木程序 |
| `Ctrl+W` | 关闭当前标签页 |
| `Esc` | 发送「停止」（有对话框打开时是取消对话框） |
| `F6` | 焦点在侧边栏 → 编辑器 → 面板 → 对话之间循环 |
| `Enter`（对话输入框） | 发送；`Shift+Enter` 换行 |
| `←` / `→`（标签栏） | 切换标签；`Enter` / `Space` 激活；`Delete` 或 `Ctrl+W` 关闭；中键点击关闭 |

确认对话框：`Enter` 确认，`Esc` 取消。

## DeepSeek 对话配置

配置按「先命中先生效」的顺序（详见 [chat.md](chat.md)）：

1. 环境变量：`DEEPSEEK_API_KEY`（永远优先）、`RA_CHAT_BASE_URL`、
   `RA_CHAT_MODEL`、`RA_CHAT_TIMEOUT`（秒，默认 90）；
2. `$RA_DATA_DIR/settings.json` 的 `chat` 段：
   `{"base_url": "...", "model": "...", "api_key": "..."}`；
3. 内置默认值：`https://api.deepseek.com`、`deepseek-flash`
   （可用模型还有 `deepseek-v4-pro`）。

在 **设置 / Settings** 视图里填 Base URL、模型和 API Key 后点「保存」即可：
Key 留空表示保持不变；环境变量优先于设置页。保存后状态行显示 Key 来源
（环境变量 / 设置）。

**Key 的安全边界**：接口只返回 `has_key`（布尔）和 `source`
（`env` / `settings` / `none`），Key 本身从不返回、从不写日志、从不进事件；
错误字符串在离开模块前会被替换为 `***`。`settings.json` 原子写入，POSIX
下尽力 `chmod 0600`。

**没有 Key 时**：对话自动退回离线的规则解析器（支持「向上 2 厘米」
「turn left 5」这类中英文短指令），并提示 DeepSeek 未配置。

**对话与运动**：`POST /api/chat` 开始一轮，回答经 `/api/events` 流式推送
（`chat_delta` / `chat_tool` / `chat_pending` / `chat_done` / `chat_error`）。
只读和预览类工具立即执行并显示为可折叠的「调用」行；**任何运动类动作都不会
直接执行**，而是变成「需要确认」卡片，只有操作者点 **执行 / Run** 之后才下发，
**拒绝 / Decline** 或 180 秒超时则取消。运行中可用「停止」按钮取消本轮。

## Scratch 积木 ↔ blocks JSON 对照

程序格式是 `{"version": 1, "blocks": [...]}`（执行器与限制见
[blocks.md](blocks.md)）。编辑器把工作区生成这个 JSON，也能把它加载回积木。
工具箱分六类：运动、控制、感知、夹爪、示教点、运算。

| Scratch 积木（Blockly 类型） | blocks JSON | 说明 |
|---|---|---|
| 当 ▶ 开始 / when start（`wb_start`） | 不进 JSON，`blocks` 从它下面开始 | 必须有且只能有一个 |
| 移动 / move `方向` `毫米`（`wb_move`） | `{"move": "forward", "mm": 20}` | 方向取 `forward/back/left/right/up/down`（前进/后退/左移/右移/上升/下降）；`mm` > 0；基座坐标系平移，保持姿态 |
| 旋转 / turn `方向` `度`（`wb_turn`） | `{"turn": "left", "deg": 5}` | 相对 J1 转动；`deg` > 0；俯视左转是逆时针 |
| 去示教点 / go to point `名称`（`wb_goto`） | `{"goto": "pick"}` | 示教保存的 7 轴位姿 |
| 接近 / approach `示教点/测距` `名称`，距离 / 容差 / 步长 / 最大步数（`wb_approach`） | `{"approach": {"waypoint": "pre_grasp"}, "distance_mm": 3, "tolerance_mm": 0.3, "step_mm": 5, "max_steps": 6}` | 测距源写 `{"range": "tof_down"}`；容差必须小于距离；`max_steps` 为 1..64 的整数 |
| 如果 / if `条件`，那么 / 否则（`wb_if`） | `{"if": {...}, "then": [...], "else": [...]}` | 读一次观测，执行一个分支 |
| 重复直到 / repeat until `条件`，最大步数 `n`，执行（`wb_until`） | `{"until": {...}, "do": [...], "max_steps": 4}` | 先检查条件再执行；`do` 至少含一个积木 |
| 靠近示教点 / near waypoint `名称` `毫米`（`wb_cond_waypoint`） | `{"near_waypoint": "pick", "mm": 5}` | 末端到示教点的 3D 距离 |
| 识别到 / recognized `名称` 置信度 ≥ `数值`（`wb_cond_recognized`） | `{"recognized": "part_a", "min_confidence": 0.9}` | `min_confidence` 在 0..1 |
| 接近物体 / near object `名称` `毫米`（`wb_cond_object`） | `{"near_object": "part_a", "mm": 20}` | 标定后的工具到目标距离 |
| 运算 / Operators：`math_number`、`math_whole_number` | 只作为数字输入出现在上面的积木里 | `max_steps` 用整数块 |

约束（生成器和服务端校验一致）：名称 1..64 个字符；毫米 / 度数必须大于 0；
容差小于距离；`max_steps` 是 1..64 的整数；嵌套最多 8 层；任意执行路径的
积木访问不超过 128 次；未知字段、非法数值一律拒绝。JSON 里的方向词中英文
均可，Scratch 下拉框写入的是英文值。程序格式 v1 没有夹爪步骤（工具箱
「夹爪」分类里只有提示），需要夹爪动作时用机械臂技能里的动作。

## 机械臂技能与算法状态

**机械臂 / Arms** 视图的每一行是 `examples/arms/<id>/` 下的技能包
（`arm.json` + `SKILL.md`，内置 AgileX NERO 七轴和 AgileX Piper 六轴，
见 [arm-skills.md](arm-skills.md)）。启用复选框决定 agent 能列出哪些型号；
导入的 .zip 带「导入 / Imported」徽标；自定义图标放
`$RA_DATA_DIR/arm-icons/<id>.png`（不超过 64 KB）。点击行打开该型号的
操作说明（`SKILL.md`）。

**模型算法 / Algorithms** 视图的状态徽标（悬停看 `status_detail`）：

| 状态 | 徽标 | 含义 |
|---|---|---|
| `ready` | 就绪 / Ready | 依赖和权重齐备 |
| `missing-weights` | 缺权重 / Missing weights | `weights.path` 不存在，`status_detail` 指出放置位置 |
| `missing-deps` | 缺依赖 / Missing deps | `requires` 里有模块未安装，`status_detail` 列出模块名 |
| `interface-only` | 仅接口 / Interface only | 只声明了接口约定，尚未接入 |
| `error` | 出错 / Error | 包非法，原因在 `error` / `status_detail` |

算法包放在 `examples/algos/<id>/`，包格式、状态判定顺序和内置清单见
[algorithms.md](algorithms.md)。

## 查询参数

| 参数 | 作用 |
|---|---|
| `?mock=1` | 新端点返回预置数据（对话、算法、程序、设置、积木运行、日志），便于在后端接口就绪前预览界面；机械臂状态、相机和 broker 控制仍然走真实服务。状态栏会出现 `mock` 标记；首次打开时会并排展示相机和 `square` 示例程序 |
| `?theme=light` / `?theme=dark` | 覆盖已保存的主题（否则用设置页的「跟随系统 / 深色 / 浅色」） |
| `?view=arms` / `algos` / `programs` / `settings` | 打开时直接展开对应的侧边栏视图 |
| `?program=<名称>` | 打开时在 Scratch 标签页里加载该程序 |

同页还兼容旧的紧凑面板：`?compact=1` 或 `?skin=codex` / `dsh` / `mcp` /
`web` 会退回单面板页面（见 [console.md](console.md)）。

## 安全注意事项

- 状态栏 **急停 / E-stop** 没有确认步骤，直接发送 `estop` 并锁存：检查
  机械臂后必须人工重启 `ra-armd` 才能恢复，页面上无法解锁。
- `Esc` 等价于「停止」：停止当前运动并保持位姿，从不让关节掉电（disable）。
- **执行 / Execute** 走两步：先校验整个程序（含不会走到的分支），再弹出
  危险样式的确认框（积木数、最坏访问次数、警告），确认后才以 `execute`
  模式下发。仿真只走运动学场景，不产生真实运动。
- 对话里所有运动类动作都停在确认卡片上（执行 / Run 才下发），拒绝或超时
  等于什么都没发生；只读和预览类工具才会立即运行。
- 服务端默认只预览：真机后端必须 `ra-armd --backend nero|piper --execute`
  才接受运动；软限位（模型限位内收 3°）、单步 60° 保护、8° 超前上限、
  指令 TTL 等钳位在 `ra-armd` 一侧，详见 [safety.md](safety.md)。
  软件保护不能替代物理急停、清空工作区和在场的操作者。

## 相关文档

- [console.md](console.md) —— 控制台服务、HTTP API、套件导航
- [chat.md](chat.md) —— DeepSeek 对话协议、配置与模型
- [blocks.md](blocks.md) —— 积木程序格式、校验限制、示例
- [arm-skills.md](arm-skills.md) —— 机械臂技能包
- [algorithms.md](algorithms.md) —— 算法包与状态
- [motions.md](motions.md) —— 预录动作库
- [safety.md](safety.md) —— 安全钳位与操作规程

---

# Workbench

## Overview

The workbench is the page `ra-console` serves at
<http://127.0.0.1:8080>: a VS Code-style operating surface with an activity
bar, side bar views, editor groups, a bottom panel, a chat side bar and a
status bar. It speaks the same protocols as the simulated arm and the replay
camera (see [architecture.md](architecture.md),
[broker-protocol.md](broker-protocol.md), [camera-protocol.md](camera-protocol.md)),
so the whole stack runs before any arm is connected.

## How to open it

Three terminals (same as the README quick start):

```bash
# terminal 1 — simulated arm owner
ra-armd --backend sim

# terminal 2 — synthetic depth camera
ra-camera-replay

# terminal 3 — workbench server
ra-console
```

Then browse to <http://127.0.0.1:8080> (port from `RA_CONSOLE_PORT` /
`--port`, see [console.md](console.md)). A fresh visit opens the camera tab;
previously saved tabs, splits and theme are restored automatically.

## Layout

### Activity bar

Top to bottom: **Arms (机械臂)**, **Algorithms (模型算法)**,
**Programs (程序)**, (spacer), **Chat (Agent 对话)**, **Settings (设置)**.
The first three and Settings switch the side bar view; Chat toggles the
secondary side bar. Clicking the active view again hides the side bar.

### Side bar views

| View | Content |
|---|---|
| Arms | Arm skill packages: filter box, .zip import, select all / deselect / invert, enable checkboxes; rows show name, vendor · DoF, summary and an "导入 / Imported" badge for imported packages. Clicking a row opens that model's `SKILL.md` as a document tab. The header count shows "enabled / total". |
| Algorithms | Grouped as **Vision (视觉模型)**, **Policies (控制策略)**, **Built-in (内置算法)** (anything else goes to "Other / 其他"); each row has a status badge (see "Arm skills and algorithm statuses" below) and an enable checkbox, plus .zip import and select all / deselect / invert. Clicking a row opens the algorithm document. |
| Programs | Two groups: **Examples (示例)** (`examples/blocks/`) and **Mine (我的)** (`$RA_DATA_DIR/programs/`). "New program" creates an empty block program; clicking a row opens it in an editor group. |
| Settings | Agent chat configuration (Base URL / model / API key), appearance (Auto / Dark / Light) and local-service links (broker, camera, … from `/api/config`). |

The side bar is resizable by dragging (double-click resets); the header has a
refresh button (shown only when the view supports refresh) and a collapse
button.

### Editor groups

The center holds two editor groups (A / B) with a draggable split
(`Ctrl+\` splits / joins). Tabs can be dragged between groups; middle-click or
`Ctrl+W` closes one. Three editor kinds:

- **Camera (相机)** — pulls `/camera.jpg` frame by frame, colour / depth
  toggle, fit / fill, snapshot download and a compact joint + end-effector
  overlay; an offline placeholder when the camera is unreachable.
- **Scratch block program** — a Blockly editor (zelos renderer). Toolbar:
  program name, **Validate (校验)**, simulation-scene picker,
  **Simulate (仿真)**, **Execute (执行)** (primary button; validates first,
  then asks in a confirmation dialog), **Save (保存)**,
  **Export JSON (导出 JSON)** and zoom-to-fit. Unsaved edits keep a local
  draft that is restored on reopen; saving writes
  `$RA_DATA_DIR/programs/<name>.json` (name: 1..64 letters, digits, `_` or
  `-`).
- **Document (文档)** — the Markdown guide of an arm skill or algorithm (the
  renderer never evaluates HTML).

### Bottom panel

Two tabs:

- **Log (日志)** — the server-side log ring buffer (`GET /api/logs`) plus
  live SSE `log` events; filter by level (all / info / warn / error) and
  source (all / broker / job / chat / camera / ui), with auto-scroll, copy
  and clear.
- **Output (输出)** — result cards for validate, simulate, execute, save and
  chat actions (Done / Failed / Warning / Info badges, facts, warnings and
  JSON). A new result opens the panel on this tab automatically.

Panel height is draggable (double-click resets).

### Secondary side bar: Chat

The right side bar is the DeepSeek assistant: a message list with light
Markdown, collapsible tool-call rows and confirmation cards for motions;
answers stream in over SSE. The header has "New chat" and "Stop" buttons; the
composer sends on `Enter` and inserts a newline on `Shift+Enter`. Without an
API key a banner says the chat falls back to the rule parser and offers a
"Settings" button.

### Status bar

Left to right: broker connection, arm model (click opens the Arms view),
run state (**Ready (就绪)**, **Dry run (只读)**, **Stopped (已停止)**,
**E-stop (急停)**, **Offline (未连接)**), the running job's progress (step
count or event count), camera state, a theme toggle, and on the far right the
**E-stop (急停)** button — sent with no confirmation step. `?mock=1` adds a
`mock` tag to the bar.

Layout, visibility, split, theme and the open camera / scratch tabs persist in
browser `localStorage` (`ra.wb.*`) and survive a reload.

## Keyboard shortcuts

`Ctrl` maps to `Cmd` on macOS.

| Shortcut | Action |
|---|---|
| `Ctrl+B` | Show / hide the side bar |
| `Ctrl+Alt+B` | Show / hide the secondary side bar (chat) |
| `Ctrl+J` | Show / hide the bottom panel |
| `Ctrl+\` | Split / join the editor groups |
| `Ctrl+S` | Save the active block program |
| `Ctrl+W` | Close the active tab |
| `Esc` | Send "stop" (with a dialog open, it cancels the dialog) |
| `F6` | Cycle focus: side bar → editor → panel → chat |
| `Enter` in the chat composer | Send (`Shift+Enter` for a newline) |
| `←` / `→` in the tab strip | Move between tabs; `Enter` / `Space` activates; `Delete` or `Ctrl+W` closes; middle-click closes |

Confirmation dialogs: `Enter` confirms, `Esc` cancels.

## DeepSeek chat configuration

Configuration is first-hit-wins (details in [chat.md](chat.md)):

1. environment: `DEEPSEEK_API_KEY` (always wins), `RA_CHAT_BASE_URL`,
   `RA_CHAT_MODEL`, `RA_CHAT_TIMEOUT` (seconds, default 90);
2. the `chat` section of `$RA_DATA_DIR/settings.json`:
   `{"base_url": "...", "model": "...", "api_key": "..."}`;
3. built-in defaults: `https://api.deepseek.com`, `deepseek-flash`
   (`deepseek-v4-pro` is the other known model id).

Fill in Base URL, model and API key in the **Settings** view and press Save:
a blank key keeps the stored one; the environment variable beats the saved
settings. The status line shows where the key came from (environment /
settings).

**Key handling**: endpoints return only `has_key` (boolean) and `source`
(`env` / `settings` / `none`) — the key itself is never returned, never
logged and never placed in an event; error strings are scrubbed to `***`
before they leave the module. `settings.json` is written atomically with a
best-effort `chmod 0600` on POSIX.

**Without a key** the chat falls back to the offline rule parser (short
Chinese or English commands like "up 2 cm" / "turn left 5") and notes that
DeepSeek is not configured.

**Chat and motion**: `POST /api/chat` starts a turn and the answer streams on
`/api/events` (`chat_delta` / `chat_tool` / `chat_pending` / `chat_done` /
`chat_error`). Read-only and preview tools run immediately and appear as
collapsible "Called" rows; **no motion action ever runs from the model** —
each one becomes a "Needs confirmation" card and is only sent after the
operator presses **Run (执行)**. **Decline (拒绝)** or a 180-second timeout
cancels it. "Stop" cancels the running turn.

## Scratch blocks ↔ blocks JSON

A program is `{"version": 1, "blocks": [...]}` (executor semantics and
limits in [blocks.md](blocks.md)). The editor generates that JSON from the
workspace and loads it back. The toolbox has six categories: Motion, Control,
Sensing, Gripper, Points, Operators.

| Scratch block (Blockly type) | blocks JSON | Notes |
|---|---|---|
| when start (当 ▶ 开始, `wb_start`) | not in the JSON; `blocks` starts below it | exactly one required |
| move `dir` `mm` (移动, `wb_move`) | `{"move": "forward", "mm": 20}` | `dir` is `forward/back/left/right/up/down`; `mm` > 0; orientation-preserving move in the base frame |
| turn `dir` `deg` (旋转, `wb_turn`) | `{"turn": "left", "deg": 5}` | relative J1 rotation; `deg` > 0; left is counter-clockwise seen from above |
| go to point `name` (去示教点, `wb_goto`) | `{"goto": "pick"}` | taught 7-joint pose |
| approach `waypoint/range` `name` + distance / tolerance / step / max steps (接近, `wb_approach`) | `{"approach": {"waypoint": "pre_grasp"}, "distance_mm": 3, "tolerance_mm": 0.3, "step_mm": 5, "max_steps": 6}` | range source writes `{"range": "tof_down"}`; tolerance must be smaller than distance; `max_steps` is an integer 1..64 |
| if `cond` then / else (如果, `wb_if`) | `{"if": {...}, "then": [...], "else": [...]}` | reads one observation, runs one branch |
| repeat until `cond`, max steps `n`, do (重复直到, `wb_until`) | `{"until": {...}, "do": [...], "max_steps": 4}` | checks the condition first; `do` needs at least one block |
| near waypoint `name` `mm` (靠近示教点, `wb_cond_waypoint`) | `{"near_waypoint": "pick", "mm": 5}` | 3-D link7-to-taught-pose distance |
| recognized `name` confidence ≥ `value` (识别到, `wb_cond_recognized`) | `{"recognized": "part_a", "min_confidence": 0.9}` | `min_confidence` is 0..1 |
| near object `name` `mm` (接近物体, `wb_cond_object`) | `{"near_object": "part_a", "mm": 20}` | calibrated tool-to-target distance |
| Operators: `math_number`, `math_whole_number` | numbers plugged into the blocks above | `max_steps` uses the whole-number block |

Limits (generator and server agree): names are 1..64 characters; mm / deg
values must be greater than 0; tolerance < distance; `max_steps` is an
integer 1..64; nesting is at most 8 levels; any execution path visits at most
128 blocks; unknown fields and invalid values are rejected. Direction words
in the JSON may be Chinese or English; the Scratch dropdowns write the
English values. Program format v1 has no gripper step (the toolbox "Gripper"
category only says so) — use an arm-skill gripper motion instead.

## Arm skills and algorithm statuses

Each row in the **Arms** view is a skill package under `examples/arms/<id>/`
(`arm.json` + `SKILL.md`; built-ins are AgileX NERO 7-DoF and AgileX Piper
6-DoF — see [arm-skills.md](arm-skills.md)). The enable checkbox decides
which models the agent may list; imported .zip packages carry an
"Imported (导入)" badge; custom icons go to
`$RA_DATA_DIR/arm-icons/<id>.png` (64 KB max). Clicking a row opens that
model's operating guide (`SKILL.md`).

Status badges in the **Algorithms** view (hover for `status_detail`):

| Status | Badge | Meaning |
|---|---|---|
| `ready` | Ready (就绪) | dependencies and weights are present |
| `missing-weights` | Missing weights (缺权重) | `weights.path` does not exist; `status_detail` says where to put it |
| `missing-deps` | Missing deps (缺依赖) | a module from `requires` is missing; `status_detail` lists them |
| `interface-only` | Interface only (仅接口) | the contract is declared but not wired in |
| `error` | Error (出错) | invalid package; the reason is in `error` / `status_detail` |

Algorithm packages live under `examples/algos/<id>/`; the package format,
status precedence and the built-in list are in
[algorithms.md](algorithms.md).

## Query options

| Option | Effect |
|---|---|
| `?mock=1` | The newer endpoints serve canned data (chat, algorithms, programs, settings, block runs, logs) so the UI can be previewed before those backend tasks land; arm state, camera and the broker controls still hit the real services. A `mock` tag appears in the status bar; a first visit opens the camera and the `square` example side by side |
| `?theme=light` / `?theme=dark` | Overrides the saved theme (otherwise the Settings view's Auto / Dark / Light applies) |
| `?view=arms` / `algos` / `programs` / `settings` | Opens that side bar view on load |
| `?program=<name>` | Opens that program in a Scratch tab on load |

The same page still serves the earlier compact panel as an escape hatch:
`?compact=1` or `?skin=codex` / `dsh` / `mcp` / `web` (see
[console.md](console.md)).

## Safety notes

- The status bar **E-stop (急停)** has no confirmation step: it sends `estop`
  and latches. After inspecting the arm you must restart `ra-armd` by hand;
  the page cannot clear it.
- `Esc` equals "stop": it stops the current motion and holds the pose; it
  never disables joints.
- **Execute (执行)** is two-step: the whole program is validated first
  (including branches that will not be taken), then a danger-styled dialog
  shows the block count, worst-case visits and warnings before anything is
  sent with `execute`. Simulate only runs a kinematic scene — no real motion.
- In chat, every motion action waits on its confirmation card (Run sends it);
  declining or letting it time out sends nothing. Only read-only and preview
  tools run immediately.
- The server previews by default: real backends need
  `ra-armd --backend nero|piper --execute` before they accept motion. Soft
  limits (model limits minus a 3° margin), the 60° step guard, the 8° lead
  cap and command TTLs live in `ra-armd` — see [safety.md](safety.md).
  Software guards never replace a physical e-stop, a clear workspace and an
  operator who is watching.

## See also

- [console.md](console.md) — console server, HTTP API, suite navigation
- [chat.md](chat.md) — DeepSeek chat protocol, configuration, model ids
- [blocks.md](blocks.md) — block program format, validation limits, examples
- [arm-skills.md](arm-skills.md) — arm skill packages
- [algorithms.md](algorithms.md) — algorithm packages and statuses
- [motions.md](motions.md) — the pre-recorded motion library
- [safety.md](safety.md) — clamp chain and operating procedure
