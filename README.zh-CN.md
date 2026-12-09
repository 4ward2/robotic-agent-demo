# robotic-agent-demo

[English](README.md)

本仓库让大模型 Agent 通过 MCP 工具驱动 7 轴 AgileX NERO 或 6 轴 Piper 机械臂，以及奥比中光深度相机。自然语言指令、积木程序、手柄遥操作、浏览器控制台和相机服务都连到同一个 arm broker；由它独占硬件。自带模拟臂和回放相机，协议与真机完全一致，因此在接上任何机械臂之前，整套系统就能在笔记本上跑通。

## 架构

```text
  LLM agent (MCP 客户端)
        │ MCP (stdio)                 │ MCP (stdio)
 ┌──────▼───────┐              ┌──────▼────────┐
 │ ra-mcp-arm   │              │ra-mcp-camera  │
 │ arm_* 工具   │              │ camera_* 工具 │
 └──────┬───────┘              └──────┬────────┘
        │ agent.say / agent.blocks    │ 启动 / 读取
 控制台 ─┐                           │
 游戏 UI ─┼─ broker JSON lines ─┐    │
 CLI ─────┘   127.0.0.1:7789    │    │
 回放 ──────────────────────────┤    │
                       ┌────────▼────▼─┐   ┌── NRC1 帧 :7777 ──┐
                       │ ra-armd       │   │ ra-camera（真机） │
                       │ 唯一 CAN 拥有者│   │ ra-camera-replay  │
                       │ 安全钳位      │   └───────────────────┘
                       └────────┬──────┘
                                │ ArmBackend
                 sim | nero_can (pyAgxArm) | piper_can (pyAgxArm)
```

细节见 [docs/architecture.md](docs/architecture.md)、[docs/broker-protocol.md](docs/broker-protocol.md)、[docs/camera-protocol.md](docs/camera-protocol.md)。

## 无硬件快速上手

```bash
python -m venv .venv
# Windows: .venv\Scripts\activate
# POSIX:  . .venv/bin/activate
pip install -e ".[mcp,camera,dev]"
```

三个终端：

```bash
# 终端 1 —— 模拟机械臂 owner
ra-armd --backend sim

# 终端 2 —— 合成深度相机
ra-camera-replay

# 终端 3 —— Agent 控制台
ra-console
```

浏览器打开 <http://127.0.0.1:8080>。

## 对它说话

```bash
ra-agent say "up 2 cm"                 # 只预览
ra-agent say "up 2 cm" --execute       # 真正运动并闭环核验
ra-agent motions                       # 列出预录动作
ra-agent play nero-pick-demo-smooth --speed 0.5 --execute
```

不加 `--execute` 时，`say` 和 `play` 只做规划。动作库说明见 [docs/motions.md](docs/motions.md)。

## 给大模型 Agent 用

把 [examples/mcp.json](examples/mcp.json) 放进 MCP 客户端配置（Claude Code 是 `.mcp.json`）。配置会启动两个 stdio 服务：

| 服务 | 模块 | 工具 |
|---|---|---|
| `robot-arm` | `ra-mcp-arm`（`robot_agent.mcp.arm_server`） | `arm_state`、`arm_points`、`arm_predict`、`arm_move_joints`、`arm_say`、`arm_run_blocks`、`arm_motions`、`arm_play_motion`、`arm_home`、`arm_gripper`、`arm_stop`、`arm_resume`、`arm_estop` |
| `robot-camera` | `ra-mcp-camera`（`robot_agent.mcp.camera_server`） | `camera_list_devices`、`camera_start`、`camera_stop`、`camera_status`、`camera_meta`、`camera_snapshot` |

运动类工具默认只预览，传 `execute=true` 才会动。先启动机械臂 owner（`ra-armd --backend sim`）。更多见 [docs/mcp.md](docs/mcp.md)。

## 真机

机械臂通过 `pyAgxArm` 走 CAN。设置 `RA_CAN_INTERFACE` / `RA_CAN_CHANNEL`（默认 `agx_cando` / `0`），安装 `pip install -e ".[hardware]"`，然后：

```bash
ra-armd --backend nero --execute    # 或 --backend piper
ra-armd --backend nero              # dry run：只读
```

奥比中光相机需要 Orbbec SDK v1，用 `ORBBEC_SDK_DIR` 指向包含 `OrbbecSDK.dll` 或 `libOrbbecSDK.so` 的目录。安装步骤见 [docs/orbbec-setup.md](docs/orbbec-setup.md)。之后运行 `ra-camera`。

安全要点（全文见 [docs/safety.md](docs/safety.md)）：

- 默认 dry run；真机后端必须加 `--execute` 才接受运动指令
- 每条机械臂只有一个 CAN 拥有者（`ra-armd` 或手柄遥操作程序）
- 软限位（模型限位内收 3°）、单步 60° 保护、超前上限 8°、TTL
- `stop` / `estop` 立即生效；`estop` 锁存，必须人工重启 owner

## 应用

| 应用 | 路径 | 说明 |
|---|---|---|
| Agent 控制台 | `ra-console` | 浏览器里的指令 / 动作库 / 积木程序 / 示教点 —— [docs/console.md](docs/console.md) |
| VECTOR-7 遥操作 UI | `apps/game_ui` | 手柄 / 键盘 / 鼠标机械臂界面和 broker 桥 |
| 手柄遥操作 | `apps/teleop` | NERO 与 Piper 遥操作、轨迹录制 —— [docs/teleop.md](docs/teleop.md) |
| Bevy 桌面端 | `apps/bevy_teleop` | 相机 + 点动 + 示教与回放；CI 中尚未编译 |
| 物体跟踪 | `apps/object_track` | CSRT 跟踪与视觉伺服 |
| 视觉记忆演示 | `robot_agent/vision` | 免训练物体记忆，端口 8000 —— [docs/vision.md](docs/vision.md) |

## DSH 与 Codex 插件

同一套界面核心（`integrations/ui`）负责渲染机械臂面板、机械臂技能列表和工具卡片，并按所在宿主自动切换外观：

| 宿主 | 插件包 | 界面形态 |
|---|---|---|
| DSH（DeepSeek Harness） | `integrations/dsh/dsh-robot-agent` | 右侧栏标签页加工具卡片，使用 DSH 主题 |
| Codex 桌面版 | `integrations/codex` | MCP App（`ui://robot-agent/panel`），使用 Codex 传入的样式变量 |
| 浏览器 | `ra-console` | 同一面板；加 `?skin=codex` 或 `?skin=dsh` 可预览对应外观 |

安装：

```bash
dsh plugin --profile web add ./integrations/dsh/dsh-robot-agent
codex plugin marketplace add ./integrations/codex
codex plugin add robot-agent@robot-agent-local
```

在两个宿主里，凡是会让机械臂运动的工具都要先经过确认；停止和急停不需要确认。细节见各插件包的 README。

## 工作台

`ra-console` 打开的页面就是一套 VS Code 风格的工作台：活动栏加侧边栏视图（机械臂 / 模型算法 / 程序 / 设置），两个编辑器组让相机画面和 Scratch 积木程序并排工作，底部面板是日志 / 输出，次侧边栏是 DeepSeek 对话，状态栏显示机械臂状态、运行中的任务和一键急停。

和快速上手一样开三个终端：

```bash
ra-armd --backend sim      # 模拟机械臂 owner
ra-camera-replay           # 合成深度相机
ra-console                 # 工作台服务
```

然后浏览器打开 <http://127.0.0.1:8080>。

DeepSeek 对话：导出 `DEEPSEEK_API_KEY`，或在「设置」视图里填入 Key —— Key 存在 `$RA_DATA_DIR/settings.json`，接口从不返回。没有 Key 时对话退回离线规则解析器。对话中的运动类动作绝不会直接执行：每一项都变成确认卡片，点「执行」后才会动。

布局、快捷键、Scratch 积木 ↔ blocks JSON 对照表、查询参数（`?mock=1`、`?theme=`、`?view=`）和安全要点见 [docs/workbench.md](docs/workbench.md)；对话协议与模型见 [docs/chat.md](docs/chat.md)。

## 机械臂技能

每种机械臂是 `examples/arms/<id>/` 下的一个技能包：`arm.json` 记录厂商、轴数和限位，`SKILL.md` 是操作说明。内置松灵 NERO（七轴）和松灵 Piper（六轴）。在技能列表里勾选要启用的型号，支持多选、导入 .zip、全选、取消选择和反选。agent 通过 `arm_load_skill` 按需加载某个型号的说明，不会把机械臂信息注入全局上下文。如需在本机使用自己的图标，放到 `$RA_DATA_DIR/arm-icons/<id>.png`（不超过 64 KB）。详见 [docs/arm-skills.md](docs/arm-skills.md)。

## 目录结构

```text
robotic-agent-demo/
├── apps/
│   ├── bevy_teleop/
│   ├── camera_client_csharp/
│   ├── game_ui/
│   ├── object_track/
│   └── teleop/
├── docs/
├── examples/
│   ├── blocks/
│   ├── calibration/
│   ├── motions/
│   └── mcp.json
├── models/
├── robot_agent/
│   ├── agent/
│   ├── arm/
│   ├── broker/
│   ├── camera/
│   ├── console/
│   ├── mcp/
│   ├── vision/
│   └── config.py
├── tests/
├── third_party/
├── tools/
├── LICENSE
├── THIRD_PARTY_NOTICES.md
├── pyproject.toml
├── README.md
└── README.zh-CN.md
```

## 环境变量

地址和路径都来自 [robot_agent/config.py](robot_agent/config.py)，以及 `robot_agent/` 下读取 `RA_*` 的模块。

| 变量 | 默认值 | 用途 |
|---|---|---|
| `RA_BROKER_HOST` | `127.0.0.1` | 机械臂 broker 主机 |
| `RA_BROKER_PORT` | `7789` | 机械臂 broker 端口 |
| `RA_BROKER_STATUS` | `<RA_DATA_DIR>/arm-broker.json` | broker 状态文件 |
| `RA_CAMERA_HOST` | `127.0.0.1` | 相机服务主机 |
| `RA_CAMERA_PORT` | `7777` | 相机服务端口 |
| `RA_CAN_INTERFACE` | `agx_cando` | pyAgxArm 使用的 python-can 接口 |
| `RA_CAN_CHANNEL` | `0` | CAN 通道 |
| `RA_CAN_BITRATE` | `1000000` | CAN 波特率 |
| `ORBBEC_SDK_DIR` | *(未设置)* | Orbbec SDK v1 动态库所在目录 |
| `RA_DATA_DIR` | `~/.robot_agent` | 日志、示教点、录制、物体记忆 |
| `RA_MODELS_DIR` | `./models` | 可选视觉模型权重 |
| `RA_CONSOLE_PORT` | `8080` | Agent 控制台 HTTP 端口 |
| `RA_TELEOP_URL` | `http://127.0.0.1:8090/` | 控制台套件跳转到遥操作 UI |
| `RA_VISION_URL` | `http://127.0.0.1:8000/` | 控制台套件跳转到视觉演示 |
| `RA_WAYPOINTS` | `<RA_DATA_DIR>/waypoints.sqlite3` | 示教点数据库路径 |
| `RA_CAMERA_REPLAY` | 关闭 | 相机 MCP 默认使用回放服务 |
| `RA_CAMERA_REPLAY_DIR` | *(未设置)* | 回放模式循环播放的采集目录 |
| `RA_CAMERA_MCP_STATE` | `<RA_DATA_DIR>/camera_mcp/state.json` | 相机 MCP 子进程状态 |
| `RA_VISION_CAMERA` | `0` | 视觉演示的相机源（`0`、`1` 或 `service`） |

## 测试

```bash
PYTHONPATH=. python -m pytest -q
```

## 许可

MIT，见 [LICENSE](LICENSE)。第三方组件、随仓库头文件和模型权重许可见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。AgileX、NERO、Piper、Orbbec、DaBai 是各自所有者的商标。本项目独立开发，与上述厂商无隶属关系，亦不受其背书。
