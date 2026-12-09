# dsh-robot-agent

为 DSH 构建的机械臂插件：在 DSH 的 Web 界面中查看机械臂状态、相机画面、动作程序与安全控制，并让模型通过工具安全地预览、请求批准和执行动作。

Built for DSH. This project is not affiliated with, endorsed by, or sponsored by the Robot Agent project or any robot vendor.

## 中文

### 这是什么

`dsh-robot-agent` 把本仓库的 Python 机械臂控制台接到 DSH：

- 一个右侧栏标签页「机械臂 / Robot」：状态点、后端与模型、停止 / 恢复 / 急停、彩色 / 深度相机、J1..Jn 关节软限位与实测值、末端 XYZ（毫米）。
- 十一个模型工具：读取状态、动作列表、示教点、拍照、自然语言动作、回放动作、运行积木程序、示教、停止、恢复、急停。
- 所有会移动机械臂的工具都先让控制台做预览；预览通过后必须经过 DSH 人工批准才会真正下发。急停和停止永远不询问。
- 插件不直接连接机械臂硬件，只通过控制台的 HTTP API 与 broker 通信。

### 前置条件

- DSH >= 0.1.5（本插件按 0.1.5-rc.2 的类型定义编写）。
- 本仓库的 Python 服务正在运行：
  - `ra-armd --backend sim`（或真实后端）
  - `ra-console`（默认 `http://127.0.0.1:8080`）
  - 需要相机时运行 `ra-camera-replay` 或 `ra-camera`
- Node.js 18+（仅测试需要；插件本身无构建步骤）。

### 安装

```bash
dsh plugin --profile web add ./integrations/dsh/dsh-robot-agent
```

安装后重启 DSH Web。右侧栏的引导页会出现「机械臂 / Robot」，点击即可打开面板。

### 配置

`cordis.patch.yml` 默认插入：

```yaml
- insert:
    - id: robot-agent
      name: dsh-robot-agent
      config:
        baseUrl: http://127.0.0.1:8080
```

| 字段 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `baseUrl` | string | `http://127.0.0.1:8080` | 控制台 HTTP 地址，不要带结尾斜杠 |
| `requestTimeoutMs` | number | `15000` | 单次后端请求超时（毫秒） |

### 工具与批准

| 工具 | 作用 | 是否询问批准 |
| --- | --- | --- |
| `robot_state` | 读取实时状态（角度为度，末端为毫米） | 否（只读） |
| `robot_motions` | 列出动作程序 | 否（只读） |
| `robot_points` | 列出示教点 | 否（只读） |
| `robot_look` | 抓取彩色 / 深度相机画面并保存为图片附件 | 否（不移动） |
| `robot_say` | 自然语言动作，速度 1–30% | 是（预览通过后） |
| `robot_play_motion` | 回放命名动作，速度倍率 0.1–1.5 | 是（预览通过后） |
| `robot_run_blocks` | `validate` / `simulate` / `execute` 积木程序 | 仅 `execute` 询问 |
| `robot_teach` | 把当前姿态保存为示教点 | 否（不移动） |
| `robot_stop` | 停止当前任务并让机械臂停下 | 否（停止必须快） |
| `robot_resume` | 清除普通停止，恢复接受动作 | 否 |
| `robot_estop` | 急停并锁存 | 否（急停永不询问） |

### 安全说明

- 动作永远会询问：`robot_say`、`robot_play_motion`、`robot_run_blocks(mode=execute)` 都先预览，预览有错误或 `problems` 非空时直接失败，不询问也不移动；预览通过后才向 DSH 的批准服务提问，只有 `allowed-once` 才会下发。
- 急停永远不询问：`robot_estop`、`robot_stop` 不经过批准流程，避免在危险时等待对话框。
- 单调守卫：插件每 1000 ms 缓存一次 `/api/state`。缓存显示未连接、急停、故障或 dry-run 时，守卫会拒绝上述会移动的工具；守卫无法被后续监听器改回允许。
- 插件不直接对硬件说话：它只调用控制台 API，由控制台与 broker 负责真实或仿真后端。
- `/robot` 代理路由需要认证：DSH 组合了 `connection` 服务时沿用其 Host/Origin 与浏览器 Cookie 校验；没有该服务时只接受回环地址。
- 急停会锁存。插件不会自动清除急停；请先在机械臂 / broker 侧确认安全并显式复位。

### 卸载

```bash
dsh plugin --profile web remove dsh-robot-agent
```

然后重启 DSH Web。

### 测试

```bash
RA_CONSOLE_URL=http://127.0.0.1:8080 node --test \
  integrations/dsh/dsh-robot-agent/test/host.test.mjs \
  integrations/dsh/dsh-robot-agent/test/client.test.mjs
```

后端不可达时，实时测试会带明确原因跳过；客户端渲染测试始终运行。

## English

### What this is

`dsh-robot-agent` connects this repository's Python robot console to DSH:

- One right-sidebar tab, "机械臂 / Robot": state dot, backend and model, Stop / Resume / E-stop, color / depth camera, J1..Jn soft-limit tracks with measured values, and end-effector XYZ in millimetres.
- Eleven model tools: state, motion list, teach points, camera, natural-language motion, recorded motion playback, block programs, teach, stop, resume, and emergency stop.
- Every tool that can move the arm previews first, then requires explicit DSH human approval before dispatch. Stop and E-stop never ask.
- The plugin never talks to robot hardware. It only uses the console HTTP API and lets the console/broker own the hardware or simulator.

### Requirements

- DSH >= 0.1.5 (written against the 0.1.5-rc.2 type definitions).
- These Python services from this repository are running:
  - `ra-armd --backend sim` (or a real backend)
  - `ra-console` (default `http://127.0.0.1:8080`)
  - `ra-camera-replay` or `ra-camera` when camera frames are needed
- Node.js 18+ for tests only; the plugin itself has no build step.

### Install

```bash
dsh plugin --profile web add ./integrations/dsh/dsh-robot-agent
```

Restart DSH Web. The right-sidebar guide shows "机械臂 / Robot"; pick it to open the panel.

### Configuration

| Field | Type | Default | Meaning |
| --- | --- | --- | --- |
| `baseUrl` | string | `http://127.0.0.1:8080` | Console HTTP base URL without a trailing slash |
| `requestTimeoutMs` | number | `15000` | Per-request timeout in milliseconds |

### Tools and approval

| Tool | What it does | Asks for approval |
| --- | --- | --- |
| `robot_state` | Read live state (degrees, millimetres) | No (read-only) |
| `robot_motions` | List motion programs | No (read-only) |
| `robot_points` | List saved teach points | No (read-only) |
| `robot_look` | Capture a color/depth frame as an image attachment | No (no motion) |
| `robot_say` | Natural-language motion, speed 1–30% | Yes, after a clean preview |
| `robot_play_motion` | Play a named motion, time scale 0.1–1.5 | Yes, after a clean preview |
| `robot_run_blocks` | `validate` / `simulate` / `execute` a block program | Only `execute` |
| `robot_teach` | Save the current pose as a teach point | No (no motion) |
| `robot_stop` | Stop the current job and the arm | No; stop must be fast |
| `robot_resume` | Clear a normal stop | No |
| `robot_estop` | Emergency stop, latched | No; E-stop never asks |

### Safety notes

- Motion always asks: `robot_say`, `robot_play_motion`, and `robot_run_blocks(mode=execute)` preview first. A preview error or non-empty `problems` fails immediately without asking or moving. Only a clean preview reaches the approval service, and only `allowed-once` dispatches.
- E-stop never asks: `robot_estop` and `robot_stop` bypass approval so an emergency is not blocked by a dialog.
- Monotonic guard: the plugin caches `/api/state` every 1000 ms. If the cache says disconnected, e-stopped, faulted, or dry-run, the guard refuses every motion tool above and a later listener cannot turn that refusal back into permission.
- No direct hardware access: all calls go to the console API; the console and broker own the real or simulated backend.
- The `/robot` proxy route is authenticated: when DSH composes the `connection` service, its Host/Origin and browser-cookie checks apply. Without that service only loopback requests are accepted.
- E-stop latches. The plugin never clears it automatically; confirm safety and reset at the robot/broker first.

### Remove

```bash
dsh plugin --profile web remove dsh-robot-agent
```

Then restart DSH Web.

### Tests

```bash
RA_CONSOLE_URL=http://127.0.0.1:8080 node --test \
  integrations/dsh/dsh-robot-agent/test/host.test.mjs \
  integrations/dsh/dsh-robot-agent/test/client.test.mjs
```

Live tests skip with a clear reason when the backend is unreachable; client render tests always run.
