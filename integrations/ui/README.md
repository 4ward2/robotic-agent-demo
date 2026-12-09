# Robot UI (shared, host-adaptive)

One vanilla-JS UI core for the robot arm, used by:

- the **Codex desktop / MCP Apps** host, as the single-file app `robot_agent/mcp/ui/panel.html`
  served from `ui://robot-agent/panel` (`text/html;profile=mcp-app`);
- the **standalone Python console** (`robot_agent.console.server`), full-page;
- the **DSH** frontend, which gets the `dsh` skin from `--dsw-alias-*` variables whenever
  the panel is mounted there (the console exposes it as `?skin=dsh`; inside a DSH pane,
  `mountPanel(root, {host: 'dsh', api: httpApi('', {routes: 'robot'})})` uses the plugin's
  `/robot` proxy).

The skin is chosen automatically at runtime, so the same markup looks native in
each host. No runtime dependencies: ES2020 + CSS, Node built-ins only for the build.

## Layout

```
integrations/ui/
  src/i18n.js      bilingual strings (labels "中文 / English", long sentences per locale)
  src/detect.js    detectHost() / detectTheme() / applySkin()
  src/bridge.js    MCP Apps view client (JSON-RPC 2.0 over postMessage)
  src/api.js       httpApi(base, {routes}) and mcpAppsApi(bridge)
  src/core.js      mountPanel() / unmountPanel() / renderToolCard() / unmountToolCard()
  styles/base.css  structure; only --ra-* semantic variables
  styles/codex.css MCP Apps standard variables + Codex metrics
  styles/dsh.css   --dsw-alias-* variables + DSH idioms
  styles/mcp.css   neutral fallbacks for a generic MCP Apps host
  styles/web.css   standalone defaults (Codex light/dark values)
  build.mjs        bundles dist/ and copies into the Python packages
  dist/            committed outputs (users never need Node)
  dev/host-sim.*   MCP Apps host simulator for manual checks
```

## Skins and detection

`detectHost()` returns `dsh | codex | mcp | web`, in this order:

1. an explicit `host` option;
2. `?skin=dsh|codex|mcp|web` (standalone console, dev harness);
3. `window.__ModuleLoader__` → **dsh** (DSH mounts every client plugin through it);
4. MCP Apps handshake facts: `hostInfo.client_type === 'codex_desktop'`, or
   `hostInfo.name === 'chatgpt'` with `hostContext.platform === 'desktop'` → **codex**;
   any other MCP Apps host → **mcp**;
5. otherwise **web**.

The chosen skin sits on `[data-ra-skin]` (panel root and `<html>`); the theme sits on
`[data-theme="light|dark"]` plus `color-scheme`.

Each skin only sets `--ra-*` values (and a few host-idiomatic overrides):

| skin | source of values |
| --- | --- |
| `codex` | `--color-*`, `--font-*`, `--border-radius-*`, `--shadow-*` from `hostContext.styles.variables`; fallbacks are Codex's defaults; 14px/1.5 base, 10px action radius, 16px cards, 6px status dot |
| `dsh` | `--dsw-alias-bg-base`, `--dsw-alias-label-*`, `--dsw-alias-border-l*`, `--dsw-alias-state-*`, `--dsw-font-family`; borderless elevated surfaces + `--dsw-elevation-prominent`, 13px base, 7px dot |
| `mcp` | the same standard variables with neutral fallbacks |
| `web` | the Codex light/dark values without a host |

`bridge.js` applies `hostContext.styles.variables` onto `:root` and mirrors
`hostContext.theme` to `<html>`, so a real host's palette always wins over the fallbacks.

## API adapters

Both adapters expose the same surface:

```js
getState() getMotions() previewPlay(name, speed) play(name, speed)
stop() resume() estop() cameraFrame(stream) getJob(id)
arms() selectArms(action, ids) importArm(file) removeArm(id) armIconUrl(id)
```

- `httpApi(baseUrl, { routes: 'api' | 'robot' })`
  - `'api'` → the Python console (`/api/state`, `/api/play`, `/camera.jpg`,
    `/api/arms`, `/api/arms/select`, `/api/arms/import`, …);
  - `'robot'` → the DSH host plugin proxy (`/robot/state`, `/robot/play`,
    `/robot/camera.jpg`, `/robot/arms*`, …).
- `mcpAppsApi(bridge)` → MCP `tools/call`: `arm_state`, `arm_motions`,
  `arm_play_motion`, `arm_stop`, `arm_resume`, `arm_estop`, `arm_camera_frame`,
  `arm_skills`, `arm_select_skills`, `arm_import_skill`. MCP hosts get arm icons
  as `icon_data_uri` (≤ 64 KiB each); otherwise the panel draws a generic glyph.
  Removing imported packages is HTTP-only.

## Arm skills sidebar

`mountPanel` renders an Extensions-style **机械臂技能 / Arm skills** section above
the camera: search over name/vendor/summary, import a `.zip`, select all /
deselect all / invert, per-row checkboxes, and a remove confirm for imported
packages. Selection is written immediately (`set`/`all`/`none`/`invert`) and the
list re-renders from the server response. Space toggles the focused row and
Ctrl/Cmd+A selects all while the list has focus.

The motions list only shows motions declared by enabled arm skills (connected
arm first) and dims motions whose joint count differs from the connected arm,
with a "需要 Piper（六轴） / Needs Piper (6-DoF)"-style tooltip. With no skill
enabled it shows "先在机械臂技能里勾选型号 / Select an arm skill first".

Backend warning/problem strings are shown bilingually in tool cards and preview
rows (J7 soft-limit clipping, wrong joint count, range outside the limits); any
other message falls back to its raw text.


Playback safety: `play()` is only called after the host's own approval path on MCP Apps
hosts (`hasHostApproval` is true, the host gates `tools/call`). Plain HTTP adapters have no
approval channel, so the panel shows an inline confirm row (确认播放 / Yes, play) instead.
E-stop never asks.

## Build

```bash
node integrations/ui/build.mjs
```

Writes `dist/robot-ui.js` (IIFE, global `RobotUI`), `dist/robot-ui.css`
(base + all skins), `dist/panel.html` (single-file MCP App: inlined CSS/JS, the
`ui/initialize` handshake, host detection and the panel mount), and copies:

- `robot_agent/mcp/ui/panel.html` (Python package data, `robot_agent.mcp`);
- `robot_agent/console/web/robot-ui.js`, `robot-ui.css` (served at `/static/`).

Dist outputs are committed; rebuilding is only needed after editing `src/` or `styles/`.

## Standalone console skins

The console page takes `?skin=codex|dsh|mcp|web` and `?theme=light|dark`, e.g.
`http://127.0.0.1:8080/?skin=dsh` mounts the panel with the DSH palette.

## Host simulator

```bash
python -m http.server 8099 --bind 127.0.0.1     # from the repository root
# http://127.0.0.1:8099/integrations/ui/dev/host-sim.html?host=codex&theme=light
```

`host-sim.html` iframes `dist/panel.html`, answers `ui/initialize` with
`hostInfo {name:'chatgpt', client_type:'codex_desktop'}` (`?host=codex`) or
`{name:'generic-host'}` (`?host=mcp`), passes `hostContext` with the standard
`styles.variables` for the requested theme, and answers `tools/call` by forwarding to the
console HTTP API (`?api=`, default `http://127.0.0.1:8080`). `?card=play|say|blocks|state|look|stop|estop`
pushes one sample tool card.

The console answers loopback origins (`http://127.0.0.1:*`, `http://localhost:*`) with CORS
headers, so a simulator page served from another local port can call the API.

---

## 中文速览

- 一个共享的机械臂面板与工具卡片：DSH 侧栏、Codex 桌面（MCP Apps）与独立控制台共用。
- 皮肤自动选择：显式参数 → `?skin=` → DSH 的 `window.__ModuleLoader__` →
  MCP Apps 的 `hostInfo`/`hostContext` → 默认 `web`。
- `styles/base.css` 只用 `--ra-*` 语义变量；各皮肤分别映射 MCP Apps 标准变量与
  DSH 的 `--dsw-alias-*` 变量。
- 播放动作时：MCP Apps 宿主走自己的批准流程；HTTP 面板显示内联确认行；急停永不询问。
- 重新构建：`node integrations/ui/build.mjs`（产物已提交，普通用户无需 Node）。

Tests (node:test, no npm packages, no browser): `node --test integrations/ui/test/*.test.mjs`.
