# Agent console

`ra-console` serves one browser page that shows the arm, the camera and the
agent workbench. Everything that moves goes through the arm broker; motion
requests are previews until the page explicitly executes them.

## Start

```bash
ra-console
ra-console --port 8080 --broker-port 7789 --camera-port 7777
```

Open <http://127.0.0.1:8080>.

| Option / variable | Default | Meaning |
|---|---|---|
| `--host` | `127.0.0.1` | HTTP bind address |
| `--port` / `RA_CONSOLE_PORT` | `8080` | HTTP port |
| `--broker-host` / `RA_BROKER_HOST` | `127.0.0.1` | arm broker |
| `--broker-port` / `RA_BROKER_PORT` | `7789` | arm broker port |
| `--camera-host` / `RA_CAMERA_HOST` | `127.0.0.1` | camera service |
| `--camera-port` / `RA_CAMERA_PORT` | `7777` | camera service port |

The page reuses the VECTOR-7 design system and arm renderer from
`apps/game_ui` (served under `/shared/`), so the console and the teleop UI
look the same.

## Page areas

### Stage

The arm is drawn with the same renderer as the VECTOR-7 teleop UI. Drag to
orbit, wheel to zoom, double-click to reset the camera. A readout shows link7
position (mm), the active broker client and the gripper opening.

A camera inset sits in the stage with colour and depth toggles (depth is
colourised amber-to-teal). Start `ra-camera` or `ra-camera-replay` and the
frame appears; fold the inset with the collapse button when you need the
stage.

### Joint strip

One track per joint on the live soft-limit scale:

| Mark | Meaning |
|---|---|
| Cyan bar | measured angle |
| Amber tick | planned target (from the current preview or job) |
| Amber band | joint range a motion covers |
| Red hatch | outside the soft limits |

A joint within 3° of a soft limit turns its marker red (`is-near`).

### Workbench tabs

| Tab | Chinese label | What it does |
|---|---|---|
| Instructions | 指令 | one natural-language `say` instruction, speed 1–30%, preview then execute |
| Motion library | 动作库 | lists `examples/motions` and `$RA_DATA_DIR/motions`, preview card, play |
| Block programs | 积木程序 | programs from `examples/blocks` and `$RA_DATA_DIR/programs`, validate / offline simulate / execute |
| Taught points | 示教点 | name the current pose, list points, preview `回到 <name>` |

Saved programs live in `$RA_DATA_DIR/programs/<name>.json` and keep the block
program next to the Blockly workspace, so the editor reopens exactly where it
was. `examples/blocks` stays read-only; a user file with the same name overrides
the example.

### Assistant chat

The secondary side bar is the DeepSeek assistant (see [chat.md](chat.md)).
`POST /api/chat` streams `chat_delta` text, runs read-only and preview tools as
`chat_tool`, and turns every motion into a `chat_pending` action that the
operator must approve with `POST /api/chat/confirm`. Without an API key the
rule parser answers and says once that DeepSeek is not configured.

### Algorithms

The activity bar lists the algorithm packages from `robot_agent.algos`
(`examples/algos` built-ins plus `$RA_DATA_DIR/algos` imports): kind, version,
license, readiness status and an enable toggle. Packages carry an optional icon,
a SKILL.md for the model and a zip import.

### Execution log

The bottom panel logs previews, job start/progress, verification errors and
safety actions. Every record is also kept in a 1000-entry ring buffer and
published as a `log` event, so the panel can be reopened without losing the
history. Sources are `broker` (connect/disconnect), `job` (start, finish,
failure, stop), `chat` (tool calls, pending actions, confirmations), `camera`
(relay errors and recovery) and `ui` (settings and program saves). Clear it with
清空.

## Preview then execute

Every motion path is two-step:

1. **Preview** — the page posts without `execute`. The server returns the
   planned joints (and for motions: play time, approach distance, limit
   problems). The joint strip shows the plan as an amber tick or band.
2. **Execute** — the primary button posts with `execute: true`. The server
   starts a job, streams progress on `/api/events`, and reports measured
   errors when the job finishes.

One job runs at a time. The active card gets a progress bar and a stop
button that posts `/api/job/stop`.

## Stop, resume, emergency stop

| Control | Endpoint | Effect |
|---|---|---|
| 停止 | `/api/stop` | stop the current motion and hold the pose; also stops the running job |
| 恢复 | `/api/resume` | re-arm after stop / hold so motion is accepted again |
| 急停 | `/api/estop` | emergency stop; latches — restart `ra-armd` after inspecting the arm |
| Esc key | same as 停止 | keyboard shortcut for `/api/stop` |

`stop` never disables the arm. `estop` cannot be resumed from the page.

## Suite navigation

The top bar links the three browser apps:

| App | Default URL | Override |
|---|---|---|
| Agent console | <http://127.0.0.1:8080/> | `RA_CONSOLE_PORT` / `--port` |
| Teleop UI (VECTOR-7) | <http://127.0.0.1:8090/> | `RA_TELEOP_URL` |
| Vision memory demo | <http://127.0.0.1:8000/> | `RA_VISION_URL` |

`/api/config` publishes those link URLs so the nav follows the environment.

## HTTP API

### GET

| Path | Response |
|---|---|
| `/` or `/index.html` | console HTML |
| `/static/*` | console CSS/JS |
| `/shared/*` | assets from `apps/game_ui` |
| `/api/config` | broker / camera addresses and suite links |
| `/api/state` | last broker state snapshot |
| `/api/events` | server-sent events: `state`, `job_start`, `job_event`, `job_done`, `log`, `chat_*` |
| `/api/logs?limit=200` | `{"logs": [{ts, level, source, text}]}`, newest last (ring buffer of 1000) |
| `/api/motions` | `{"motions": [...]}` from the motion library |
| `/api/motions/{name}` | summary plus a downsampled joint path for the preview band |
| `/api/blocks` | programs in `examples/blocks` (skips `*-scene.json`) |
| `/api/programs` | `{"programs": [{name, source: "example"|"user", updated}]}` |
| `/api/programs/{name}` | `{name, source, program, workspace}`; user files win over examples |
| `/api/points` | taught point names for this broker |
| `/api/arms`, `/api/arms/{id}/icon`, `/api/arms/{id}/skill` | arm skill packages |
| `/api/algos`, `/api/algos/{id}/icon`, `/api/algos/{id}/doc` | algorithm packages (`503` if `robot_agent.algos` is missing) |
| `/api/settings/chat` | `{base_url, model, has_key, source, models}` — never the key |
| `/api/chat/{session}` | message history plus pending actions of one chat session |
| `/api/camera` | camera relay status and available streams |
| `/camera.mjpg?stream=color|depth` | MJPEG relay of the camera service |

### POST

Body is JSON. Motion endpoints take `"execute": true` to move.

| Path | Body (main fields) | Effect |
|---|---|---|
| `/api/say` | `text`, `speed`, `execute` | one natural-language instruction |
| `/api/play` | `name`, `speed`, `execute` | preview or play a motion |
| `/api/blocks` | `name`, `mode` (`validate` / `simulate` / `execute`) or inline `program`, `mode`, `scene?` | block program; inline programs need no approval for validate/simulate |
| `/api/programs/{name}` | `program`, `workspace?` | validate and save `$RA_DATA_DIR/programs/{name}.json` (name `^[\w-]{1,64}$`) |
| `/api/teach` | `name`, `update` | store the current pose as a taught point |
| `/api/home` | `execute` | broker home pose |
| `/api/gripper` | `width_m`, `force_n` | gripper opening |
| `/api/stop` | — | stop job and hold |
| `/api/resume` | — | re-arm after stop |
| `/api/estop` | — | stop job and emergency-stop |
| `/api/job/stop` | — | stop the running job only |
| `/api/chat` | `message`, `session?` | start one assistant turn (events on `/api/events`) |
| `/api/chat/confirm` | `action`, `approve` | approve or decline a queued motion |
| `/api/chat/stop` | `session` | cancel the running turn |
| `/api/settings/chat` | `base_url?`, `model?`, `api_key?` | store chat settings (`""` clears the key) |
| `/api/arms/select`, `/api/algos/select` | `action` (`set`/`enable`/`disable`/`all`/`none`/`invert`), `ids?` | enabled set |
| `/api/arms/import`, `/api/algos/import` | `application/zip` body | import a skill / algorithm package |
| `/api/arms/{id}/remove`, `/api/algos/{id}/remove` | — | delete an imported package |

Errors come back as `{"ok": false, "error": "..."}`. A second job while one
is running returns HTTP 409.
