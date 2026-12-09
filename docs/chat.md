# Assistant chat (DeepSeek)

The workbench secondary sidebar talks to DeepSeek through the console:
`POST /api/chat` starts a turn, the answer streams over `/api/events`, and every
motion the model proposes waits for the operator's confirmation.

## Verified DeepSeek facts (fetched 2026-12-08)

Sources: <https://api-docs.deepseek.com/>, <https://api-docs.deepseek.com/quick_start/pricing/>,
<https://api-docs.deepseek.com/guides/tool_calls/>,
<https://api-docs.deepseek.com/guides/thinking_mode/>,
<https://api-docs.deepseek.com/api/create-chat-completion/>.

| Item | Verified value |
|---|---|
| Base URL (OpenAI format) | `https://api.deepseek.com` |
| Endpoint | `POST /chat/completions` |
| Auth header | `Authorization: Bearer $DEEPSEEK_API_KEY` |
| Model ids | `deepseek-flash` (served by DeepSeek-V4.1-Flash-1017), `deepseek-v4-pro` (DeepSeek-V4-Pro-0813) |
| Legacy model ids | `deepseek-v4-flash`, `deepseek-v4-flash-vision-exp` are still accepted but now served by V4.1-Flash at the Flash price |
| Context / max output | 1M / 384K tokens |
| Pricing per 1M tokens | flash: $0.15 in (cache miss) / $0.003 (cache hit) / $0.60 out off-peak, double at peak; pro: $0.66 / $0.022 / $1.98 off-peak, double at peak. Peak = 01:00–04:00 and 06:00–10:00 UTC, Mon–Fri |
| Streaming | `stream: true` -> data-only SSE lines, terminated by `data: [DONE]`. Text arrives as `choices[0].delta.content`; tool calls arrive as `delta.tool_calls[]` fragments keyed by `index` with `id`, `function.name` and `function.arguments` split across chunks; the last chunk carries `usage` |
| Tool calling | OpenAI schema: `tools: [{type: "function", function: {name, description, parameters}}]`, `tool_choice: none/auto/required`; the assistant message returns `tool_calls`, and each result is a `{"role": "tool", "tool_call_id": ..., "content": ...}` message |
| Thinking mode | Enabled by default (effort `high`); switch with `{"thinking": {"type": "enabled"|"disabled"}}` or `reasoning_effort` (`none` disables). With `tools` present, `reasoning_content` must be replayed in later requests or the API answers 400 |
| JSON output | `response_format: {"type": "json_object"}`; the prompt must ask for JSON (not used here) |
| Anthropic format | `https://api.deepseek.com/anthropic` (not used here) |

What the console implements from that: streaming SSE over `urllib` only,
fragmented `tool_calls` reassembly by `index`, `thinking` explicitly disabled
(fast operator answers, no reasoning to replay), and `reasoning_content`
preserved in the history if a model ever returns it.

## Configuration

First hit wins, per field:

1. environment: `DEEPSEEK_API_KEY`, `RA_CHAT_BASE_URL`, `RA_CHAT_MODEL`
   (and `RA_CHAT_TIMEOUT`, seconds, default 90);
2. `$RA_DATA_DIR/settings.json`:
   `{"chat": {"base_url": "...", "model": "...", "api_key": "..."}}`;
3. defaults: `https://api.deepseek.com`, `deepseek-flash`.

The settings file is written atomically (temp file + rename) and the console
tries `chmod 0600` on it (POSIX only; Windows ignores the mode and relies on the
user profile ACL). The key is never returned by an endpoint (`has_key` is a
boolean), never logged and never placed in an event; error strings are scrubbed
before they leave the module.

```bash
export DEEPSEEK_API_KEY=sk-...                 # wins over settings.json
export RA_CHAT_BASE_URL=http://127.0.0.1:9000  # proxy / compatible server
export RA_CHAT_MODEL=deepseek-v4-pro
```

| Endpoint | Meaning |
|---|---|
| `GET /api/settings/chat` | `{base_url, model, has_key, source, models, default_base_url, default_model}`; `source` is `env`, `settings` or `none` |
| `POST /api/settings/chat` | `{base_url?, model?, api_key?}`; `"api_key": ""` clears the stored key, omitting it keeps the current key |

## Tools offered to the model

Read-only / preview tools run immediately and are reported as `chat_tool`
events. Motion tools never run on their own: they run the preview, emit
`chat_pending`, and wait for `POST /api/chat/confirm`.

| Tool | Arguments | Kind |
|---|---|---|
| `robot_state` | — | read: joints, link7 pose, flags, job |
| `arm_skills` | — | read: installed arm packages |
| `arm_load_skill` | `id` | read: the arm's SKILL.md (truncated) |
| `algo_list` | — | read: algorithm packages |
| `algo_doc` | `id` | read: the package SKILL.md |
| `motions_list` | — | read: motion library |
| `points_list` | — | read: taught points |
| `say_preview` | `instruction`, `speed_percent` | preview |
| `play_preview` | `name`, `speed` | preview |
| `blocks_validate` | `program` | preview |
| `blocks_simulate` | `program`, `scene` | preview (offline arm) |
| `say_execute` | `instruction`, `speed_percent` | pending |
| `play_execute` | `name`, `speed` | pending |
| `blocks_execute` | `program` | pending |
| `home` | — | pending |
| `gripper` | `width_m`, `force_n` | pending |

The system prompt makes the model read `robot_state` first, load the arm skill
before the first motion, and never claim that the arm moved unless a tool result
says so. No camera image is ever sent to the model.

## Event protocol on `/api/events`

| Event | Fields |
|---|---|
| `chat_delta` | `session`, `turn`, `text` |
| `chat_tool` | `session`, `turn`, `call: {id, name, args}`, `result` |
| `chat_pending` | `session`, `turn`, `action: {id, tool, args, preview}` |
| `chat_done` | `session`, `turn`, `stopped?` |
| `chat_error` | `session`, `turn`, `error` |

A confirmed action also produces a `chat_tool` event whose `call.id` is the
action id, so the UI can replace the pending card with its result.

## Endpoints

| Endpoint | Body | Result |
|---|---|---|
| `POST /api/chat` | `{message, session?}` | `{session, turn, configured}`; the turn runs in a thread and streams events |
| `POST /api/chat/confirm` | `{action, approve}` | `{ok, action, approved, tool, executed}`; `executed` is true when the action ran outside a waiting turn |
| `POST /api/chat/stop` | `{session}` | `{ok, session}`; cancels the turn and declines its pending action |
| `GET /api/chat/<session>` | — | `{session, turn, running, messages, history, pending}` |

`messages`/`history` are the same list: `{role: user|assistant|tool, text, ts}`
plus `name`/`call` on tool lines. Unknown sessions and unknown actions answer
404/400.

## Without an API key

`POST /api/chat` answers through the rule parser (`robot_agent.agent.semantic`):

1. the first turn of a session adds one notice that DeepSeek is not configured
   (add a key in the settings gear);
2. a message that parses as a motion gets a preview and then a `chat_pending`
   for `say_execute` — approving it still runs the job;
3. `状态` / `status` and `点位列表` / `list points` answer from the live state;
4. everything else gets a short bilingual help text with example commands.

## Tests

`tests/test_chat.py` starts a fake OpenAI-compatible server in a thread that
streams canned SSE (including fragmented tool calls) and checks: `chat_tool`
then `chat_pending`, approve and decline, cancel with `chat_done {stopped}`,
history, the request contract (`model`, `stream`, `tools`, `thinking`), the
no-key fallback and that the API key never appears in a response, an event or a
log. Run it with:

```bash
PYTHONPATH=. .venv/Scripts/python.exe -m pytest -q tests/test_chat.py
```
