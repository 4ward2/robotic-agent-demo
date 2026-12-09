/**
 * Dev harness: acts as an MCP Apps host for ../dist/panel.html.
 *
 *   ?host=codex   hostInfo {name:'chatgpt', client_type:'codex_desktop'}
 *   ?host=mcp     hostInfo {name:'generic-host'}
 *   ?theme=light|dark
 *   ?api=…        robot console base URL (default http://127.0.0.1:8080)
 *   ?card=play|say|blocks|state|look|stop|estop   also push one sample tool card
 *
 * The host answers ui/initialize with hostContext (including the standard
 * styles.variables a Codex desktop host passes), answers tools/call by
 * forwarding to the console HTTP API, and mirrors size-changed into the
 * iframe height.
 */

const params = new URLSearchParams(location.search)
const HOST = params.get('host') === 'mcp' ? 'mcp' : 'codex'
const THEME = params.get('theme') === 'dark' ? 'dark' : 'light'
const API = (params.get('api') || 'http://127.0.0.1:8080').replace(/\/+$/, '')
const CARD = params.get('card')

const COMMON_VARS = {
  '--font-sans': '-apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif',
  '--font-mono': 'ui-monospace, "SFMono-Regular", "SF Mono", menlo, consolas, "Liberation Mono", monospace',
  '--font-text-xs-size': '11px',
  '--font-text-sm-size': '12px',
  '--font-text-md-size': '14px',
  '--font-text-lg-size': '16px',
  '--font-text-xs-line-height': 'calc(1 / .75)',
  '--font-text-sm-line-height': 'calc(1.25 / .875)',
  '--font-text-md-line-height': '1.5',
  '--font-text-lg-line-height': '1.5',
  '--border-radius-xs': '4px',
  '--border-radius-sm': '6px',
  '--border-radius-md': '8px',
  '--border-radius-lg': '10px',
  '--border-radius-xl': '12px',
  '--border-radius-full': '9999px',
  '--border-width-regular': '1px',
}

const LIGHT_VARS = Object.assign({}, COMMON_VARS, {
  '--color-background-primary': '#ffffff',
  '--color-background-secondary': 'color-mix(in oklab, #ffffff 70%, transparent)',
  '--color-background-tertiary': 'color-mix(in oklab, #ededed 40%, transparent)',
  '--color-background-inverse': '#1a1c1f',
  '--color-background-ghost': 'transparent',
  '--color-background-danger': 'color-mix(in oklab, #e02e2a 12%, transparent)',
  '--color-background-success': 'color-mix(in oklab, #00a240 12%, transparent)',
  '--color-background-warning': 'color-mix(in oklab, #e25507 12%, transparent)',
  '--color-text-primary': '#1a1c1f',
  '--color-text-secondary': 'color-mix(in srgb, #1a1c1f 65%, transparent)',
  '--color-text-tertiary': 'color-mix(in oklab, #1a1c1f 50%, transparent)',
  '--color-text-inverse': '#ffffff',
  '--color-text-danger': '#911e1b',
  '--color-text-success': '#00692a',
  '--color-text-warning': '#923b0f',
  '--color-border-primary': 'color-mix(in oklab, #1a1c1f 8%, transparent)',
  '--color-border-secondary': 'color-mix(in oklab, #1a1c1f 12%, transparent)',
  '--color-ring-primary': '#0169cc',
  '--shadow-hairline': '0 0 0 .5px #0000001a',
  '--shadow-sm': '0 1px 2px 0 rgb(0 0 0 / 8%)',
  '--shadow-md': '0 4px 8px -2px rgb(0 0 0 / 10%)',
  '--shadow-lg': '0 8px 16px -4px rgb(0 0 0 / 12%)',
  '--shadow-card': '0 4px 16px 0 #0000000d',
})

const DARK_VARS = Object.assign({}, COMMON_VARS, {
  '--color-background-primary': '#181818',
  '--color-background-secondary': 'color-mix(in oklab, #212121 96%, transparent)',
  '--color-background-tertiary': '#212121',
  '--color-background-inverse': '#dfdfdf',
  '--color-background-ghost': 'transparent',
  '--color-background-danger': 'color-mix(in oklab, #e02e2a 18%, transparent)',
  '--color-background-success': 'color-mix(in oklab, #04b84c 18%, transparent)',
  '--color-background-warning': 'color-mix(in oklab, #e25507 18%, transparent)',
  '--color-text-primary': '#dfdfdf',
  '--color-text-secondary': 'color-mix(in srgb, #dfdfdf 65%, transparent)',
  '--color-text-tertiary': 'color-mix(in oklab, #ffffff 50%, transparent)',
  '--color-text-inverse': '#0d0d0d',
  '--color-text-danger': '#e02e2a',
  '--color-text-success': '#04b84c',
  '--color-text-warning': '#e25507',
  '--color-border-primary': 'color-mix(in oklab, #ffffff 8%, transparent)',
  '--color-border-secondary': 'color-mix(in oklab, #ffffff 16%, transparent)',
  '--color-ring-primary': '#0285ff',
  '--shadow-hairline': '0 0 0 .5px #ffffff1f',
  '--shadow-sm': '0 1px 2px 0 rgb(0 0 0 / 40%)',
  '--shadow-md': '0 4px 8px -2px rgb(0 0 0 / 45%)',
  '--shadow-lg': '0 8px 16px -4px rgb(0 0 0 / 50%)',
  '--shadow-card': '0 4px 16px 0 #00000040',
})

const iframe = document.getElementById('panel')
const logEl = document.getElementById('log')
const summary = document.getElementById('summary')

document.documentElement.setAttribute('data-theme', THEME)
document.getElementById('host-label').textContent = HOST === 'codex' ? 'host: codex_desktop' : 'host: generic-host'
document.getElementById('theme-label').textContent = 'theme: ' + THEME
document.getElementById('card-label').textContent = CARD ? 'card: ' + CARD : ''

const LOG = []
function log(line) {
  LOG.push(line)
  if (LOG.length > 40) LOG.shift()
  logEl.textContent = LOG.join('\n')
}

const HOST_INFO = HOST === 'codex'
  ? { name: 'chatgpt', version: '0.0.0-dev', client_type: 'codex_desktop' }
  : { name: 'generic-host', version: '0.0.0-dev' }

const HOST_CONTEXT = {
  theme: THEME,
  platform: 'desktop',
  displayMode: 'inline',
  availableDisplayModes: ['inline'],
  locale: 'zh-CN',
  timeZone: 'Asia/Shanghai',
  userAgent: 'chatgpt',
  deviceCapabilities: { hover: true, touch: false },
  containerDimensions: { maxWidth: 900, maxHeight: 900 },
  safeAreaInsets: { top: 0, right: 0, bottom: 0, left: 0 },
  styles: { variables: THEME === 'dark' ? DARK_VARS : LIGHT_VARS },
}

let frameWindow = null
const pending = new Map()

function post(message) {
  if (!frameWindow) return
  frameWindow.postMessage(message, '*')
}

function notify(method, paramsValue) {
  const message = { jsonrpc: '2.0', method }
  if (paramsValue !== undefined) message.params = paramsValue
  post(message)
}

function reply(id, result) {
  post({ jsonrpc: '2.0', id, result })
}

function fail(id, message) {
  post({ jsonrpc: '2.0', id, error: { code: -32000, message } })
}

async function httpJson(path, init) {
  const response = await fetch(API + path, Object.assign({ cache: 'no-store' }, init || {}))
  const text = await response.text()
  let payload = null
  try {
    payload = text ? JSON.parse(text) : null
  } catch (error) {
    payload = null
  }
  if (!response.ok) {
    const message = payload && payload.error ? payload.error : 'HTTP ' + response.status
    throw new Error(message)
  }
  return payload
}

function postJson(path, body) {
  return httpJson(path, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify(body || {}),
  })
}

function toBase64(buffer) {
  const bytes = new Uint8Array(buffer)
  let binary = ''
  const chunk = 0x8000
  for (let i = 0; i < bytes.length; i += chunk) {
    binary += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk))
  }
  return btoa(binary)
}

async function armSkillsPayload() {
  const payload = await httpJson('/api/arms')
  const enabled = Array.isArray(payload.enabled) ? payload.enabled : []
  const available = []
  for (const arm of payload.arms || []) {
    const row = Object.assign({}, arm)
    delete row.icon
    if (arm.icon) {
      try {
        const response = await fetch(API + '/api/arms/' + encodeURIComponent(arm.id) + '/icon', { cache: 'no-store' })
        if (response.ok) {
          const buffer = await response.arrayBuffer()
          if (buffer.byteLength <= 65536) {
            row.icon_data_uri = 'data:' + (response.headers.get('content-type') || 'image/png') + ';base64,' + toBase64(buffer)
          }
        }
      } catch (error) {
        /* no icon: the panel draws its generic glyph */
      }
    }
    available.push(row)
  }
  return { enabled, available }
}

async function importArmSkill(zipBase64) {
  const binary = atob(zipBase64)
  const bytes = new Uint8Array(binary.length)
  for (let i = 0; i < binary.length; i += 1) bytes[i] = binary.charCodeAt(i)
  const response = await fetch(API + '/api/arms/import', {
    method: 'POST',
    headers: { 'content-type': 'application/zip' },
    body: bytes,
  })
  const text = await response.text()
  let payload = null
  try {
    payload = text ? JSON.parse(text) : null
  } catch (error) {
    payload = null
  }
  if (!response.ok) throw new Error(payload && payload.error ? payload.error : 'HTTP ' + response.status)
  return armSkillsPayload()
}

async function callTool(name, args) {
  if (name === 'arm_state') return httpJson('/api/state')
  if (name === 'arm_motions') return httpJson('/api/motions')
  if (name === 'arm_skills') return armSkillsPayload()
  if (name === 'arm_select_skills') {
    await postJson('/api/arms/select', { action: args.action || 'set', ids: args.ids || [] })
    return armSkillsPayload()
  }
  if (name === 'arm_import_skill') return importArmSkill(args.zip_base64 || '')
  if (name === 'arm_play_motion') {
    return postJson('/api/play', { name: args.name, speed: args.speed, execute: Boolean(args.execute) })
  }
  if (name === 'arm_stop') return postJson('/api/stop', {})
  if (name === 'arm_resume') return postJson('/api/resume', {})
  if (name === 'arm_estop') return postJson('/api/estop', {})
  if (name === 'arm_camera_frame') {
    const stream = args.stream === 'depth' ? 'depth' : 'color'
    const response = await fetch(API + '/camera.jpg?stream=' + stream + '&t=' + Date.now(), { cache: 'no-store' })
    if (!response.ok) {
      const text = await response.text()
      throw new Error('camera unavailable: ' + text.slice(0, 200))
    }
    const buffer = await response.arrayBuffer()
    return { __image: toBase64(buffer), mimeType: 'image/jpeg', stream: stream }
  }
  throw new Error('unknown tool: ' + name)
}

function toolContent(payload) {
  if (payload && typeof payload.__image === 'string') {
    return {
      content: [
        { type: 'text', text: JSON.stringify({ stream: payload.stream, image: true }) },
        { type: 'image', data: payload.__image, mimeType: payload.mimeType },
      ],
    }
  }
  return { content: [{ type: 'text', text: JSON.stringify(payload) }] }
}

async function handleCall(id, params) {
  const name = params && params.name
  const args = (params && params.arguments) || {}
  log('tools/call ' + name + ' ' + JSON.stringify(args))
  try {
    const payload = await callTool(name, args)
    reply(id, toolContent(payload))
  } catch (error) {
    reply(id, { isError: true, content: [{ type: 'text', text: String(error && error.message || error) }] })
  }
}

function resize(height) {
  const next = Math.max(80, Math.min(2400, Number(height) || 0))
  iframe.style.height = next + 'px'
}

const SAMPLE_CARDS = {
  say: {
    tool: 'arm_say',
    args: { instruction: '向上移动 2 厘米', speed_percent: 20 },
    result: {
      ok: true, executed: false, status: 'preview',
      target_deg: [0, 30, -1.8, 60, 0, 0, 0],
      base_delta_mm: [0.2, 0.1, 20.0],
      warnings: ['J2 target 30.4° differs from measured 30.0° by 0.4°'],
    },
  },
  play: {
    tool: 'arm_play_motion',
    args: { name: 'nero-pick-demo-smooth', speed: 0.5 },
    result: {
      ok: true, executed: false, status: 'preview',
      name: 'nero-pick-demo-smooth', speed: 0.5, play_time_s: 99.6,
      approach_max_deg: 12.4, start_deg: [-2.6, 32.2, -6, 57, -0.3, -2.9, 61.6],
      target_deg: [-2.6, 17.3, -6, 75.7, -0.3, -2.9, 87.9],
      warnings: ['J7 range [61.6, 87.9] deg leaves soft limits [-87.0, 87.0] by 0.9 deg; clipped to the soft limit'],
      problems: [],
    },
  },
  blocks: {
    tool: 'arm_run_blocks',
    args: { name: 'square', mode: 'validate' },
    result: { ok: true, executed: false, status: 'executed', valid: true, max_block_visits: 6, warnings: [] },
  },
  state: {
    tool: 'arm_state',
    args: {},
    result: { ok: true, status: 'executed', backend: 'sim', model: 'nero', joints_deg: [0, 30, 0, 60, 0, 0, 0] },
  },
  look: {
    tool: 'arm_camera_frame',
    args: { stream: 'color' },
    result: { ok: false, executed: false, status: 'failed', error: 'camera unavailable: start ra-camera-replay' },
  },
  stop: {
    tool: 'arm_stop',
    args: {},
    result: { ok: true, status: 'executed', accepted: true },
  },
  estop: {
    tool: 'arm_estop',
    args: {},
    result: { ok: true, status: 'executed', accepted: true },
  },
}

function sendSampleCard() {
  const sample = SAMPLE_CARDS[CARD]
  if (!sample) return
  notify('ui/notifications/tool-input', { name: sample.tool, arguments: sample.args })
  setTimeout(function () {
    notify('ui/notifications/tool-result', {
      name: sample.tool,
      arguments: sample.args,
      result: { content: [{ type: 'text', text: JSON.stringify(sample.result) }] },
    })
  }, 60)
}

window.addEventListener('message', function (event) {
  if (event.source && !frameWindow) frameWindow = event.source
  if (frameWindow && event.source !== frameWindow) return
  const data = event.data
  if (!data || data.jsonrpc !== '2.0') return

  if (typeof data.method === 'string') {
    if (data.method === 'ui/initialize') {
      log('ui/initialize from app ' + JSON.stringify(data.params && data.params.appInfo))
      summary.textContent = 'initialized with ' + HOST_INFO.name
      reply(data.id, {
        protocolVersion: '2025-06-18',
        hostInfo: HOST_INFO,
        hostCapabilities: {
          openLinks: {},
          downloadFile: {},
          serverTools: {},
          serverResources: {},
          message: {},
        },
        hostContext: HOST_CONTEXT,
      })
      return
    }
    if (data.method === 'ui/notifications/initialized') {
      log('ui/notifications/initialized (inside the 5 s window)')
      setTimeout(sendSampleCard, 120)
      return
    }
    if (data.method === 'ui/notifications/size-changed') {
      resize(data.params && data.params.height)
      return
    }
    if (data.method === 'tools/call') {
      handleCall(data.id, data.params)
      return
    }
    log('notification ' + data.method)
    if (data.id !== undefined && data.id !== null) reply(data.id, {})
    return
  }
  if (data.id !== undefined) {
    log('response ' + data.id + (data.error ? ' error ' + data.error.message : ' ok'))
  }
})

iframe.addEventListener('load', function () {
  frameWindow = iframe.contentWindow
  log('iframe loaded: ../dist/panel.html')
})

// Start the app only once the host is listening, so ui/initialize is never lost.
iframe.src = '../dist/panel.html'
