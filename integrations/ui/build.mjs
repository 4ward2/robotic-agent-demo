#!/usr/bin/env node
/**
 * Bundle integrations/ui/src into the two shipped artefacts plus the
 * single-file MCP App, then copy them where the Python packages expect them.
 *
 *   node integrations/ui/build.mjs
 *
 * Node built-ins only.  No npm packages, no network, no minifier: the output
 * stays readable so users never need Node to run the UI (dist/ is committed).
 */

import { existsSync } from 'node:fs'
import { cp, mkdir, readFile, writeFile } from 'node:fs/promises'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const HERE = dirname(fileURLToPath(import.meta.url))
const REPO = resolve(HERE, '..', '..')
const SRC = join(HERE, 'src')
const STYLES = join(HERE, 'styles')
const DIST = join(HERE, 'dist')

const SCRIPTS = ['i18n.js', 'detect.js', 'bridge.js', 'api.js', 'core.js']
const SHEETS = ['base.css', 'codex.css', 'dsh.css', 'mcp.css', 'web.css']
const VERSION = '1.0.0'

// Standalone workbench: its own bundle, loaded after robot-ui.js (which keeps
// providing the shared HTTP adapter and the compact panel untouched).
const WORKBENCH_SRC = join(SRC, 'workbench')
const WORKBENCH_SCRIPTS = [
  'wb-util.js',
  'wb-api.js',
  'wb-markdown.js',
  'wb-layout.js',
  'wb-views.js',
  'wb-editor-camera.js',
  'wb-editor-arm.js',
  'wb-editor-doc.js',
  'wb-editor-scratch.js',
  'wb-panel.js',
  'wb-chat.js',
  'wb-main.js',
]
const WORKBENCH_SHEETS = ['workbench.css']
const VENDOR = join(HERE, 'vendor')

const COPY_TARGETS = [
  { from: 'panel.html', to: join(REPO, 'robot_agent', 'mcp', 'ui', 'panel.html') },
  { from: 'robot-ui.js', to: join(REPO, 'robot_agent', 'console', 'web', 'robot-ui.js') },
  { from: 'robot-ui.css', to: join(REPO, 'robot_agent', 'console', 'web', 'robot-ui.css') },
  { from: 'workbench.js', to: join(REPO, 'robot_agent', 'console', 'web', 'workbench.js') },
  { from: 'workbench.css', to: join(REPO, 'robot_agent', 'console', 'web', 'workbench.css') },
]

const BOOT = `(function () {
  var bridge = RobotUI.createBridge()
  var root = document.getElementById('root')
  var toolSlot = document.getElementById('tool')
  var lastTool = null

  function toolNameOf(params) {
    if (!params || typeof params !== 'object') return ''
    if (typeof params.name === 'string') return params.name
    if (typeof params.toolName === 'string') return params.toolName
    if (params.tool && typeof params.tool.name === 'string') return params.tool.name
    if (params.call && typeof params.call.name === 'string') return params.call.name
    return ''
  }

  function showCard(tool, args, result, phase) {
    if (!tool) return
    toolSlot.hidden = false
    RobotUI.renderToolCard(toolSlot, { tool: tool, args: args || {}, result: result, phase: phase })
  }

  bridge.onEvent(function (type, params) {
    if (type === 'tool-input' || type === 'tool-input-partial') {
      var tool = toolNameOf(params)
      var args = (params && (params.arguments || params.args || params.input)) || {}
      if (tool) lastTool = { tool: tool, args: args }
      showCard(tool || (lastTool && lastTool.tool), args, null, 'running')
      return
    }
    if (type === 'tool-result') {
      var name = toolNameOf(params) || (lastTool && lastTool.tool) || ''
      var result = params && params.result !== undefined ? params.result : params
      var callArgs = (params && (params.arguments || params.args)) || (lastTool && lastTool.args) || {}
      showCard(name, callArgs, result, 'result')
      return
    }
    if (type === 'tool-cancelled') {
      toolSlot.hidden = true
      lastTool = null
      return
    }
    if (type === 'host-context-changed') {
      var theme = params && params.theme
      if (theme === 'light' || theme === 'dark') root.setAttribute('data-theme', theme)
    }
  })

  bridge.initialize().then(function (handshake) {
    var host = RobotUI.detectHost({
      hostInfo: handshake && handshake.hostInfo,
      hostContext: handshake && handshake.hostContext,
    })
    var theme = RobotUI.detectTheme({ hostContext: handshake && handshake.hostContext })
    RobotUI.applySkin(host, theme)
    var api = host === 'codex' || host === 'mcp'
      ? RobotUI.mcpAppsApi(bridge)
      : RobotUI.httpApi('', { routes: 'api' })
    RobotUI.mountPanel(root, {
      api: api,
      host: host,
      locale: navigator.language,
      hostContext: handshake && handshake.hostContext,
    })

    // A host (or a dev harness) may seed the first tool call either as a
    // global or through the ?tool= query parameter.
    var seeded = null
    try {
      var params = new URLSearchParams(location.search)
      var seededTool = params.get('tool')
      if (seededTool) seeded = { tool: seededTool, args: {}, result: null }
    } catch (error) {
      seeded = null
    }
    if (!seeded && window.__RA_TOOL__ && typeof window.__RA_TOOL__ === 'object') {
      seeded = window.__RA_TOOL__
    }
    if (seeded) {
      showCard(seeded.tool || seeded.name, seeded.args || seeded.arguments || {}, seeded.result || null,
        seeded.result ? 'result' : 'running')
    }
  })
})()
`

function banner(kind) {
  return `/* Robot UI ${VERSION} — ${kind}. Generated by integrations/ui/build.mjs; edit the sources in integrations/ui/. */\n`
}

async function buildScript() {
  const parts = []
  for (const name of SCRIPTS) {
    const body = await readFile(join(SRC, name), 'utf8')
    parts.push(`// ---- ${name} ${'-'.repeat(Math.max(4, 68 - name.length))}\n${body.trim()}\n`)
  }
  const exported = [
    'mountPanel',
    'unmountPanel',
    'renderToolCard',
    'unmountToolCard',
    'createBridge',
    'applyHostContext',
    'applySkin',
    'detectHost',
    'detectTheme',
    'httpApi',
    'mcpAppsApi',
    'setLocale',
    'getLocale',
    't',
  ]
  return `${banner('IIFE, global RobotUI')}(function (global) {
  'use strict'

${parts.join('\n')}

  global.RobotUI = {
${exported.map((name) => `    ${name}: ${name},`).join('\n')}
    version: '${VERSION}',
  }
})(typeof globalThis !== 'undefined' ? globalThis : window)
`
}

async function buildStyles() {
  const parts = []
  for (const name of SHEETS) {
    const body = await readFile(join(STYLES, name), 'utf8')
    parts.push(body.trim())
  }
  return `${banner('base + codex + dsh + mcp + web skins')}\n${parts.join('\n\n')}\n`
}

function buildPanel(css, js) {
  return `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="color-scheme" content="light dark">
<title>机械臂 / Robot arm</title>
<style>
${css}
html, body {
  margin: 0;
  padding: 0;
  background: var(--ra-bg);
  color: var(--ra-text);
  font-family: var(--ra-font-sans);
}
#root { min-width: 0; }
.ra-tool-slot { padding: 12px 12px 0; }
.ra-tool-slot[hidden] { display: none; }
</style>
</head>
<body>
<div id="tool" class="ra-tool-slot" hidden></div>
<div id="root"></div>
<script>
${js}
</script>
<script>
${BOOT}
</script>
</body>
</html>
`
}

async function buildWorkbench() {
  const parts = []
  for (const name of WORKBENCH_SCRIPTS) {
    const body = await readFile(join(WORKBENCH_SRC, name), 'utf8')
    parts.push(`// ---- workbench/${name} ${'-'.repeat(Math.max(4, 60 - name.length))}\n${body.trim()}\n`)
  }
  return `${banner('standalone workbench, IIFE, global Workbench')}(function (global) {
  'use strict'

${parts.join('\n')}

  global.Workbench = {
    boot: WB.boot,
    actions: WB.actions,
    layout: WB.layout,
    panel: WB.panel,
    chat: WB.chat,
    WB: WB,
    version: '${VERSION}',
  }
})(typeof globalThis !== 'undefined' ? globalThis : window)
`
}

async function buildWorkbenchStyles() {
  const parts = []
  for (const name of WORKBENCH_SHEETS) {
    const body = await readFile(join(STYLES, name), 'utf8')
    parts.push(body.trim())
  }
  return `${banner('workbench shell and panels')}\n${parts.join('\n\n')}\n`
}

async function main() {
  await mkdir(DIST, { recursive: true })
  const js = await buildScript()
  const css = await buildStyles()
  const panel = buildPanel(css, js)

  const workbenchJs = await buildWorkbench()
  const workbenchCss = await buildWorkbenchStyles()

  const outputs = [
    ['robot-ui.js', js],
    ['robot-ui.css', css],
    ['panel.html', panel],
    ['workbench.js', workbenchJs],
    ['workbench.css', workbenchCss],
  ]
  for (const [name, body] of outputs) {
    await writeFile(join(DIST, name), body, 'utf8')
  }

  for (const target of COPY_TARGETS) {
    await mkdir(dirname(target.to), { recursive: true })
    const body = outputs.find(([name]) => name === target.from)[1]
    await writeFile(target.to, body, 'utf8')
  }

  const vendorSource = join(VENDOR, 'blockly')
  const vendorTarget = join(REPO, 'robot_agent', 'console', 'web', 'vendor', 'blockly')
  await mkdir(dirname(vendorTarget), { recursive: true })
  await cp(vendorSource, vendorTarget, { recursive: true, force: true })

  const threeTarget = join(REPO, 'robot_agent', 'console', 'web', 'vendor', 'three')
  await mkdir(dirname(threeTarget), { recursive: true })
  await cp(join(VENDOR, 'three'), threeTarget, { recursive: true, force: true })

  const armsSource = join(HERE, 'assets', 'arms')
  const armsTarget = join(REPO, 'robot_agent', 'console', 'web', 'assets', 'arms')
  if (existsSync(armsSource)) {
    await mkdir(dirname(armsTarget), { recursive: true })
    await cp(armsSource, armsTarget, { recursive: true, force: true })
  }

  const sizes = outputs.map(([name, body]) => `${name} ${(body.length / 1024).toFixed(1)} KiB`)
  process.stdout.write(`robot-ui: ${sizes.join(', ')}\n`)
  process.stdout.write(
    'copied: robot_agent/mcp/ui/panel.html, robot_agent/console/web/robot-ui.{js,css}, '
    + 'workbench.{js,css}, vendor/blockly/, vendor/three/, assets/arms/\n',
  )
}

main().catch((error) => {
  process.stderr.write(`build failed: ${error && error.stack ? error.stack : error}\n`)
  process.exitCode = 1
})
