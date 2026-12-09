import test from 'node:test'
import assert from 'node:assert/strict'
import { createRequire } from 'node:module'
import { pathToFileURL } from 'node:url'
import os from 'node:os'
import path from 'node:path'
import { fileURLToPath } from 'node:url'

const here = path.dirname(fileURLToPath(import.meta.url))
const clientPath = path.resolve(here, '..', 'client.js')

/**
 * React for rendering tests: the plugin's own devDependencies first
 * (`npm install --legacy-peer-deps` in this folder), then an explicit
 * DSH_PROFILE_NODE_MODULES, then the default DSH profile folder. The DSH web
 * shell bundles React, so a profile may not contain it.
 */
const roots = [
  path.resolve(here, '..'),
  process.env.DSH_PROFILE_NODE_MODULES,
  path.join(os.homedir(), '.dsh', 'profiles', 'node_modules'),
].filter(Boolean)

function resolveFrom(root, specifier) {
  try {
    const require = createRequire(path.join(root, 'package.json'))
    return require.resolve(specifier)
  } catch {
    return undefined
  }
}

let reactPath
let serverPath
for (const root of roots) {
  const react = resolveFrom(root, 'react')
  const server = resolveFrom(root, 'react-dom/server')
  if (react && server) {
    reactPath = react
    serverPath = server
    break
  }
}

if (!reactPath || !serverPath) {
  throw new Error(
    'client.test.mjs needs real react and react-dom/server. '
    + 'Set DSH_PROFILE_NODE_MODULES to a node_modules directory that contains them.',
  )
}

const requireReact = createRequire(reactPath)
const React = requireReact('react')
const ReactDOMServer = requireReact(serverPath)

const uiStub = new Proxy({}, { get: () => () => null })
function fakeRequire(specifier) {
  if (specifier === 'react') return React
  if (specifier === 'react-dom/server') return ReactDOMServer
  if (specifier === 'react/jsx-runtime') return { jsx: React.createElement, jsxs: React.createElement, Fragment: React.Fragment }
  if (specifier.startsWith('@deepseek-ai/')) return uiStub
  throw new Error(`unexpected client require: ${specifier}`)
}

let registration
globalThis.window = {
  __ModuleLoader__: {
    load(value) {
      registration = value
    },
  },
}

await import(pathToFileURL(clientPath).href)

test('client.js registers a DSH client bundle', () => {
  assert.ok(registration, 'window.__ModuleLoader__.load should be called')
  assert.equal(registration.id, 'dsh-robot-agent')
  assert.equal(typeof registration.factory, 'function')
})

function makeClientContext() {
  const dictionaries = new Map()
  const tabs = []
  const registrations = []
  const effects = []
  const locale = {
    register(namespace, dicts) {
      dictionaries.set(namespace, dicts)
      return () => dictionaries.delete(namespace)
    },
    bind(namespace) {
      return (key, params) => {
        const template = dictionaries.get(namespace)?.zh?.[key] ?? key
        if (!params) return template
        return template.replace(/\{(\w+)\}/g, (match, name) => (name in params ? String(params[name]) : match))
      }
    },
  }
  const slots = {
    inject(_name, callback) {
      return callback()
    },
    register(definition, component) {
      registrations.push({ definition, component })
      return () => {}
    },
  }
  const ctx = {
    effect(execute) {
      const dispose = execute()
      effects.push(dispose)
      return dispose
    },
    locale,
    sidebarRightTabs: {
      register(definition) {
        tabs.push(definition)
        return () => {}
      },
    },
    slots,
  }
  return { ctx, dictionaries, tabs, registrations, effects }
}

const mod = registration.factory(fakeRequire)
const mounted = makeClientContext()
mod.apply(mounted.ctx)
const t = mounted.ctx.locale.bind('robot')

test('the shared robot UI core is inlined and exposed', () => {
  assert.ok(mod.robotUi, 'the factory should expose the inlined core')
  assert.equal(typeof mod.robotUi.mountPanel, 'function')
  assert.equal(typeof mod.robotUi.renderToolCard, 'function')
  assert.equal(typeof mod.robotUi.httpApi, 'function')
  assert.match(mod.coreCss, /\.ra-panel/)
  assert.match(mod.coreCss, /data-ra-skin="dsh"/)
  assert.match(mod.coreCss, /\.ra-arm-row/)
})

test('apply registers the robot tab, its body, title, locale and four tool cards', () => {
  assert.deepEqual(mod.inject, ['slots', 'locale', 'sidebarRightTabs'])
  assert.equal(mounted.tabs.length, 1)
  assert.equal(mounted.tabs[0].kind, 'robot')
  assert.equal(mounted.tabs[0].id, 'dsh-robot-agent')
  assert.equal(mounted.tabs[0].title(), '机械臂 / Robot')
  assert.equal(mounted.dictionaries.get('robot').zh['tab.title'], '机械臂 / Robot')
  assert.equal(mounted.dictionaries.get('robot').en['tab.title'], '机械臂 / Robot')

  const byName = (name) => mounted.registrations.filter((entry) => entry.definition.name === name)
  assert.equal(byName('sidebar.right.pane.tab').length, 1)
  assert.equal(byName('sidebar.right.pane.tab.title').length, 1)
  const cards = byName('tool.call.toolview').map((entry) => entry.definition.key).sort()
  assert.deepEqual(cards, ['robot_look', 'robot_play_motion', 'robot_run_blocks', 'robot_say'])
})

test('the right-sidebar pane mounts the shared panel into its own node', () => {
  const panelEntry = mounted.registrations.find((entry) => entry.definition.name === 'sidebar.right.pane.tab')
  const html = ReactDOMServer.renderToString(React.createElement(panelEntry.component, {
    t,
    locale: 'zh-CN',
    useTabInfo: () => ({
      tab: { visible: true, title: '机械臂 / Robot', navigation: {}, actions: {} },
      panel: { id: 'pane-1' },
      sidebar: { expanded: true, fullscreen: false },
    }),
  }))
  assert.match(html, /data-robot-panel-mount/)
  assert.match(html, /机械臂 \/ Robot/)
  assert.match(html, /class="robotMount"/)
})

function runningBlock(name, args) {
  return {
    kind: 'running',
    callId: 'call-1',
    name,
    argsRaw: JSON.stringify(args),
    turn: 1,
    step: 1,
    time: Date.now(),
    subCalls: [],
  }
}

function resultBlock(name, args, meta, options = {}) {
  return {
    kind: 'tool-result',
    seq: 1,
    time: Date.now(),
    callId: 'call-1',
    call: { name, argsRaw: JSON.stringify(args) },
    callTime: Date.now(),
    content: options.content ?? [{ type: 'text', text: options.text ?? 'ok' }],
    isError: Boolean(options.isError),
    meta,
    subCalls: [],
  }
}

function cardFor(toolName) {
  return mounted.registrations.find((entry) => entry.definition.name === 'tool.call.toolview' && entry.definition.key === toolName).component
}

function renderCard(toolName, block) {
  return ReactDOMServer.renderToString(React.createElement(cardFor(toolName), { t, block }))
}

test('each tool-card slot renders through the shared card renderer', () => {
  const html = renderCard('robot_say', runningBlock('robot_say', { instruction: '向上 2 厘米' }))
  assert.match(html, /data-robot-tool-card="robot_say"/)

  const result = renderCard('robot_play_motion', resultBlock('robot_play_motion', { name: 'nero-pick-demo' }, {
    status: 'preview',
    name: 'nero-pick-demo',
    speed: 0.5,
  }))
  assert.match(result, /data-robot-tool-card="robot_play_motion"/)

  const failed = renderCard('robot_look', resultBlock('robot_look', { stream: 'color' }, null, {
    isError: true,
    text: 'camera offline',
  }))
  assert.match(failed, /data-robot-tool-card="robot_look"/)
})
