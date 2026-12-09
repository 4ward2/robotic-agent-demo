/**
 * Test harness: loads the workbench sources inside node:vm with a minimal fake
 * window/document. Node built-ins only — no npm packages, no browser.
 *
 * Only the modules under test are loaded (wb-util, wb-api, wb-markdown,
 * wb-editor-scratch), in the same order as build.mjs concatenates them, so the
 * DOM/UI modules (layout, views, panel, chat, main) never run.
 */

import { readFileSync } from 'node:fs'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'
import vm from 'node:vm'

const HERE = dirname(fileURLToPath(import.meta.url))

export const REPO_ROOT = resolve(HERE, '..', '..', '..', '..')
export const WORKBENCH_SRC = join(REPO_ROOT, 'integrations', 'ui', 'src', 'workbench')
export const EXAMPLES_DIR = join(REPO_ROOT, 'examples', 'blocks')
export const CONTRACT_PATH = join(REPO_ROOT, '.venv', 'delegate', 'workbench-contract.md')
export const BLOCKS_DOC_PATH = join(REPO_ROOT, 'docs', 'blocks.md')

// ---------------------------------------------------------------------------
// Minimal fake DOM (elements, text nodes, fragments) good enough for
// wb-util.js, wb-markdown.js and module-level evaluation of wb-editor-scratch.js.
// ---------------------------------------------------------------------------

const ELEMENT_NODE = 1
const TEXT_NODE = 3
const FRAGMENT_NODE = 11

export class FakeNode {
  constructor(nodeType, nodeName, data) {
    this.nodeType = nodeType
    this.nodeName = nodeName || null
    this.data = data
    this.childNodes = []
    this.attributes = {}
    this.parentNode = null
    this.className = ''
    this.style = {}
  }

  appendChild(child) {
    if (child && child.nodeType === FRAGMENT_NODE) {
      while (child.childNodes.length) this.appendChild(child.childNodes[0])
      return child
    }
    if (child && child.parentNode) child.parentNode.removeChild(child)
    child.parentNode = this
    this.childNodes.push(child)
    return child
  }

  removeChild(child) {
    const index = this.childNodes.indexOf(child)
    if (index >= 0) this.childNodes.splice(index, 1)
    if (child) child.parentNode = null
    return child
  }

  get firstChild() {
    return this.childNodes.length ? this.childNodes[0] : null
  }

  setAttribute(name, value) {
    this.attributes[name] = String(value)
  }

  getAttribute(name) {
    return Object.prototype.hasOwnProperty.call(this.attributes, name)
      ? this.attributes[name]
      : null
  }

  hasAttribute(name) {
    return Object.prototype.hasOwnProperty.call(this.attributes, name)
  }

  get textContent() {
    if (this.nodeType === TEXT_NODE) return this.data
    return this.childNodes.map((child) => child.textContent).join('')
  }

  set textContent(value) {
    this.childNodes.forEach((child) => { child.parentNode = null })
    this.childNodes = []
    const text = value === undefined || value === null ? '' : String(value)
    if (text) this.appendChild(new FakeNode(TEXT_NODE, '#text', text))
  }

  addEventListener() {}
  removeEventListener() {}
  set title(value) { this._title = String(value) }
  get title() { return this._title || '' }
  set href(value) { this._href = String(value) }
  get href() { return this._href === undefined ? null : this._href }
  set target(value) { this._target = String(value) }
  get target() { return this._target === undefined ? '' : this._target }
  set rel(value) { this._rel = String(value) }
  get rel() { return this._rel === undefined ? '' : this._rel }
}

function createFakeDocument() {
  const created = []
  function make(node) {
    created.push(node)
    return node
  }
  return {
    created,
    createElement(tag) {
      return make(new FakeNode(ELEMENT_NODE, String(tag).toLowerCase()))
    },
    createElementNS(_ns, tag) {
      return make(new FakeNode(ELEMENT_NODE, String(tag).toLowerCase()))
    },
    createTextNode(text) {
      return make(new FakeNode(TEXT_NODE, '#text', String(text)))
    },
    createDocumentFragment() {
      return make(new FakeNode(FRAGMENT_NODE, '#document-fragment'))
    },
    querySelector() { return null },
    querySelectorAll() { return [] },
    getElementById() { return null },
    head: new FakeNode(ELEMENT_NODE, 'head'),
    body: new FakeNode(ELEMENT_NODE, 'body'),
    addEventListener() {},
  }
}

/** Depth-first list of element nodes under `root` (inclusive). */
export function collectElements(root) {
  const out = []
  const stack = [root]
  while (stack.length) {
    const node = stack.pop()
    if (!node) continue
    if (node.nodeType === ELEMENT_NODE) out.push(node)
    for (let i = node.childNodes.length - 1; i >= 0; i -= 1) stack.push(node.childNodes[i])
  }
  return out
}

/** Concatenated text content of the tree. */
export function textOf(root) {
  return root ? root.textContent : ''
}

/** JSON round-trip so node:assert/strict deep compares never cross VM realms. */
export function plain(value) {
  return JSON.parse(JSON.stringify(value))
}

function createLocalStorage() {
  const map = new Map()
  return {
    getItem(key) { return map.has(String(key)) ? map.get(String(key)) : null },
    setItem(key, value) { map.set(String(key), String(value)) },
    removeItem(key) { map.delete(String(key)) },
    clear() { map.clear() },
  }
}

// wb-api.js does `init.body instanceof Blob`; node:vm realms have no Blob.
class FakeBlob {
  constructor(parts) {
    this.parts = parts ? parts.map(String) : []
  }
}

// ---------------------------------------------------------------------------
// VM loader
// ---------------------------------------------------------------------------

export function loadWorkbench() {
  const document = createFakeDocument()
  const sandbox = {
    console,
    setTimeout,
    clearTimeout,
    setInterval,
    clearInterval,
    document,
    localStorage: createLocalStorage(),
    navigator: { language: 'zh-CN' },
    Blob: FakeBlob,
    // No network in tests: anything that misses the mock layer must fail loudly.
    fetch() {
      return Promise.reject(new Error('network is disabled in tests'))
    },
  }
  sandbox.window = sandbox
  const context = vm.createContext(sandbox)

  function run(code, filename) {
    return vm.runInContext(code, context, { filename })
  }
  function load(name) {
    run(readFileSync(join(WORKBENCH_SRC, name), 'utf8'), name)
  }

  // Order matches build.mjs's WORKBENCH_SCRIPTS concatenation.
  load('wb-util.js')
  // Normally set at the top of wb-layout.js; wb-editor-scratch.js assigns into it.
  run('WB.editorFactory = WB.editorFactory || {}', 'test-prelude')
  load('wb-api.js')
  load('wb-markdown.js')
  load('wb-editor-scratch.js')
  load('wb-editor-arm.js')

  return { context, document, WB: sandbox.WB, run }
}

/** Resolve `predicate()` or throw after `deadlineMs`. */
export function waitFor(predicate, deadlineMs = 5000, stepMs = 20) {
  return new Promise((resolve, reject) => {
    const started = Date.now()
    function tick() {
      let value = null
      try {
        value = predicate()
      } catch (error) {
        reject(error)
        return
      }
      if (value) {
        resolve(value)
        return
      }
      if (Date.now() - started > deadlineMs) {
        reject(new Error(`waitFor timed out after ${deadlineMs} ms`))
        return
      }
      setTimeout(tick, stepMs)
    }
    tick()
  })
}
