/**
 * Host detection: which skin and which API path the panel should use.
 *
 *   'dsh'   — the DSH web frontend (its module loader owns the page)
 *   'codex' — the Codex desktop MCP Apps host
 *   'mcp'   — any other MCP Apps host
 *   'web'   — standalone browser page (the agent console)
 *
 * Explicit input wins, then a ?skin= query parameter (standalone console),
 * then the DSH loader global, then the MCP Apps handshake facts:
 * hostInfo.client_type === 'codex_desktop', or hostInfo.name === 'chatgpt'
 * with hostContext.platform === 'desktop'.
 */

var RA_SKINS = ['dsh', 'codex', 'mcp', 'web']

function raNormalizeSkin(value) {
  if (typeof value !== 'string') return null
  var skin = value.trim().toLowerCase()
  return RA_SKINS.indexOf(skin) >= 0 ? skin : null
}

function raUrlParam(win, name) {
  try {
    var search = win && win.location && typeof win.location.search === 'string' ? win.location.search : ''
    if (!search) return null
    var params = new URLSearchParams(search)
    return params.get(name)
  } catch (error) {
    return null
  }
}

function detectHost(options) {
  var opts = options || {}
  var explicit = raNormalizeSkin(opts.explicit)
  if (explicit) return explicit

  var win = opts.window || (typeof window !== 'undefined' ? window : null)

  // DSH loads every client plugin through window.__ModuleLoader__; the panel is
  // mounted inside its right-sidebar pane.
  if (win && (win.__ModuleLoader__ || win.__dshHost)) return 'dsh'

  var hostInfo = opts.hostInfo || null
  var hostContext = opts.hostContext || null
  if (hostInfo && typeof hostInfo === 'object') {
    var clientType = typeof hostInfo.client_type === 'string' ? hostInfo.client_type : ''
    var name = typeof hostInfo.name === 'string' ? hostInfo.name.toLowerCase() : ''
    var platform = hostContext && typeof hostContext.platform === 'string' ? hostContext.platform : ''
    if (clientType === 'codex_desktop') return 'codex'
    if (name === 'chatgpt' && platform === 'desktop') return 'codex'
    return 'mcp'
  }

  // Standalone console / dev harness: ?skin=dsh|codex|mcp|web
  var skinParam = raNormalizeSkin(opts.skin || raUrlParam(win, 'skin'))
  if (skinParam) return skinParam

  return 'web'
}

/** Theme the panel should paint before the host has said anything. */
function detectTheme(options) {
  var opts = options || {}
  var win = opts.window || (typeof window !== 'undefined' ? window : null)
  var fromHost = opts.hostContext && typeof opts.hostContext.theme === 'string' ? opts.hostContext.theme : ''
  if (fromHost === 'light' || fromHost === 'dark') return fromHost
  var fromQuery = raUrlParam(win, 'theme')
  if (fromQuery === 'light' || fromQuery === 'dark') return fromQuery
  try {
    if (win && typeof win.matchMedia === 'function' && win.matchMedia('(prefers-color-scheme: dark)').matches) return 'dark'
  } catch (error) {
    /* no matchMedia: stay light */
  }
  return 'light'
}

/** Put the skin and theme on an element (defaults to <html>). */
function applySkin(host, theme, target) {
  var el = target || (typeof document !== 'undefined' ? document.documentElement : null)
  if (!el) return
  el.setAttribute('data-ra-skin', raNormalizeSkin(host) || 'web')
  if (theme === 'light' || theme === 'dark') {
    el.setAttribute('data-theme', theme)
    el.style.colorScheme = theme
  }
}
