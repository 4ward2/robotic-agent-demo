/**
 * Minimal MCP Apps view-side client (JSON-RPC 2.0 over postMessage).
 *
 * Implements the public MCP Apps handshake only:
 *   ui/initialize                        -> {protocolVersion, hostInfo, hostCapabilities, hostContext}
 *   ui/notifications/initialized         (sent right after the result, inside the 5 s window)
 *   ui/notifications/tool-input[tool-result|tool-cancelled|host-context-changed]
 *   ui/notifications/size-changed        (ResizeObserver driven)
 *   tools/call                           (requests with ids and timeouts)
 *
 * Host context styles are copied onto :root as CSS custom properties, and the
 * theme is mirrored to <html data-theme> plus color-scheme.
 */

var RA_PROTOCOL_VERSION = '2025-06-18'
var RA_APP_INFO = { name: 'robot-agent-panel', version: '1.0.0' }

function raIsObject(value) {
  return value !== null && typeof value === 'object'
}

/** Apply hostContext.theme and hostContext.styles.variables to the document. */
function applyHostContext(hostContext) {
  if (!raIsObject(hostContext)) return false
  if (typeof document === 'undefined') return false
  var root = document.documentElement
  if (hostContext.theme === 'light' || hostContext.theme === 'dark') {
    root.setAttribute('data-theme', hostContext.theme)
    root.style.colorScheme = hostContext.theme
  }
  var styles = hostContext.styles
  var variables = styles && raIsObject(styles.variables) ? styles.variables : null
  if (variables) {
    Object.keys(variables).forEach(function (name) {
      if (typeof name !== 'string' || name.indexOf('--') !== 0) return
      var value = variables[name]
      if (typeof value === 'string' || typeof value === 'number') {
        root.style.setProperty(name, String(value))
      }
    })
  }
  return true
}

function createBridge(options) {
  var opts = options || {}
  var win = opts.window || (typeof window !== 'undefined' ? window : null)
  var requestTimeoutMs = typeof opts.requestTimeoutMs === 'number' ? opts.requestTimeoutMs : 15000
  var initTimeoutMs = typeof opts.initTimeoutMs === 'number' ? opts.initTimeoutMs : 4000
  var target = opts.target || (win && win.parent && win.parent !== win ? win.parent : null)
  var nextId = 1
  var pending = {}
  var listeners = []
  var disposed = false
  var sizeObserver = null
  var sizeFrame = 0

  var state = {
    hostInfo: null,
    hostCapabilities: null,
    hostContext: null,
    standalone: !target,
    initialized: false,
  }

  function post(message) {
    if (disposed || !target) return false
    try {
      // Sandboxed MCP Apps frames have an opaque origin, so the host is
      // addressed with '*' and validates the sender itself.
      target.postMessage(message, '*')
      return true
    } catch (error) {
      return false
    }
  }

  function emit(type, data) {
    listeners.slice().forEach(function (listener) {
      try {
        listener(type, data)
      } catch (error) {
        // a broken listener must not stop the others
      }
    })
  }

  function settle(id, ok, payload) {
    var entry = pending[id]
    if (!entry) return
    delete pending[id]
    if (entry.timer) clearTimeout(entry.timer)
    if (ok) entry.resolve(payload)
    else entry.reject(payload)
  }

  function request(method, params, timeoutMs) {
    if (!target) {
      return Promise.reject(new Error('no MCP Apps host is connected'))
    }
    var id = nextId++
    var message = { jsonrpc: '2.0', id: id, method: method }
    if (params !== undefined) message.params = params
    var timeout = typeof timeoutMs === 'number' ? timeoutMs : requestTimeoutMs
    return new Promise(function (resolve, reject) {
      pending[id] = { resolve: resolve, reject: reject, timer: null }
      pending[id].timer = setTimeout(function () {
        settle(id, false, new Error('MCP request timed out: ' + method))
      }, timeout)
      if (!post(message)) settle(id, false, new Error('MCP host is not reachable'))
    })
  }

  function notify(method, params) {
    var message = { jsonrpc: '2.0', method: method }
    if (params !== undefined) message.params = params
    return post(message)
  }

  function handleHostRequest(message) {
    var id = message.id
    var method = typeof message.method === 'string' ? message.method : ''
    if (method === 'ping') {
      post({ jsonrpc: '2.0', id: id, result: {} })
      return
    }
    if (method === 'ui/open-link' && raIsObject(message.params) && typeof message.params.url === 'string') {
      try {
        win.open(message.params.url, '_blank', 'noopener')
      } catch (error) {
        /* blocked popup: ignore */
      }
    }
    // Unhandled host requests still need an answer, otherwise the host waits.
    post({ jsonrpc: '2.0', id: id, result: {} })
  }

  function handleNotification(message) {
    var method = message.method
    var params = raIsObject(message.params) ? message.params : {}
    if (method === 'ui/notifications/host-context-changed') {
      var context = raIsObject(params.hostContext) ? params.hostContext : params
      state.hostContext = Object.assign({}, state.hostContext || {}, context)
      applyHostContext(state.hostContext)
      emit('host-context-changed', state.hostContext)
      return
    }
    if (method === 'ui/notifications/tool-input' || method === 'ui/notifications/tool-input-partial') {
      emit(method === 'ui/notifications/tool-input' ? 'tool-input' : 'tool-input-partial', params)
      return
    }
    if (method === 'ui/notifications/tool-result') {
      emit('tool-result', params)
      return
    }
    if (method === 'ui/notifications/tool-cancelled') {
      emit('tool-cancelled', params)
      return
    }
    if (method === 'ui/resource-teardown') {
      emit('resource-teardown', params)
    }
  }

  function onMessage(event) {
    if (disposed) return
    var data = event && event.data
    if (typeof data === 'string') {
      try {
        data = JSON.parse(data)
      } catch (error) {
        return
      }
    }
    if (!raIsObject(data) || data.jsonrpc !== '2.0') return
    if (data.id !== undefined && data.id !== null && (data.result !== undefined || data.error !== undefined)) {
      if (data.error) {
        var error = new Error(typeof data.error.message === 'string' ? data.error.message : 'MCP error')
        error.code = data.error.code
        settle(data.id, false, error)
      } else {
        settle(data.id, true, data.result)
      }
      return
    }
    if (typeof data.method === 'string' && data.method.indexOf('ui/') === 0) {
      if (data.id !== undefined && data.id !== null) handleHostRequest(data)
      else handleNotification(data)
    }
  }

  function startSizeTracking() {
    if (sizeObserver || typeof window === 'undefined') return
    var Observer = typeof window.ResizeObserver === 'function' ? window.ResizeObserver : null
    if (!Observer) return
    var measure = function () {
      if (sizeFrame) return
      var schedule = typeof window.requestAnimationFrame === 'function'
        ? window.requestAnimationFrame.bind(window)
        : function (fn) { return setTimeout(fn, 16) }
      sizeFrame = schedule(function () {
        sizeFrame = 0
        var doc = document.documentElement
        var width = Math.ceil((doc && doc.clientWidth) || 0)
        var height = Math.ceil(Math.max(
          (doc && doc.scrollHeight) || 0,
          (document.body && document.body.scrollHeight) || 0
        ))
        notify('ui/notifications/size-changed', { width: width, height: height })
      })
    }
    sizeObserver = new Observer(measure)
    sizeObserver.observe(document.documentElement)
    if (document.body) sizeObserver.observe(document.body)
    measure()
  }

  function initialize() {
    if (state.initialized) {
      return Promise.resolve({
        protocolVersion: RA_PROTOCOL_VERSION,
        hostInfo: state.hostInfo,
        hostCapabilities: state.hostCapabilities,
        hostContext: state.hostContext,
        standalone: state.standalone,
      })
    }
    state.initialized = true
    if (!target) {
      return Promise.resolve({
        protocolVersion: RA_PROTOCOL_VERSION,
        hostInfo: null,
        hostCapabilities: null,
        hostContext: null,
        standalone: true,
      })
    }
    return request('ui/initialize', {
      protocolVersion: RA_PROTOCOL_VERSION,
      appInfo: RA_APP_INFO,
      appCapabilities: {},
    }, initTimeoutMs).then(function (result) {
      result = raIsObject(result) ? result : {}
      state.hostInfo = raIsObject(result.hostInfo) ? result.hostInfo : null
      state.hostCapabilities = raIsObject(result.hostCapabilities) ? result.hostCapabilities : null
      state.hostContext = raIsObject(result.hostContext) ? result.hostContext : null
      if (state.hostContext) applyHostContext(state.hostContext)
      // The host gives the view 5 seconds to confirm the handshake.
      notify('ui/notifications/initialized', {})
      startSizeTracking()
      return {
        protocolVersion: typeof result.protocolVersion === 'string' ? result.protocolVersion : RA_PROTOCOL_VERSION,
        hostInfo: state.hostInfo,
        hostCapabilities: state.hostCapabilities,
        hostContext: state.hostContext,
        standalone: false,
      }
    }).catch(function () {
      state.standalone = true
      return {
        protocolVersion: RA_PROTOCOL_VERSION,
        hostInfo: null,
        hostCapabilities: null,
        hostContext: null,
        standalone: true,
      }
    })
  }

  function callTool(name, args, timeoutMs) {
    return request('tools/call', { name: name, arguments: args || {} }, timeoutMs)
  }

  function onEvent(listener) {
    if (typeof listener !== 'function') return function () {}
    listeners.push(listener)
    return function () {
      var index = listeners.indexOf(listener)
      if (index >= 0) listeners.splice(index, 1)
    }
  }

  function dispose() {
    disposed = true
    Object.keys(pending).forEach(function (id) {
      settle(Number(id) || id, false, new Error('bridge disposed'))
    })
    if (sizeObserver) {
      sizeObserver.disconnect()
      sizeObserver = null
    }
  }

  if (win && typeof win.addEventListener === 'function') {
    win.addEventListener('message', onMessage)
  }

  return {
    get hostInfo() { return state.hostInfo },
    get hostCapabilities() { return state.hostCapabilities },
    get hostContext() { return state.hostContext },
    get standalone() { return state.standalone },
    initialize: initialize,
    request: request,
    notify: notify,
    callTool: callTool,
    onEvent: onEvent,
    dispose: dispose,
    applyHostContext: function (context) {
      state.hostContext = Object.assign({}, state.hostContext || {}, context || {})
      return applyHostContext(state.hostContext)
    },
  }
}
