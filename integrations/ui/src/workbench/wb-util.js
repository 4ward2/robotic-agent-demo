/**
 * Workbench utilities: DOM helpers, icon set, formatting, storage.
 *
 * The workbench is one plain-script bundle: every file shares this scope and
 * extends the single WB namespace.  No imports, no build-time transforms.
 */

var WB = {
  version: '1.0.0',
  mock: false,
  theme: 'dark',
  util: {},
}

WB.util.el = function (tag, className, text) {
  var node = document.createElement(tag)
  if (className) node.className = className
  if (text !== undefined && text !== null) node.textContent = String(text)
  return node
}

WB.util.clear = function (node) {
  while (node && node.firstChild) node.removeChild(node.firstChild)
  return node
}

WB.util.svg = (function () {
  var NS = 'http://www.w3.org/2000/svg'
  return function (paths, size, strokeWidth) {
    var svg = document.createElementNS(NS, 'svg')
    svg.setAttribute('viewBox', '0 0 24 24')
    svg.setAttribute('width', String(size || 16))
    svg.setAttribute('height', String(size || 16))
    svg.setAttribute('fill', 'none')
    svg.setAttribute('stroke', 'currentColor')
    svg.setAttribute('stroke-width', String(strokeWidth || 1.5))
    svg.setAttribute('stroke-linecap', 'round')
    svg.setAttribute('stroke-linejoin', 'round')
    svg.setAttribute('aria-hidden', 'true')
    paths.forEach(function (spec) {
      var parts = Array.isArray(spec) ? spec : [spec]
      var kind = parts[0]
      var tag = kind === 'circle' ? 'circle' : kind === 'rect' ? 'rect' : kind === 'line' ? 'line' : 'path'
      var node = document.createElementNS(NS, tag)
      if (tag === 'circle') {
        node.setAttribute('cx', String(parts[1]))
        node.setAttribute('cy', String(parts[2]))
        node.setAttribute('r', String(parts[3]))
      } else if (tag === 'rect') {
        node.setAttribute('x', String(parts[1]))
        node.setAttribute('y', String(parts[2]))
        node.setAttribute('width', String(parts[3]))
        node.setAttribute('height', String(parts[4]))
        node.setAttribute('rx', String(parts[5] || 0))
      } else if (tag === 'line') {
        node.setAttribute('x1', String(parts[1]))
        node.setAttribute('y1', String(parts[2]))
        node.setAttribute('x2', String(parts[3]))
        node.setAttribute('y2', String(parts[4]))
      } else {
        node.setAttribute('d', String(Array.isArray(spec) ? parts[1] : spec))
      }
      svg.appendChild(node)
    })
    return svg
  }
})()

var WB_ICON_PATHS = {
  arms: ['M4 20.5h6', 'M7 20.5V15l4.2-4.2', 'M11.2 10.8 16 6.2', 'M16 6.2V3.8', 'M14.2 3.8h3.6',
    'M18 15.5v-3.2l-2.5-2.4', 'M16.2 15.5h3.6', 'M18 15.5v2.2'],
  algos: ['M12 3.2 20 7.6v8.8L12 20.8 4 16.4V7.6Z', ['circle', 12, 12, 2.6],
    ['line', 12, 6.4, 12, 9.4], ['line', 12, 14.6, 12, 17.6], ['line', 7.5, 10, 10, 11.4], ['line', 14, 12.6, 16.5, 14]],
  programs: ['M6 3.5h8l4 4v13H6z', 'M14 3.5v4h4'],
  settings: [['circle', 12, 12, 3.1],
    'M12 3.4v2.1', 'M12 18.5v2.1', 'M4.9 12H2.8', 'M21.2 12h-2.1',
    'M6.9 6.9 5.4 5.4', 'M18.6 18.6l-1.5-1.5', 'M17.1 6.9l1.5-1.5', 'M5.4 18.6l1.5-1.5'],
  chat: ['M4 5.5h16v10.5H9.5L4 20.5z', 'M8 9h8', 'M8 12.5h5'],
  camera: ['M3 8h3.5L8.5 5h7l2 3H21v11H3V8Z', ['circle', 12, 13.5, 3.4]],
  close: ['M6.5 6.5l11 11', 'M17.5 6.5l-11 11'],
  chevron: ['M9.5 6.5 15 12l-5.5 5.5'],
  chevronDown: ['M6.5 9.5 12 15l5.5-5.5'],
  split: ['M4 4.5h16v15H4z', 'M12 4.5v15'],
  play: ['M8 5.5v13l11-6.5Z'],
  stop: ['M6.5 6.5h11v11h-11z'],
  save: ['M5 4.5h11l3 3v12H5z', 'M8.5 4.5h7v5h-7z', ['rect', 8.5, 13, 7, 4.5, 0.6]],
  download: ['M12 4v10', 'M8 10.5l4 4 4-4', 'M5 19.5h14'],
  upload: ['M12 3.5v9', 'M8 9l4 4 4-4', 'M4 15.5v3.2h16v-3.2'],
  all: ['M2 12.5 5.5 16 11 8', 'M9 12.5 12.5 16 22 6.5'],
  none: ['M5 5h14v14H5z'],
  invert: ['M3 8h14', 'M14 5l3 3-3 3', 'M21 16H7', 'M10 13l-3 3 3 3'],
  plus: ['M12 5v14', 'M5 12h14'],
  send: ['M12 19V5', 'M6 11l6-6 6 6'],
  trash: ['M4.5 6.5h15', 'M9 6.5V4.5h6v2', 'M6.5 6.5l1 13h9l1-13', 'M10.5 10v6', 'M13.5 10v6'],
  refresh: ['M19.5 12a7.5 7.5 0 1 1-2.2-5.3', 'M19.5 4.5V9H15'],
  fit: ['M4.5 9V4.5H9', 'M15 4.5h4.5V9', 'M19.5 15v4.5H15', 'M9 19.5H4.5V15'],
  fill: ['M4.5 4.5h15v15h-15z', 'M4.5 9.5h15', 'M9.5 4.5v15'],
  snapshot: ['M3 8h3.5L8.5 5h7l2 3H21v11H3V8Z', ['circle', 12, 13.2, 3.1]],
  check: ['M5 12.5 9.5 17 19 7'],
  clock: [['circle', 12, 12, 8], 'M12 7.5V12l3 1.8'],
  warning: ['M12 3.5 21 19.5H3Z', 'M12 9.5v4.2', 'M12 16.4v.4'],
  folder: ['M3.5 6.5h6l2 2.5h9v10h-17z'],
  file: ['M6 3.5h8l4 4v13H6z', 'M14 3.5v4h4', 'M9 12h6', 'M9 15.5h6'],
  search: [['circle', 11, 11, 6.2], 'M15.5 15.5 20 20'],
  key: [['circle', 7.5, 12, 3.2], 'M10.7 12H21', 'M17 12v3.2', 'M19.5 12v2.2'],
  bot: ['M6 8.5h12v10H6z', ['circle', 9.5, 12.5, 1.1], ['circle', 14.5, 12.5, 1.1], 'M12 5v3.5', 'M9 18.5v2', 'M15 18.5v2'],
  cube: ['M12 3.5 20 8v8l-8 4.5L4 16V8Z', 'M4 8l8 4.5 8-4.5', 'M12 12.5v8'],
  layers: ['M12 3.5 21 8l-9 4.5L3 8Z', 'M4.5 12.5 12 16l7.5-3.5', 'M4.5 16.5 12 20l7.5-3.5'],
  link: ['M10 14a4 4 0 0 0 5.7 0l2.8-2.8a4 4 0 1 0-5.7-5.7L11.6 6.7',
    'M14 10a4 4 0 0 0-5.7 0l-2.8 2.8a4 4 0 1 0 5.7 5.7l1.2-1.2'],
  list: ['M5 7h14', 'M5 12h14', 'M5 17h14'],
  filter: ['M4 5.5h16', 'M7 12h10', 'M10 18.5h4'],
  copy: ['M8 8V4.5h11.5V16H16', 'M4.5 8H16v11.5H4.5z'],
  info: [['circle', 12, 12, 8], 'M12 11v5', 'M12 7.8v.4'],
  bell: ['M6 16.5V10a6 6 0 0 1 12 0v6.5', 'M4.5 16.5h15', 'M10 19.5h4'],
  target: [['circle', 12, 12, 7.4], ['circle', 12, 12, 1.8], ['line', 12, 2.2, 12, 5.4],
    ['line', 12, 18.6, 12, 21.8], ['line', 2.2, 12, 5.4, 12], ['line', 18.6, 12, 21.8, 12]],
  grid: [['rect', 4, 4, 16, 16, 1], 'M4 9.5h16', 'M4 14.5h16', 'M9.5 4v16', 'M14.5 4v16'],
  wireframe: [['rect', 4, 4, 16, 16, 1], 'M4 20 20 4', 'M4 4 20 20', 'M12 4v16', 'M4 12h16'],
  tag: ['M4 4.5h8.5l7.5 7.5-8 8-8-8z', ['circle', 8.4, 8.4, 1.3]],
}

WB.util.icon = function (name, size) {
  var paths = WB_ICON_PATHS[name] || WB_ICON_PATHS.info
  var svg = WB.util.svg(paths, size || 16)
  svg.setAttribute('class', 'wb-icon wb-icon-' + name)
  return svg
}

WB.util.mono = function (text, className) {
  var node = document.createElement('code')
  node.textContent = String(text)
  if (className) node.className = className
  return node
}

WB.util.fixed = function (value, digits) {
  var parsed = typeof value === 'number' ? value : Number(value)
  if (!Number.isFinite(parsed)) return '—'
  return parsed.toFixed(typeof digits === 'number' ? digits : 1)
}

WB.util.clamp = function (value, low, high) {
  return Math.max(low, Math.min(high, value))
}

WB.util.debounce = function (fn, delay) {
  var timer = null
  return function () {
    var args = arguments
    var self = this
    if (timer) clearTimeout(timer)
    timer = setTimeout(function () {
      timer = null
      fn.apply(self, args)
    }, delay)
  }
}

WB.util.time = function (stamp) {
  var date = stamp ? new Date(typeof stamp === 'number' && stamp < 1e12 ? stamp * 1000 : stamp) : new Date()
  if (Number.isNaN(date.getTime())) return '—'
  function pad(n) { return n < 10 ? '0' + n : String(n) }
  return pad(date.getHours()) + ':' + pad(date.getMinutes()) + ':' + pad(date.getSeconds())
}

WB.util.date = function (stamp) {
  if (!stamp) return ''
  var date = new Date(typeof stamp === 'number' && stamp < 1e12 ? stamp * 1000 : stamp)
  if (Number.isNaN(date.getTime())) return String(stamp)
  function pad(n) { return n < 10 ? '0' + n : String(n) }
  return date.getFullYear() + '-' + pad(date.getMonth() + 1) + '-' + pad(date.getDate())
    + ' ' + pad(date.getHours()) + ':' + pad(date.getMinutes())
}

WB.util.download = function (filename, text, mime) {
  var blob = new Blob([text], { type: mime || 'application/json;charset=utf-8' })
  var url = URL.createObjectURL(blob)
  var link = document.createElement('a')
  link.href = url
  link.download = filename
  document.body.appendChild(link)
  link.click()
  document.body.removeChild(link)
  setTimeout(function () { URL.revokeObjectURL(url) }, 4000)
}

WB.util.copyText = function (text) {
  if (navigator.clipboard && navigator.clipboard.writeText) {
    return navigator.clipboard.writeText(text)
  }
  return new Promise(function (resolve, reject) {
    var area = document.createElement('textarea')
    area.value = text
    area.style.position = 'fixed'
    area.style.opacity = '0'
    document.body.appendChild(area)
    area.select()
    try {
      document.execCommand('copy')
      resolve()
    } catch (error) {
      reject(error)
    } finally {
      document.body.removeChild(area)
    }
  })
}

WB.util.store = {
  get: function (key, fallback) {
    try {
      var raw = localStorage.getItem('ra.wb.' + key)
      if (raw === null) return fallback
      return JSON.parse(raw)
    } catch (error) {
      return fallback
    }
  },
  set: function (key, value) {
    try {
      localStorage.setItem('ra.wb.' + key, JSON.stringify(value))
    } catch (error) {
      /* private mode or quota: layout simply does not persist */
    }
  },
  remove: function (key) {
    try {
      localStorage.removeItem('ra.wb.' + key)
    } catch (error) {
      /* ignore */
    }
  },
}

WB.util.prefersDark = function () {
  return typeof window.matchMedia === 'function' && window.matchMedia('(prefers-color-scheme: dark)').matches
}

/** Resolve the locale text of a {zh,en} object. */
WB.util.localeText = function (value) {
  if (value === null || value === undefined) return ''
  if (typeof value === 'string') return value
  if (typeof value !== 'object') return String(value)
  var zh = typeof value.zh === 'string' ? value.zh : ''
  var en = typeof value.en === 'string' ? value.en : ''
  var zhLocale = typeof RobotUI !== 'undefined' && RobotUI.getLocale ? RobotUI.getLocale() === 'zh' : true
  return zhLocale ? (zh || en) : (en || zh)
}
