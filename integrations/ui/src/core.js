/**
 * Shared robot panel + tool cards.
 *
 * mountPanel(root, {api, host, locale})        live panel (state, camera, joints, motions)
 * renderToolCard(root, {tool, args, result, phase})   one compact tool card
 *
 * Everything is built with DOM calls (no innerHTML for dynamic data), styled
 * only through the --ra-* semantic variables that the skins in
 * integrations/ui/styles define.
 */

var RA_DEFAULT_SPEED = 0.5
var RA_STATE_INTERVAL_MS = 300
var RA_CAMERA_INTERVAL_MS = 250
var RA_MOTION_INTERVAL_MS = 10000

var RA_TOOL_KINDS = {
  robot_say: 'say',
  robot_play_motion: 'play',
  robot_run_blocks: 'blocks',
  robot_look: 'look',
  robot_state: 'state',
  robot_stop: 'stop',
  robot_estop: 'estop',
  arm_say: 'say',
  arm_play_motion: 'play',
  arm_run_blocks: 'blocks',
  arm_look: 'look',
  arm_state: 'state',
  arm_stop: 'stop',
  arm_estop: 'estop',
  arm_camera_frame: 'look',
}

var RA_RESULT_STATUSES = ['executed', 'preview', 'declined', 'failed', 'running']

var RA_MOUNTS = typeof WeakMap === 'function' ? new WeakMap() : null

function raEl(tag, className, text) {
  var element = document.createElement(tag)
  if (className) element.className = className
  if (text !== undefined && text !== null) element.textContent = String(text)
  return element
}

function raNumber(value, digits) {
  var parsed = typeof value === 'number' ? value : Number(value)
  if (!Number.isFinite(parsed)) return '—'
  return parsed.toFixed(typeof digits === 'number' ? digits : 1)
}

function raVector(value, digits) {
  if (!Array.isArray(value)) return '—'
  return value.map(function (item) {
    var parsed = Number(item)
    if (!Number.isFinite(parsed)) return '—'
    var fixed = parsed.toFixed(typeof digits === 'number' ? digits : 1)
    return parsed > 0 ? '+' + fixed : fixed
  }).join(', ')
}

function raPct(value, low, high) {
  if (!Number.isFinite(value) || !Number.isFinite(low) || !Number.isFinite(high) || high <= low) return 50
  return Math.max(0, Math.min(100, ((value - low) / (high - low)) * 100))
}

function raStateKey(state) {
  if (!state || state.connected !== true) return 'offline'
  if (state.estopped === true) return 'estop'
  if (state.fault) return 'stopped'
  if (state.dry_run === true) return 'dry'
  return 'ready'
}

function raSpeedOf(meta, args) {
  var candidates = []
  if (meta) {
    candidates.push(meta.speed, meta.speed_percent, meta.time_scale)
  }
  if (args) {
    candidates.push(args.speed, args.speed_percent)
  }
  for (var i = 0; i < candidates.length; i += 1) {
    var parsed = Number(candidates[i])
    if (candidates[i] !== undefined && candidates[i] !== null && Number.isFinite(parsed)) return parsed
  }
  return null
}

function raScale(value) {
  var parsed = Number(value)
  if (!Number.isFinite(parsed)) return '—'
  return '×' + String(Math.round(parsed * 100) / 100)
}

function raMaxJointChange(meta) {
  if (meta && Number.isFinite(Number(meta.max_joint_deg))) return Number(meta.max_joint_deg)
  var start = meta && Array.isArray(meta.start_deg) ? meta.start_deg : null
  var target = meta && Array.isArray(meta.target_deg) ? meta.target_deg : null
  if (!start || !target || start.length !== target.length || start.length === 0) return null
  var peak = 0
  for (var i = 0; i < start.length; i += 1) {
    var a = Number(start[i])
    var b = Number(target[i])
    if (!Number.isFinite(a) || !Number.isFinite(b)) return null
    peak = Math.max(peak, Math.abs(b - a))
  }
  return peak
}

/** Pull a meta object out of any of the shapes the two hosts produce. */
function raCardMeta(result, args) {
  if (!raIsObject(result)) return null
  if (raIsObject(result.meta)) return result.meta
  if (raIsObject(result.structuredContent)) return result.structuredContent
  if (raIsObject(result.call) && raIsObject(result.call.meta)) return result.call.meta
  if (raIsObject(result.result)) return result.result
  var payload = raToolPayload(result)
  if (raIsObject(payload) && Object.keys(payload).length > 0) return payload
  return raIsObject(args) ? args : null
}

function raCardStatus(phase, result, meta) {
  if (phase === 'running' || phase === 'call' || phase === 'pending') return 'running'
  if (phase === 'declined' || (result && result.declined === true)) return 'declined'
  if (result && typeof result.status === 'string' && RA_RESULT_STATUSES.indexOf(result.status) >= 0) {
    return result.status
  }
  if (result && result.isError) return 'failed'
  if (meta) {
    if (typeof meta.status === 'string' && RA_RESULT_STATUSES.indexOf(meta.status) >= 0) return meta.status
    if (meta.declined === true) return 'declined'
    if (meta.executed === true) return 'executed'
    if (meta.ok === false) return 'failed'
    if (meta.executed === false) return 'preview'
    if (Array.isArray(meta.problems) && meta.problems.length > 0) return 'failed'
  }
  if (phase === 'cancelled' || phase === 'error') return phase === 'cancelled' ? 'declined' : 'failed'
  return result ? 'preview' : 'running'
}

function raStatusLabel(status) {
  if (status === 'executed') return t('result.executed')
  if (status === 'preview') return t('result.preview')
  if (status === 'declined') return t('result.declined')
  if (status === 'running') return t('result.running')
  return t('result.failed')
}

function raKindOf(tool) {
  if (typeof tool !== 'string') return 'unknown'
  var short = tool.indexOf('/') >= 0 ? tool.slice(tool.lastIndexOf('/') + 1) : tool
  if (RA_TOOL_KINDS[short]) return RA_TOOL_KINDS[short]
  if (RA_TOOL_KINDS[tool]) return RA_TOOL_KINDS[tool]
  if (/estop|e_stop/.test(short)) return 'estop'
  if (/stop|hold/.test(short)) return 'stop'
  if (/say|instruction/.test(short)) return 'say'
  if (/play|motion/.test(short)) return 'play'
  if (/blocks|program/.test(short)) return 'blocks'
  if (/look|camera|frame/.test(short)) return 'look'
  if (/state/.test(short)) return 'state'
  return 'unknown'
}

function raKindLabel(kind) {
  var key = 'kind.' + kind
  var label = t(key)
  return label === key ? t('kind.unknown') : label
}

var RA_ICON_PATHS = {
  say: ['M4 5.5h16v10H9l-5 4v-14Z', 'M8 10h8'],
  play: ['M5 20h5', 'M7.5 20v-4.5l5-5', 'M14.5 8.5 18 5', 'M18 5V3'],
  blocks: ['M4 5h7v7H4z', 'M13 5h7v7h-7z', 'M4 14h7v5H4z', 'M13 14h7v5h-7z'],
  look: ['M3 8h3.5L8.5 5h7l2 3H21v11H3V8Z', 'M12 16.2a3.2 3.2 0 1 0 0-6.4 3.2 3.2 0 0 0 0 6.4Z'],
  state: ['M3 13h4l2.5-6 3.5 12 3-9 1.5 3h3.5'],
  stop: ['M6.5 6.5h11v11h-11z'],
  estop: ['M12 3.5 20 8v8l-8 4.5L4 16V8l8-4.5Z', 'M12 8v5', 'M12 15.6v.4'],
  arm: ['M4 20.5h6', 'M7 20.5V15l4.2-4.2', 'M11.2 10.8 16 6.2', 'M16 6.2V3.8', 'M14.2 3.8h3.6', 'M18 15.5v-3.2l-2.5-2.4', 'M16.2 15.5h3.6', 'M18 15.5v2.2'],
  import: ['M12 4v10', 'M8 10l4 4 4-4', 'M5 19h14'],
  all: ['M4 7h9', 'M4 12h9', 'M4 17h9', 'M17 7.5l2 2 3.5-3.5'],
  none: ['M4 5.5h16v13H4z'],
  invert: ['M8 8h9', 'M8 8l3-3', 'M8 8l3 3', 'M16 16H7', 'M16 16l-3-3', 'M16 16l-3 3'],
  unknown: ['M12 4a8 8 0 1 0 0 16 8 8 0 0 0 0-16Z', 'M12 10v6', 'M12 7.2v.6'],
}

var RA_SVG_NS = 'http://www.w3.org/2000/svg'

function raIcon(kind) {
  var paths = RA_ICON_PATHS[kind] || RA_ICON_PATHS.unknown
  var svg = document.createElementNS(RA_SVG_NS, 'svg')
  svg.setAttribute('class', 'ra-icon')
  svg.setAttribute('viewBox', '0 0 24 24')
  svg.setAttribute('width', '16')
  svg.setAttribute('height', '16')
  svg.setAttribute('fill', 'none')
  svg.setAttribute('stroke', 'currentColor')
  svg.setAttribute('stroke-width', '1.6')
  svg.setAttribute('stroke-linecap', 'round')
  svg.setAttribute('stroke-linejoin', 'round')
  svg.setAttribute('aria-hidden', 'true')
  paths.forEach(function (d) {
    var path = document.createElementNS(RA_SVG_NS, 'path')
    path.setAttribute('d', d)
    svg.appendChild(path)
  })
  return svg
}

// -- shared fragments -------------------------------------------------------------

function raFacts(list) {
  var wrap = raEl('div', 'ra-facts')
  list.forEach(function (item) {
    if (!item || item.value === null || item.value === undefined) return
    var fact = raEl('span', 'ra-fact')
    fact.appendChild(raEl('span', 'ra-fact-label', item.label))
    fact.appendChild(raEl('span', 'ra-fact-value', item.value))
    wrap.appendChild(fact)
  })
  return wrap.childElementCount > 0 ? wrap : null
}

function raTextList(title, items) {
  if (!Array.isArray(items) || items.length === 0) return null
  var wrap = raEl('div', 'ra-list-block')
  wrap.appendChild(raEl('div', 'ra-list-title', title))
  var list = raEl('ul', 'ra-list')
  items.forEach(function (item) {
    list.appendChild(raEl('li', null, raLocalizeMessage(item)))
  })
  wrap.appendChild(list)
  return wrap
}

// -- panel ------------------------------------------------------------------------

function mountPanel(root, options) {
  if (!root) throw new Error('mountPanel needs a root element')
  var opts = options || {}
  var api = opts.api
  if (!api) throw new Error('mountPanel needs an api adapter')

  setLocale(opts.locale)
  var host = raNormalizeSkin(opts.host) || detectHost({})
  var theme = detectTheme({ hostContext: opts.hostContext })

  root.setAttribute('data-ra-skin', host)
  root.setAttribute('data-theme', theme)
  if (document.documentElement.getAttribute('data-ra-skin') === null) {
    document.documentElement.setAttribute('data-ra-skin', host)
  }
  if (document.documentElement.getAttribute('data-theme') === null) {
    document.documentElement.setAttribute('data-theme', theme)
    document.documentElement.style.colorScheme = theme
  }

  root.textContent = ''
  var panel = raEl('div', 'ra-panel')
  panel.setAttribute('data-ra-panel', '')
  root.appendChild(panel)

  // status line -----------------------------------------------------------------
  var statusRow = raEl('div', 'ra-status')
  statusRow.setAttribute('data-state', 'offline')
  statusRow.appendChild(raEl('span', 'ra-dot'))
  var statusLabel = raEl('span', 'ra-status-label', t('status.offline'))
  statusRow.appendChild(statusLabel)
  var statusMeta = raEl('span', 'ra-meta', '—')
  statusRow.appendChild(statusMeta)
  panel.appendChild(statusRow)

  // safety actions --------------------------------------------------------------
  var actions = raEl('div', 'ra-actions')
  var stopButton = raEl('button', 'ra-btn', t('action.stop'))
  stopButton.type = 'button'
  stopButton.setAttribute('data-action', 'stop')
  var resumeButton = raEl('button', 'ra-btn', t('action.resume'))
  resumeButton.type = 'button'
  resumeButton.setAttribute('data-action', 'resume')
  var estopButton = raEl('button', 'ra-btn ra-btn-danger', t('action.estop'))
  estopButton.type = 'button'
  estopButton.setAttribute('data-action', 'estop')
  actions.appendChild(stopButton)
  actions.appendChild(resumeButton)
  actions.appendChild(estopButton)
  panel.appendChild(actions)

  var busy = false
  function setBusy(next) {
    busy = next
    ;[stopButton, resumeButton, estopButton].forEach(function (button) {
      button.disabled = busy
    })
  }
  function safety(path) {
    setBusy(true)
    var call = typeof api[path] === 'function' ? api[path]() : Promise.reject(new Error('unsupported'))
    return call.catch(function () {
      // the next state poll reports the failure
    }).then(function () {
      setBusy(false)
      pollState()
    })
  }
  stopButton.addEventListener('click', function () { safety('stop') })
  resumeButton.addEventListener('click', function () { safety('resume') })
  estopButton.addEventListener('click', function () { safety('estop') })

  // arm skills (Extensions-style sidebar) -----------------------------------------
  var armsSupported = typeof api.arms === 'function'
  var armSection = raEl('section', 'ra-section ra-arms')
  armSection.hidden = !armsSupported
  var armHead = raEl('div', 'ra-section-head ra-arms-head')
  armHead.appendChild(raEl('span', 'ra-section-title', t('arms.title')))
  var armCount = raEl('span', 'ra-chip ra-arms-count', '0 / 0')
  armHead.appendChild(armCount)
  armSection.appendChild(armHead)

  var armToolbar = raEl('div', 'ra-arms-toolbar')
  var armSearch = document.createElement('input')
  armSearch.type = 'search'
  armSearch.className = 'ra-input ra-arms-search'
  armSearch.placeholder = t('arms.search')
  armSearch.setAttribute('aria-label', t('arms.search'))
  armToolbar.appendChild(armSearch)

  var armButtons = raEl('div', 'ra-arms-buttons')
  function armToolButton(kind, label, handler) {
    var button = raEl('button', 'ra-iconbtn')
    button.type = 'button'
    button.setAttribute('title', label)
    button.setAttribute('aria-label', label)
    button.setAttribute('data-arm-action', kind)
    button.appendChild(raIcon(kind))
    button.addEventListener('click', handler)
    armButtons.appendChild(button)
    return button
  }
  var importInput = document.createElement('input')
  importInput.type = 'file'
  importInput.accept = '.zip,application/zip'
  importInput.hidden = true
  importInput.addEventListener('change', onArmImport)
  armToolbar.appendChild(importInput)
  var importButton = typeof api.importArm === 'function'
    ? armToolButton('import', t('arms.import'), function () { importInput.click() })
    : null
  var allButton = armToolButton('all', t('arms.selectAll'), function () { selectArms('all') })
  var noneButton = armToolButton('none', t('arms.deselectAll'), function () { selectArms('none') })
  var invertButton = armToolButton('invert', t('arms.invert'), function () { selectArms('invert') })
  armToolbar.appendChild(armButtons)
  armSection.appendChild(armToolbar)

  var armError = raEl('div', 'ra-note ra-arms-error')
  armError.hidden = true
  armSection.appendChild(armError)

  var armList = raEl('ul', 'ra-arm-list')
  armList.setAttribute('role', 'listbox')
  armList.setAttribute('aria-multiselectable', 'true')
  armList.tabIndex = 0
  armSection.appendChild(armList)

  var armEmpty = raEl('div', 'ra-hint', t('arms.empty'))
  armEmpty.hidden = true
  armSection.appendChild(armEmpty)
  panel.appendChild(armSection)

  armSearch.addEventListener('input', function () {
    armQuery = armSearch.value || ''
    renderArms()
  })
  armList.addEventListener('keydown', function (event) {
    if ((event.ctrlKey || event.metaKey) && (event.key === 'a' || event.key === 'A')) {
      event.preventDefault()
      selectArms('all')
    }
  })

  // camera ----------------------------------------------------------------------
  var cameraSection = raEl('section', 'ra-section')
  var cameraHead = raEl('div', 'ra-section-head')
  cameraHead.appendChild(raEl('span', 'ra-section-title', t('camera.title')))
  var segmented = raEl('span', 'ra-segmented')
  segmented.setAttribute('role', 'group')
  segmented.setAttribute('aria-label', t('camera.title'))
  var colorButton = raEl('button', 'ra-seg', t('camera.color'))
  colorButton.type = 'button'
  colorButton.setAttribute('data-stream', 'color')
  var depthButton = raEl('button', 'ra-seg', t('camera.depth'))
  depthButton.type = 'button'
  depthButton.setAttribute('data-stream', 'depth')
  segmented.appendChild(colorButton)
  segmented.appendChild(depthButton)
  cameraHead.appendChild(segmented)
  cameraSection.appendChild(cameraHead)

  var frame = raEl('div', 'ra-frame')
  var image = document.createElement('img')
  image.className = 'ra-cam'
  image.alt = t('camera.alt')
  image.hidden = true
  frame.appendChild(image)
  cameraSection.appendChild(frame)
  var cameraHint = raEl('div', 'ra-hint', t('camera.waiting'))
  cameraSection.appendChild(cameraHint)
  panel.appendChild(cameraSection)

  var stream = 'color'
  function setStream(next) {
    stream = next === 'depth' ? 'depth' : 'color'
    colorButton.setAttribute('aria-pressed', String(stream === 'color'))
    depthButton.setAttribute('aria-pressed', String(stream === 'depth'))
    image.hidden = true
    image.removeAttribute('src')
    cameraHint.hidden = false
    cameraHint.textContent = t('camera.waiting')
    pollCamera()
  }
  colorButton.addEventListener('click', function () { setStream('color') })
  depthButton.addEventListener('click', function () { setStream('depth') })

  // joints + end effector -------------------------------------------------------
  var jointsSection = raEl('section', 'ra-section')
  var jointsHead = raEl('div', 'ra-section-head')
  jointsHead.appendChild(raEl('span', 'ra-section-title', t('joints.title')))
  jointsSection.appendChild(jointsHead)
  var jointList = raEl('ul', 'ra-joints')
  jointsSection.appendChild(jointList)
  var jointsEmpty = raEl('div', 'ra-hint', t('joints.empty'))
  jointsEmpty.hidden = true
  jointsSection.appendChild(jointsEmpty)
  var eef = raEl('div', 'ra-eef')
  eef.appendChild(raEl('span', 'ra-eef-label', t('eef.title')))
  var eefValue = raEl('span', 'ra-eef-value', '—')
  eef.appendChild(eefValue)
  jointsSection.appendChild(eef)
  panel.appendChild(jointsSection)

  // motions ---------------------------------------------------------------------
  var motionSection = raEl('section', 'ra-section ra-motion-section')
  var motionHead = raEl('div', 'ra-section-head')
  motionHead.appendChild(raEl('span', 'ra-section-title', t('motions.title')))
  motionSection.appendChild(motionHead)
  var motionList = raEl('ul', 'ra-motions')
  motionSection.appendChild(motionList)
  var motionsEmpty = raEl('div', 'ra-hint', t('motions.empty'))
  motionsEmpty.hidden = true
  motionSection.appendChild(motionsEmpty)
  panel.appendChild(motionSection)

  var timers = []
  var stopped = false
  var visible = true
  var lastState = null
  var motionItems = []
  var openPreview = null
  var openPreviewName = null
  var armState = { arms: [], enabled: [] }
  var armQuery = ''
  var armBusy = false
  var lastMotions = []
  var connectedModel = null
  var connectedJoints = 0

  // -- arm skills: data, rendering, selection ------------------------------------
  function setArmError(message) {
    armError.hidden = !message
    armError.textContent = message ? String(message) : ''
  }

  function setArmBusy(next) {
    armBusy = next
    ;[importButton, allButton, noneButton, invertButton].forEach(function (button) {
      if (button) button.disabled = next
    })
    armList.setAttribute('aria-busy', next ? 'true' : 'false')
    armSearch.disabled = next
  }

  function summarizeError(error) {
    return String(error && error.message ? error.message : error)
  }

  function applyArms(payload) {
    if (!payload) return
    if (Array.isArray(payload.arms)) armState.arms = payload.arms
    if (Array.isArray(payload.enabled)) armState.enabled = payload.enabled
    renderArms()
    renderMotions(lastMotions)
  }

  function armVendorLabel(arm) {
    var en = arm.vendor
      ? arm.vendor.replace(/\s+(Robotics|Inc\.?|Ltd\.?|Co\.?)$/i, '').trim()
      : ''
    if (arm.vendor_zh && en) return arm.vendor_zh + ' / ' + en
    return arm.vendor_zh || en
  }

  function armIconNode(arm) {
    var box = raEl('span', 'ra-arm-icon')
    function glyph() {
      box.textContent = ''
      box.classList.add('ra-arm-icon-glyph')
      box.appendChild(raIcon('arm'))
    }
    if (arm.icon_url) {
      var img = document.createElement('img')
      img.src = arm.icon_url
      img.alt = ''
      img.loading = 'lazy'
      img.addEventListener('error', glyph)
      box.appendChild(img)
    } else {
      glyph()
    }
    return box
  }

  function toggleArm(arm) {
    if (armBusy) {
      renderArms()
      return
    }
    var ids = armState.arms.filter(function (item) { return item.enabled })
      .map(function (item) { return item.id })
    var index = ids.indexOf(arm.id)
    if (index >= 0) ids.splice(index, 1)
    else ids.push(arm.id)
    selectArms('set', ids)
  }

  function selectArms(action, ids) {
    if (typeof api.selectArms !== 'function') return
    setArmBusy(true)
    setArmError('')
    api.selectArms(action, ids).then(function (payload) {
      applyArms(payload)
    }).catch(function (error) {
      setArmError(t('arms.selectFailed') + ': ' + summarizeError(error))
    }).then(function () {
      setArmBusy(false)
    })
  }

  function onArmImport() {
    var file = importInput.files && importInput.files[0]
    importInput.value = ''
    if (!file || armBusy) return
    if (typeof api.importArm !== 'function') {
      setArmError(t('arms.importUnsupported'))
      return
    }
    setArmBusy(true)
    setArmError('')
    api.importArm(file).then(function (payload) {
      applyArms(payload)
    }).catch(function (error) {
      setArmError(t('arms.importFailed') + ': ' + summarizeError(error))
    }).then(function () {
      setArmBusy(false)
    })
  }

  function confirmArmRemove(arm, row) {
    var sibling = row.nextSibling
    if (sibling && sibling.getAttribute && sibling.getAttribute('data-arm-confirm') === arm.id) return
    var stale = armList.querySelectorAll('.ra-arm-confirm')
    for (var index = 0; index < stale.length; index += 1) {
      stale[index].parentNode.removeChild(stale[index])
    }
    var box = raEl('li', 'ra-arm-confirm')
    box.setAttribute('data-arm-confirm', arm.id)
    box.appendChild(raEl('span', 'ra-arm-confirm-text', t('arms.removeConfirm')))
    var no = raEl('button', 'ra-btn ra-btn-ghost', t('arms.removeNo'))
    no.type = 'button'
    var yes = raEl('button', 'ra-btn ra-btn-danger', t('arms.removeYes'))
    yes.type = 'button'
    box.appendChild(no)
    box.appendChild(yes)
    row.parentNode.insertBefore(box, row.nextSibling)
    no.addEventListener('click', function () {
      if (box.parentNode) box.parentNode.removeChild(box)
    })
    yes.addEventListener('click', function () {
      if (box.parentNode) box.parentNode.removeChild(box)
      if (typeof api.removeArm !== 'function') {
        setArmError(t('arms.removeUnsupported'))
        return
      }
      setArmBusy(true)
      setArmError('')
      api.removeArm(arm.id).then(function (payload) {
        applyArms(payload)
      }).catch(function (error) {
        setArmError(t('arms.removeFailed') + ': ' + summarizeError(error))
      }).then(function () {
        setArmBusy(false)
      })
    })
    no.focus()
  }

  function renderArms() {
    if (!armsSupported) return
    var focusId = document.activeElement && document.activeElement.getAttribute
      ? document.activeElement.getAttribute('data-arm-id')
      : null
    var arms = armState.arms
    var enabledCount = arms.filter(function (arm) { return arm.enabled }).length
    armCount.textContent = enabledCount + ' / ' + arms.length

    var query = armQuery.trim().toLowerCase()
    var visible = arms.filter(function (arm) {
      if (!query) return true
      var hay = [
        arm.id,
        arm.name,
        arm.vendor,
        arm.vendor_zh,
        arm.summary && arm.summary.zh,
        arm.summary && arm.summary.en,
      ].join(' ').toLowerCase()
      return hay.indexOf(query) >= 0
    })

    armList.textContent = ''
    visible.forEach(function (arm) {
      var row = raEl('li', 'ra-arm-row')
      row.setAttribute('role', 'option')
      row.setAttribute('aria-selected', String(arm.enabled))
      row.setAttribute('data-arm-id', arm.id)
      row.tabIndex = 0
      row.appendChild(armIconNode(arm))

      var main = raEl('span', 'ra-arm-main')
      main.appendChild(raEl('span', 'ra-arm-name', arm.name))
      var pills = raEl('span', 'ra-arm-pills')
      var vendor = armVendorLabel(arm)
      if (vendor) pills.appendChild(raEl('span', 'ra-pill', vendor))
      var dof = arm.dof_label.zh || arm.dof_label.en
        ? arm.dof_label.zh + (arm.dof_label.zh && arm.dof_label.en ? ' / ' : '') + arm.dof_label.en
        : ''
      if (dof) pills.appendChild(raEl('span', 'ra-pill', dof))
      if (arm.source === 'imported') {
        pills.appendChild(raEl('span', 'ra-pill ra-pill-imported', t('arms.imported')))
      }
      main.appendChild(pills)
      var summary = arm.summary && (arm.summary[getLocale()] || arm.summary.zh || arm.summary.en)
      if (summary) main.appendChild(raEl('span', 'ra-arm-summary', String(summary)))
      row.appendChild(main)

      var remove = null
      if (arm.source === 'imported' && typeof api.removeArm === 'function') {
        remove = raEl('button', 'ra-arm-remove', '\u00d7')
        remove.type = 'button'
        remove.title = t('arms.remove')
        remove.setAttribute('aria-label', t('arms.remove') + ' ' + arm.name)
        remove.addEventListener('click', function (event) {
          event.stopPropagation()
          confirmArmRemove(arm, row)
        })
        row.appendChild(remove)
      }

      var check = document.createElement('input')
      check.type = 'checkbox'
      check.className = 'ra-arm-check'
      check.checked = arm.enabled
      check.setAttribute('aria-label', arm.name)
      check.addEventListener('change', function () { toggleArm(arm) })
      row.appendChild(check)

      row.addEventListener('keydown', function (event) {
        if (event.key === ' ' || event.key === 'Spacebar') {
          event.preventDefault()
          toggleArm(arm)
        }
      })
      row.addEventListener('click', function (event) {
        if (event.target === check) return
        if (remove && (event.target === remove || remove.contains(event.target))) return
        row.focus()
      })
      armList.appendChild(row)
    })

    armList.hidden = visible.length === 0
    armEmpty.hidden = visible.length > 0
    armEmpty.textContent = arms.length ? t('arms.noMatch') : t('arms.empty')

    if (focusId) {
      for (var i = 0; i < armList.children.length; i += 1) {
        var child = armList.children[i]
        if (child.getAttribute && child.getAttribute('data-arm-id') === focusId) {
          child.focus()
          break
        }
      }
    }
  }

  function pollArms() {
    if (stopped || !armsSupported) return
    api.arms().then(function (payload) {
      applyArms(payload)
    }).catch(function () {
      if (armState.arms.length === 0) {
        armList.hidden = true
        armEmpty.hidden = false
        armEmpty.textContent = t('arms.empty')
      }
    })
  }

  function later(fn, delay) {
    var id = setTimeout(function () {
      timers = timers.filter(function (item) { return item !== id })
      if (!stopped) fn()
    }, delay)
    timers.push(id)
    return id
  }

  function updateStatus(state) {
    lastState = state
    var key = raStateKey(state)
    statusRow.setAttribute('data-state', key)
    statusLabel.textContent = t('status.' + key)
    var backend = state && state.backend ? String(state.backend) : '—'
    var model = state && state.model ? String(state.model) : '—'
    statusMeta.textContent = backend + ' · ' + model
    statusMeta.title = state && state.broker ? String(state.broker) : ''
    var nextModel = state && state.model ? String(state.model) : null
    var nextJoints = state && Array.isArray(state.q_deg) ? state.q_deg.length : 0
    if (nextModel !== connectedModel || nextJoints !== connectedJoints) {
      connectedModel = nextModel
      connectedJoints = nextJoints
      renderMotions(lastMotions)
    }
  }

  function updateJoints(state) {
    var joints = state && Array.isArray(state.q_deg) ? state.q_deg : []
    var limits = state && Array.isArray(state.soft_limits_deg) ? state.soft_limits_deg : []
    var targets = state && Array.isArray(state.target_deg) ? state.target_deg : []
    var xyz = state && Array.isArray(state.link7_xyz_mm) ? state.link7_xyz_mm : []

    jointsEmpty.hidden = joints.length > 0
    jointList.hidden = joints.length === 0
    jointList.textContent = ''

    joints.forEach(function (raw, index) {
      var range = Array.isArray(limits[index]) ? limits[index] : [-180, 180]
      var low = Number(range[0])
      var high = Number(range[1])
      if (!Number.isFinite(low) || !Number.isFinite(high) || high <= low) {
        low = -180
        high = 180
      }
      // The track spans the soft range plus a margin, so the hatched bands show
      // what is outside the soft limits (where the broker clips and refuses).
      var pad = Math.max(3, (high - low) * 0.08)
      var domainLow = low - pad
      var domainHigh = high + pad
      var measured = Number(raw)
      var target = Number(targets[index])
      var hasTarget = Number.isFinite(target) && Math.abs(target - measured) > 0.05

      var item = raEl('li', 'ra-joint')
      item.appendChild(raEl('span', 'ra-joint-name', 'J' + (index + 1)))
      var track = raEl('span', 'ra-track')
      track.title = 'J' + (index + 1) + ' soft limits ' + raNumber(low, 1) + '..' + raNumber(high, 1) + '°'
      var softStart = raPct(low, domainLow, domainHigh)
      var softEnd = raPct(high, domainLow, domainHigh)
      var leftZone = raEl('span', 'ra-out')
      leftZone.style.left = '0%'
      leftZone.style.width = softStart + '%'
      track.appendChild(leftZone)
      var rightZone = raEl('span', 'ra-out')
      rightZone.style.left = softEnd + '%'
      rightZone.style.width = Math.max(0, 100 - softEnd) + '%'
      track.appendChild(rightZone)
      var soft = raEl('span', 'ra-soft')
      soft.style.left = softStart + '%'
      soft.style.width = Math.max(0, softEnd - softStart) + '%'
      track.appendChild(soft)
      if (hasTarget) {
        var tick = raEl('span', 'ra-target')
        tick.style.left = raPct(target, domainLow, domainHigh) + '%'
        tick.title = raNumber(target, 1) + '°'
        track.appendChild(tick)
      }
      var marker = raEl('span', 'ra-marker')
      marker.style.left = raPct(measured, domainLow, domainHigh) + '%'
      track.appendChild(marker)
      item.appendChild(track)
      item.appendChild(raEl('span', 'ra-value', raNumber(measured, 1) + '°'))
      jointList.appendChild(item)
    })

    eefValue.textContent = xyz.length >= 3
      ? raNumber(xyz[0], 1) + ', ' + raNumber(xyz[1], 1) + ', ' + raNumber(xyz[2], 1) + ' ' + t('eef.unit')
      : '—'
  }

  function pollState() {
    if (stopped) return
    api.getState().then(function (state) {
      updateStatus(state)
      updateJoints(state)
    }).catch(function (error) {
      updateStatus({ connected: false, error: String(error && error.message || error) })
      updateJoints(null)
    }).then(function () {
      later(pollState, RA_STATE_INTERVAL_MS)
    })
  }

  function pollCamera() {
    if (stopped) return
    if (!visible || (typeof document !== 'undefined' && document.hidden)) {
      later(pollCamera, RA_CAMERA_INTERVAL_MS)
      return
    }
    api.cameraFrame(stream).then(function (result) {
      if (stopped) return
      if (result && result.src) {
        image.src = result.src
        image.hidden = false
        cameraHint.hidden = true
      } else {
        image.hidden = true
        cameraHint.hidden = false
        cameraHint.textContent = t('camera.offline')
      }
    }).catch(function () {
      if (stopped) return
      image.hidden = true
      cameraHint.hidden = false
      cameraHint.textContent = t('camera.error')
    }).then(function () {
      later(pollCamera, RA_CAMERA_INTERVAL_MS)
    })
  }

  function closePreview() {
    if (openPreview && openPreview.parentNode) openPreview.parentNode.removeChild(openPreview)
    openPreview = null
    openPreviewName = null
    motionItems.forEach(function (item) {
      item.button.setAttribute('aria-expanded', 'false')
    })
  }

  function noteRow(text, tone) {
    var row = raEl('div', 'ra-note', text)
    if (tone) row.setAttribute('data-tone', tone)
    return row
  }

  function watchJob(result, note) {
    var job = null
    if (raIsObject(result) && raIsObject(result.job)) job = result.job
    else if (raIsObject(result) && typeof result.job === 'number') job = { id: result.job }
    if (!job || job.id === undefined || job.id === null || typeof api.getJob !== 'function') return
    var id = job.id
    var deadline = Date.now() + 180000
    function tick() {
      if (stopped || Date.now() > deadline) return
      api.getJob(id).then(function (payload) {
        var current = payload && payload.job
        if (!current || current.running) {
          later(tick, 500)
          return
        }
        var jobResult = current.result || {}
        if (jobResult.ok === false || jobResult.error) {
          note.textContent = raLocalizeMessage(jobResult.error || t('motions.playFailed'))
          note.setAttribute('data-tone', 'danger')
        } else {
          note.textContent = t('result.executed')
          note.setAttribute('data-tone', 'success')
        }
        pollState()
      }).catch(function () {
        later(tick, 1000)
      })
    }
    later(tick, 400)
  }

  function runPlay(item, preview, playButton, note) {
    playButton.disabled = true
    note.hidden = false
    note.removeAttribute('data-tone')
    note.textContent = t('motions.loading')
    api.play(item.name, RA_DEFAULT_SPEED).then(function (result) {
      if (raIsObject(result) && result.executed === false) {
        var problems = Array.isArray(result.problems) ? result.problems : []
        note.textContent = problems.length
          ? problems.map(raLocalizeMessage).join('; ')
          : t('motions.playFailed')
        note.setAttribute('data-tone', 'danger')
        return
      }
      note.textContent = t('motions.started')
      note.setAttribute('data-tone', 'success')
      watchJob(result, note)
      pollState()
    }).catch(function (error) {
      var declined = error && error.code === 'declined'
      note.textContent = declined ? t('result.declined') : String(error && error.message || error)
      note.setAttribute('data-tone', declined ? 'warning' : 'danger')
    }).then(function () {
      playButton.disabled = false
    })
  }

  function renderPreview(preview, item, note) {
    if (!openPreview || openPreviewName !== item.name) return
    var body = openPreview.querySelector('.ra-preview-body')
    if (!body || !preview) return
    body.textContent = ''
    var motion = raIsObject(preview.motion) ? preview.motion : {}
    var facts = raFacts([
      { label: t('motions.playTime'), value: preview.play_time_s !== undefined ? raNumber(preview.play_time_s, 1) + ' s' : null },
      { label: t('motions.approach'), value: preview.approach_max_deg !== undefined ? raNumber(preview.approach_max_deg, 2) + '°' : null },
      { label: t('motions.speed'), value: raScale(preview.speed !== undefined ? preview.speed : RA_DEFAULT_SPEED) },
      { label: t('motions.duration'), value: motion.duration_s !== undefined ? raNumber(motion.duration_s, 1) + ' s' : null },
    ])
    if (facts) body.appendChild(facts)
    var warnings = raTextList(t('motions.warnings'), preview.warnings)
    if (warnings) body.appendChild(warnings)
    var problems = raTextList(t('motions.problems'), preview.problems)
    if (problems) body.appendChild(problems)
  }

  function openPreviewFor(item) {
    if (openPreviewName === item.name) {
      closePreview()
      return
    }
    closePreview()
    openPreviewName = item.name
    item.button.setAttribute('aria-expanded', 'true')

    var preview = raEl('li', 'ra-preview')
    preview.setAttribute('data-motion', item.name)
    var previewBody = raEl('div', 'ra-preview-body')
    previewBody.appendChild(noteRow(t('motions.loading')))
    preview.appendChild(previewBody)

    var note = noteRow('')
    note.hidden = true
    preview.appendChild(note)

    var controls = raEl('div', 'ra-actions')
    var playButton = raEl('button', 'ra-btn ra-btn-primary', t('motions.play'))
    playButton.type = 'button'
    var closeButton = raEl('button', 'ra-btn ra-btn-ghost', t('motions.close'))
    closeButton.type = 'button'
    controls.appendChild(playButton)
    controls.appendChild(closeButton)

    var confirmRow = raEl('div', 'ra-confirm')
    confirmRow.hidden = true
    var confirmText = raEl('span', 'ra-confirm-text', t('motions.confirm'))
    confirmRow.appendChild(confirmText)
    var confirmYes = raEl('button', 'ra-btn ra-btn-primary', t('motions.confirmYes'))
    confirmYes.type = 'button'
    var confirmNo = raEl('button', 'ra-btn ra-btn-ghost', t('motions.confirmNo'))
    confirmNo.type = 'button'
    confirmRow.appendChild(confirmYes)
    confirmRow.appendChild(confirmNo)
    preview.appendChild(controls)
    preview.appendChild(confirmRow)

    item.row.parentNode.insertBefore(preview, item.row.nextSibling)
    openPreview = preview

    closeButton.addEventListener('click', function () {
      closePreview()
    })
    confirmNo.addEventListener('click', function () {
      confirmRow.hidden = true
      controls.hidden = false
      playButton.focus()
    })
    playButton.addEventListener('click', function () {
      // MCP Apps hosts run their own approval path inside tools/call; plain
      // HTTP (standalone console, DSH panel) has none, so ask here first.
      if (api.hasHostApproval) {
        runPlay(item, preview, playButton, note)
        return
      }
      controls.hidden = true
      confirmRow.hidden = false
      confirmYes.focus()
    })
    confirmYes.addEventListener('click', function () {
      confirmRow.hidden = true
      controls.hidden = false
      runPlay(item, preview, playButton, note)
    })

    api.previewPlay(item.name, RA_DEFAULT_SPEED).then(function (result) {
      previewBody.textContent = ''
      renderPreview(result, item, note)
      if (!previewBody.childElementCount) {
        previewBody.appendChild(noteRow(t('motions.previewFailed'), 'danger'))
      }
      if (raIsObject(result) && Array.isArray(result.problems) && result.problems.length > 0) {
        playButton.disabled = true
        playButton.title = result.problems.map(raLocalizeMessage).join('; ')
      }
    }).catch(function (error) {
      previewBody.textContent = ''
      previewBody.appendChild(noteRow(String(error && error.message || error), 'danger'))
      playButton.disabled = true
    })
  }

  function motionJointCount(motion) {
    if (!raIsObject(motion)) return 0
    var value = motion.joint_count !== undefined ? motion.joint_count : motion.joints
    var count = Number(value)
    return Number.isFinite(count) ? count : 0
  }

  function motionRobotName(motion) {
    var robot = motion && typeof motion.robot === 'string' ? motion.robot : ''
    return robot ? robot.charAt(0).toUpperCase() + robot.slice(1) : '—'
  }

  function motionNeedText(motion) {
    var name = motionRobotName(motion)
    var dof = raDofLabel(motionJointCount(motion))
    return '需要 ' + name + '（' + dof.zh + '） / Needs ' + name + ' (' + dof.en + ')'
  }

  function motionVisible(motion) {
    return armState.arms.some(function (arm) {
      if (!arm.enabled) return false
      if (Array.isArray(arm.motions)) return arm.motions.indexOf(String(motion.name)) >= 0
      return Boolean(motion.robot) && motion.robot === arm.id
    })
  }

  function renderMotions(motions) {
    lastMotions = Array.isArray(motions) ? motions : []
    motionItems = []
    motionList.textContent = ''
    var enabledArms = armState.arms.filter(function (arm) { return arm.enabled })
    if (enabledArms.length === 0) {
      motionList.hidden = true
      motionsEmpty.hidden = false
      motionsEmpty.textContent = t('motions.noArm')
      closePreview()
      return
    }

    // Motions of the connected arm first, everything else after.
    var connected = []
    var others = []
    lastMotions.forEach(function (motion) {
      if (!raIsObject(motion) || !motionVisible(motion)) return
      if (connectedModel && motion.robot === connectedModel) connected.push(motion)
      else others.push(motion)
    })

    motionsEmpty.hidden = connected.length + others.length > 0
    motionsEmpty.textContent = t('motions.empty')
    motionList.hidden = connected.length + others.length === 0

    connected.concat(others).forEach(function (motion) {
      var name = String(motion.name || '—')
      var count = motionJointCount(motion)
      var mismatch = connectedJoints > 0 && count > 0 && count !== connectedJoints
      var row = raEl('li', 'ra-motion-row')
      if (mismatch) row.className += ' ra-motion-row-dim'
      var button = raEl('button', 'ra-motion')
      button.type = 'button'
      button.setAttribute('aria-expanded', 'false')
      if (mismatch) {
        button.title = motionNeedText(motion)
        row.title = button.title
        row.setAttribute('data-arm-mismatch', String(count))
      }
      button.appendChild(raEl('span', 'ra-motion-name', name))
      button.appendChild(raEl('span', 'ra-motion-robot', String(motion.robot || '—')))
      button.appendChild(raEl('span', 'ra-motion-duration',
        motion.duration_s !== undefined ? raNumber(motion.duration_s, 1) + ' s' : '—'))
      row.appendChild(button)
      motionList.appendChild(row)
      var item = { name: name, row: row, button: button, motion: motion }
      motionItems.push(item)
      button.addEventListener('click', function () {
        openPreviewFor(item)
      })
    })
  }

  function pollMotions() {
    if (stopped) return
    api.getMotions().then(function (payload) {
      var motions = payload && Array.isArray(payload.motions) ? payload.motions : (Array.isArray(payload) ? payload : [])
      closePreview()
      renderMotions(motions)
    }).catch(function () {
      if (!motionItems.length) {
        motionsEmpty.hidden = false
      }
    }).then(function () {
      later(pollMotions, RA_MOTION_INTERVAL_MS)
    })
  }

  var visibilityHandler = null
  if (typeof document !== 'undefined') {
    visibilityHandler = function () {
      if (!document.hidden && visible) pollCamera()
    }
    document.addEventListener('visibilitychange', visibilityHandler)
  }

  // Hosts push theme changes onto <html>; mirror them to the panel root so the
  // [data-ra-skin][data-theme] fallbacks follow along.
  var themeObserver = null
  if (typeof MutationObserver === 'function') {
    themeObserver = new MutationObserver(function () {
      var theme = document.documentElement.getAttribute('data-theme')
      if (theme === 'light' || theme === 'dark') root.setAttribute('data-theme', theme)
    })
    themeObserver.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] })
  }

  var intersection = null
  if (typeof IntersectionObserver === 'function') {
    intersection = new IntersectionObserver(function (entries) {
      entries.forEach(function (entry) {
        visible = entry.isIntersecting
      })
    }, { threshold: 0.01 })
    intersection.observe(panel)
  }

  pollState()
  pollMotions()
  pollArms()
  setStream('color')

  function unmount() {
    stopped = true
    timers.forEach(function (id) { clearTimeout(id) })
    timers = []
    if (visibilityHandler) document.removeEventListener('visibilitychange', visibilityHandler)
    if (themeObserver) themeObserver.disconnect()
    if (intersection) intersection.disconnect()
    if (typeof api.dispose === 'function') {
      try {
        api.dispose()
      } catch (error) {
        /* adapter has nothing to release */
      }
    }
    root.textContent = ''
    root.removeAttribute('data-ra-panel')
    if (RA_MOUNTS) RA_MOUNTS.delete(root)
  }

  if (RA_MOUNTS) RA_MOUNTS.set(root, unmount)

  return { unmount: unmount, root: panel }
}

/** Stop polling, release object URLs and clear a mounted panel. */
function unmountPanel(root) {
  if (!root) return
  var mounted = RA_MOUNTS ? RA_MOUNTS.get(root) : null
  if (typeof mounted === 'function') {
    mounted()
    return
  }
  root.textContent = ''
  root.removeAttribute('data-ra-panel')
}

// -- tool cards -------------------------------------------------------------------

function renderToolCard(root, options) {
  if (!root) throw new Error('renderToolCard needs a root element')
  var opts = options || {}
  var tool = typeof opts.tool === 'string' ? opts.tool : ''
  var kind = raKindOf(tool)
  var args = opts.args
  if (typeof args === 'string') {
    try {
      args = JSON.parse(args)
    } catch (error) {
      args = {}
    }
  }
  if (!raIsObject(args)) args = {}

  setLocale(opts.locale)
  var result = opts.result
  var phase = typeof opts.phase === 'string' ? opts.phase : (result ? 'result' : 'running')
  var meta = raCardMeta(result, args)
  var status = raCardStatus(phase, result, meta)

  root.textContent = ''
  root.setAttribute('data-ra-tool', tool)
  var card = raEl('div', 'ra-card')
  card.setAttribute('data-ra-kind', kind)
  card.setAttribute('data-status', status)
  root.appendChild(card)

  var head = raEl('div', 'ra-card-head')
  head.appendChild(raIcon(kind))
  head.appendChild(raEl('span', 'ra-kind', raKindLabel(kind)))
  var title = raEl('span', 'ra-title', '')
  var speed = raSpeedOf(meta, args)

  if (kind === 'say') {
    title.textContent = String((meta && meta.instruction) || args.instruction || '—')
  } else if (kind === 'play') {
    var motionName = (meta && (meta.name || (raIsObject(meta.motion) && meta.motion.name)))
      || args.name || '—'
    title.textContent = String(motionName)
  } else if (kind === 'blocks') {
    title.textContent = String((meta && meta.name) || args.name || '—')
  } else if (kind === 'look') {
    var lookStream = (meta && meta.stream) || args.stream || 'color'
    title.textContent = lookStream === 'depth' ? t('camera.depth') : t('camera.color')
  } else if (kind === 'state') {
    var backend = (meta && meta.backend) || '—'
    var model = (meta && meta.model) || '—'
    title.textContent = backend + ' · ' + model
  } else {
    title.textContent = t('status.' + raStateKey(meta || {}))
  }
  head.appendChild(title)

  if (speed !== null && kind !== 'state' && kind !== 'stop' && kind !== 'estop') {
    var isPercent = kind === 'say'
    head.appendChild(raEl('span', 'ra-chip',
      t('motions.speed') + ' ' + (isPercent ? raNumber(speed, 0) + '%' : raScale(speed))))
  }
  var badge = raEl('span', 'ra-badge', raStatusLabel(status))
  badge.setAttribute('data-status', status)
  head.appendChild(badge)
  card.appendChild(head)

  var facts = raFacts([
    { label: t('metric.baseDelta'), value: meta && Array.isArray(meta.base_delta_mm) ? '(' + raVector(meta.base_delta_mm) + ') mm' : null },
    { label: t('metric.maxJoint'), value: raMaxJointChange(meta) !== null ? raNumber(raMaxJointChange(meta), 2) + '°' : null },
    { label: t('metric.positionError'), value: meta && meta.position_error_mm !== undefined ? raNumber(meta.position_error_mm, 3) + ' mm' : null },
    { label: t('metric.endError'), value: meta && meta.end_error_deg !== undefined ? raNumber(meta.end_error_deg, 3) + '°' : null },
    { label: t('motions.playTime'), value: meta && meta.play_time_s !== undefined ? raNumber(meta.play_time_s, 1) + ' s' : null },
    { label: t('metric.mode'), value: (meta && meta.mode) || args.mode || null },
    { label: t('metric.visits'), value: meta && meta.max_block_visits !== undefined ? String(meta.max_block_visits) : null },
  ])
  if (facts) card.appendChild(facts)

  var warnings = raTextList(t('metric.warnings'), meta && meta.warnings)
  if (warnings) card.appendChild(warnings)
  var problems = raTextList(t('metric.problems'), meta && meta.problems)
  if (problems) card.appendChild(problems)

  if (meta && meta.error) {
    var error = raEl('p', 'ra-error', String(meta.error))
    card.appendChild(error)
  }

  if (kind === 'look') {
    var src = raImageOf(result && result.content)
    if (!src && result && typeof result.image === 'string') src = result.image
    if (src) {
      var img = document.createElement('img')
      img.className = 'ra-card-image'
      img.src = src
      img.alt = t('camera.alt')
      card.appendChild(img)
    } else if (status !== 'running') {
      card.appendChild(raEl('span', 'ra-card-muted', t('metric.noImage')))
    }
  }

  if (status === 'failed') {
    var text = raIsObject(result) ? raTextOf(result.content) : ''
    if (text && !(meta && meta.error)) {
      card.appendChild(raEl('p', 'ra-error', text))
    }
  }

  return card
}

function unmountToolCard(root) {
  if (!root) return
  root.textContent = ''
  root.removeAttribute('data-ra-tool')
}
