/**
 * Camera editor tab: pulls /camera.jpg frame by frame, color/depth toggle,
 * fit/fill, snapshot download, a compact joint + end-effector overlay and an
 * offline empty state.
 */

WB.editorFactory.camera = (function () {
  var el = WB.util.el
  var POLL_MS = 260

  function sampleFrame() {
    var svg = ''
      + '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 480">'
      + '<rect width="640" height="480" fill="#141a1d"/>'
      + '<g stroke="#243035" stroke-width="1">'
      + Array.from({ length: 13 }, function (_, i) {
        return '<line x1="' + (i * 50 + 20) + '" y1="40" x2="' + (i * 50 + 20) + '" y2="440"/>'
      }).join('')
      + Array.from({ length: 9 }, function (_, i) {
        return '<line x1="20" y1="' + (i * 50 + 40) + '" x2="620" y2="' + (i * 50 + 40) + '"/>'
      }).join('')
      + '</g>'
      + '<rect x="30" y="30" width="580" height="420" fill="none" stroke="#3a4750"/>'
      + '<g fill="none" stroke="#7fb3c8" stroke-width="7" stroke-linecap="round" stroke-linejoin="round">'
      + '<path d="M120 400 L180 330 L250 300 L310 260 L300 190"/>'
      + '<path d="M300 190 L255 170"/>'
      + '<path d="M300 190 L350 205"/>'
      + '</g>'
      + '<circle cx="120" cy="400" r="10" fill="#7fb3c8"/>'
      + '<g fill="none" stroke="#e8b46a" stroke-width="4">'
      + '<path d="M300 190 L320 150"/><path d="M320 150 L305 132"/><path d="M320 150 L338 136"/>'
      + '</g>'
      + '<rect x="405" y="300" width="86" height="86" rx="6" fill="none" stroke="#4ec9a5" stroke-width="3"/>'
      + '<text x="405" y="292" fill="#4ec9a5" font-family="Segoe UI, sans-serif" font-size="15">part_a · 0.96</text>'
      + '<text x="36" y="64" fill="#8b9ba3" font-family="Segoe UI, sans-serif" font-size="14">'
      + '示例画面 / sample frame — 不是相机 / not the camera</text>'
      + '</svg>'
    return 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(svg)
  }

  function create(spec) {
    var state = {
      stream: 'color',
      fit: 'contain',
      running: false,
      disposed: false,
      timer: null,
      failures: 0,
      live: false,
      state: null,
      frame: null,
    }

    var root = el('div', 'wb-cam')
    var toolbar = el('div', 'wb-editor-toolbar')
    toolbar.setAttribute('role', 'toolbar')
    toolbar.setAttribute('aria-label', '相机工具 / Camera tools')

    var seg = el('span', 'wb-seg')
    var colorBtn = el('button', null, '彩色 / Color')
    colorBtn.type = 'button'
    var depthBtn = el('button', null, '深度 / Depth')
    depthBtn.type = 'button'
    seg.appendChild(colorBtn)
    seg.appendChild(depthBtn)
    toolbar.appendChild(seg)

    function toggleButton(icon, label, pressed, handler) {
      var button = el('button', 'wb-icon-btn')
      button.type = 'button'
      button.title = label
      button.setAttribute('aria-label', label)
      button.setAttribute('aria-pressed', String(Boolean(pressed)))
      button.appendChild(WB.util.icon(icon))
      button.addEventListener('click', handler)
      toolbar.appendChild(button)
      return button
    }

    var fitBtn = toggleButton('fill', '填充 / Fill the view', false, function () {
      state.fit = state.fit === 'cover' ? 'contain' : 'cover'
      fitBtn.setAttribute('aria-pressed', String(state.fit === 'cover'))
      frameEl.setAttribute('data-fit', state.fit === 'cover' ? 'fill' : 'contain')
      fitBtn.title = state.fit === 'cover' ? '适应 / Fit' : '填充 / Fill'
    })
    var snapshotBtn = toggleButton('download', '保存快照 / Save a snapshot', false, function () {
      snapshot()
    })
    toolbar.appendChild(el('span', 'wb-spacer'))

    var live = el('span', 'wb-cam-state')
    var liveDot = el('span', 'wb-live-dot')
    liveDot.setAttribute('data-state', 'offline')
    live.appendChild(liveDot)
    var liveText = el('span', null, '相机离线 / Camera offline')
    live.appendChild(liveText)
    toolbar.appendChild(live)

    root.appendChild(toolbar)

    var stage = el('div', 'wb-cam-stage')
    var frameEl = el('div', 'wb-cam-frame')
    frameEl.setAttribute('data-fit', 'contain')
    var image = document.createElement('img')
    image.alt = '机械臂相机画面 / Robot camera frame'
    image.hidden = true
    frameEl.appendChild(image)

    var empty = el('div', 'wb-empty')
    empty.style.position = 'absolute'
    empty.style.inset = '0'
    empty.style.pointerEvents = 'none'
    empty.appendChild(WB.util.icon('camera', 40))
    var emptyTitle = el('div', 'wb-empty-title', '相机离线 / Camera offline')
    empty.appendChild(emptyTitle)
    var emptyHint = el('div', 'wb-empty-hint', '')
    empty.appendChild(emptyHint)

    var tag = el('span', 'wb-cam-tag', '彩色 / Color')
    tag.hidden = true

    var overlay = el('div', 'wb-cam-overlay')
    var overlayTitle = el('div', 'wb-cam-overlay-title')
    overlayTitle.appendChild(el('span', null, '关节 / Joints'))
    var overlayModel = el('span', null, '—')
    overlayTitle.appendChild(overlayModel)
    overlay.appendChild(overlayTitle)
    var jointRows = el('div')
    overlay.appendChild(jointRows)
    var eef = el('div', 'wb-cam-eef')
    eef.appendChild(el('span', null, '末端 / EEF'))
    var eefValue = el('b', null, '—')
    eef.appendChild(eefValue)
    overlay.appendChild(eef)

    stage.appendChild(frameEl)
    stage.appendChild(empty)
    stage.appendChild(tag)
    stage.appendChild(overlay)
    root.appendChild(stage)

    function setLive(next, text) {
      if (state.live === next && text === undefined) return
      state.live = next
      liveDot.setAttribute('data-state', next ? 'live' : 'offline')
      liveText.textContent = next ? '实时 / Live' : (text || '相机离线 / Camera offline')
      WB.layout.updateCamera(next ? 'live' : 'offline', text || '')
    }

    function setEmpty(title, hint) {
      emptyTitle.textContent = title
      emptyHint.textContent = hint
      empty.hidden = false
    }

    function updateJoints(value) {
      if (!value || !Array.isArray(value.q_deg) || !value.q_deg.length) {
        WB.util.clear(jointRows)
        jointRows.appendChild(el('div', 'wb-faint', '没有关节数据 / No joint data'))
        eefValue.textContent = '—'
        return
      }
      state.state = value
      var limits = Array.isArray(value.soft_limits_deg) ? value.soft_limits_deg : []
      WB.util.clear(jointRows)
      value.q_deg.slice(0, 7).forEach(function (raw, index) {
        var range = Array.isArray(limits[index]) ? limits[index] : [-180, 180]
        var low = Number(range[0])
        var high = Number(range[1])
        if (!Number.isFinite(low) || !Number.isFinite(high) || high <= low) { low = -180; high = 180 }
        var measured = Number(raw)
        var row = el('div', 'wb-cam-joint')
        row.appendChild(el('span', 'wb-cam-joint-name', 'J' + (index + 1)))
        var track = el('span', 'wb-cam-track')
        var marker = el('span')
        marker.style.left = WB.util.clamp(((measured - low) / (high - low)) * 100, 0, 100) + '%'
        track.appendChild(marker)
        row.appendChild(track)
        row.appendChild(el('span', 'wb-cam-joint-value', WB.util.fixed(measured, 1) + '°'))
        jointRows.appendChild(row)
      })
      var xyz = Array.isArray(value.link7_xyz_mm) ? value.link7_xyz_mm : []
      eefValue.textContent = xyz.length >= 3
        ? xyz.map(function (v) { return WB.util.fixed(v, 0) }).join(', ') + ' mm'
        : '—'
      overlayModel.textContent = value.model ? String(value.model) : '—'
    }

    function snapshot() {
      var current = state.frame
      if (!current) {
        WB.panel.output('camera', { status: 'error', title: '没有可保存的画面 / No frame to save', error: '先等相机出画面 / Wait for a camera frame first.' })
        return
      }
      var link = document.createElement('a')
      link.href = current
      link.download = 'camera-' + state.stream + '-' + Date.now() + '.jpg'
      document.body.appendChild(link)
      link.click()
      document.body.removeChild(link)
      WB.panel.output('camera', {
        status: 'ok',
        title: '快照已保存 / Snapshot saved',
        facts: [{ label: '流 / Stream', value: state.stream }],
      })
    }

    function applyStream() {
      colorBtn.setAttribute('aria-pressed', String(state.stream === 'color'))
      depthBtn.setAttribute('aria-pressed', String(state.stream === 'depth'))
      tag.textContent = state.stream === 'depth' ? '深度 / Depth' : '彩色 / Color'
      image.hidden = true
      image.removeAttribute('src')
      tag.hidden = true
      state.failures = 0
      state.sampleShown = false
      setEmpty(
        state.stream === 'depth' ? '等待深度画面… / Waiting for a depth frame…' : '相机离线 / Camera offline',
        '启动 ra-camera-replay 或 ra-camera 后会自动出现画面。 / Start ra-camera-replay or ra-camera and the frame appears here.'
      )
      poll(true)
    }

    colorBtn.addEventListener('click', function () {
      if (state.stream === 'color') return
      state.stream = 'color'
      applyStream()
    })
    depthBtn.addEventListener('click', function () {
      if (state.stream === 'depth') return
      state.stream = 'depth'
      applyStream()
    })

    function poll(immediate) {
      if (state.disposed) return
      if (state.timer) {
        clearTimeout(state.timer)
        state.timer = null
      }
      if (!state.running) return
      var started = Date.now()
      WB.api.cameraFrame(state.stream).then(function (result) {
        if (state.disposed || !state.running) return
        if (result && result.src) {
          state.failures = 0
          state.sampleShown = false
          state.frame = result.src
          image.src = result.src
          image.hidden = false
          tag.hidden = false
          empty.hidden = true
          setLive(true)
        } else {
          missingFrame()
        }
      }).catch(function () {
        if (!state.disposed) missingFrame()
      }).then(function () {
        if (state.disposed || !state.running) return
        var wait = Math.max(60, POLL_MS - (Date.now() - started))
        state.timer = setTimeout(function () { poll() }, wait)
      })
    }

    function missingFrame() {
      state.failures += 1
      if (WB.mock) {
        if (!state.sampleShown) {
          state.sampleShown = true
          state.frame = sampleFrame()
          image.src = state.frame
        }
        image.hidden = false
        tag.hidden = false
        tag.textContent = '示例 / Sample'
        empty.hidden = true
        setLive(false, '示例画面 / sample frame')
        return
      }
      if (state.failures === 1 || state.failures % 8 === 0) {
        image.hidden = true
        tag.hidden = true
        setEmpty(
          state.stream === 'depth' ? '深度流不可用 / No depth stream' : '相机离线 / Camera offline',
          '启动 ra-camera-replay 或 ra-camera 后会自动出现画面。 / Start ra-camera-replay or ra-camera and the frame appears here.'
        )
        setLive(false)
      }
    }

    function onVisibility() {
      if (document.hidden) return
      poll(true)
    }

    document.addEventListener('visibilitychange', onVisibility)
    var unsubscribe = WB.bus.on('state', function (payload) {
      updateJoints(payload)
    })

    return {
      element: root,
      onShow: function () {
        if (state.running) {
          poll(true)
          return
        }
        state.running = true
        WB.api.state().then(updateJoints).catch(function () {})
        poll(true)
      },
      onHide: function () {
        state.running = false
        if (state.timer) clearTimeout(state.timer)
        state.timer = null
      },
      dispose: function () {
        state.disposed = true
        state.running = false
        if (state.timer) clearTimeout(state.timer)
        document.removeEventListener('visibilitychange', onVisibility)
        unsubscribe()
      },
    }
  }

  return { create: create }
})()
