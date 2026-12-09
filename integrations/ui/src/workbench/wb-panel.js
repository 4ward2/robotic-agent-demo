/**
 * Bottom panel: Log (SSE type "log" + GET /api/logs) and Output (results of
 * validate / simulate / execute / save / chat actions).
 */

WB.panel = (function () {
  var el = WB.util.el
  var state = {
    logs: [],
    output: [],
    level: 'all',
    source: 'all',
    autoScroll: true,
    active: 'log',
    mounted: false,
    views: {},
    logNote: null,
    liveLog: false,
  }
  var MAX_LOGS = 600
  var MAX_OUTPUT = 80

  function levelLabel(level) {
    if (level === 'warn') return '警告 / warn'
    if (level === 'error') return '错误 / error'
    return '信息 / info'
  }

  function buildTabs(frame) {
    var defs = [
      { id: 'log', title: '日志 / Log' },
      { id: 'output', title: '输出 / Output' },
    ]
    defs.forEach(function (def) {
      var button = el('button', 'wb-panel-tab', def.title)
      button.type = 'button'
      button.setAttribute('role', 'tab')
      button.setAttribute('data-panel-tab', def.id)
      button.addEventListener('click', function () { activate(def.id) })
      frame.tabs.appendChild(button)
    })
  }

  // -- log --------------------------------------------------------------------
  function buildLogView() {
    var view = el('div', 'wb-panel-view')
    view.setAttribute('data-panel-view', 'log')

    var toolbar = el('div', 'wb-toolbar')
    toolbar.style.padding = '4px 8px'

    var level = document.createElement('select')
    level.className = 'wb-select'
    level.setAttribute('aria-label', '日志级别 / Log level')
    ;[
      { value: 'all', label: '级别：全部 / Level: all' },
      { value: 'info', label: '信息 / Info' },
      { value: 'warn', label: '警告 / Warn' },
      { value: 'error', label: '错误 / Error' },
    ].forEach(function (option) {
      var node = document.createElement('option')
      node.value = option.value
      node.textContent = option.label
      level.appendChild(node)
    })
    level.addEventListener('change', function () {
      state.level = level.value
      renderLog()
    })
    toolbar.appendChild(level)

    var source = document.createElement('select')
    source.className = 'wb-select'
    source.setAttribute('aria-label', '日志来源 / Log source')
    ;[
      { value: 'all', label: '来源：全部 / Source: all' },
      { value: 'broker', label: 'broker' },
      { value: 'job', label: 'job' },
      { value: 'chat', label: 'chat' },
      { value: 'camera', label: 'camera' },
      { value: 'ui', label: 'ui' },
    ].forEach(function (option) {
      var node = document.createElement('option')
      node.value = option.value
      node.textContent = option.label
      source.appendChild(node)
    })
    source.addEventListener('change', function () {
      state.source = source.value
      renderLog()
    })
    toolbar.appendChild(source)

    var spacer = el('span', 'wb-spacer')
    spacer.style.flex = '1'
    toolbar.appendChild(spacer)

    var autoLabel = el('label', 'wb-check')
    var auto = document.createElement('input')
    auto.type = 'checkbox'
    auto.checked = state.autoScroll
    auto.addEventListener('change', function () { state.autoScroll = auto.checked })
    autoLabel.appendChild(auto)
    autoLabel.appendChild(document.createTextNode('自动滚动 / Auto-scroll'))
    toolbar.appendChild(autoLabel)

    var copy = el('button', 'wb-icon-btn')
    copy.type = 'button'
    copy.title = '复制日志 / Copy the log'
    copy.setAttribute('aria-label', '复制日志 / Copy the log')
    copy.appendChild(WB.util.icon('copy'))
    copy.addEventListener('click', function () {
      var text = state.logs.map(function (row) {
        return WB.util.time(row.ts) + ' ' + row.level + ' ' + row.source + ' ' + row.text
      }).join('\n')
      WB.util.copyText(text).then(function () {
        WB.panel.output('log', { status: 'ok', title: '日志已复制 / Log copied', facts: [{ label: '行 / Lines', value: String(state.logs.length) }] })
      }).catch(function () {})
    })
    toolbar.appendChild(copy)

    var clear = el('button', 'wb-icon-btn')
    clear.type = 'button'
    clear.title = '清空日志 / Clear the log'
    clear.setAttribute('aria-label', '清空日志 / Clear the log')
    clear.appendChild(WB.util.icon('trash'))
    clear.addEventListener('click', function () {
      state.logs = []
      renderLog()
    })
    toolbar.appendChild(clear)

    view.appendChild(toolbar)

    var list = el('div', 'wb-log-list')
    list.setAttribute('role', 'log')
    list.setAttribute('aria-live', 'polite')
    view.appendChild(list)

    state.views.logList = list
    state.views.logView = view
    return view
  }

  function renderLog() {
    var list = state.views.logList
    if (!list) return
    WB.util.clear(list)
    var rows = state.logs.filter(function (row) {
      if (state.level !== 'all' && row.level !== state.level) return false
      if (state.source !== 'all' && row.source !== state.source) return false
      return true
    })
    if (state.logNote && !state.liveLog) {
      var note = el('div', 'wb-note', state.logNote)
      list.appendChild(note)
    }
    if (!rows.length) {
      list.appendChild(el('div', 'wb-note', '没有日志 / No log entries'))
      return
    }
    rows.slice(-500).forEach(function (row) {
      var node = el('div', 'wb-log-row')
      node.appendChild(el('span', 'wb-log-time', WB.util.time(row.ts)))
      var level = el('span', 'wb-log-level', row.level || 'info')
      level.setAttribute('data-level', row.level || 'info')
      node.appendChild(level)
      node.appendChild(el('span', 'wb-log-source', row.source || 'ui'))
      node.appendChild(el('span', 'wb-log-text', row.text || ''))
      list.appendChild(node)
    })
    if (state.autoScroll) list.scrollTop = list.scrollHeight
  }

  function addLog(entry) {
    if (!entry || typeof entry.text !== 'string') return
    var row = {
      ts: entry.ts || Date.now() / 1000,
      level: entry.level || 'info',
      source: entry.source || 'ui',
      text: entry.text,
    }
    var last = state.logs[state.logs.length - 1]
    if (last && last.ts === row.ts && last.text === row.text && last.source === row.source) return
    state.logs.push(row)
    if (state.logs.length > MAX_LOGS) state.logs.splice(0, state.logs.length - MAX_LOGS)
    if (state.active === 'log') renderLog()
  }

  function loadLogs() {
    WB.api.logs(200).then(function (payload) {
      var rows = payload && Array.isArray(payload.logs) ? payload.logs : []
      rows.forEach(addLog)
      state.logNote = null
      renderLog()
    }).catch(function (error) {
      if (state.liveLog) return
      state.logNote = error && error.status === 404
        ? '日志接口还没有就绪 / the log endpoint is not available yet. 用 ?mock=1 预览数据。 / Add ?mock=1 for canned data.'
        : '无法读取日志 / Could not load the log: ' + String(error && error.message || error)
      renderLog()
    })
  }

  // -- output -----------------------------------------------------------------
  function buildOutputView() {
    var view = el('div', 'wb-panel-view')
    view.setAttribute('data-panel-view', 'output')
    var toolbar = el('div', 'wb-toolbar')
    toolbar.style.padding = '4px 8px'
    toolbar.appendChild(el('span', 'wb-faint', '校验、仿真、执行的结果 / Results of validate, simulate and execute'))
    var spacer = el('span')
    spacer.style.flex = '1'
    toolbar.appendChild(spacer)
    var clear = el('button', 'wb-btn wb-btn-ghost', '清空 / Clear')
    clear.type = 'button'
    clear.addEventListener('click', function () {
      state.output = []
      renderOutput()
    })
    toolbar.appendChild(clear)
    view.appendChild(toolbar)
    var list = el('div', 'wb-output')
    view.appendChild(list)
    state.views.outputList = list
    state.views.outputView = view
    return view
  }

  function statusBadge(status) {
    var map = {
      ok: { text: '完成 / Done', tone: 'ok' },
      error: { text: '失败 / Failed', tone: 'error' },
      warn: { text: '警告 / Warning', tone: 'warn' },
      info: { text: '信息 / Info', tone: 'muted' },
    }
    var info = map[status] || map.info
    var badge = el('span', 'wb-badge', info.text)
    badge.setAttribute('data-tone', info.tone)
    return badge
  }

  function renderOutput() {
    var list = state.views.outputList
    if (!list) return
    WB.util.clear(list)
    if (!state.output.length) {
      list.appendChild(el('div', 'wb-note', '还没有输出 / Nothing here yet. 校验或执行一个积木程序。 / Validate or run a block program.'))
      return
    }
    state.output.slice().reverse().forEach(function (entry) {
      var row = el('div', 'wb-out-row')
      var head = el('div', 'wb-out-head')
      head.appendChild(el('span', 'wb-out-title', entry.title || entry.kind || '结果'))
      head.appendChild(statusBadge(entry.status))
      head.appendChild(el('span', 'wb-out-time', WB.util.time(entry.ts)))
      row.appendChild(head)
      var body = el('div', 'wb-out-body')
      if (entry.facts && entry.facts.length) {
        var facts = el('div', 'wb-facts')
        entry.facts.forEach(function (fact) {
          var item = el('span', 'wb-fact')
          item.appendChild(el('span', null, fact.label + ' '))
          item.appendChild(el('b', null, String(fact.value)))
          facts.appendChild(item)
        })
        body.appendChild(facts)
      }
      if (entry.error) body.appendChild(el('div', 'wb-inline-error', entry.error))
      if (entry.warnings && entry.warnings.length) {
        var warnings = el('ul', 'wb-result-list')
        entry.warnings.forEach(function (text) { warnings.appendChild(el('li', null, String(text))) })
        body.appendChild(warnings)
      }
      if (entry.bullets && entry.bullets.length) {
        var bullets = el('ul', 'wb-result-list')
        entry.bullets.forEach(function (text) { bullets.appendChild(el('li', null, String(text))) })
        body.appendChild(bullets)
      }
      if (entry.text) body.appendChild(el('p', 'wb-dim', entry.text))
      if (entry.json !== undefined) {
        var pre = el('pre', 'wb-pre', JSON.stringify(entry.json, null, 2))
        body.appendChild(pre)
      }
      row.appendChild(body)
      list.appendChild(row)
    })
    list.scrollTop = 0
  }

  function output(kind, entry) {
    var record = Object.assign({ ts: Date.now() / 1000, kind: kind, status: 'info' }, entry || {})
    state.output.push(record)
    if (state.output.length > MAX_OUTPUT) state.output.splice(0, state.output.length - MAX_OUTPUT)
    if (!state.mounted) return
    renderOutput()
    WB.layout.showPanel()
    activate('output')
  }

  // -- mounting ---------------------------------------------------------------
  function activate(id) {
    state.active = id === 'output' ? 'output' : 'log'
    var frame = state.frame
    if (!frame) return
    Array.prototype.forEach.call(frame.tabs.children, function (button) {
      button.setAttribute('aria-selected', String(button.getAttribute('data-panel-tab') === state.active))
    })
    state.views.logView.hidden = state.active !== 'log'
    state.views.outputView.hidden = state.active !== 'output'
    WB.layout.setPanelTab(state.active)
  }

  function mount(frame) {
    state.frame = frame
    buildTabs(frame)
    var logView = buildLogView()
    var outputView = buildOutputView()
    frame.body.appendChild(logView)
    frame.body.appendChild(outputView)
    state.mounted = true
    state.active = 'log'
    activate(WB.layout.savedPanelTab() === 'output' ? 'output' : 'log')
    loadLogs()
    WB.bus.on('log', function (event) {
      state.liveLog = true
      addLog(event)
    })
    renderOutput()
    return api
  }

  var api = {
    mount: mount,
    activate: activate,
    output: output,
    addLog: addLog,
    logs: function () { return state.logs },
    state: state,
  }
  return api
})()
