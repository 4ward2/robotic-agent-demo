/**
 * Workbench boot: mount the shell, the side bar views, the panel, the chat,
 * start the state poller, connect the event stream and restore the session.
 *
 *   Workbench.boot({ mock, theme, view })
 *
 * ?mock=1       canned data for the endpoints task B is adding
 * ?theme=dark   override the saved theme
 * ?view=algos   open a side bar view (arms | algos | programs | settings)
 */

WB.actions = {
  openAlgoDoc: function (row) {
    if (!row) return
    WB.layout.openTab({
      kind: 'doc',
      key: 'doc:algo:' + row.id,
      title: row.name || row.id,
      icon: 'file',
      payload: {
        title: row.name || row.id,
        subtitle: [row.vendor, row.version ? 'v' + row.version : '', WB.util.localeText(row.summary)]
          .filter(Boolean).join(' · '),
        url: 'algo:' + row.id,
      },
    })
  },
  openArmDoc: function (arm) {
    if (!arm) return
    WB.layout.openTab({
      kind: 'doc',
      key: 'doc:arm:' + arm.id,
      title: arm.name || arm.id,
      icon: 'arms',
      payload: {
        title: arm.name || arm.id,
        subtitle: [arm.vendor_zh || arm.vendor, arm.dof_label ? (arm.dof_label.zh || arm.dof_label.en) : '']
          .filter(Boolean).join(' · '),
        url: 'arm:' + arm.id,
      },
    })
  },
  openProgram: function (name, options) {
    var opts = options || {}
    WB.api.program(name).then(function (payload) {
      WB.layout.openTab({
        kind: 'scratch',
        key: 'scratch:' + name,
        title: name,
        icon: 'programs',
        group: opts.group,
        payload: {
          name: name,
          source: payload && payload.source ? payload.source : 'example',
          program: payload && payload.program ? payload.program : { version: 1, blocks: [] },
          workspace: payload && payload.workspace ? payload.workspace : null,
        },
      })
    }).catch(function (error) {
      var status = error && error.status
      WB.panel.output('programs', {
        status: 'error',
        title: '打不开程序 / Could not open the program',
        facts: [{ label: '程序 / Program', value: name }],
        error: status === 404
          ? '控制台还没有 /api/programs 接口，或没有这个程序 / no /api/programs endpoint yet, or no such program. 用 ?mock=1 预览。/ Add ?mock=1 to preview.'
          : String(error && error.message || error),
      })
    })
  },
  newProgram: function () {
    WB.actions.newProgramCount = (WB.actions.newProgramCount || 0) + 1
    var suffix = WB.actions.newProgramCount === 1 ? '' : '-' + WB.actions.newProgramCount
    var name = 'untitled' + suffix
    WB.layout.openTab({
      kind: 'scratch',
      key: 'scratch:' + name,
      title: '未命名 / Untitled' + (suffix ? ' ' + suffix : ''),
      icon: 'programs',
      payload: { name: name, source: 'user', program: { version: 1, blocks: [] }, workspace: null },
    })
    WB.layout.setView('programs')
  },
  save: function () {
    var tab = WB.layout.activeTab()
    if (!tab || tab.spec.kind !== 'scratch') {
      WB.panel.output('save', { status: 'info', title: '没有可保存的积木程序 / Nothing to save', text: '打开或新建一个积木标签页。 / Open or create a block tab.' })
      return
    }
    if (tab.instance && typeof tab.instance.save === 'function') tab.instance.save()
  },
  stop: function () {
    WB.api.stop().then(function () {
      WB.panel.output('stop', { status: 'ok', title: '已发送停止 / Stop sent' })
    }).catch(function (error) {
      WB.panel.output('stop', {
        status: 'error',
        title: '停止失败 / Stop failed',
        error: String(error && error.message || error),
      })
    })
  },
  estop: function () {
    WB.api.estop().then(function () {
      WB.panel.output('estop', { status: 'ok', title: '急停已发送 / E-stop sent', text: '没有确认步骤。 / Sent without confirmation.' })
    }).catch(function (error) {
      WB.panel.output('estop', {
        status: 'error',
        title: '急停失败 / E-stop failed',
        error: String(error && error.message || error),
      })
    })
  },
}

WB.boot = function (options) {
  var opts = options || {}
  WB.mock = opts.mock === true
  var root = document.getElementById('wb-root') || document.body
  WB.layout.mount(root)
  if (opts.theme === 'light' || opts.theme === 'dark') WB.layout.setThemeMode(opts.theme, { persist: false })
  WB.views.mountAll()

  // Kick off Blockly script loading during idle so the Scratch tab is ready
  // when the user opens it.  The loading placeholder stays for the rare case
  // where the first open beats the network.
  var preloadBlockly = function () {
    try {
      if (WB.editorFactory && WB.editorFactory.scratch && WB.editorFactory.scratch.preload) {
        WB.editorFactory.scratch.preload()
      }
    } catch (error) { /* never block boot */ }
  }
  if (typeof window.requestIdleCallback === 'function') {
    window.requestIdleCallback(preloadBlockly, { timeout: 2000 })
  } else {
    setTimeout(preloadBlockly, 120)
  }

  var panelBody = WB.util.el('div')
  var frame = WB.layout.buildPanelFrame(panelBody)
  WB.panel.mount(frame)
  WB.chat.mount(WB.layout.state.el.chatHost)

  if (WB.mock) {
    var statusBar = WB.layout.state.el.status
    var mockTag = WB.util.el('span', 'wb-status-item', 'mock')
    mockTag.title = '其余端点为预置数据 / the newer endpoints serve canned data'
    mockTag.style.color = 'var(--wb-warn)'
    statusBar.insertBefore(mockTag, statusBar.children[statusBar.children.length - 2] || null)
  }

  // -- live state -------------------------------------------------------------
  var stopped = false
  function poll() {
    if (stopped) return
    WB.api.state().then(function (state) {
      WB.layout.updateState(state)
    }).catch(function (error) {
      WB.layout.updateState({ connected: false, error: String(error && error.message || error) })
    }).then(function () {
      if (!stopped) setTimeout(poll, 600)
    })
  }
  poll()

  // -- event stream -----------------------------------------------------------
  WB.api.connectEvents()
  var jobCounts = {}
  WB.bus.on('job_start', function (event) {
    jobCounts[event.job] = 0
    WB.layout.updateJob({ id: event.job, kind: event.kind, label: event.label, running: true })
  })
  WB.bus.on('job_event', function (event) {
    if (event.job !== undefined) jobCounts[event.job] = (jobCounts[event.job] || 0) + 1
    var payload = event.event || {}
    WB.layout.updateJob({
      id: event.job,
      kind: event.kind,
      label: event.label,
      running: true,
      step: payload.step,
      steps: payload.steps,
      events: payload.step === undefined ? jobCounts[event.job] : undefined,
    })
  })
  WB.bus.on('job_done', function (event) {
    WB.layout.updateJob(null)
    var result = event.result || {}
    if (result.ok === false || result.error) {
      WB.panel.addLog({ level: 'error', source: 'job', text: 'job ' + event.job + ' failed: ' + (result.error || 'unknown error') })
    }
  })

  // -- tabs -------------------------------------------------------------------
  function activateArmSim() {
    var groups = (WB.layout.state && WB.layout.state.groups) || []
    for (var i = 0; i < groups.length; i += 1) {
      var tabs = groups[i].tabs || []
      for (var j = 0; j < tabs.length; j += 1) {
        if (tabs[j].spec && tabs[j].spec.kind === 'arm') {
          WB.layout.activateTab(tabs[j].id)
          return true
        }
      }
    }
    return false
  }

  var restored = WB.layout.restoreTabs(WB.layout.savedTabs())
  if (!restored) {
    var armTab = WB.layout.openTab({
      kind: 'arm', key: 'arm-sim', title: '机械臂仿真 / Arm sim', icon: 'arms', group: 'a', payload: {},
    })
    WB.layout.openTab({ kind: 'camera', key: 'camera', title: '相机 / Camera', group: 'a', payload: {} })
    WB.layout.activateTab(armTab.id)
    WB.actions.openProgram('square', { group: 'b' })
  } else {
    // restore leaves the last-opened tab active (usually Camera); show the 3D arm
    activateArmSim()
  }

  if (opts.view) WB.layout.openView(opts.view)
  else WB.layout.openView(WB.mock && !restored ? 'arms' : WB.layout.state.view)

  if (opts.program) WB.actions.openProgram(opts.program)

  if (WB.mock) {
    WB.panel.activate('log')
    WB.panel.addLog({ level: 'info', source: 'ui', text: 'workbench mock mode: canned chat, algos, programs, logs' })
  }

  window.addEventListener('beforeunload', function () {
    stopped = true
    WB.layout.persist()
  })

  return {
    layout: WB.layout,
    panel: WB.panel,
    chat: WB.chat,
    actions: WB.actions,
  }
}
