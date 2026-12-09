/**
 * Workbench API: one thin client for the console HTTP API, plus a mock layer
 * for the endpoints that task B is still adding (chat, programs, logs, algos,
 * settings, inline block runs).
 *
 *   WB.api.state() / cameraFrame(stream) / arms() ...  delegate to the shared
 *   RobotUI httpApi adapter, so the embedded panel and the workbench agree.
 *
 * `?mock=1` intercepts only those newer endpoints and serves canned data; the
 * real arm, camera, logs and SSE stream keep working.
 */

WB.bus = (function () {
  var handlers = {}
  return {
    on: function (type, fn) {
      if (!handlers[type]) handlers[type] = []
      handlers[type].push(fn)
      return function () { WB.bus.off(type, fn) }
    },
    off: function (type, fn) {
      var list = handlers[type]
      if (!list) return
      var index = list.indexOf(fn)
      if (index >= 0) list.splice(index, 1)
    },
    emit: function (type, payload) {
      var list = handlers[type] ? handlers[type].slice() : []
      list.forEach(function (fn) {
        try {
          fn(payload)
        } catch (error) {
          if (typeof console !== 'undefined') console.error('workbench listener failed', error)
        }
      })
    },
  }
})()

WB.api = (function () {
  var core = null
  var eventSource = null
  var connection = 'idle'

  function ensureCore() {
    if (!core) core = RobotUI.httpApi('', { routes: 'api', timeoutMs: 20000 })
    return core
  }

  function httpError(message, status) {
    var error = new Error(message)
    error.status = status
    return error
  }

  function request(path, init, timeoutMs) {
    if (WB.mock && WB.mockApi && WB.mockApi.handles(path)) {
      return WB.mockApi.handle(path, init)
    }
    var options = Object.assign({ cache: 'no-store', credentials: 'omit' }, init || {})
    var controller = typeof AbortController === 'function' ? new AbortController() : null
    var timer = 0
    if (controller) {
      options.signal = controller.signal
      timer = setTimeout(function () { controller.abort() }, timeoutMs || 20000)
    }
    return fetch(path, options).then(function (response) {
      return response.text().then(function (text) {
        var payload = null
        try {
          payload = text ? JSON.parse(text) : null
        } catch (error) {
          payload = null
        }
        if (!response.ok) {
          var message = payload && typeof payload.error === 'string'
            ? payload.error
            : 'HTTP ' + response.status + ' ' + response.statusText
          throw httpError(message, response.status)
        }
        if (payload === null) throw httpError('响应不是 JSON / response was not JSON', response.status)
        return payload
      })
    }).finally(function () {
      if (timer) clearTimeout(timer)
    })
  }

  function requestText(path, timeoutMs) {
    if (WB.mock && WB.mockApi && WB.mockApi.handles(path)) {
      return WB.mockApi.handle(path, {}).then(function (payload) {
        return typeof payload === 'string' ? payload : (payload && payload.text) || ''
      })
    }
    var controller = typeof AbortController === 'function' ? new AbortController() : null
    var timer = 0
    var options = { cache: 'no-store', credentials: 'omit' }
    if (controller) {
      options.signal = controller.signal
      timer = setTimeout(function () { controller.abort() }, timeoutMs || 20000)
    }
    return fetch(path, options).then(function (response) {
      return response.text().then(function (text) {
        if (!response.ok) {
          throw httpError(text && text.length < 300 ? text : 'HTTP ' + response.status, response.status)
        }
        return text
      })
    }).finally(function () {
      if (timer) clearTimeout(timer)
    })
  }

  function get(path, timeoutMs) {
    return request(path, { method: 'GET' }, timeoutMs)
  }

  function post(path, body, timeoutMs) {
    return request(path, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body || {}),
    }, timeoutMs)
  }

  function upload(path, file) {
    return request(path, {
      method: 'POST',
      headers: { 'content-type': 'application/zip' },
      body: file,
    }, 120000)
  }

  function connectEvents() {
    if (eventSource) return eventSource
    if (typeof EventSource !== 'function') {
      connection = 'unsupported'
      WB.bus.emit('sse', { state: connection })
      return null
    }
    eventSource = new EventSource('/api/events')
    eventSource.onopen = function () {
      connection = 'open'
      WB.bus.emit('sse', { state: connection })
    }
    eventSource.onerror = function () {
      connection = 'error'
      WB.bus.emit('sse', { state: connection })
    }
    eventSource.onmessage = function (message) {
      var payload = null
      try {
        payload = JSON.parse(message.data)
      } catch (error) {
        return
      }
      if (!payload || typeof payload.type !== 'string') return
      WB.bus.emit(payload.type, payload)
    }
    return eventSource
  }

  return {
    request: request,
    get: get,
    post: post,
    connectEvents: connectEvents,
    connection: function () { return connection },
    // -- shared adapter (the compact panel's adapter) -------------------------
    state: function () { return ensureCore().getState() },
    cameraFrame: function (stream) { return ensureCore().cameraFrame(stream) },
    getJob: function (id) {
      if (WB.mock && WB.mockApi) return get('/api/job?id=' + encodeURIComponent(String(id)))
      return ensureCore().getJob(id)
    },
    getMotions: function () { return ensureCore().getMotions() },
    arms: function () { return ensureCore().arms() },
    selectArms: function (action, ids) { return ensureCore().selectArms(action, ids) },
    importArm: function (file) { return ensureCore().importArm(file) },
    removeArm: function (id) { return ensureCore().removeArm(id) },
    armSkill: function (id) {
      return requestText('/api/arms/' + encodeURIComponent(String(id)) + '/skill')
    },
    estop: function () { return ensureCore().estop() },
    stop: function () { return ensureCore().stop() },
    resume: function () { return ensureCore().resume() },
    config: function () { return get('/api/config') },
    blocksIndex: function () { return get('/api/blocks') },
    // -- task B endpoints -----------------------------------------------------
    algos: function () { return get('/api/algos') },
    algoDoc: function (id) {
      return requestText('/api/algos/' + encodeURIComponent(String(id)) + '/doc')
    },
    algoSelect: function (action, ids) {
      return post('/api/algos/select', { action: action, ids: Array.isArray(ids) ? ids : [] })
    },
    algoImport: function (file) { return upload('/api/algos/import', file) },
    algoRemove: function (id) {
      return post('/api/algos/' + encodeURIComponent(String(id)) + '/remove', {})
    },
    programs: function () { return get('/api/programs') },
    program: function (name) { return get('/api/programs/' + encodeURIComponent(String(name))) },
    saveProgram: function (name, payload) {
      return post('/api/programs/' + encodeURIComponent(String(name)), payload, 60000)
    },
    runBlocks: function (body, timeoutMs) { return post('/api/blocks', body, timeoutMs || 120000) },
    logs: function (limit) { return get('/api/logs?limit=' + (limit || 200)) },
    settingsChat: function () { return get('/api/settings/chat') },
    saveSettingsChat: function (body) { return post('/api/settings/chat', body) },
    chatSend: function (message, session) {
      return post('/api/chat', { message: message, session: session || undefined })
    },
    chatHistory: function (session) {
      return get('/api/chat/' + encodeURIComponent(String(session)))
    },
    chatConfirm: function (actionId, approve) {
      return post('/api/chat/confirm', { action: actionId, approve: approve })
    },
    chatStop: function (session) { return post('/api/chat/stop', { session: session }) },
    chatSeed: function () {
      if (WB.mock && WB.mockApi) return Promise.resolve(WB.mockApi.chatSeed())
      return Promise.resolve([])
    },
  }
})()

// -- canned data for the endpoints task B is adding -----------------------------

WB.mockApi = (function () {
  var PROGRAMS = {
    square: {
      version: 1,
      blocks: [
        { move: 'forward', mm: 20 },
        { move: 'left', mm: 20 },
        { move: 'back', mm: 20 },
        { move: 'right', mm: 20 },
        { turn: 'left', deg: 5 },
        { turn: 'right', deg: 5 },
      ],
    },
    'blind-distance': {
      version: 1,
      blocks: [
        { approach: { waypoint: 'pre_grasp' }, distance_mm: 3, tolerance_mm: 0.3, step_mm: 5, max_steps: 6 },
        { approach: { range: 'tof_down' }, distance_mm: 12, tolerance_mm: 0.3, step_mm: 5, max_steps: 6 },
        { goto: 'start' },
      ],
    },
    'pick-if-seen': {
      version: 1,
      blocks: [
        {
          if: { recognized: 'red_can', min_confidence: 0.8 },
          then: [
            { until: { near_object: 'red_can', mm: 30 }, do: [{ move: 'forward', mm: 5 }], max_steps: 10 },
            { move: 'down', mm: 20 },
          ],
          else: [{ turn: 'left', deg: 10 }],
        },
      ],
    },
    'turn-and-return': {
      version: 1,
      blocks: [
        {
          if: { near_waypoint: '方位演示起点', mm: 0.25 },
          then: [
            { turn: 'left', deg: 3 },
            {
              until: { near_waypoint: '方位演示起点', mm: 0.25 },
              do: [{ turn: 'right', deg: 1 }],
              max_steps: 4,
            },
            { goto: '方位演示起点' },
          ],
          else: [],
        },
      ],
    },
  }

  var USER_PROGRAMS = {
    'my-pick': {
      version: 1,
      blocks: [
        { goto: 'pick' },
        { move: 'down', mm: 20 },
        { move: 'up', mm: 20 },
      ],
    },
  }

  var ALGOS = [
    {
      id: 'yolo-parts',
      name: '零件检测 / Part detector',
      kind: 'vision',
      vendor: '示例视觉 / Example Vision',
      version: '1.2.0',
      license: 'Apache-2.0',
      summary: { zh: '检测红罐、方块等目标，输出框与置信度。', en: 'Detects cans and blocks; returns boxes and confidence.' },
      tags: ['detection', 'yolo'],
      status: 'ready',
      status_detail: '',
      enabled: true,
      source: 'builtin',
      has_icon: false,
    },
    {
      id: 'depth-segment',
      name: '深度分割 / Depth segmenter',
      kind: 'vision',
      vendor: '示例视觉 / Example Vision',
      version: '0.4.1',
      license: 'MIT',
      summary: { zh: '在深度图上分割工作台上的物料。', en: 'Segments parts on the table from the depth image.' },
      tags: ['depth', 'segmentation'],
      status: 'missing-weights',
      status_detail: 'models/depth-segment.pt',
      enabled: false,
      source: 'builtin',
      has_icon: false,
    },
    {
      id: 'act-pick',
      name: 'ACT 抓取策略 / ACT pick policy',
      kind: 'policy',
      vendor: '示例策略 / Example Policy',
      version: '2.0.0',
      license: 'BSD-3-Clause',
      summary: { zh: '从相机特征预测一小段关节轨迹。', en: 'Predicts a short joint trajectory from camera features.' },
      tags: ['imitation', 'act'],
      status: 'missing-deps',
      status_detail: 'torch, einops',
      enabled: false,
      source: 'imported',
      has_icon: false,
    },
    {
      id: 'grasp-preview',
      name: '抓取位姿预览 / Grasp pose preview',
      kind: 'policy',
      vendor: '本仓库 / This repo',
      version: '0.1.0',
      license: 'MIT',
      summary: { zh: '只给出抓取位姿和接近方向，不直接控制机械臂。', en: 'Suggests grasp poses and approach vectors only.' },
      tags: ['grasp', 'preview'],
      status: 'interface-only',
      status_detail: '',
      enabled: true,
      source: 'builtin',
      has_icon: false,
    },
    {
      id: 'rule-parser',
      name: '指令解析 / Rule parser',
      kind: 'builtin',
      vendor: '本仓库 / This repo',
      version: '1.0.0',
      license: 'MIT',
      summary: { zh: '把“向上 2 厘米”这类中文或英文指令变成动作。', en: 'Turns short Chinese or English commands into motions.' },
      tags: ['text', 'offline'],
      status: 'ready',
      status_detail: '',
      enabled: true,
      source: 'builtin',
      has_icon: false,
    },
    {
      id: 'piper-ik',
      name: 'Piper 逆解 / Piper IK',
      kind: 'builtin',
      vendor: '本仓库 / This repo',
      version: '1.0.0',
      license: 'MIT',
      summary: { zh: '六轴 Piper 的关节逆解与软限位检查。', en: 'Six-axis Piper inverse kinematics with soft-limit checks.' },
      tags: ['kinematics'],
      status: 'ready',
      status_detail: '',
      enabled: true,
      source: 'builtin',
      has_icon: false,
    },
    {
      id: 'nerro-ik',
      name: 'NERO 逆解 / NERO IK',
      kind: 'builtin',
      vendor: '本仓库 / This repo',
      version: '1.0.0',
      license: 'MIT',
      summary: { zh: '七轴 NERO 的关节逆解，含 J7 软限位提示。', en: 'Seven-axis NERO IK with a J7 soft-limit hint.' },
      tags: ['kinematics'],
      status: 'ready',
      status_detail: '',
      enabled: true,
      source: 'builtin',
      has_icon: false,
    },
  ]

  var DOCS = {
    'yolo-parts': '# 零件检测 / Part detector\n\n'
      + '检测工作台上的目标，返回每个目标的类别、框和置信度。\n\n'
      + '## 输入\n\n- RGB 画面，宽高 >= 320\n\n## 输出\n\n```json\n{"part_a": {"seen": true, "confidence": 0.96}}\n```\n\n'
      + '观测文件里的 `observed_at` 必须与采样时间一致。\n',
    'depth-segment': '# 深度分割 / Depth segmenter\n\n'
      + '在深度图上分割物料，输出每个连通区域的毫米距离。\n\n'
      + '## 状态\n\n缺少权重 `models/depth-segment.pt`，导入权重后重启控制台即可。\n',
    'act-pick': '# ACT 抓取策略 / ACT pick policy\n\n'
      + '从相机特征预测 16 步关节轨迹。\n\n## 依赖\n\n- torch\n- einops\n\n安装依赖后再勾选启用。\n',
    'grasp-preview': '# 抓取位姿预览 / Grasp pose preview\n\n'
      + '这是一个只读接口：给出候选抓取位姿与接近方向，实际运动仍由积木程序或对话确认执行。\n',
    'rule-parser': '# 指令解析 / Rule parser\n\n'
      + '离线规则解析器，支持中文与英文的短指令，例如“向上 2 厘米”“turn left 5”。\n\n'
      + '没有配置 API Key 时，Agent 对话就使用这个解析器。\n',
    'piper-ik': '# Piper 逆解 / Piper IK\n\n'
      + '六轴 Piper 的逆解、软限位与关节数量检查。\n',
    'nerro-ik': '# NERO 逆解 / NERO IK\n\n'
      + '七轴 NERO 的逆解，J7 超出软限位时会给出提示并贴边。\n',
  }

  var CHAT_SEED = [
    {
      role: 'user',
      text: '先看看机械臂状态，然后把方块向左移动 20 毫米。 / Check the arm, then move the block 20 mm to the left.',
    },
    {
      role: 'assistant',
      text: '我先读取状态，再给你一个执行前的预览。 / Let me read the state first, then preview the motion.',
    },
    {
      role: 'tool',
      call: { id: 'call-1', name: 'robot_state', args: {} },
      result: { connected: true, model: 'nero', q_deg: [50, 30, 32, 59, 0, 0, 0], backend: 'sim' },
    },
    {
      role: 'assistant',
      text: '机械臂已连接（NERO，7 轴，仿真后端）。计划：\n\n'
        + '- 向左平移 20 mm\n- 保持姿态不变\n- 执行前 7 个积木步骤全部校验\n\n'
        + 'Arm connected (NERO, 7 axes, simulated). Plan: translate left 20 mm and keep the orientation.',
    },
    {
      role: 'pending',
      action: {
        id: 'mock-action-1',
        tool: 'robot_run_blocks',
        args: { program: PROGRAMS.square, mode: 'execute' },
        preview: {
          max_block_visits: 9,
          blocks: 6,
          max_joint_deg: 4.99,
          warnings: ['J7 软限位：程序没有用到 J7 / J7 soft limit: J7 is not used'],
        },
      },
    },
  ]

  var state = {
    enabled: ALGOS.filter(function (row) { return row.enabled }).map(function (row) { return row.id }),
    imported: [],
    programs: {},
    settings: { base_url: 'https://api.deepseek.com', model: 'deepseek-chat', has_key: true, source: 'settings' },
    turn: 0,
    session: 'mock-session',
    job: null,
    jobStarted: 0,
    logs: [
      { type: 'log', ts: -42, level: 'info', source: 'broker', text: 'broker connected on 127.0.0.1:7789' },
      { type: 'log', ts: -38, level: 'info', source: 'camera', text: 'camera replay 640x480 30 fps' },
      { type: 'log', ts: -31, level: 'info', source: 'ui', text: 'workbench mounted (mock endpoints)' },
      { type: 'log', ts: -24, level: 'info', source: 'job', text: 'validate square: 9 block visits, ok' },
      { type: 'log', ts: -18, level: 'warn', source: 'camera', text: 'depth frame is older than 1 s; showing the color stream' },
      { type: 'log', ts: -11, level: 'info', source: 'chat', text: 'chat turn 1 finished (rule parser fallback)' },
      { type: 'log', ts: -4, level: 'error', source: 'job', text: 'approach cancelled: target distance changed before dispatch' },
    ],
  }

  function clone(value) {
    return JSON.parse(JSON.stringify(value))
  }

  function now() {
    return Date.now()
  }

  function delay(value, ms) {
    return new Promise(function (resolve) {
      setTimeout(function () { resolve(clone(value)) }, ms === undefined ? 90 : ms)
    })
  }

  function failure(message, status) {
    var error = new Error(message)
    error.status = status || 503
    return Promise.reject(error)
  }

  function programList() {
    var rows = Object.keys(PROGRAMS).map(function (name) {
      return { name: name, source: 'example', updated: null }
    })
    rows = rows.concat(Object.keys(USER_PROGRAMS).map(function (name) {
      return { name: name, source: 'user', updated: now() - 3600 * 1000 }
    }))
    rows = rows.concat(Object.keys(state.programs).map(function (name) {
      return { name: name, source: 'user', updated: state.programs[name].updated }
    }))
    return rows
  }

  function algoRows() {
    return ALGOS.concat(state.imported).map(function (row) {
      var copy = clone(row)
      copy.enabled = state.enabled.indexOf(copy.id) >= 0
      return copy
    })
  }

  function selectAlgos(action, ids) {
    var all = algoRows().map(function (row) { return row.id })
    var list = state.enabled.slice()
    if (action === 'all') list = all
    else if (action === 'none') list = []
    else if (action === 'invert') list = all.filter(function (id) { return list.indexOf(id) < 0 })
    else if (action === 'set') list = ids || []
    else if (action === 'enable') (ids || []).forEach(function (id) { if (list.indexOf(id) < 0) list.push(id) })
    else if (action === 'disable') list = list.filter(function (id) { return (ids || []).indexOf(id) < 0 })
    state.enabled = list.filter(function (id) { return all.indexOf(id) >= 0 })
    return { ok: true, algos: algoRows(), enabled: state.enabled.slice() }
  }

  function chatMessages() {
    return CHAT_SEED.map(function (item) { return clone(item) })
  }

  function emitLater(events, step) {
    var index = 0
    function next() {
      if (index >= events.length) return
      var item = events[index]
      index += 1
      var payload = item.payload || {}
      if (payload.type === undefined) payload = Object.assign({ type: item.type }, payload)
      WB.bus.emit(item.type, payload)
      if (index < events.length) setTimeout(next, step || 260)
    }
    next()
  }

  function chatTurn(text) {
    var turn = ++state.turn
    var session = state.session
    var pending = {
      id: 'mock-action-' + turn,
      tool: /stop|急停/i.test(text) ? 'robot_stop' : 'robot_run_blocks',
      args: { program: PROGRAMS.square, mode: 'execute' },
      preview: {
        max_block_visits: 9,
        blocks: 6,
        max_joint_deg: 4.99,
        warnings: ['J7 软限位：程序没有用到 J7 / J7 soft limit: J7 is not used'],
      },
    }
    var events = [
      { type: 'chat_delta', payload: { session: session, turn: turn, text: '明白，我先把动作整理成积木程序。 / Understood, building a block program first.' } },
      { type: 'chat_tool', payload: { session: session, turn: turn, call: { id: 'call-' + turn, name: 'robot_state', args: {} }, result: { connected: true, model: 'nero', backend: 'sim' } } },
      { type: 'chat_delta', payload: { session: session, turn: turn, text: '\n\n这是执行前的预览，确认后才会运动。 / Here is the preview; the arm only moves after you confirm.' } },
      { type: 'chat_pending', payload: { session: session, turn: turn, action: pending } },
      { type: 'chat_done', payload: { session: session, turn: turn } },
    ]
    setTimeout(function () { emitLater(events, 240) }, 260)
    return { session: session, turn: turn }
  }

  function ref(ts) {
    return ts < 0 ? now() / 1000 + ts : ts
  }

  function jobProgress() {
    if (!state.job) return { job: null }
    var elapsed = now() - state.job.started
    var steps = Math.min(6, Math.floor(elapsed / 350))
    return {
      job: {
        id: state.job.id,
        kind: 'blocks',
        label: state.job.label,
        running: steps < 6,
        started: state.job.started / 1000,
        step: steps,
        steps: 6,
        result: steps >= 6 ? { mode: 'execute', ok: true, events: [] } : undefined,
      },
    }
  }

  function startJob(label) {
    var id = Math.floor(now() % 100000)
    state.job = { id: id, label: label || 'square', started: now() }
    WB.bus.emit('job_start', { type: 'job_start', job: id, kind: 'blocks', label: 'blocks ' + (label || 'square') })
    for (var step = 1; step <= 6; step += 1) {
      (function (n) {
        setTimeout(function () {
          WB.bus.emit('job_event', {
            type: 'job_event', job: id, kind: 'blocks',
            event: { verified: { move: 'forward', mm: 20 }, step: n, steps: 6 },
          })
          if (n === 6) {
            WB.bus.emit('job_done', {
              type: 'job_done', job: id, kind: 'blocks', label: 'blocks ' + (label || 'square'),
              result: { mode: 'execute', ok: true, events: [] },
            })
          }
        }, n * 380)
      })(step)
    }
    return { job: id, label: label || 'square', mock: true }
  }

  function handles(path) {
    var url = String(path).split('?')[0]
    return url.indexOf('/api/algos') === 0
      || url.indexOf('/api/programs') === 0
      || url === '/api/blocks'
      || url === '/api/job'
      || url === '/api/logs'
      || url.indexOf('/api/settings/chat') === 0
      || url.indexOf('/api/chat') === 0
  }

  function handle(path, init) {
    var url = String(path)
    var route = url.split('?')[0]
    var method = (init && init.method) || 'GET'
    var body = {}
    if (init && typeof init.body === 'string') {
      try { body = JSON.parse(init.body) } catch (error) { body = {} }
    } else if (init && init.body instanceof Blob) {
      body = { file: init.body }
    }

    if (route === '/api/algos' && method === 'GET') {
      return delay({ algos: algoRows(), enabled: state.enabled.slice() })
    }
    if (route === '/api/algos/select') {
      return delay(selectAlgos(String(body.action || 'set'), body.ids))
    }
    if (route === '/api/algos/import') {
      var row = {
        id: 'imported-policy',
        name: '导入策略 / Imported policy',
        kind: 'policy',
        vendor: '导入 / Imported',
        version: '0.1.0',
        license: 'MIT',
        summary: { zh: '刚导入的示例算法包。', en: 'A freshly imported example package.' },
        tags: ['imported'],
        status: 'interface-only',
        status_detail: '',
        enabled: false,
        source: 'imported',
        has_icon: false,
      }
      state.imported = state.imported.filter(function (item) { return item.id !== row.id }).concat([row])
      return delay({ ok: true, algos: algoRows(), enabled: state.enabled.slice() })
    }
    var docMatch = /^\/api\/algos\/([^/]+)\/doc$/.exec(route)
    if (docMatch) {
      var docId = decodeURIComponent(docMatch[1])
      var doc = DOCS[docId]
      if (!doc) return failure('unknown algo ' + docId, 404)
      return delay({ text: doc }, 120)
    }
    var iconMatch = /^\/api\/algos\/([^/]+)\/icon$/.exec(route)
    if (iconMatch) return failure('no icon', 404)
    if (route === '/api/algos' && method === 'POST') return failure('method not allowed', 405)
    var removeMatch = /^\/api\/algos\/([^/]+)\/remove$/.exec(route)
    if (removeMatch) {
      var removeId = decodeURIComponent(removeMatch[1])
      state.imported = state.imported.filter(function (item) { return item.id !== removeId })
      state.enabled = state.enabled.filter(function (id) { return id !== removeId })
      return delay({ ok: true, algos: algoRows(), enabled: state.enabled.slice() })
    }

    if (route === '/api/programs' && method === 'GET') {
      return delay({ programs: programList() })
    }
    var programMatch = /^\/api\/programs\/([^/]+)$/.exec(route)
    if (programMatch) {
      var name = decodeURIComponent(programMatch[1])
      if (method === 'GET') {
        if (PROGRAMS[name]) return delay({ name: name, source: 'example', program: PROGRAMS[name], workspace: null })
        if (USER_PROGRAMS[name]) return delay({ name: name, source: 'user', program: USER_PROGRAMS[name], workspace: null })
        if (state.programs[name]) {
          return delay({
            name: name,
            source: 'user',
            program: state.programs[name].program,
            workspace: state.programs[name].workspace || null,
          })
        }
        return failure('unknown program ' + name, 404)
      }
      state.programs[name] = { program: body.program || { version: 1, blocks: [] }, workspace: body.workspace || null, updated: now() }
      return delay({ ok: true, name: name, source: 'user', updated: now() })
    }

    if (route === '/api/blocks' && method === 'GET') {
      return delay({
        programs: [
          { name: 'square', has_scene: true },
          { name: 'blind-distance', has_scene: true },
          { name: 'pick-if-seen', has_scene: false },
          { name: 'turn-and-return', has_scene: false },
        ],
      })
    }
    if (route === '/api/blocks' && method === 'POST') {
      var mode = String(body.mode || 'validate')
      if (mode === 'validate') {
        var count = Array.isArray(body.program && body.program.blocks) ? body.program.blocks.length : 0
        if (!body.program || body.program.version !== 1) {
          return failure('expected program version 1', 400)
        }
        return delay({ mode: 'validate', valid: true, max_block_visits: Math.max(1, count * 2 - 2) })
      }
      if (mode === 'simulate') {
        if (!body.scene && !body.scene_name && !body.name) {
          return failure('simulate needs a scene', 400)
        }
        return delay({
          mode: 'simulate',
          ok: true,
          events: [
            { start: { move: 'forward', mm: 20 } },
            { verified: { move: 'forward', mm: 20 } },
            { simulated_final_deg: [50, 30, 32, 59, 0, 0, 0] },
          ],
          final_deg: [50, 30, 32, 59, 0, 0, 0],
          play_time_s: 2.4,
          scene: body.scene_name || body.name || 'inline',
        }, 380)
      }
      return delay(startJob(body.name || 'scratch'), 200)
    }
    if (route === '/api/job') return delay(jobProgress(), 50)

    if (route === '/api/logs') {
      return delay({
        logs: state.logs.map(function (item) {
          return { type: 'log', ts: ref(item.ts), level: item.level, source: item.source, text: item.text }
        }),
      })
    }

    if (route === '/api/settings/chat' && method === 'GET') {
      return delay(state.settings)
    }
    if (route === '/api/settings/chat' && method === 'POST') {
      if (typeof body.base_url === 'string' && body.base_url) state.settings.base_url = body.base_url
      if (typeof body.model === 'string' && body.model) state.settings.model = body.model
      if (typeof body.api_key === 'string' && body.api_key) {
        state.settings.has_key = true
        state.settings.source = 'settings'
      }
      return delay({ ok: true, has_key: state.settings.has_key, source: state.settings.source, model: state.settings.model, base_url: state.settings.base_url })
    }

    if (route === '/api/chat' && method === 'POST') {
      return delay(chatTurn(String(body.message || '')))
    }
    if (route === '/api/chat/confirm') {
      var approved = body.approve === true
      var session = state.session
      var turn = ++state.turn
      if (!approved) {
        emitLater([
          { type: 'chat_delta', payload: { session: session, turn: turn, text: '好的，已取消，没有下发运动。 / Declined — nothing was sent to the arm.' } },
          { type: 'chat_done', payload: { session: session, turn: turn } },
        ], 200)
        return delay({ ok: true, approve: false })
      }
      var job = startJob('square')
      emitLater([
        { type: 'chat_delta', payload: { session: session, turn: turn, text: '开始执行，进度在下方输出面板。 / Running now; progress is in the Output panel.' } },
        { type: 'chat_done', payload: { session: session, turn: turn } },
      ], 200)
      return delay({ ok: true, approve: true, job: job.job })
    }
    if (route === '/api/chat/stop') {
      emitLater([{ type: 'chat_done', payload: { session: state.session, turn: state.turn } }], 120)
      return delay({ ok: true })
    }
    var chatHistory = /^\/api\/chat\/([^/]+)$/.exec(route)
    if (chatHistory) {
      return delay({ session: decodeURIComponent(chatHistory[1]), messages: chatMessages() })
    }

    return failure('mock endpoint not implemented: ' + route, 404)
  }

  return {
    handles: handles,
    handle: handle,
    chatSeed: chatMessages,
    programList: programList,
  }
})()
