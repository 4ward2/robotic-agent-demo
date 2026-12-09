/**
 * Side bar views: Arms, Algorithms, Programs, Settings.
 * All four share the extension-row / toolbar idioms and read the same API
 * adapters as the embedded compact panel.
 */

WB.views = (function () {
  var el = WB.util.el

  function iconButton(name, title, handler) {
    var button = el('button', 'wb-icon-btn')
    button.type = 'button'
    button.title = title
    button.setAttribute('aria-label', title)
    button.appendChild(WB.util.icon(name))
    if (handler) button.addEventListener('click', handler)
    return button
  }

  function makeView(id, title) {
    var element = el('div', 'wb-view')
    element.setAttribute('data-view', id)
    var view = {
      id: id,
      title: title,
      element: element,
      refresh: null,
      onShow: null,
    }
    return view
  }

  function iconBox(kind, url, letter) {
    var box = el('span', 'wb-ext-icon')
    if (url) {
      var img = document.createElement('img')
      img.src = url
      img.alt = ''
      img.loading = 'lazy'
      img.addEventListener('error', function () {
        WB.util.clear(box)
        box.appendChild(WB.util.icon(kind, 22))
      })
      box.appendChild(img)
    } else if (letter) {
      box.textContent = letter
      box.style.fontWeight = '600'
      box.style.fontSize = '13px'
    } else {
      box.appendChild(WB.util.icon(kind, 22))
    }
    return box
  }

  function checkbox(label, checked, onChange) {
    var wrap = el('label', 'wb-check')
    var input = document.createElement('input')
    input.type = 'checkbox'
    input.checked = Boolean(checked)
    input.setAttribute('aria-label', label)
    input.addEventListener('change', onChange)
    wrap.appendChild(input)
    return { element: wrap, input: input }
  }

  function emptyState(title, hint) {
    var wrap = el('div', 'wb-empty')
    wrap.appendChild(WB.util.icon('info', 32))
    wrap.appendChild(el('div', 'wb-empty-title', title))
    if (hint) wrap.appendChild(el('div', 'wb-empty-hint', hint))
    return wrap
  }

  function errorNote(message) {
    return el('div', 'wb-note', message)
  }

  // -- arms ------------------------------------------------------------------
  function armsView() {
    var view = makeView('arms', '机械臂 / Arms')
    var state = { arms: [], loading: false, query: '', error: '', ready: false }

    var toolbar = el('div', 'wb-toolbar wb-toolbar-wrap')
    var search = el('div', 'wb-search')
    var searchIcon = el('span', 'wb-search-icon')
    searchIcon.appendChild(WB.util.icon('search'))
    var filter = document.createElement('input')
    filter.type = 'search'
    filter.className = 'wb-input wb-input-search'
    filter.placeholder = '筛选机械臂 / Filter arms'
    filter.setAttribute('aria-label', '筛选机械臂 / Filter arms')
    search.appendChild(searchIcon)
    search.appendChild(filter)
    toolbar.appendChild(search)

    var fileInput = document.createElement('input')
    fileInput.type = 'file'
    fileInput.accept = '.zip,application/zip'
    fileInput.hidden = true

    var importBtn = iconButton('upload', '导入 / Import', function () { fileInput.click() })
    var allBtn = iconButton('all', '全选 / Select all', function () { select('all') })
    var noneBtn = iconButton('none', '取消选择 / Deselect all', function () { select('none') })
    var invertBtn = iconButton('invert', '反选 / Invert', function () { select('invert') })
    toolbar.appendChild(importBtn)
    toolbar.appendChild(allBtn)
    toolbar.appendChild(noneBtn)
    toolbar.appendChild(invertBtn)
    toolbar.appendChild(fileInput)
    view.element.appendChild(toolbar)

    var listWrap = el('div')
    listWrap.style.overflow = 'auto'
    listWrap.style.flex = '1'
    listWrap.style.minHeight = '0'
    view.element.appendChild(listWrap)

    function setBusy(next) {
      state.loading = next
      ;[importBtn, allBtn, noneBtn, invertBtn].forEach(function (button) { button.disabled = next })
    }

    function apply(payload) {
      if (!payload) return
      if (Array.isArray(payload.arms)) state.arms = payload.arms
      render()
    }

    function select(action, ids) {
      setBusy(true)
      WB.api.selectArms(action, ids).then(function (payload) {
        state.error = ''
        apply(payload)
      }).catch(function (error) {
        state.error = String(error && error.message || error)
        render()
      }).then(function () { setBusy(false) })
    }

    function toggle(arm) {
      var ids = state.arms.filter(function (row) { return row.enabled })
        .map(function (row) { return row.id })
      var index = ids.indexOf(arm.id)
      if (index >= 0) ids.splice(index, 1)
      else ids.push(arm.id)
      select('set', ids)
    }

    function render() {
      WB.util.clear(listWrap)
      if (state.error) listWrap.appendChild(errorNote('无法读取机械臂 / Could not load arms: ' + state.error))
      var query = state.query.trim().toLowerCase()
      var arms = state.arms.filter(function (arm) {
        if (!query) return true
        return [arm.id, arm.name, arm.vendor, arm.vendor_zh]
          .concat(arm.summary ? [arm.summary.zh, arm.summary.en] : [])
          .join(' ').toLowerCase().indexOf(query) >= 0
      })
      WB.layout.state.el.sideCount.textContent = state.arms.length
        ? state.arms.filter(function (arm) { return arm.enabled }).length + ' / ' + state.arms.length
        : ''
      if (!arms.length) {
        listWrap.appendChild(emptyState(
          state.arms.length ? '没有匹配的机械臂 / No matching arms' : '没有机械臂技能 / No arm skills',
          state.arms.length ? null : '导入一个 .zip 技能包，或在示例目录里添加。 / Import a .zip package or add one under examples/arms.'))
        return
      }
      arms.forEach(function (arm) {
        var row = el('div', 'wb-ext')
        row.tabIndex = 0
        row.setAttribute('role', 'button')
        row.setAttribute('aria-label', arm.name + ' — 打开技能说明 / open the skill document')
        row.appendChild(iconBox('arms', arm.icon_url))
        var main = el('span', 'wb-ext-main')

        var box = checkbox(arm.name, arm.enabled, function () { toggle(arm) })
        var head = el('div', 'wb-ext-head')
        head.appendChild(el('span', 'wb-ext-name', arm.name))
        head.appendChild(box.element)
        main.appendChild(head)

        var summary = WB.util.localeText(arm.summary) || ''
        main.appendChild(el('div', 'wb-ext-summary', summary || ''))

        var foot = el('div', 'wb-ext-foot')
        var vendor = [arm.vendor_zh || arm.vendor,
          arm.dof_label ? (arm.dof_label.zh || arm.dof_label.en) : '']
          .filter(Boolean).join(' · ')
        foot.appendChild(el('span', 'wb-ext-meta', vendor))
        if (arm.source === 'imported') {
          var imported = el('span', 'wb-badge', '导入 / Imported')
          imported.setAttribute('data-tone', 'muted')
          foot.appendChild(imported)
        } else {
          var armBadge = el('span', 'wb-badge', arm.enabled ? '已启用 / Enabled' : '未启用 / Disabled')
          armBadge.setAttribute('data-tone', arm.enabled ? 'ok' : 'muted')
          foot.appendChild(armBadge)
        }
        main.appendChild(foot)
        row.appendChild(main)

        row.addEventListener('click', function (event) {
          if (event.target === box.input || box.element.contains(event.target)) return
          WB.actions.openArmDoc(arm)
        })
        row.addEventListener('keydown', function (event) {
          if (event.key === ' ' || event.key === 'Spacebar') {
            event.preventDefault()
            toggle(arm)
          } else if (event.key === 'Enter') {
            event.preventDefault()
            WB.actions.openArmDoc(arm)
          }
        })
        listWrap.appendChild(row)
      })
    }

    filter.addEventListener('input', function () {
      state.query = filter.value || ''
      render()
    })
    fileInput.addEventListener('change', function () {
      var file = fileInput.files && fileInput.files[0]
      fileInput.value = ''
      if (!file) return
      setBusy(true)
      WB.api.importArm(file).then(function (payload) {
        state.error = ''
        apply(payload)
        WB.panel.output('import', {
          status: 'ok',
          title: '导入机械臂技能 / Arm skill imported',
          facts: [{ label: '文件 / File', value: file.name }],
        })
      }).catch(function (error) {
        state.error = String(error && error.message || error)
        render()
        WB.panel.output('import', { status: 'error', title: '导入失败 / Import failed', error: state.error })
      }).then(function () { setBusy(false) })
    })

    view.onShow = function () {
      if (state.ready) {
        render()
        return
      }
      state.ready = true
      setBusy(true)
      WB.api.arms().then(function (payload) {
        state.error = ''
        apply(payload)
      }).catch(function (error) {
        state.error = String(error && error.message || error)
        render()
      }).then(function () { setBusy(false) })
    }
    view.refresh = view.onShow
    WB.layout.registerView(view)
    return view
  }

  // -- algorithms ------------------------------------------------------------
  var ALGO_GROUPS = [
    { kind: 'vision', title: '视觉模型 / Vision' },
    { kind: 'policy', title: '控制策略 / Policies' },
    { kind: 'builtin', title: '内置算法 / Built-in' },
  ]

  var ALGO_STATUS = {
    ready: { text: '就绪 / Ready', tone: 'ok' },
    'missing-weights': { text: '缺权重 / Missing weights', tone: 'warn' },
    'missing-deps': { text: '缺依赖 / Missing deps', tone: 'warn' },
    'interface-only': { text: '仅接口 / Interface only', tone: 'muted' },
    error: { text: '出错 / Error', tone: 'error' },
  }

  function algoView() {
    var view = makeView('algos', '模型算法 / Algorithms')
    var state = { algos: [], loading: false, query: '', error: '', status: 0, ready: false }

    var toolbar = el('div', 'wb-toolbar wb-toolbar-wrap')
    var search = el('div', 'wb-search')
    var searchIcon = el('span', 'wb-search-icon')
    searchIcon.appendChild(WB.util.icon('search'))
    var filter = document.createElement('input')
    filter.type = 'search'
    filter.className = 'wb-input wb-input-search'
    filter.placeholder = '筛选算法 / Filter algorithms'
    filter.setAttribute('aria-label', '筛选算法 / Filter algorithms')
    search.appendChild(searchIcon)
    search.appendChild(filter)
    toolbar.appendChild(search)

    var fileInput = document.createElement('input')
    fileInput.type = 'file'
    fileInput.accept = '.zip,application/zip'
    fileInput.hidden = true
    var importBtn = iconButton('upload', '导入 / Import', function () { fileInput.click() })
    var allBtn = iconButton('all', '全选 / Select all', function () { select('all') })
    var noneBtn = iconButton('none', '取消选择 / Deselect all', function () { select('none') })
    var invertBtn = iconButton('invert', '反选 / Invert', function () { select('invert') })
    toolbar.appendChild(importBtn)
    toolbar.appendChild(allBtn)
    toolbar.appendChild(noneBtn)
    toolbar.appendChild(invertBtn)
    toolbar.appendChild(fileInput)
    view.element.appendChild(toolbar)

    var listWrap = el('div')
    listWrap.style.overflow = 'auto'
    listWrap.style.flex = '1'
    listWrap.style.minHeight = '0'
    view.element.appendChild(listWrap)

    function setBusy(next) {
      state.loading = next
      ;[importBtn, allBtn, noneBtn, invertBtn].forEach(function (button) { button.disabled = next })
    }

    function apply(payload) {
      if (!payload) return
      if (Array.isArray(payload.algos)) {
        var enabled = Array.isArray(payload.enabled) ? payload.enabled : null
        state.algos = payload.algos.map(function (row) {
          if (enabled && enabled.indexOf(row.id) >= 0) row.enabled = true
          else if (enabled) row.enabled = false
          return row
        })
      }
      render()
    }

    function select(action, ids) {
      setBusy(true)
      WB.api.algoSelect(action, ids).then(function (payload) {
        state.error = ''
        apply(payload)
      }).catch(function (error) {
        state.error = errorMessage(error)
        render()
      }).then(function () { setBusy(false) })
    }

    function errorMessage(error) {
      var status = error && error.status
      if (status === 404) {
        return '控制台还没有 /api/algos 接口 / The console does not serve /api/algos yet. 用 ?mock=1 预览数据，或等后端任务合入。 / Add ?mock=1 for canned data, or wait for the backend task.'
      }
      return String(error && error.message || error)
    }

    function toggle(row) {
      setBusy(true)
      WB.api.algoSelect(row.enabled ? 'disable' : 'enable', [row.id]).then(function (payload) {
        state.error = ''
        apply(payload)
      }).catch(function (error) {
        state.error = errorMessage(error)
        render()
      }).then(function () { setBusy(false) })
    }

    function render() {
      WB.util.clear(listWrap)
      if (state.error) listWrap.appendChild(errorNote(state.error))
      var query = state.query.trim().toLowerCase()
      var visible = state.algos.filter(function (row) {
        if (!query) return true
        var summary = row.summary || {}
        return [row.id, row.name, row.vendor, row.version]
          .concat([summary.zh, summary.en])
          .concat(Array.isArray(row.tags) ? row.tags : [])
          .join(' ').toLowerCase().indexOf(query) >= 0
      })
      WB.layout.state.el.sideCount.textContent = state.algos.length
        ? state.algos.filter(function (row) { return row.enabled }).length + ' / ' + state.algos.length
        : ''
      if (!visible.length) {
        if (state.algos.length) {
          listWrap.appendChild(emptyState('没有匹配的算法 / No matching algorithms'))
        } else if (!state.error) {
          if (state.loading && !state.ready) {
            listWrap.appendChild(emptyState('加载中… / Loading…'))
          } else {
            listWrap.appendChild(emptyState('没有算法 / No algorithms',
              '算法包放在 examples/algos/<id>/ 下。/ Algorithm packages live under examples/algos/<id>/.'))
          }
        }
        return
      }
      ALGO_GROUPS.forEach(function (group) {
        var rows = visible.filter(function (row) { return (row.kind || 'builtin') === group.kind })
        if (!rows.length) return
        var label = el('div', 'wb-section-label')
        label.appendChild(document.createTextNode(group.title))
        var count = el('span', 'wb-count', String(rows.length))
        label.appendChild(count)
        listWrap.appendChild(label)
        rows.forEach(function (row) {
          listWrap.appendChild(algoRow(row, toggle))
        })
      })
      var other = visible.filter(function (row) {
        return ALGO_GROUPS.every(function (group) { return group.kind !== (row.kind || 'builtin') })
      })
      if (other.length) {
        var label = el('div', 'wb-section-label', '其他 / Other')
        listWrap.appendChild(label)
        other.forEach(function (row) { listWrap.appendChild(algoRow(row, toggle)) })
      }
    }

    function algoRow(row, onToggle) {
      var node = el('div', 'wb-ext')
      node.tabIndex = 0
      node.setAttribute('role', 'button')
      node.setAttribute('aria-label', row.name + ' — 打开说明 / open the document')
      var iconUrl = row.has_icon
        ? '/api/algos/' + encodeURIComponent(row.id) + '/icon'
        : null
      node.appendChild(iconBox(row.kind === 'vision' ? 'camera' : row.kind === 'policy' ? 'bot' : 'cube', iconUrl,
        (row.name || '?').trim().charAt(0)))
      var main = el('span', 'wb-ext-main')

      var box = checkbox(row.name || row.id, row.enabled, function () { onToggle(row) })
      var head = el('div', 'wb-ext-head')
      head.appendChild(el('span', 'wb-ext-name', row.name || row.id))
      head.appendChild(box.element)
      main.appendChild(head)

      var summary = WB.util.localeText(row.summary) || ''
      main.appendChild(el('div', 'wb-ext-summary', summary || ''))

      var foot = el('div', 'wb-ext-foot')
      var vendor = [row.vendor, row.version ? 'v' + row.version : ''].filter(Boolean).join(' · ')
      foot.appendChild(el('span', 'wb-ext-meta', vendor))
      var info = ALGO_STATUS[row.status] || { text: '未知 / Unknown', tone: 'muted' }
      var badge = el('span', 'wb-badge', info.text)
      badge.setAttribute('data-tone', info.tone)
      badge.title = row.status_detail ? String(row.status_detail) : info.text
      foot.appendChild(badge)
      main.appendChild(foot)
      node.appendChild(main)

      node.addEventListener('click', function (event) {
        if (event.target === box.input || box.element.contains(event.target)) return
        WB.actions.openAlgoDoc(row)
      })
      node.addEventListener('keydown', function (event) {
        if (event.key === ' ' || event.key === 'Spacebar') {
          event.preventDefault()
          onToggle(row)
        } else if (event.key === 'Enter') {
          event.preventDefault()
          WB.actions.openAlgoDoc(row)
        }
      })
      return node
    }

    filter.addEventListener('input', function () {
      state.query = filter.value || ''
      render()
    })
    fileInput.addEventListener('change', function () {
      var file = fileInput.files && fileInput.files[0]
      fileInput.value = ''
      if (!file) return
      setBusy(true)
      WB.api.algoImport(file).then(function (payload) {
        state.error = ''
        apply(payload)
        WB.panel.output('import', {
          status: 'ok',
          title: '导入算法包 / Algorithm package imported',
          facts: [{ label: '文件 / File', value: file.name }],
        })
      }).catch(function (error) {
        state.error = errorMessage(error)
        render()
        WB.panel.output('import', { status: 'error', title: '导入失败 / Import failed', error: state.error })
      }).then(function () { setBusy(false) })
    })

    view.onShow = function () {
      if (state.ready) {
        render()
        return
      }
      if (state.loading) return
      setBusy(true)
      WB.api.algos().then(function (payload) {
        state.error = ''
        state.ready = true
        apply(payload)
      }).catch(function (error) {
        state.error = errorMessage(error)
        state.ready = true
        render()
      }).then(function () { setBusy(false) })
    }
    view.refresh = view.onShow
    WB.layout.registerView(view)
    return view
  }

  // -- programs --------------------------------------------------------------
  function programsView() {
    var view = makeView('programs', '程序 / Programs')
    var state = { programs: [], error: '', ready: false }

    var toolbar = el('div', 'wb-toolbar')
    var newButton = el('button', 'wb-btn')
    newButton.type = 'button'
    newButton.appendChild(WB.util.icon('plus', 16))
    newButton.appendChild(document.createTextNode('新建程序 / New program'))
    newButton.addEventListener('click', function () { WB.actions.newProgram() })
    toolbar.appendChild(newButton)
    var refresh = iconButton('refresh', '重新读取 / Reload', function () { view.refresh() })
    toolbar.appendChild(refresh)
    view.element.appendChild(toolbar)

    var listWrap = el('div')
    listWrap.style.overflow = 'auto'
    listWrap.style.flex = '1'
    listWrap.style.minHeight = '0'
    view.element.appendChild(listWrap)

    function errorMessage(error) {
      if (error && error.status === 404) {
        return '控制台还没有 /api/programs 接口 / The console does not serve /api/programs yet. 用 ?mock=1 预览数据。 / Add ?mock=1 for canned data.'
      }
      return String(error && error.message || error)
    }

    function render() {
      WB.util.clear(listWrap)
      if (state.error) listWrap.appendChild(errorNote(state.error))
      WB.layout.state.el.sideCount.textContent = state.programs.length ? String(state.programs.length) : ''
      if (!state.programs.length) {
        if (!state.error) {
          listWrap.appendChild(emptyState('没有程序 / No programs',
            '新建一个积木程序，或把 JSON 放到 examples/blocks/ 下。 / Create a block program or drop JSON into examples/blocks/.'))
        }
        return
      }
      ;[
        { source: 'example', title: '示例 / Examples' },
        { source: 'user', title: '我的 / Mine' },
      ].forEach(function (group) {
        var rows = state.programs.filter(function (row) { return (row.source || 'user') === group.source })
        if (!rows.length) return
        listWrap.appendChild(el('div', 'wb-section-label', group.title))
        rows.forEach(function (row) {
          var node = el('div', 'wb-row')
          node.tabIndex = 0
          node.setAttribute('role', 'button')
          node.style.minHeight = '26px'
          var glyph = el('span')
          glyph.style.display = 'inline-flex'
          glyph.appendChild(WB.util.icon('file', 15))
          node.appendChild(glyph)
          var main = el('span', 'wb-row-main')
          main.appendChild(el('span', 'wb-row-title', row.name))
          var meta = group.source === 'example' ? '示例 / Example' : '我的 / Mine'
          if (row.updated) meta += ' · ' + WB.util.date(row.updated)
          main.appendChild(el('span', 'wb-row-sub', meta))
          node.appendChild(main)
          node.addEventListener('click', function () { WB.actions.openProgram(row.name) })
          node.addEventListener('keydown', function (event) {
            if (event.key === 'Enter') {
              event.preventDefault()
              WB.actions.openProgram(row.name)
            }
          })
          listWrap.appendChild(node)
        })
      })
    }

    view.onShow = function () {
      state.ready = true
      WB.api.programs().then(function (payload) {
        state.error = ''
        state.programs = payload && Array.isArray(payload.programs) ? payload.programs : []
        render()
      }).catch(function (error) {
        state.error = errorMessage(error)
        state.programs = []
        render()
      })
    }
    view.refresh = view.onShow
    WB.layout.registerView(view)
    return view
  }

  // -- settings --------------------------------------------------------------
  function settingsView() {
    var view = makeView('settings', '设置 / Settings')
    var body = el('div')
    body.style.overflow = 'auto'
    body.style.flex = '1'
    body.style.minHeight = '0'
    body.style.paddingBottom = '24px'
    view.element.appendChild(body)

    body.appendChild(el('div', 'wb-section-label', 'Agent 对话 / Chat'))

    var chatForm = el('form')
    chatForm.style.display = 'flex'
    chatForm.style.flexDirection = 'column'
    chatForm.style.gap = '10px'
    body.appendChild(chatForm)

    function field(label, input, hint) {
      var wrap = el('label', 'wb-field')
      wrap.appendChild(el('span', 'wb-field-label', label))
      wrap.appendChild(input)
      if (hint) wrap.appendChild(el('span', 'wb-faint', hint))
      chatForm.appendChild(wrap)
      return input
    }

    var baseUrl = document.createElement('input')
    baseUrl.className = 'wb-input'
    baseUrl.type = 'url'
    baseUrl.placeholder = 'https://api.deepseek.com'
    baseUrl.autocomplete = 'off'
    field('Base URL', baseUrl, 'OpenAI 兼容地址 / OpenAI-compatible endpoint')

    var model = document.createElement('input')
    model.className = 'wb-input'
    model.placeholder = 'deepseek-chat'
    model.autocomplete = 'off'
    field('模型 / Model', model)

    var apiKey = document.createElement('input')
    apiKey.className = 'wb-input'
    apiKey.type = 'password'
    apiKey.placeholder = '•••••••• (不显示已保存的 Key / saved keys are never shown)'
    apiKey.autocomplete = 'new-password'
    field('API Key', apiKey, '留空则保持不变；环境变量 DEEPSEEK_API_KEY 优先。 / Leave blank to keep it; the environment variable wins.')

    var submit = el('button', 'wb-btn wb-btn-primary', '保存 / Save')
    submit.type = 'submit'
    var submitRow = el('div', 'wb-toolbar')
    submitRow.appendChild(submit)
    chatForm.appendChild(submitRow)

    var chatStatus = el('div', 'wb-note')
    chatStatus.hidden = true
    body.appendChild(chatStatus)

    function showChatStatus(settings, source) {
      chatStatus.hidden = false
      var hasKey = settings && settings.has_key
      var src = settings && settings.source
      chatStatus.setAttribute('data-tone', hasKey ? 'ok' : 'warn')
      chatStatus.textContent = (hasKey
        ? '已配置 Key（来源：' + (src === 'env' ? '环境变量 / environment' : '设置 / settings') + '）'
        : '没有 API Key：对话会退回到规则解析器 / No API key: chat falls back to the rule parser.')
        + (source ? ' · ' + source : '')
    }

    chatForm.addEventListener('submit', function (event) {
      event.preventDefault()
      submit.disabled = true
      var payload = { base_url: baseUrl.value.trim(), model: model.value.trim() }
      if (apiKey.value) payload.api_key = apiKey.value
      apiKey.value = ''
      WB.api.saveSettingsChat(payload).then(function (result) {
        showChatStatus(result, '已保存 / Saved')
        WB.bus.emit('settings', result)
        WB.panel.output('settings', { status: 'ok', title: '对话设置已保存 / Chat settings saved',
          facts: [{ label: '模型 / Model', value: result.model || model.value || '—' },
            { label: 'Key', value: result.has_key ? '已配置 / configured' : '未配置 / missing' }] })
      }).catch(function (error) {
        var note = error && error.status === 404
          ? '设置接口还没有就绪 / The settings endpoint is not available yet. 用 ?mock=1 预览。 / Add ?mock=1 for canned data.'
          : String(error && error.message || error)
        showChatStatus(null, note)
        WB.panel.output('settings', { status: 'error', title: '保存失败 / Save failed', error: note })
      }).then(function () { submit.disabled = false })
    })

    body.appendChild(el('div', 'wb-section-label', '外观 / Appearance'))
    var themeRow = el('div', 'wb-toolbar')
    var seg = el('span', 'wb-seg')
    ;[
      { id: 'auto', label: '跟随系统 / Auto' },
      { id: 'dark', label: '深色 / Dark' },
      { id: 'light', label: '浅色 / Light' },
    ].forEach(function (option) {
      var button = el('button', null, option.label)
      button.type = 'button'
      button.setAttribute('data-theme-mode', option.id)
      button.addEventListener('click', function () {
        WB.layout.setThemeMode(option.id)
        syncThemeButtons()
      })
      seg.appendChild(button)
    })
    themeRow.appendChild(seg)
    body.appendChild(themeRow)

    function syncThemeButtons() {
      var mode = WB.layout.themeMode()
      Array.prototype.forEach.call(seg.children, function (button) {
        button.setAttribute('aria-pressed', String(button.getAttribute('data-theme-mode') === mode))
      })
    }
    syncThemeButtons()
    WB.bus.on('theme', syncThemeButtons)

    body.appendChild(el('div', 'wb-section-label', '本机服务 / Local services'))
    var links = el('div')
    links.style.padding = '0 16px'
    links.style.display = 'flex'
    links.style.flexDirection = 'column'
    links.style.gap = '4px'
    body.appendChild(links)

    function linkRow(label, href) {
      var row = el('div', 'wb-row')
      row.appendChild(WB.util.icon('link', 14))
      var link = document.createElement('a')
      link.href = href
      link.target = '_blank'
      link.rel = 'noopener noreferrer'
      link.textContent = label
      link.style.textDecoration = 'none'
      row.appendChild(link)
      links.appendChild(row)
    }

    function loadConfig() {
      WB.api.config().then(function (config) {
        WB.util.clear(links)
        if (config && config.broker) linkRow('broker ' + config.broker, '')
        if (config && config.camera) linkRow('camera ' + config.camera, '')
        var map = config && config.links ? config.links : {}
        Object.keys(map).forEach(function (key) {
          var href = String(map[key] || '')
          if (!href) return
          // links may be relative to another loopback port; keep them clickable only when http(s)
          if (!/^https?:\/\//i.test(href)) return
          linkRow(key + ' ' + href, href)
        })
        if (!links.childElementCount) links.appendChild(el('div', 'wb-faint', '没有可用的本机服务 / No local services'))
      }).catch(function () {
        WB.util.clear(links)
        links.appendChild(el('div', 'wb-faint', '配置接口不可用 / Config endpoint unavailable'))
      })
    }

    view.onShow = function () {
      WB.api.settingsChat().then(function (settings) {
        baseUrl.value = settings && settings.base_url ? settings.base_url : ''
        model.value = settings && settings.model ? settings.model : ''
        showChatStatus(settings, '')
        WB.bus.emit('chat-settings', settings)
      }).catch(function (error) {
        showChatStatus(null, error && error.status === 404
          ? '设置接口还没有就绪 / The settings endpoint is not available yet; add ?mock=1 to preview.'
          : String(error && error.message || error))
      })
      loadConfig()
    }
    view.refresh = view.onShow
    WB.layout.registerView(view)
    return view
  }

  var arms = null
  var algos = null
  var programs = null
  var settings = null

  function mountAll() {
    arms = armsView()
    algos = algoView()
    programs = programsView()
    settings = settingsView()
    WB.layout.setView(WB.layout.state.view)
  }

  return {
    mountAll: mountAll,
    arms: function () { return arms },
    algos: function () { return algos },
    programs: function () { return programs },
    settings: function () { return settings },
  }
})()
