/**
 * Workbench shell: activity bar, side bar, editor groups with tabs and a
 * draggable split, bottom panel, secondary side bar, status bar, sashes,
 * keyboard shortcuts and layout persistence.
 *
 * Editors register through WB.editors.<kind>.create(spec) and return
 * {element, onShow, onHide, dispose}. The shell only moves DOM nodes around,
 * so an editor keeps its Blockly workspace or camera loop while it is hidden.
 */

WB.editorFactory = WB.editorFactory || {}

WB.layout = (function () {
  var state = {
    root: null,
    el: {},
    groups: [],
    views: {},
    viewOrder: [],
    view: 'arms',
    visible: { sidebar: true, secondary: true, panel: true },
    sizes: { sidebar: 300, secondary: 360, panel: 200, split: 0.5 },
    split: false,
    activeGroup: 'a',
    panelTab: 'log',
    panelTabs: {},
    themeMode: 'auto',
    booted: false,
  }

  var store = WB.util.store
  var SIDEBAR_MIN = 220
  var SIDEBAR_MAX = 560
  var SECONDARY_MIN = 280
  var SECONDARY_MAX = 620
  var PANEL_MIN = 90

  function el(tag, cls, text) { return WB.util.el(tag, cls, text) }

  function persist() {
    var tabs = []
    state.groups.forEach(function (group) {
      group.tabs.forEach(function (tab) {
        var spec = tab.spec
        var payload = spec.payload || {}
        if (spec.kind !== 'camera' && spec.kind !== 'scratch' && spec.kind !== 'arm') return
        var saved = { kind: spec.kind, key: spec.key, title: spec.title, payload: {} }
        if (spec.kind === 'camera' || spec.kind === 'arm') saved.payload = payload
        if (spec.kind === 'scratch') {
          saved.payload = tab.instance && tab.instance.snapshot
            ? tab.instance.snapshot()
            : {
              name: payload.name,
              source: payload.source,
              scene: payload.scene,
              program: payload.program,
              workspace: payload.workspace,
            }
        }
        tabs.push({ group: group.id, spec: saved })
      })
    })
    store.set('layout', {
      visible: state.visible,
      sizes: state.sizes,
      split: state.split,
      view: state.view,
      panelTab: state.panelTab,
      themeMode: state.themeMode,
      activeGroup: state.activeGroup,
      tabs: tabs,
    })
  }

  var persistSoon = WB.util.debounce(persist, 250)

  // -- theme ------------------------------------------------------------------
  function resolveTheme() {
    if (state.themeMode === 'dark' || state.themeMode === 'light') return state.themeMode
    return WB.util.prefersDark() ? 'dark' : 'light'
  }

  function applyTheme() {
    var resolved = resolveTheme()
    WB.theme = resolved
    document.documentElement.setAttribute('data-wb-theme', resolved)
    document.documentElement.style.colorScheme = resolved
    if (state.root) state.root.setAttribute('data-wb-theme', resolved)
    WB.bus.emit('theme', { theme: resolved, mode: state.themeMode })
  }

  function setThemeMode(mode, opts) {
    state.themeMode = mode === 'dark' || mode === 'light' ? mode : 'auto'
    applyTheme()
    if (!opts || opts.persist !== false) persistSoon()
  }

  // -- small builders ---------------------------------------------------------
  function iconButton(name, title, handler, extra) {
    var button = el('button', 'wb-icon-btn')
    button.type = 'button'
    button.setAttribute('aria-label', title)
    button.title = title
    button.appendChild(WB.util.icon(name))
    if (handler) button.addEventListener('click', handler)
    if (extra) Object.keys(extra).forEach(function (key) { button.setAttribute(key, extra[key]) })
    return button
  }

  function groupById(id) {
    for (var i = 0; i < state.groups.length; i += 1) {
      if (state.groups[i].id === id) return state.groups[i]
    }
    return null
  }

  function tabById(tabId) {
    for (var i = 0; i < state.groups.length; i += 1) {
      var group = state.groups[i]
      for (var j = 0; j < group.tabs.length; j += 1) {
        if (group.tabs[j].id === tabId) return { group: group, tab: group.tabs[j] }
      }
    }
    return null
  }

  function activeTab(groupId) {
    var group = groupById(groupId || state.activeGroup)
    if (!group) return null
    for (var i = 0; i < group.tabs.length; i += 1) {
      if (group.tabs[i].id === group.active) return group.tabs[i]
    }
    return null
  }

  // -- tab bar ----------------------------------------------------------------
  function tabIcon(kind) {
    if (kind === 'camera') return 'camera'
    if (kind === 'arm') return 'arms'
    if (kind === 'scratch') return 'programs'
    if (kind === 'doc') return 'file'
    return 'file'
  }

  function renderTabs(group) {
    var list = group.tabsEl
    WB.util.clear(list)
    group.tabs.forEach(function (tab) {
      var selected = tab.id === group.active
      var node = el('div', 'wb-tab')
      node.setAttribute('role', 'tab')
      node.setAttribute('aria-selected', String(selected))
      node.setAttribute('tabindex', selected ? '0' : '-1')
      node.setAttribute('data-tab-id', tab.id)
      node.setAttribute('draggable', 'true')
      var glyph = el('span', 'wb-tab-icon')
      glyph.appendChild(WB.util.icon(tab.icon || tabIcon(tab.spec.kind), 16))
      node.appendChild(glyph)
      var label = el('span', 'wb-tab-label', tab.spec.title)
      node.appendChild(label)
      if (tab.dirty) {
        var dot = el('span', 'wb-tab-dirty', '•')
        dot.setAttribute('aria-label', '未保存 / unsaved')
        dot.style.fontSize = '14px'
        dot.style.lineHeight = '1'
        node.appendChild(dot)
      }
      var close = el('button', 'wb-tab-close')
      close.type = 'button'
      close.setAttribute('aria-label', '关闭 / Close ' + tab.spec.title)
      close.title = '关闭 / Close  (Ctrl+W)'
      close.appendChild(WB.util.icon('close', 12))
      close.addEventListener('click', function (event) {
        event.stopPropagation()
        closeTab(tab.id)
      })
      close.addEventListener('pointerdown', function (event) { event.stopPropagation() })
      node.appendChild(close)

      node.addEventListener('click', function () {
        state.activeGroup = group.id
        activateTab(tab.id)
      })
      node.addEventListener('auxclick', function (event) {
        if (event.button === 1) {
          event.preventDefault()
          closeTab(tab.id)
        }
      })
      node.addEventListener('keydown', function (event) {
        var index = group.tabs.indexOf(tab)
        if (event.key === 'ArrowRight' || event.key === 'ArrowLeft') {
          event.preventDefault()
          var next = group.tabs[(index + (event.key === 'ArrowRight' ? 1 : -1) + group.tabs.length) % group.tabs.length]
          if (next) {
            activateTab(next.id)
            var focusNode = list.querySelector('[data-tab-id="' + next.id + '"]')
            if (focusNode) focusNode.focus()
          }
        } else if (event.key === 'Enter' || event.key === ' ') {
          event.preventDefault()
          activateTab(tab.id)
        } else if (event.key === 'Delete' || (event.key === 'w' && (event.ctrlKey || event.metaKey))) {
          event.preventDefault()
          closeTab(tab.id)
        }
      })
      node.addEventListener('dragstart', function (event) {
        event.dataTransfer.setData('text/plain', tab.id)
        event.dataTransfer.effectAllowed = 'move'
        node.style.opacity = '0.5'
      })
      node.addEventListener('dragend', function () { node.style.opacity = '' })
      list.appendChild(node)
    })
  }

  function renderGroupBody(group) {
    var body = group.bodyEl
    while (body.firstChild) body.removeChild(body.firstChild)
    var tab = activeTab(group.id)
    if (!tab) {
      body.appendChild(emptyGroup(group))
      return
    }
    if (!tab.instance) {
      var factory = WB.editorFactory[tab.spec.kind]
      tab.instance = factory
        ? factory.create(tab.spec, { group: group.id, layout: api, tab: tab })
        : unsupportedEditor(tab.spec)
    }
    body.appendChild(tab.instance.element)
    if (typeof tab.instance.onShow === 'function') tab.instance.onShow()
  }

  function unsupportedEditor(spec) {
    var wrap = el('div', 'wb-empty')
    wrap.appendChild(WB.util.icon('file', 32))
    wrap.appendChild(el('div', 'wb-empty-title', '未知的编辑器 / Unknown editor: ' + spec.kind))
    return { element: wrap, dispose: function () {} }
  }

  function emptyGroup(group) {
    var wrap = el('div', 'wb-empty')
    wrap.appendChild(WB.util.icon('file', 32))
    wrap.appendChild(el('div', 'wb-empty-title', group.id === 'b'
      ? '右侧编辑器组为空 / This editor group is empty'
      : '没有打开的编辑器 / No open editors'))
    var actions = el('div', 'wb-toolbar')
    var cam = el('button', 'wb-btn', '打开相机 / Open camera')
    cam.type = 'button'
    cam.addEventListener('click', function () {
      openTab({ kind: 'camera', key: 'camera', title: '相机 / Camera', group: group.id })
    })
    var scratch = el('button', 'wb-btn', '新建积木程序 / New block program')
    scratch.type = 'button'
    scratch.addEventListener('click', function () {
      WB.actions.newProgram()
    })
    actions.appendChild(cam)
    actions.appendChild(scratch)
    wrap.appendChild(actions)
    return wrap
  }

  function refreshGroup(group) {
    renderTabs(group)
    renderGroupBody(group)
    var bottle = group.el.querySelector('.wb-tabbar')
    if (bottle) bottle.setAttribute('data-empty', group.tabs.length ? 'false' : 'true')
  }

  function activateTab(tabId) {
    var found = tabById(tabId)
    if (!found) return
    var group = found.group
    if (!state.split && group.id === 'b') {
      state.split = true
      applySplit()
    }
    if (group.active === tabId) {
      state.activeGroup = group.id
      return
    }
    var previous = activeTab(group.id)
    if (previous && previous.instance && typeof previous.instance.onHide === 'function') previous.instance.onHide()
    group.active = tabId
    if (state.split && group.id === 'b') ensureGroupVisible('b')
    state.activeGroup = group.id
    refreshGroup(group)
    persistSoon()
  }

  function closeTab(tabId) {
    var found = tabById(tabId)
    if (!found) return
    var group = found.group
    var tab = found.tab
    var index = group.tabs.indexOf(tab)
    if (tab.instance && typeof tab.instance.dispose === 'function') tab.instance.dispose()
    group.tabs.splice(index, 1)
    if (group.active === tabId) {
      var next = group.tabs[Math.min(index, group.tabs.length - 1)]
      group.active = next ? next.id : null
    }
    refreshGroup(group)
    if (!group.tabs.length && group.id === 'b' && state.split) {
      state.split = false
      applySplit()
      state.activeGroup = 'a'
    }
    persistSoon()
  }

  function moveTab(tabId, targetGroupId, beforeTabId) {
    var found = tabById(tabId)
    if (!found) return
    var target = groupById(targetGroupId)
    if (!target) return
    var tab = found.tab
    var source = found.group
    if (source === target) {
      var from = target.tabs.indexOf(tab)
      target.tabs.splice(from, 1)
      var insert = beforeTabId ? target.tabs.findIndex(function (item) { return item.id === beforeTabId }) : -1
      if (insert < 0) insert = target.tabs.length
      target.tabs.splice(insert, 0, tab)
      target.active = tab.id
      state.activeGroup = target.id
      refreshGroup(target)
      persistSoon()
      return
    }
    source.tabs.splice(source.tabs.indexOf(tab), 1)
    var at = beforeTabId ? target.tabs.findIndex(function (item) { return item.id === beforeTabId }) : -1
    if (at < 0) at = target.tabs.length
    target.tabs.splice(at, 0, tab)
    target.active = tab.id
    state.activeGroup = target.id
    if (source.active === tab.id) {
      var next = source.tabs[source.tabs.length - 1]
      source.active = next ? next.id : null
    }
    if (target.id === 'b') {
      state.split = true
      applySplit()
    }
    if (!source.tabs.length && source.id === 'b') {
      state.split = false
      applySplit()
    }
    refreshGroup(source)
    refreshGroup(target)
    persistSoon()
  }

  function bindDrop(group) {
    function indexAt(event) {
      var nodes = Array.prototype.slice.call(group.tabsEl.querySelectorAll('.wb-tab'))
      for (var i = 0; i < nodes.length; i += 1) {
        var rect = nodes[i].getBoundingClientRect()
        if (event.clientX < rect.left + rect.width / 2) return nodes[i].getAttribute('data-tab-id')
      }
      return null
    }
    ;[group.tabbarEl, group.bodyEl].forEach(function (node) {
      node.addEventListener('dragover', function (event) {
        event.preventDefault()
        event.dataTransfer.dropEffect = 'move'
        node.style.outline = '1px solid var(--wb-accent)'
        node.style.outlineOffset = '-1px'
      })
      node.addEventListener('dragleave', function () {
        node.style.outline = ''
      })
      node.addEventListener('drop', function (event) {
        event.preventDefault()
        node.style.outline = ''
        var tabId = event.dataTransfer.getData('text/plain')
        if (!tabId) return
        moveTab(tabId, group.id, node === group.tabbarEl ? indexAt(event) : null)
      })
    })
  }

  function buildGroup(id) {
    var group = { id: id, tabs: [], active: null }
    group.el = el('section', 'wb-group')
    group.el.setAttribute('data-group', id)
    group.el.setAttribute('aria-label', '编辑器组 ' + id.toUpperCase())
    group.tabbarEl = el('div', 'wb-tabbar')
    group.tabsEl = el('div', 'wb-tabs')
    group.tabsEl.setAttribute('role', 'tablist')
    group.tabsEl.setAttribute('aria-label', '打开的编辑器 / Open editors')
    group.tabbarEl.appendChild(group.tabsEl)
    var tools = el('div', 'wb-tab-tools')
    var split = iconButton('split', '拆分编辑器 / Split editor  (Ctrl+\\)', function () { toggleSplit(id) })
    tools.appendChild(split)
    group.tabbarEl.appendChild(tools)
    group.bodyEl = el('div', 'wb-group-body')
    group.el.appendChild(group.tabbarEl)
    group.el.appendChild(group.bodyEl)
    bindDrop(group)
    state.groups.push(group)
    return group
  }

  // -- split ------------------------------------------------------------------
  function applySplit() {
    var groupB = groupById('b')
    var sash = state.el.splitSash
    if (!groupB) return
    groupB.el.hidden = !state.split
    if (sash) sash.hidden = !state.split
    if (state.split) {
      var ratio = WB.util.clamp(state.sizes.split, 0.2, 0.8)
      var groupA = groupById('a')
      groupA.el.style.flex = ratio + ' 1 0'
      groupB.el.style.flex = (1 - ratio) + ' 1 0'
    } else {
      var groupA2 = groupById('a')
      if (groupA2) groupA2.el.style.flex = '1 1 100%'
    }
    persistSoon()
  }

  function ensureGroupVisible(id) {
    if (id === 'b' && !state.split) {
      state.split = true
      applySplit()
    }
  }

  function toggleSplit(groupId) {
    var group = groupById(groupId || state.activeGroup)
    if (!state.split) {
      var source = group || groupById('a')
      var tab = source ? activeTab(source.id) : null
      if (!tab) {
        state.split = true
        applySplit()
        refreshGroup(groupById('a'))
        refreshGroup(groupById('b'))
        return
      }
      moveTab(tab.id, source.id === 'a' ? 'b' : 'a', null)
      return
    }
    // joining: move every tab of B back into A, keep the active one on top
    var a = groupById('a')
    var b = groupById('b')
    if (b && b.tabs.length) {
      var moving = b.tabs.slice()
      moving.forEach(function (tab) {
        b.tabs.splice(b.tabs.indexOf(tab), 1)
        a.tabs.push(tab)
      })
      a.active = b.active || a.active
      if (b.active) {
        var index = a.tabs.findIndex(function (item) { return item.id === b.active })
        if (index >= 0) {
          a.tabs.push(a.tabs.splice(index, 1)[0])
        }
      }
      b.active = null
      refreshGroup(a)
      refreshGroup(b)
    }
    state.split = false
    state.activeGroup = 'a'
    applySplit()
  }

  // -- visibility / sizing ----------------------------------------------------
  function applySizes() {
    state.el.sidebar.style.width = state.sizes.sidebar + 'px'
    state.el.secondary.style.width = state.sizes.secondary + 'px'
    state.el.panel.style.height = state.sizes.panel + 'px'
    state.el.sidebar.hidden = !state.visible.sidebar
    state.el.secondary.hidden = !state.visible.secondary
    state.el.panel.hidden = !state.visible.panel
    state.el.sashSidebar.hidden = !state.visible.sidebar
    state.el.sashSecondary.hidden = !state.visible.secondary
    state.el.sashPanel.hidden = !state.visible.panel
    applySplit()
    syncActivity()
    if (state.el && state.el.root) {
      WB.bus.emit('layout', {})
    }
  }

  function setSidebarVisible(next) {
    state.visible.sidebar = next
    applySizes()
    persistSoon()
  }

  function toggleSidebar() { setSidebarVisible(!state.visible.sidebar) }
  function togglePanel() {
    state.visible.panel = !state.visible.panel
    applySizes()
    persistSoon()
  }
  function toggleSecondary() {
    state.visible.secondary = !state.visible.secondary
    applySizes()
    persistSoon()
  }

  function syncActivity() {
    Object.keys(state.el.activityButtons || {}).forEach(function (id) {
      var button = state.el.activityButtons[id]
      if (id === 'chat') {
        button.setAttribute('aria-pressed', String(state.visible.secondary))
      } else {
        button.setAttribute('aria-pressed', String(state.visible.sidebar && state.view === id))
      }
    })
  }

  // -- sashes -----------------------------------------------------------------
  function bindSash(node, axis, onDrag) {
    node.addEventListener('pointerdown', function (event) {
      if (event.button !== 0) return
      event.preventDefault()
      node.setPointerCapture(event.pointerId)
      node.setAttribute('data-dragging', 'true')
      var start = axis === 'x' ? event.clientX : event.clientY
      var startSize = onDrag.start()
      function move(moveEvent) {
        var current = axis === 'x' ? moveEvent.clientX : moveEvent.clientY
        onDrag.move(current - start, startSize)
      }
      function up() {
        node.removeAttribute('data-dragging')
        node.removeEventListener('pointermove', move)
        node.removeEventListener('pointerup', up)
        node.removeEventListener('pointercancel', up)
        persistSoon()
      }
      node.addEventListener('pointermove', move)
      node.addEventListener('pointerup', up)
      node.addEventListener('pointercancel', up)
    })
    node.addEventListener('dblclick', function () {
      if (onDrag.reset) onDrag.reset()
      persistSoon()
    })
  }

  function sidebarDrag() {
    return {
      start: function () { return state.sizes.sidebar },
      move: function (delta, startSize) {
        state.sizes.sidebar = Math.round(WB.util.clamp(startSize + delta, SIDEBAR_MIN, SIDEBAR_MAX))
        state.el.sidebar.style.width = state.sizes.sidebar + 'px'
      },
      reset: function () {
        state.sizes.sidebar = 300
        state.el.sidebar.style.width = '300px'
      },
    }
  }

  function secondaryDrag() {
    return {
      start: function () { return state.sizes.secondary },
      move: function (delta, startSize) {
        state.sizes.secondary = Math.round(WB.util.clamp(startSize - delta, SECONDARY_MIN, SECONDARY_MAX))
        state.el.secondary.style.width = state.sizes.secondary + 'px'
      },
      reset: function () {
        state.sizes.secondary = 360
        state.el.secondary.style.width = '360px'
      },
    }
  }

  function panelDrag() {
    return {
      start: function () { return state.sizes.panel },
      move: function (delta, startSize) {
        var max = Math.max(PANEL_MIN + 40, window.innerHeight - 220)
        state.sizes.panel = Math.round(WB.util.clamp(startSize - delta, PANEL_MIN, max))
        state.el.panel.style.height = state.sizes.panel + 'px'
      },
      reset: function () {
        state.sizes.panel = 200
        state.el.panel.style.height = '200px'
      },
    }
  }

  function splitDrag() {
    return {
      start: function () { return state.sizes.split },
      move: function (delta) {
        var rect = state.el.editor.getBoundingClientRect()
        if (rect.width <= 0) return
        state.sizes.split = WB.util.clamp(state.sizes.split + delta / rect.width, 0.2, 0.8)
        applySplit()
      },
      reset: function () {
        state.sizes.split = 0.5
        applySplit()
      },
    }
  }

  // -- side bar views ---------------------------------------------------------
  function registerView(view) {
    state.views[view.id] = view
    if (state.viewOrder.indexOf(view.id) < 0) state.viewOrder.push(view.id)
    if (!view.element.parentNode) state.el.sideBody.appendChild(view.element)
    view.element.hidden = state.view !== view.id
  }

  function setView(id) {
    if (!state.views[id]) return
    var changed = state.view !== id
    state.view = id
    state.viewOrder.forEach(function (key) {
      var view = state.views[key]
      if (view) view.element.hidden = key !== id
    })
    var view = state.views[id]
    state.el.sideTitle.textContent = view.title
    state.el.sideCount.textContent = ''
    if (state.el.sideRefresh) state.el.sideRefresh.hidden = typeof view.refresh !== 'function'
    if (changed && typeof view.onShow === 'function') view.onShow()
    syncActivity()
    persistSoon()
  }

  function openView(id) {
    if (!state.views[id]) return
    state.visible.sidebar = true
    applySizes()
    setView(id)
    if (state.views[id] && typeof state.views[id].onShow === 'function') state.views[id].onShow()
    persistSoon()
  }

  function selectView(id) {
    if (state.view === id && state.visible.sidebar) {
      setSidebarVisible(false)
      return
    }
    state.visible.sidebar = true
    applySizes()
    setView(id)
    if (state.views[id] && typeof state.views[id].onShow === 'function') state.views[id].onShow()
    persistSoon()
  }

  function refreshView() {
    var view = state.views[state.view]
    if (view && typeof view.refresh === 'function') view.refresh()
  }

  // -- dialogs ----------------------------------------------------------------
  function dialog(options) {
    var opts = options || {}
    return new Promise(function (resolve) {
      var backdrop = el('div', 'wb-dialog-backdrop')
      var box = el('div', 'wb-dialog')
      box.setAttribute('role', 'dialog')
      box.setAttribute('aria-modal', 'true')
      box.setAttribute('aria-label', opts.title || '确认 / Confirm')
      backdrop.appendChild(box)
      var title = el('h2', null, opts.title || '确认 / Confirm')
      box.appendChild(title)
      if (opts.message) {
        var message = el('p', null, opts.message)
        box.appendChild(message)
      }
      if (Array.isArray(opts.facts) && opts.facts.length) {
        var facts = el('div', 'wb-facts')
        opts.facts.forEach(function (fact) {
          var item = el('span', 'wb-fact')
          item.appendChild(el('span', null, fact.label + ' '))
          var value = el('b', null, String(fact.value))
          item.appendChild(value)
          facts.appendChild(item)
        })
        box.appendChild(facts)
      }
      if (Array.isArray(opts.bullets) && opts.bullets.length) {
        var ul = el('ul')
        opts.bullets.forEach(function (text) { ul.appendChild(el('li', null, text)) })
        box.appendChild(ul)
      }
      var actions = el('div', 'wb-dialog-actions')
      var cancel = el('button', 'wb-btn', opts.cancelLabel || '取消 / Cancel')
      cancel.type = 'button'
      var confirm = el('button', opts.danger ? 'wb-btn wb-btn-danger' : 'wb-btn wb-btn-primary',
        opts.confirmLabel || '确认 / Confirm')
      confirm.type = 'button'
      actions.appendChild(cancel)
      actions.appendChild(confirm)
      box.appendChild(actions)
      document.body.appendChild(backdrop)

      function finish(value) {
        document.removeEventListener('keydown', onKey, true)
        if (backdrop.parentNode) backdrop.parentNode.removeChild(backdrop)
        resolve(value)
      }
      function onKey(event) {
        if (event.key === 'Escape') {
          event.preventDefault()
          event.stopPropagation()
          finish(false)
        } else if (event.key === 'Enter' && document.activeElement !== cancel) {
          event.preventDefault()
          finish(true)
        }
      }
      cancel.addEventListener('click', function () { finish(false) })
      confirm.addEventListener('click', function () { finish(true) })
      backdrop.addEventListener('mousedown', function (event) {
        if (event.target === backdrop) finish(false)
      })
      document.addEventListener('keydown', onKey, true)
      confirm.focus()
    })
  }

  // -- public tabs ------------------------------------------------------------
  function tabKey(spec) {
    if (spec.key) return spec.key
    if (spec.kind === 'camera') return 'camera'
    return spec.kind + ':' + (spec.payload && (spec.payload.name || spec.payload.id) || spec.title || 'untitled')
  }

  function openTab(spec) {
    var key = tabKey(spec)
    var existing = null
    state.groups.forEach(function (group) {
      group.tabs.forEach(function (tab) {
        if (tab.spec.kind === spec.kind && tab.spec.key === key) existing = tab
      })
    })
    if (existing) {
      activateTab(existing.id)
      return existing
    }
    var targetId = spec.group || state.activeGroup
    var target = groupById(targetId) || groupById('a')
    if (targetId === 'b') {
      state.split = true
      ensureGroupVisible('b')
    }
    var tabSpec = {
      kind: spec.kind,
      key: key,
      title: spec.title || spec.kind,
      payload: spec.payload || {},
      icon: spec.icon || null,
    }
    var tab = {
      id: 'tab-' + Math.random().toString(36).slice(2, 9),
      spec: tabSpec,
      instance: null,
      dirty: false,
    }
    target.tabs.push(tab)
    target.active = tab.id
    state.activeGroup = target.id
    applySplit()
    refreshGroup(target)
    persistSoon()
    return tab
  }

  function updateTab(tabId, changes) {
    var found = tabById(tabId)
    if (!found) return
    var tab = found.tab
    if (typeof changes.title === 'string') tab.spec.title = changes.title
    if (typeof changes.dirty === 'boolean') tab.dirty = changes.dirty
    if (changes.payload) tab.spec.payload = changes.payload
    refreshGroup(found.group)
    persistSoon()
  }

  // -- status bar -------------------------------------------------------------
  var status = {
    state: null,
    job: null,
    camera: 'offline',
    els: {},
  }

  function buildStatus() {
    var bar = el('footer', 'wb-status')
    bar.setAttribute('role', 'contentinfo')
    var broker = el('span', 'wb-status-item')
    broker.appendChild(el('span', 'wb-status-dot'))
    var brokerText = el('span', 'wb-status-text', '—')
    broker.appendChild(brokerText)
    bar.appendChild(broker)

    var model = el('button', 'wb-status-item', '—')
    model.type = 'button'
    model.setAttribute('data-clickable', 'true')
    model.title = '打开机械臂视图 / Open the arms view'
    model.addEventListener('click', function () { selectView('arms') })
    bar.appendChild(model)

    var stateItem = el('span', 'wb-status-item')
    stateItem.appendChild(el('span', 'wb-status-dot'))
    var stateText = el('span', 'wb-status-text', '未连接 / Offline')
    stateItem.appendChild(stateText)
    bar.appendChild(stateItem)

    var job = el('span', 'wb-status-item')
    job.hidden = true
    var jobSpinner = el('span', 'wb-spin')
    job.appendChild(jobSpinner)
    var jobText = el('span', 'wb-status-text', '')
    job.appendChild(jobText)
    var progress = el('span', 'wb-progress')
    progress.appendChild(el('span'))
    job.appendChild(progress)
    bar.appendChild(job)

    var camera = el('span', 'wb-status-item')
    camera.title = '相机 / Camera'
    camera.appendChild(el('span', 'wb-status-dot'))
    var cameraText = el('span', 'wb-status-text', '相机 —')
    camera.appendChild(cameraText)
    bar.appendChild(camera)

    bar.appendChild(el('span', 'wb-status-spacer'))

    var theme = iconButton('settings', '主题 / Theme', function () {
      setThemeMode(resolveTheme() === 'dark' ? 'light' : 'dark')
    })
    theme.setAttribute('title', '主题 / Theme')
    bar.appendChild(theme)

    var estop = el('button', 'wb-status-btn')
    estop.type = 'button'
    estop.title = '急停 / E-stop (no confirmation)'
    estop.appendChild(WB.util.icon('warning', 12))
    estop.appendChild(document.createTextNode('急停 / E-stop'))
    estop.addEventListener('click', function () {
      WB.actions.estop()
    })
    bar.appendChild(estop)

    status.els = { bar: bar, broker: broker, brokerText: brokerText, model: model, stateItem: stateItem, stateText: stateText, job: job, jobText: jobText, camera: camera, cameraText: cameraText, estop: estop }
    return bar
  }

  function stateKey(value) {
    if (!value || value.connected !== true) return 'offline'
    if (value.estopped === true) return 'estop'
    if (value.fault) return 'stopped'
    if (value.dry_run === true) return 'dry'
    return 'ready'
  }

  var STATE_LABEL = {
    ready: '就绪 / Ready',
    dry: '只读 / Dry run',
    stopped: '已停止 / Stopped',
    estop: '急停 / E-stop',
    offline: '未连接 / Offline',
  }

  function updateState(value) {
    status.state = value
    var key = stateKey(value)
    var brokerText = value && value.broker ? String(value.broker) : '—'
    status.els.brokerText.textContent = brokerText
    status.els.broker.title = 'broker ' + brokerText
    status.els.broker.firstChild.setAttribute('data-state', key)
    var model = value && value.model ? String(value.model) : '手臂 —'
    var backend = value && value.backend ? String(value.backend) : ''
    var joints = value && Array.isArray(value.q_deg) ? value.q_deg.length : 0
    status.els.model.textContent = model + (joints ? ' · ' + joints + ' 轴 / ' + joints + '-DoF' : '') + (backend ? ' · ' + backend : '')
    status.els.stateItem.firstChild.setAttribute('data-state', key)
    status.els.stateText.textContent = STATE_LABEL[key] || key
    status.els.bar.setAttribute('data-estop', String(key === 'estop'))
    WB.bus.emit('state', value)
  }

  function updateJob(info) {
    status.job = info
    if (!info) {
      status.els.job.hidden = true
      status.els.bar.setAttribute('data-job', 'false')
      return
    }
    status.els.job.hidden = false
    status.els.bar.setAttribute('data-job', String(info.running !== false))
    var text = info.label || info.kind || '任务 / job'
    if (info.step && info.steps) text += ' · ' + info.step + ' / ' + info.steps
    else if (typeof info.events === 'number') text += ' · ' + info.events + ' 步 / steps'
    status.els.jobText.textContent = text
  }

  function updateCamera(next, detail) {
    status.camera = next
    status.els.camera.firstChild.setAttribute('data-state', next === 'live' ? 'ready' : 'offline')
    status.els.cameraText.textContent = next === 'live'
      ? '相机 实时 / Camera live'
      : '相机 离线 / Camera offline'
    status.els.camera.title = detail || ''
  }

  // -- keyboard ---------------------------------------------------------------
  function onKeyDown(event) {
    var mod = event.ctrlKey || event.metaKey
    if (mod && !event.altKey && !event.shiftKey && (event.key === 'b' || event.key === 'B')) {
      event.preventDefault()
      toggleSidebar()
      return
    }
    if (mod && !event.altKey && !event.shiftKey && (event.key === 'j' || event.key === 'J')) {
      event.preventDefault()
      togglePanel()
      return
    }
    if (mod && event.altKey && (event.key === 'b' || event.key === 'B')) {
      event.preventDefault()
      toggleSecondary()
      return
    }
    if (mod && !event.altKey && (event.key === '\\' || event.code === 'Backslash')) {
      event.preventDefault()
      toggleSplit()
      return
    }
    if (mod && !event.altKey && (event.key === 's' || event.key === 'S')) {
      event.preventDefault()
      WB.actions.save()
      return
    }
    if (mod && !event.altKey && (event.key === 'w' || event.key === 'W')) {
      var tab = activeTab(state.activeGroup)
      if (tab) {
        event.preventDefault()
        closeTab(tab.id)
      }
      return
    }
    if (event.key === 'Escape') {
      var overlay = document.querySelector('.wb-dialog-backdrop')
      if (overlay) return
      event.preventDefault()
      WB.actions.stop()
      return
    }
    if (event.key === 'F6' && !mod) {
      event.preventDefault()
      var order = ['sidebar', 'editor', 'panel', 'secondary']
      var index = (window.__wbFocusIndex || 0) % order.length
      window.__wbFocusIndex = index + 1
      var area = order[index]
      var node = area === 'sidebar' ? state.el.sidebar
        : area === 'secondary' ? state.el.secondary
          : area === 'panel' ? state.el.panel : state.el.editor
      var focusable = node && node.querySelector('button, input, select, textarea, [tabindex="0"]')
      if (focusable) focusable.focus()
    }
  }

  // -- boot -------------------------------------------------------------------
  function mount(root) {
    state.root = root
    root.className = 'wb'
    root.setAttribute('data-wb-theme', resolveTheme())

    var saved = store.get('layout', null)
    state.restoreTabs = saved && Array.isArray(saved.tabs) ? saved.tabs : null
    if (saved && typeof saved === 'object') {
      if (saved.sizes) {
        Object.keys(state.sizes).forEach(function (key) {
          var value = Number(saved.sizes[key])
          if (Number.isFinite(value)) state.sizes[key] = value
        })
      }
      if (saved.visible) Object.keys(state.visible).forEach(function (key) {
        if (typeof saved.visible[key] === 'boolean') state.visible[key] = saved.visible[key]
      })
      if (typeof saved.split === 'boolean') state.split = saved.split
      if (typeof saved.view === 'string' && saved.view) state.view = saved.view
      if (typeof saved.panelTab === 'string') state.panelTab = saved.panelTab
      if (typeof saved.themeMode === 'string') state.themeMode = saved.themeMode
      if (saved.activeGroup === 'a' || saved.activeGroup === 'b') state.activeGroup = saved.activeGroup
    }

    var body = el('div', 'wb-body')
    root.appendChild(body)

    // activity bar
    var activity = el('nav', 'wb-activity')
    activity.setAttribute('aria-label', '活动栏 / Activity bar')
    state.el.activityButtons = {}
    function activityButton(id, icon, label, handler) {
      var button = el('button', 'wb-activity-btn')
      button.type = 'button'
      button.setAttribute('aria-label', label)
      button.title = label
      button.appendChild(WB.util.icon(icon, 24))
      button.addEventListener('click', handler)
      activity.appendChild(button)
      state.el.activityButtons[id] = button
      return button
    }
    activityButton('arms', 'arms', '机械臂 / Arms', function () { selectView('arms') })
    activityButton('algos', 'algos', '模型算法 / Algorithms', function () { selectView('algos') })
    activityButton('programs', 'programs', '程序 / Programs', function () { selectView('programs') })
    activity.appendChild(el('div', 'wb-activity-spacer'))
    activityButton('chat', 'chat', 'Agent 对话 / Chat', function () { toggleSecondary() })
    activityButton('settings', 'settings', '设置 / Settings', function () { selectView('settings') })
    body.appendChild(activity)

    // sidebar
    var sidebar = el('aside', 'wb-sidebar')
    sidebar.setAttribute('aria-label', '侧边栏 / Side bar')
    var sideHead = el('div', 'wb-side-head')
    state.el.sideTitle = el('span', 'wb-side-title', '机械臂 / Arms')
    sideHead.appendChild(state.el.sideTitle)
    state.el.sideCount = el('span', 'wb-side-count', '')
    sideHead.appendChild(state.el.sideCount)
    var sideActions = el('div', 'wb-side-actions')
    state.el.sideRefresh = iconButton('refresh', '刷新 / Refresh', function () { refreshView() })
    sideActions.appendChild(state.el.sideRefresh)
    var collapse = iconButton('close', '收起侧边栏 / Hide side bar  (Ctrl+B)', function () { setSidebarVisible(false) })
    sideActions.appendChild(collapse)
    sideHead.appendChild(sideActions)
    sidebar.appendChild(sideHead)
    var sideBody = el('div', 'wb-side-body')
    state.el.sideBody = sideBody
    sidebar.appendChild(sideBody)
    body.appendChild(sidebar)
    state.el.sidebar = sidebar

    var sashSidebar = el('div', 'wb-sash wb-sash-v')
    sashSidebar.setAttribute('role', 'separator')
    sashSidebar.setAttribute('aria-orientation', 'vertical')
    sashSidebar.title = '拖动调整宽度，双击复位 / Drag to resize, double-click to reset'
    body.appendChild(sashSidebar)
    state.el.sashSidebar = sashSidebar
    bindSash(sashSidebar, 'x', sidebarDrag())

    // center: editor + panel
    var center = el('div', 'wb-center')
    var editor = el('div', 'wb-editor')
    var groupA = buildGroup('a')
    editor.appendChild(groupA.el)
    var splitSash = el('div', 'wb-split-sash')
    splitSash.setAttribute('role', 'separator')
    splitSash.setAttribute('aria-orientation', 'vertical')
    var splitHit = el('div', 'wb-sash wb-sash-v')
    splitHit.style.position = 'absolute'
    splitHit.style.inset = '0'
    splitHit.style.margin = '0'
    splitSash.style.position = 'relative'
    splitSash.style.flex = '0 0 5px'
    splitSash.style.width = '5px'
    splitSash.style.marginLeft = '-2px'
    splitSash.style.marginRight = '-2px'
    splitSash.style.background = 'transparent'
    splitSash.style.zIndex = '5'
    splitHit.style.cursor = 'col-resize'
    splitSash.appendChild(splitHit)
    editor.appendChild(splitSash)
    var groupB = buildGroup('b')
    editor.appendChild(groupB.el)
    center.appendChild(editor)
    state.el.editor = editor
    state.el.splitSash = splitSash
    bindSash(splitSash, 'x', splitDrag())

    var sashPanel = el('div', 'wb-sash wb-sash-h')
    sashPanel.setAttribute('role', 'separator')
    sashPanel.setAttribute('aria-orientation', 'horizontal')
    sashPanel.title = '拖动调整高度，双击复位 / Drag to resize, double-click to reset'
    center.appendChild(sashPanel)
    state.el.sashPanel = sashPanel
    bindSash(sashPanel, 'y', panelDrag())

    var panel = el('section', 'wb-panel')
    panel.setAttribute('aria-label', '面板 / Panel')
    center.appendChild(panel)
    state.el.panel = panel
    body.appendChild(center)

    var sashSecondary = el('div', 'wb-sash wb-sash-v')
    sashSecondary.setAttribute('role', 'separator')
    sashSecondary.setAttribute('aria-orientation', 'vertical')
    body.appendChild(sashSecondary)
    state.el.sashSecondary = sashSecondary
    bindSash(sashSecondary, 'x', secondaryDrag())

    var secondary = el('aside', 'wb-secondary')
    secondary.setAttribute('aria-label', 'Agent 对话 / Chat')
    var chatHost = el('div', 'wb-secondary-body')
    chatHost.style.height = '100%'
    secondary.appendChild(chatHost)
    body.appendChild(secondary)
    state.el.secondary = secondary
    state.el.chatHost = chatHost

    var statusBar = buildStatus()
    state.el.status = statusBar
    root.appendChild(statusBar)

    if (typeof window.matchMedia === 'function') {
      var media = window.matchMedia('(prefers-color-scheme: dark)')
      var listener = function () {
        if (state.themeMode === 'auto') applyTheme()
      }
      if (media.addEventListener) media.addEventListener('change', listener)
      else if (media.addListener) media.addListener(listener)
    }

    applyTheme()
    applySizes()
    document.addEventListener('keydown', onKeyDown)
    state.booted = true
    return api
  }

  function restoreTabs(savedTabs) {
    if (!Array.isArray(savedTabs)) return 0
    var count = 0
    savedTabs.forEach(function (item) {
      if (!item || !item.spec) return
      if (item.spec.kind !== 'camera' && item.spec.kind !== 'scratch' && item.spec.kind !== 'arm') return
      if (item.group === 'b') {
        state.split = true
      }
      openTab({
        kind: item.spec.kind,
        key: item.spec.key,
        title: item.spec.title,
        payload: item.spec.payload || {},
        group: item.group === 'b' ? 'b' : 'a',
      })
      count += 1
    })
    applySplit()
    return count
  }

  function savedTabs() {
    return Array.isArray(state.restoreTabs) ? state.restoreTabs : []
  }

  function savedPanelTab() { return state.panelTab }
  function setPanelTab(id) {
    state.panelTab = id
    persistSoon()
  }

  function showPanel() {
    state.visible.panel = true
    applySizes()
    persistSoon()
  }

  function setSplitRatio(ratio) {
    state.sizes.split = WB.util.clamp(ratio, 0.2, 0.8)
    if (state.split) applySplit()
  }

  // Panel frame (the panel module fills the body)
  function buildPanelFrame(panelBody) {
    var panel = state.el.panel
    var head = el('div', 'wb-panel-head')
    var tabs = el('div', 'wb-panel-tabs')
    tabs.setAttribute('role', 'tablist')
    tabs.setAttribute('aria-label', '面板标签 / Panel tabs')
    head.appendChild(tabs)
    panel.appendChild(head)
    panelBody.className = 'wb-panel-body'
    panel.appendChild(panelBody)
    state.el.panelTabs = tabs
    return { head: head, tabs: tabs, body: panelBody }
  }

  var api = {
    mount: mount,
    state: state,
    openTab: openTab,
    closeTab: closeTab,
    moveTab: moveTab,
    activateTab: activateTab,
    activeTab: activeTab,
    updateTab: updateTab,
    toggleSplit: toggleSplit,
    setSplitRatio: setSplitRatio,
    toggleSidebar: toggleSidebar,
    togglePanel: togglePanel,
    toggleSecondary: toggleSecondary,
    setSidebarVisible: setSidebarVisible,
    selectView: selectView,
    openView: openView,
    setView: setView,
    registerView: registerView,
    refreshView: refreshView,
    dialog: dialog,
    setThemeMode: setThemeMode,
    applyTheme: applyTheme,
    themeMode: function () { return state.themeMode },
    status: status,
    updateState: updateState,
    updateJob: updateJob,
    updateCamera: updateCamera,
    buildPanelFrame: buildPanelFrame,
    restoreTabs: restoreTabs,
    savedTabs: savedTabs,
    savedPanelTab: savedPanelTab,
    setPanelTab: setPanelTab,
    showPanel: showPanel,
    persist: persist,
  }

  return api
})()
