/**
 * Secondary side bar chat: VS Code-chat style message list, light markdown,
 * collapsible tool calls, confirmation cards for motions, streaming over SSE.
 */

WB.chat = (function () {
  var el = WB.util.el
  var state = {
    session: null,
    turn: null,
    messages: [],
    streaming: false,
    typing: false,
    hasKey: true,
    source: 'none',
    mounted: false,
    els: {},
    pending: {},
  }

  function scrollDown() {
    var list = state.els.list
    if (!list) return
    requestAnimationFrame(function () {
      list.scrollTop = list.scrollHeight
    })
  }

  function render() {
    if (!state.mounted) return
    var list = state.els.list
    WB.util.clear(list)
    state.messages.forEach(function (message) {
      if (message.role === 'user') list.appendChild(userMessage(message))
      else if (message.role === 'assistant') list.appendChild(assistantMessage(message))
      else if (message.role === 'tool') list.appendChild(toolMessage(message))
      else if (message.role === 'pending') list.appendChild(pendingMessage(message))
    })
    if (state.typing) {
      var typing = el('div', 'wb-msg wb-msg-assistant')
      var dots = el('span', 'wb-typing')
      dots.appendChild(document.createElement('i'))
      dots.appendChild(document.createElement('i'))
      dots.appendChild(document.createElement('i'))
      typing.appendChild(dots)
      list.appendChild(typing)
    }
    if (!state.messages.length) {
      var empty = el('div', 'wb-note', '问点什么吧，例如“把方块向左移动 20 毫米”。 / Ask something like "move the block 20 mm left".')
      list.appendChild(empty)
    }
    state.els.stop.hidden = !state.streaming
    state.els.send.disabled = state.streaming
    scrollDown()
  }

  function userMessage(message) {
    var row = el('div', 'wb-msg wb-msg-user')
    var bubble = el('div', 'wb-msg-bubble', message.text)
    row.appendChild(bubble)
    return row
  }

  function assistantMessage(message) {
    var row = el('div', 'wb-msg wb-msg-assistant')
    var body = el('div', 'wb-msg-body')
    if (message.error) {
      body.appendChild(el('div', 'wb-inline-error', message.text))
    } else {
      WB.markdown.renderInto(body, message.text || '')
    }
    row.appendChild(body)
    return row
  }

  function toolMessage(message) {
    var row = el('div', 'wb-msg wb-msg-assistant')
    var box = el('div', 'wb-tool-row')
    var toggle = el('button', 'wb-tool-toggle')
    toggle.type = 'button'
    toggle.setAttribute('aria-expanded', 'false')
    var chevron = el('span', 'wb-chevron')
    chevron.appendChild(WB.util.icon('chevron', 14))
    toggle.appendChild(chevron)
    toggle.appendChild(el('span', null, '调用 / Called '))
    var name = message.call && message.call.name ? String(message.call.name) : 'tool'
    toggle.appendChild(el('span', 'wb-tool-name', name))
    toggle.appendChild(el('span', 'wb-tool-state', message.running ? '运行中 / running' : '已完成 / done'))
    box.appendChild(toggle)
    var body = el('div', 'wb-tool-body')
    body.hidden = true
    box.appendChild(body)
    toggle.addEventListener('click', function () {
      var open = toggle.getAttribute('aria-expanded') === 'true'
      toggle.setAttribute('aria-expanded', String(!open))
      body.hidden = open
      if (!open) body.scrollTop = 0
    })
    var args = message.call && message.call.args ? message.call.args : {}
    if (Object.keys(args).length) {
      var argsBlock = el('div', 'wb-tool-kv')
      argsBlock.appendChild(el('dt', null, '参数 / args'))
      var value = el('dd')
      value.appendChild(WB.util.el('span', 'wb-mono', JSON.stringify(args)))
      argsBlock.appendChild(value)
      body.appendChild(argsBlock)
    }
    if (message.result !== undefined) {
      var resultText
      if (typeof message.result === 'string') resultText = message.result
      else {
        try { resultText = JSON.stringify(message.result) } catch (error) { resultText = String(message.result) }
      }
      if (resultText && resultText.length > 600) resultText = resultText.slice(0, 600) + '…'
      var resultBlock = el('div', 'wb-tool-kv')
      resultBlock.appendChild(el('dt', null, '结果 / result'))
      var resultValue = el('dd')
      resultValue.appendChild(el('span', 'wb-mono', resultText))
      resultBlock.appendChild(resultValue)
      body.appendChild(resultBlock)
    }
    row.appendChild(box)
    return row
  }

  var PREVIEW_LABELS = {
    max_block_visits: '最坏访问 / Max visits',
    blocks: '积木 / Blocks',
    max_joint_deg: '最大关节 / Max joint',
    base_delta_mm: '位移 / Δ mm',
    play_time_s: '时长 / Time',
    position_error_mm: '位置误差 / Position error',
    end_error_deg: '终点误差 / End error',
    approach_max_deg: '接近变化 / Approach',
    speed: '速度 / Speed',
  }

  function previewFacts(preview) {
    var facts = []
    if (!preview || typeof preview !== 'object') return facts
    Object.keys(preview).forEach(function (key) {
      var value = preview[key]
      if (value === null || value === undefined) return
      if (key === 'warnings' || key === 'problems' || key === 'error' || key === 'events') return
      if (typeof value === 'object') return
      facts.push({ label: PREVIEW_LABELS[key] || key, value: typeof value === 'number' ? String(Math.round(value * 1000) / 1000) : String(value) })
    })
    return facts
  }

  function pendingMessage(message) {
    var action = message.action || {}
    var row = el('div', 'wb-msg wb-msg-assistant')
    var card = el('div', 'wb-pending')
    var head = el('div', 'wb-pending-head')
    head.appendChild(WB.util.icon('warning', 15))
    head.appendChild(el('span', null, message.status === 'declined' ? '已拒绝 / Declined'
      : message.status === 'sent' ? '已执行 / Run'
        : '需要确认 / Needs confirmation'))
    head.appendChild(el('span', 'wb-pending-sub', action.tool ? String(action.tool) : ''))
    card.appendChild(head)
    var facts = previewFacts(action.preview)
    if (facts.length) {
      var factBox = el('div', 'wb-pending-facts')
      facts.forEach(function (fact) {
        var item = el('span')
        item.appendChild(document.createTextNode(fact.label + ' '))
        item.appendChild(el('b', null, fact.value))
        factBox.appendChild(item)
      })
      card.appendChild(factBox)
    }
    var preview = action.preview || {}
    var warnings = []
    if (Array.isArray(preview.warnings)) warnings = warnings.concat(preview.warnings)
    if (Array.isArray(preview.problems)) warnings = warnings.concat(preview.problems)
    if (preview.error) warnings.push(String(preview.error))
    if (warnings.length) {
      var ul = el('ul', 'wb-pending-warn')
      warnings.forEach(function (text) { ul.appendChild(el('li', null, String(text))) })
      card.appendChild(ul)
    }
    var status = message.status || 'pending'
    if (status === 'pending') {
      var actions = el('div', 'wb-pending-actions')
      var run = el('button', 'wb-btn wb-btn-primary', '执行 / Run')
      run.type = 'button'
      var decline = el('button', 'wb-btn wb-btn-ghost', '拒绝 / Decline')
      decline.type = 'button'
      actions.appendChild(run)
      actions.appendChild(decline)
      card.appendChild(actions)
      function confirm(approve) {
        run.disabled = true
        decline.disabled = true
        WB.api.chatConfirm(action.id !== undefined ? action.id : action, approve).then(function () {
          message.status = approve ? 'sent' : 'declined'
          render()
        }).catch(function (error) {
          message.status = 'pending'
          run.disabled = false
          decline.disabled = false
          WB.panel.output('chat', {
            status: 'error',
            title: '确认失败 / Confirmation failed',
            error: error && error.status === 404
              ? '对话确认接口还没有就绪 / the chat confirmation endpoint is not available yet.'
              : String(error && error.message || error),
          })
        })
      }
      run.addEventListener('click', function () { confirm(true) })
      decline.addEventListener('click', function () { confirm(false) })
    }
    row.appendChild(card)
    return row
  }

  function appendAssistant(text, extra) {
    var last = state.messages[state.messages.length - 1]
    var message = Object.assign({ role: 'assistant', text: text || '' }, extra || {})
    if (last && last.role === 'assistant' && !last.error && !extra) {
      last.text = (last.text || '') + (text || '')
    } else {
      state.messages.push(message)
    }
  }

  function onDelta(event) {
    if (!accept(event)) return
    state.typing = false
    appendAssistant(event.text || '')
    render()
  }

  function accept(event) {
    if (!event) return false
    if (state.session && event.session && event.session !== state.session) return false
    if (!state.session && event.session) state.session = event.session
    if (event.turn !== undefined && state.turn !== null && event.turn !== state.turn) return false
    return true
  }

  function onTool(event) {
    if (!accept(event)) return
    state.typing = false
    state.messages.push({ role: 'tool', call: event.call || {}, result: event.result, running: false })
    render()
  }

  function onPending(event) {
    if (!accept(event)) return
    state.typing = false
    if (event.action) {
      state.pending[event.action.id] = event.action
      state.messages.push({ role: 'pending', action: event.action, status: 'pending' })
    }
    render()
  }

  function onDone(event) {
    if (!accept(event)) return
    state.streaming = false
    state.typing = false
    render()
  }

  function onError(event) {
    if (event && event.session && state.session && event.session !== state.session) return
    state.streaming = false
    state.typing = false
    appendAssistant('请求失败 / Request failed: ' + String(event && event.error || 'unknown error'), { error: true })
    render()
  }

  function send() {
    var input = state.els.input
    var text = input ? input.value.trim() : ''
    if (!text || state.streaming) return
    input.value = ''
    autoGrow()
    state.messages.push({ role: 'user', text: text })
    state.streaming = true
    state.typing = true
    render()
    WB.api.chatSend(text, state.session).then(function (result) {
      if (result && result.session) state.session = result.session
      if (result && result.turn !== undefined) state.turn = result.turn
      if (!result || result.session === undefined) {
        // a synchronous fallback answer (rule parser) may come back inline
        if (result && typeof result.text === 'string') {
          appendAssistant(result.text)
          state.streaming = false
          state.typing = false
          render()
        }
      }
    }).catch(function (error) {
      state.streaming = false
      state.typing = false
      var message = error && error.status === 404
        ? '对话接口还没有就绪 / the chat endpoint is not available yet. 用 ?mock=1 预览。/ Add ?mock=1 to preview.'
        : String(error && error.message || error)
      appendAssistant(message, { error: true })
      render()
      WB.panel.output('chat', { status: 'error', title: '发送失败 / Send failed', error: message })
    })
  }

  function stop() {
    if (!state.streaming) return
    WB.api.chatStop(state.session).catch(function () {}).then(function () {
      state.streaming = false
      state.typing = false
      appendAssistant('已停止 / Stopped.')
      render()
    })
  }

  function newChat() {
    state.messages = []
    state.session = null
    state.turn = null
    state.streaming = false
    state.typing = false
    state.pending = {}
    render()
    if (state.els.input) state.els.input.focus()
  }

  function autoGrow() {
    var input = state.els.input
    if (!input) return
    input.style.height = 'auto'
    input.style.height = Math.min(140, input.scrollHeight) + 'px'
  }

  function showBanner(show, source) {
    var banner = state.els.banner
    if (!banner) return
    banner.hidden = !show
    if (show) {
      var text = banner.querySelector('.wb-chat-banner-text')
      if (text) {
        text.textContent = source === 'none'
          ? '没有配置 API Key，对话会退回规则解析器。 / No API key: chat falls back to the rule parser.'
          : 'API Key 未配置。 / API key is not configured.'
      }
    }
  }

  function mount(container) {
    var root = el('section', 'wb-chat')
    root.setAttribute('aria-label', 'Agent 对话 / Chat')

    var head = el('div', 'wb-chat-head')
    head.appendChild(el('span', 'wb-chat-title', 'Agent 对话 / Chat'))
    var newBtn = el('button', 'wb-icon-btn')
    newBtn.type = 'button'
    newBtn.title = '新对话 / New chat'
    newBtn.setAttribute('aria-label', '新对话 / New chat')
    newBtn.appendChild(WB.util.icon('plus'))
    newBtn.addEventListener('click', newChat)
    head.appendChild(newBtn)
    var stopBtn = el('button', 'wb-icon-btn')
    stopBtn.type = 'button'
    stopBtn.title = '停止 / Stop'
    stopBtn.setAttribute('aria-label', '停止 / Stop')
    stopBtn.appendChild(WB.util.icon('stop'))
    stopBtn.hidden = true
    stopBtn.addEventListener('click', stop)
    head.appendChild(stopBtn)
    root.appendChild(head)

    var banner = el('div', 'wb-chat-banner')
    banner.hidden = true
    banner.appendChild(el('span', 'wb-chat-banner-text', ''))
    var openSettings = el('button', null, '设置 / Settings')
    openSettings.type = 'button'
    openSettings.addEventListener('click', function () { WB.layout.selectView('settings') })
    banner.appendChild(openSettings)
    root.appendChild(banner)

    var list = el('div', 'wb-chat-list')
    list.setAttribute('role', 'log')
    list.setAttribute('aria-live', 'polite')
    root.appendChild(list)

    var compose = el('div', 'wb-chat-compose')
    var inputWrap = el('div', 'wb-chat-input-wrap')
    var input = document.createElement('textarea')
    input.className = 'wb-chat-input'
    input.rows = 2
    input.placeholder = '问点什么… / Ask something…  (Enter 发送 / send)'
    input.setAttribute('aria-label', '消息 / Message')
    input.addEventListener('input', autoGrow)
    input.addEventListener('keydown', function (event) {
      if (event.key === 'Enter' && !event.shiftKey && !event.isComposing) {
        event.preventDefault()
        send()
      }
    })
    inputWrap.appendChild(input)
    compose.appendChild(inputWrap)

    var bar = el('div', 'wb-chat-compose-bar')
    bar.appendChild(el('span', null, 'Enter 发送 · Shift+Enter 换行 / newline'))
    bar.appendChild(el('span', 'wb-spacer'))
    var sendBtn = el('button', 'wb-chat-send', '发送 / Send')
    sendBtn.type = 'button'
    sendBtn.addEventListener('click', send)
    bar.appendChild(sendBtn)
    compose.appendChild(bar)
    root.appendChild(compose)
    container.appendChild(root)

    state.els = { root: root, list: list, input: input, send: sendBtn, stop: stopBtn, banner: banner }
    state.mounted = true

    WB.bus.on('chat_delta', onDelta)
    WB.bus.on('chat_tool', onTool)
    WB.bus.on('chat_pending', onPending)
    WB.bus.on('chat_done', onDone)
    WB.bus.on('chat_error', onError)
    WB.bus.on('chat-settings', function (settings) { updateSettings(settings) })
    WB.bus.on('settings', function (settings) { updateSettings(settings) })

    function updateSettings(settings) {
      if (!settings) return
      state.hasKey = settings.has_key === true
      state.source = settings.source || (state.hasKey ? 'settings' : 'none')
      showBanner(!state.hasKey, state.source)
    }

    WB.api.settingsChat().then(updateSettings).catch(function (error) {
      if (error && error.status === 404) {
        // the endpoint is not there yet: do not nag with a banner, the chat
        // itself will explain the 404 when used.
        state.source = 'none'
        state.hasKey = true
        showBanner(false)
      }
    })

    WB.api.chatSeed().then(function (seed) {
      if (!Array.isArray(seed) || !seed.length) {
        render()
        return
      }
      seed.forEach(function (item) {
        if (item.role === 'tool') {
          state.messages.push({ role: 'tool', call: item.call, result: item.result })
        } else if (item.role === 'pending') {
          state.messages.push({ role: 'pending', action: item.action, status: 'pending' })
          if (item.action) state.pending[item.action.id] = item.action
        } else if (item.role === 'assistant' || item.role === 'user') {
          state.messages.push({ role: item.role, text: item.text })
        }
      })
      render()
    }).catch(function () { render() })

    render()
    autoGrow()
    return {
      root: root,
      send: send,
      stop: stop,
      newChat: newChat,
      messageCount: function () { return state.messages.length },
    }
  }

  return {
    mount: mount,
    state: state,
    newChat: newChat,
  }
})()
