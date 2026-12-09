/**
 * Markdown document tab: algorithm documents and arm skill documents.
 * The text arrives from the API; the markdown renderer never evaluates HTML.
 */

WB.editorFactory.doc = (function () {
  var el = WB.util.el

  function create(spec) {
    var payload = spec.payload || {}
    var root = el('div', 'wb-doc')
    var inner = el('div', 'wb-doc-inner')
    root.appendChild(inner)

    var title = el('h1', 'wb-doc-title', payload.title || spec.title || '文档 / Document')
    inner.appendChild(title)
    var sub = el('div', 'wb-doc-sub', payload.subtitle || '')
    inner.appendChild(sub)
    var prose = el('div', 'wb-prose')
    inner.appendChild(prose)

    var disposed = false
    var loaded = false

    function showText(text) {
      WB.util.clear(prose)
      if (!text) {
        prose.appendChild(el('p', 'wb-faint', '空文档 / Empty document'))
        return
      }
      prose.appendChild(WB.markdown.render(text))
    }

    if (typeof payload.text === 'string') {
      showText(payload.text)
      loaded = true
    } else {
      prose.appendChild(el('p', 'wb-faint', '正在读取… / Loading…'))
    }

    function load() {
      if (loaded || disposed || !payload.url) return
      loaded = true
      var request = payload.url.indexOf('algo:') === 0
        ? WB.api.algoDoc(payload.url.slice(5))
        : payload.url.indexOf('arm:') === 0
          ? WB.api.armSkill(payload.url.slice(4))
          : Promise.reject(new Error('unknown document source'))
      request.then(function (text) {
        if (disposed) return
        showText(text)
      }).catch(function (error) {
        if (disposed) return
        WB.util.clear(prose)
        var status = error && error.status
        prose.appendChild(el('p', 'wb-inline-error', status === 404
          ? '没有这个文档，或接口还没有就绪 / No such document, or the endpoint is not available yet.'
          : '读取失败 / Could not load the document: ' + String(error && error.message || error)))
      })
    }

    if (!payload.text) {
      var unsubscribe = null
      return {
        element: root,
        onShow: function () { load() },
        onHide: function () {},
        dispose: function () {
          disposed = true
          if (unsubscribe) unsubscribe()
        },
      }
    }

    return {
      element: root,
      onShow: function () {},
      onHide: function () {},
      dispose: function () { disposed = true },
    }
  }

  return { create: create }
})()
