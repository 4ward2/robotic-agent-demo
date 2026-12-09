/**
 * API adapters.  One interface, two transports:
 *
 *   httpApi(baseUrl, {routes})   HTTP against the Python console
 *                                ('/api/...', or '/robot/...' through the DSH host plugin)
 *   mcpAppsApi(bridge)           MCP Apps tools/call (arm_* tools)
 *
 * Shared surface:
 *   getState() getMotions() previewPlay(name, speed) play(name, speed)
 *   stop() resume() estop() cameraFrame(stream) getJob(id)
 *
 * Both adapters expose `hasHostApproval`: true when the host runs its own
 * approval path for tools/call (MCP Apps), false for plain HTTP, where the
 * panel asks with an inline confirm row instead.
 */

function raJoinUrl(base, path) {
  var root = typeof base === 'string' ? base.replace(/\/+$/, '') : ''
  return root + path
}

function raHttpJson(url, init, timeoutMs) {
  var options = Object.assign({ cache: 'no-store', credentials: 'omit' }, init || {})
  var controller = typeof AbortController === 'function' ? new AbortController() : null
  var timer = 0
  if (controller) {
    options.signal = controller.signal
    timer = setTimeout(function () {
      controller.abort()
    }, typeof timeoutMs === 'number' ? timeoutMs : 15000)
  }
  return fetch(url, options).then(function (response) {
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
        var failure = new Error(message)
        failure.status = response.status
        throw failure
      }
      if (payload === null) throw new Error('response was not JSON: ' + url)
      return payload
    })
  }).finally(function () {
    if (timer) clearTimeout(timer)
  })
}

// -- arm-skill rows ---------------------------------------------------------------

var RA_DOF_ZH = { 1: '一', 2: '二', 3: '三', 4: '四', 5: '五', 6: '六', 7: '七', 8: '八', 9: '九', 10: '十' }

function raDofLabel(joints) {
  var count = Number(joints)
  if (!Number.isFinite(count) || count < 1) return { zh: '轴数未知', en: 'unknown DoF' }
  return {
    zh: (RA_DOF_ZH[count] || String(count)) + '轴',
    en: count + '-DoF',
  }
}

function raArmRow(raw, iconFor) {
  var row = raIsObject(raw) ? raw : {}
  var joints = Number(row.joints)
  var dof = raIsObject(row.dof_label)
    ? { zh: String(row.dof_label.zh || ''), en: String(row.dof_label.en || '') }
    : raDofLabel(joints)
  var iconUrl = null
  if (typeof row.icon_data_uri === 'string' && row.icon_data_uri) iconUrl = row.icon_data_uri
  else if (row.icon && typeof iconFor === 'function') iconUrl = iconFor(row.id)
  return {
    id: String(row.id || ''),
    name: String(row.name || row.id || ''),
    vendor: typeof row.vendor === 'string' ? row.vendor : '',
    vendor_zh: typeof row.vendor_zh === 'string' ? row.vendor_zh : '',
    dof_label: dof,
    summary: raIsObject(row.summary) ? row.summary : {},
    enabled: row.enabled === true,
    source: typeof row.source === 'string' ? row.source : '',
    motions: Array.isArray(row.motions) ? row.motions.filter(function (name) { return typeof name === 'string' }) : null,
    joints: Number.isFinite(joints) ? joints : 0,
    icon_url: iconUrl,
  }
}

/** Accept both HTTP (`{arms, enabled}`) and MCP (`{available, enabled}`) replies. */
function raArmPayload(payload, iconFor) {
  var source = raIsObject(payload) ? payload : {}
  var rows = Array.isArray(source.arms) ? source.arms
    : Array.isArray(source.available) ? source.available
      : []
  var enabled = Array.isArray(source.enabled)
    ? source.enabled.filter(function (id) { return typeof id === 'string' })
    : []
  var arms = rows.map(function (raw) {
    var arm = raArmRow(raw, iconFor)
    if (enabled.indexOf(arm.id) >= 0) arm.enabled = true
    return arm
  })
  return { arms: arms, enabled: enabled }
}

function raFileBase64(file) {
  return new Promise(function (resolve, reject) {
    var reader = new FileReader()
    reader.onload = function () {
      var text = typeof reader.result === 'string' ? reader.result : ''
      var comma = text.indexOf(',')
      resolve(comma >= 0 ? text.slice(comma + 1) : text)
    }
    reader.onerror = function () {
      reject(reader.error || new Error('could not read the file'))
    }
    reader.readAsDataURL(file)
  })
}

function raHttpRaw(url, blob, contentType, timeoutMs) {
  var options = { method: 'POST', headers: { 'content-type': contentType }, body: blob, cache: 'no-store', credentials: 'omit' }
  var controller = typeof AbortController === 'function' ? new AbortController() : null
  var timer = 0
  if (controller) {
    options.signal = controller.signal
    timer = setTimeout(function () { controller.abort() }, typeof timeoutMs === 'number' ? timeoutMs : 60000)
  }
  return fetch(url, options).then(function (response) {
    return response.text().then(function (text) {
      var payload = null
      try {
        payload = text ? JSON.parse(text) : null
      } catch (error) {
        payload = null
      }
      if (!response.ok) {
        var failure = new Error(payload && typeof payload.error === 'string'
          ? payload.error
          : 'HTTP ' + response.status + ' ' + response.statusText)
        failure.status = response.status
        throw failure
      }
      if (payload === null) throw new Error('response was not JSON: ' + url)
      return payload
    })
  }).finally(function () {
    if (timer) clearTimeout(timer)
  })
}

/**
 * HTTP adapter.
 *   baseUrl  '' (same origin) or 'http://127.0.0.1:8080'
 *   routes   'api'   -> /api/state, /api/play, /camera.jpg   (Python console)
 *            'robot' -> /robot/state, /robot/play, /robot/camera.jpg (DSH plugin)
 */
function httpApi(baseUrl, options) {
  var opts = options || {}
  var base = typeof baseUrl === 'string' ? baseUrl : ''
  var routes = opts.routes === 'robot' ? 'robot' : 'api'
  var prefix = routes === 'robot' ? '/robot' : '/api'
  var cameraPath = routes === 'robot' ? '/robot/camera.jpg' : '/camera.jpg'
  var objectUrls = []

  function get(path) {
    return raHttpJson(raJoinUrl(base, path), { method: 'GET' }, opts.timeoutMs)
  }

  function post(path, body) {
    return raHttpJson(raJoinUrl(base, path), {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body || {}),
    }, opts.timeoutMs)
  }

  function iconUrl(id) {
    return raJoinUrl(base, prefix + '/arms/' + encodeURIComponent(String(id)) + '/icon')
  }

  function frame(stream) {
    var url = raJoinUrl(base, cameraPath) + '?stream=' + encodeURIComponent(stream === 'depth' ? 'depth' : 'color')
      + '&t=' + Date.now()
    var controller = typeof AbortController === 'function' ? new AbortController() : null
    var timer = 0
    if (controller) {
      timer = setTimeout(function () {
        controller.abort()
      }, typeof opts.cameraTimeoutMs === 'number' ? opts.cameraTimeoutMs : 4000)
    }
    return fetch(url, {
      cache: 'no-store',
      credentials: 'omit',
      signal: controller ? controller.signal : undefined,
    }).then(function (response) {
      if (!response.ok) return null
      return response.blob().then(function (blob) {
        if (!blob || blob.size === 0) return null
        var src = URL.createObjectURL(blob)
        objectUrls.push(src)
        // keep at most two frames alive (previous + current)
        while (objectUrls.length > 2) {
          var stale = objectUrls.shift()
          try {
            URL.revokeObjectURL(stale)
          } catch (error) {
            /* already revoked */
          }
        }
        return { src: src, stream: stream === 'depth' ? 'depth' : 'color' }
      })
    }).catch(function () {
      return null
    }).finally(function () {
      if (timer) clearTimeout(timer)
    })
  }

  return {
    kind: 'http',
    baseUrl: base,
    routes: routes,
    hasHostApproval: false,
    getState: function () { return get(prefix + '/state') },
    getMotions: function () { return get(prefix + '/motions') },
    arms: function () {
      return get(prefix + '/arms').then(function (payload) {
        return raArmPayload(payload, iconUrl)
      })
    },
    armIconUrl: iconUrl,
    selectArms: function (action, ids) {
      return post(prefix + '/arms/select', {
        action: typeof action === 'string' ? action : 'set',
        ids: Array.isArray(ids) ? ids : [],
      }).then(function (payload) {
        return raArmPayload(payload, iconUrl)
      })
    },
    importArm: function (file) {
      if (!file) return Promise.reject(new Error('no file selected'))
      return raHttpRaw(raJoinUrl(base, prefix + '/arms/import'), file, 'application/zip', 120000)
        .then(function (payload) {
          return raArmPayload(payload, iconUrl)
        })
    },
    removeArm: function (id) {
      return post(prefix + '/arms/' + encodeURIComponent(String(id)) + '/remove', {})
        .then(function (payload) {
          return raArmPayload(payload, iconUrl)
        })
    },
    previewPlay: function (name, speed) {
      return post(prefix + '/play', { name: name, speed: speed, execute: false })
    },
    play: function (name, speed) {
      return post(prefix + '/play', { name: name, speed: speed, execute: true })
    },
    stop: function () { return post(prefix + '/stop', {}) },
    resume: function () { return post(prefix + '/resume', {}) },
    estop: function () { return post(prefix + '/estop', {}) },
    cameraFrame: frame,
    getJob: function (id) {
      return get(prefix + '/job?id=' + encodeURIComponent(String(id)))
    },
    dispose: function () {
      objectUrls.splice(0).forEach(function (src) {
        try {
          URL.revokeObjectURL(src)
        } catch (error) {
          /* already revoked */
        }
      })
    },
  }
}

// -- MCP Apps adapter -------------------------------------------------------------

function raTextOf(content) {
  if (typeof content === 'string') return content
  if (Array.isArray(content)) {
    return content.filter(function (item) {
      return raIsObject(item) && item.type === 'text' && typeof item.text === 'string'
    }).map(function (item) {
      return item.text
    }).join('\n')
  }
  return ''
}

function raImageOf(content) {
  if (!Array.isArray(content)) return null
  for (var i = 0; i < content.length; i += 1) {
    var item = content[i]
    if (raIsObject(item) && item.type === 'image' && typeof item.data === 'string') {
      var mime = typeof item.mimeType === 'string' ? item.mimeType : 'image/jpeg'
      return 'data:' + mime + ';base64,' + item.data
    }
  }
  return null
}

function raToolErrorText(result) {
  var text = raTextOf(result && result.content)
  if (!text && result && result.structuredContent) {
    try {
      text = JSON.stringify(result.structuredContent)
    } catch (error) {
      text = ''
    }
  }
  return text || 'tool call failed'
}

function raToolPayload(result) {
  if (!raIsObject(result)) return {}
  if (raIsObject(result.structuredContent)) return result.structuredContent
  var text = raTextOf(result.content)
  if (text) {
    try {
      var parsed = JSON.parse(text)
      if (raIsObject(parsed)) return parsed
    } catch (error) {
      /* plain text answer: fall through */
    }
  }
  if (raIsObject(result.result)) return result.result
  return result
}

function raToolFailure(result) {
  if (!raIsObject(result)) return new Error('empty tool result')
  var text = raToolErrorText(result)
  var failure = new Error(text)
  if (!result.isError) return failure
  failure.code = /declin|denied|reject|refus|cancel|批准|拒绝/i.test(text) ? 'declined' : 'tool-error'
  failure.isError = true
  return failure
}

function mcpAppsApi(bridge) {
  function call(name, args, timeoutMs) {
    return bridge.callTool(name, args || {}, timeoutMs).then(function (result) {
      if (raIsObject(result) && result.isError) throw raToolFailure(result)
      return result
    })
  }

  function payload(name, args, timeoutMs) {
    return call(name, args, timeoutMs).then(raToolPayload)
  }

  return {
    kind: 'mcp',
    hasHostApproval: true,
    getState: function () { return payload('arm_state', {}, 20000) },
    getMotions: function () { return payload('arm_motions', {}, 20000) },
    arms: function () {
      return payload('arm_skills', {}, 20000).then(function (result) {
        return raArmPayload(result, null)
      })
    },
    armIconUrl: function () { return null },
    selectArms: function (action, ids) {
      return payload('arm_select_skills', {
        action: typeof action === 'string' ? action : 'set',
        ids: Array.isArray(ids) ? ids : [],
      }, 20000).then(function (result) {
        return raArmPayload(result, null)
      })
    },
    importArm: function (file) {
      if (!file) return Promise.reject(new Error('no file selected'))
      return raFileBase64(file).then(function (base64) {
        return payload('arm_import_skill', { zip_base64: base64 }, 120000)
      }).then(function (result) {
        return raArmPayload(result, null)
      })
    },
    previewPlay: function (name, speed) {
      return payload('arm_play_motion', { name: name, speed: speed, execute: false }, 60000)
    },
    play: function (name, speed) {
      // The host's own approval path gates this call. Playing a long recording
      // is synchronous on the MCP side, so allow well past the default timeout.
      return payload('arm_play_motion', { name: name, speed: speed, execute: true }, 300000)
    },
    stop: function () { return payload('arm_stop', {}, 20000) },
    resume: function () { return payload('arm_resume', {}, 20000) },
    estop: function () { return payload('arm_estop', {}, 20000) },
    cameraFrame: function (stream) {
      return call('arm_camera_frame', { stream: stream === 'depth' ? 'depth' : 'color' }, 25000).then(function (result) {
        var src = raImageOf(result && result.content)
        return src ? { src: src, stream: stream === 'depth' ? 'depth' : 'color' } : null
      }).catch(function () {
        return null
      })
    },
    getJob: function () {
      // The MCP server runs tool calls synchronously; the console job id does
      // not exist on this transport.
      return Promise.resolve({ job: null })
    },
    dispose: function () {},
  }
}
