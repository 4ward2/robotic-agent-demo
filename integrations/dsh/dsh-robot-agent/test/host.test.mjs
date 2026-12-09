import test from 'node:test'
import assert from 'node:assert/strict'
import { Writable } from 'node:stream'
import { EventEmitter, once } from 'node:events'
import http from 'node:http'

import { apply, __testing } from '../index.js'

const BASE = process.env.RA_CONSOLE_URL || 'http://127.0.0.1:8080'

async function readState(base = BASE) {
  try {
    const response = await fetch(`${base}/api/state`, { signal: AbortSignal.timeout(1500) })
    if (!response.ok) return null
    return await response.json()
  } catch {
    return null
  }
}

const initialState = await readState(BASE)
const liveReason = initialState
  ? false
  : `robot console not reachable at ${BASE}; start ra-console and ra-armd --backend sim`

function makeCtx(options = {}) {
  const tools = new Map()
  const guards = []
  const routes = []
  const effects = []
  const approval = {
    mode: options.approval ?? 'allowed-once',
    requests: [],
    async request(request) {
      this.requests.push(request)
      return this.mode
    },
  }
  const attachments = {
    images: [],
    async saveImage(input) {
      this.images.push(input)
      return {
        attachmentId: 'att_robot_test',
        mediaType: input.mediaType,
        bytes: input.data.length,
        width: 640,
        height: 480,
        name: input.name,
      }
    },
  }
  const connection = options.connection
  const ctx = {
    effects,
    guards,
    routes,
    approval,
    attachments,
    effect(execute, label) {
      const dispose = execute()
      effects.push({ label, dispose })
      return dispose
    },
    get(name) {
      return name === 'connection' ? connection : undefined
    },
    tools: {
      register(definition) {
        tools.set(definition.name, definition)
        return () => tools.delete(definition.name)
      },
      guard(guard) {
        guards.push(guard)
        return () => {
          const index = guards.indexOf(guard)
          if (index >= 0) guards.splice(index, 1)
        }
      },
    },
    webServer: {
      register(route) {
        routes.push(route)
        return () => {
          const index = routes.indexOf(route)
          if (index >= 0) routes.splice(index, 1)
        }
      },
    },
    disposeAll() {
      for (const effect of effects.reverse()) {
        if (typeof effect.dispose === 'function') effect.dispose()
      }
    },
  }
  ctx.toolMap = tools
  return ctx
}

async function withPlugin(options, callback) {
  const ctx = makeCtx(options)
  apply(ctx, { baseUrl: options.baseUrl ?? BASE, requestTimeoutMs: options.requestTimeoutMs ?? 5000 })
  try {
    return await callback(ctx)
  } finally {
    ctx.disposeAll()
  }
}

function execution(overrides = {}) {
  return {
    agent: { session: { id: 'test-session' } },
    callId: 'call-test-1',
    signal: new AbortController().signal,
    arguments: {},
    ...overrides,
  }
}

async function tool(ctx, name) {
  const definition = ctx.toolMap.get(name)
  assert.ok(definition, `tool ${name} should be registered`)
  return definition
}

function assertJointsClose(actual, expected, message) {
  assert.equal(actual.length, expected.length, message)
  for (let index = 0; index < actual.length; index += 1) {
    assert.ok(Math.abs(actual[index] - expected[index]) < 0.01, `${message} (J${index + 1})`)
  }
}

test('robot_state reads the live console', { skip: liveReason }, async () => {
  await withPlugin({}, async (ctx) => {
    const state = await (await tool(ctx, 'robot_state')).execute({}, execution())
    assert.equal(state.connected, true)
    assert.ok(Array.isArray(state.q_deg))
    assert.ok(state.q_deg.length >= 6)
    assert.ok(Array.isArray(state.soft_limits_deg))
  })
})

test('robot_say rejected approval does not move and asks with a bilingual reason', { skip: liveReason }, async () => {
  await withPlugin({ approval: 'rejected' }, async (ctx) => {
    const before = await readState()
    const result = await (await tool(ctx, 'robot_say')).execute(
      { instruction: '向上 2 厘米', speed_percent: 10 },
      execution({ arguments: { instruction: '向上 2 厘米', speed_percent: 10 } }),
    )
    assert.equal(result.ok, false)
    assert.equal(result.executed, false)
    assert.equal(result.decision, 'rejected')
    assert.equal(ctx.approval.requests.length, 1)
    assert.match(ctx.approval.requests[0].reason, /末端/)
    assert.match(ctx.approval.requests[0].reason, /end-effector/)
    const after = await readState()
    assertJointsClose(after.q_deg, before.q_deg, 'rejected approval must not move the arm')
  })
})

test('robot_say allowed approval executes and changes q_deg', { skip: liveReason }, async (t) => {
  const initial = await readState()
  if (initial.estopped || initial.fault || initial.dry_run) {
    t.skip(`robot is not movable: estopped=${initial.estopped} fault=${initial.fault} dry_run=${initial.dry_run}`)
    return
  }
  await withPlugin({ approval: 'allowed-once' }, async (ctx) => {
    const before = await readState()
    const args = { instruction: '向上 2 厘米', speed_percent: 10 }
    const result = await (await tool(ctx, 'robot_say')).execute(args, execution({ arguments: args }))
    assert.equal(result.executed, true)
    assert.equal(result.ok, true)
    assert.equal(ctx.approval.requests.length, 1)
    const after = await readState()
    assert.notDeepEqual(after.q_deg, before.q_deg)

    // Return to the starting neighbourhood so repeated runs do not walk away.
    const backArgs = { instruction: '向下 2 厘米', speed_percent: 10 }
    const back = await (await tool(ctx, 'robot_say')).execute(backArgs, execution({ arguments: backArgs }))
    assert.equal(back.executed, true)
    const restored = await readState()
    assert.ok(Math.abs(restored.q_deg[3] - before.q_deg[3]) < 2.5, 'restore motion should end near the start pose')
  })
})

test('robot_run_blocks validate checks a program without asking', { skip: liveReason }, async (t) => {
  const programs = await (await fetch(`${BASE}/api/blocks`, { signal: AbortSignal.timeout(3000) })).json()
  if (!(programs.programs || []).some((program) => program.name === 'square')) {
    t.skip('block program "square" is not installed')
    return
  }
  await withPlugin({ approval: 'rejected' }, async (ctx) => {
    const args = { name: 'square', mode: 'validate' }
    const result = await (await tool(ctx, 'robot_run_blocks')).execute(args, execution({ arguments: args }))
    assert.equal(result.ok, true)
    assert.equal(result.executed, false)
    assert.equal(result.mode, 'validate')
    assert.equal(result.preview.mode, 'validate')
    assert.equal(result.preview.valid, true)
    assert.equal(ctx.approval.requests.length, 0, 'validate must never ask for approval')
  })
})

test('robot_play_motion returns piper problems without asking', { skip: liveReason }, async (t) => {
  const state = await readState()
  if (state.model === 'piper') {
    t.skip('this arm is a piper; a piper motion has no joint-count mismatch to report')
    return
  }
  const motions = await (await fetch(`${BASE}/api/motions`, { signal: AbortSignal.timeout(3000) })).json()
  const piper = (motions.motions || []).find((motion) => motion.robot === 'piper')
  if (!piper) {
    t.skip('no piper motion is installed')
    return
  }
  await withPlugin({ approval: 'allowed-once' }, async (ctx) => {
    const args = { name: piper.name, speed: 0.5 }
    const result = await (await tool(ctx, 'robot_play_motion')).execute(args, execution({ arguments: args }))
    assert.equal(result.ok, false)
    assert.equal(result.executed, false)
    assert.ok(Array.isArray(result.preview.problems) && result.preview.problems.length > 0)
    assert.equal(ctx.approval.requests.length, 0, 'a bad preview must not ask for approval')
  })
})

test('robot_look saves a color frame through attachments', { skip: liveReason }, async (t) => {
  await withPlugin({}, async (ctx) => {
    const definition = await tool(ctx, 'robot_look')
    let value
    try {
      value = await definition.execute({ stream: 'color' }, execution({ arguments: { stream: 'color' } }))
    } catch (error) {
      if (error && error.status === 503) {
        t.skip('camera has no frame; start ra-camera-replay and retry')
        return
      }
      throw error
    }
    assert.equal(value.ok, true)
    assert.equal(ctx.attachments.images.length, 1)
    assert.equal(ctx.attachments.images[0].mediaType, 'image/jpeg')
    assert.equal(value.image.attachmentId, 'att_robot_test')
    const content = definition.output.render({ stream: 'color' }, value)
    assert.ok(content.some((block) => block.type === 'image'))
    assert.ok(content.some((block) => block.type === 'text'))
  })
})

test('robot_look renders an image block against a stub camera backend', async () => {
  const server = http.createServer((req, res) => {
    if (req.url && req.url.startsWith('/camera.jpg')) {
      const jpeg = Buffer.from([0xff, 0xd8, 0xff, 0xd9])
      res.writeHead(200, { 'content-type': 'image/jpeg', 'content-length': String(jpeg.length) })
      res.end(jpeg)
      return
    }
    res.writeHead(503, { 'content-type': 'application/json' })
    res.end(JSON.stringify({ error: 'no frame yet' }))
  })
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve))
  const { port } = server.address()
  try {
    await withPlugin({ baseUrl: `http://127.0.0.1:${port}` }, async (ctx) => {
      const definition = await tool(ctx, 'robot_look')
      const value = await definition.execute({ stream: 'depth' }, execution({ arguments: { stream: 'depth' } }))
      assert.equal(value.ok, true)
      assert.equal(value.stream, 'depth')
      assert.equal(ctx.attachments.images.length, 1)
      const content = definition.output.render({ stream: 'depth' }, value)
      assert.ok(content.some((block) => block.type === 'image' && block.attachment.attachmentId === 'att_robot_test'))
    })
  } finally {
    await new Promise((resolve) => server.close(resolve))
  }
})

test('the monotonic guard denies motion while cached state is unsafe', async () => {
  await withPlugin({}, async (ctx) => {
    ctx.disposeAll()
    assert.equal(ctx.guards.length, 1)
    const guard = ctx.guards[0]

    __testing.setCachedState({ connected: true, estopped: true, fault: null, dry_run: false })
    assert.match(guard({ name: 'robot_say', arguments: { instruction: '向上 2 厘米' } }), /E-STOP/)
    assert.match(guard({ name: 'robot_play_motion', arguments: { name: 'piper-short-3s' } }), /E-STOP/)
    assert.match(guard({ name: 'robot_run_blocks', arguments: { name: 'square', mode: 'execute' } }), /E-STOP/)
    assert.equal(guard({ name: 'robot_run_blocks', arguments: { name: 'square', mode: 'validate' } }), undefined)
    assert.equal(guard({ name: 'robot_state', arguments: {} }), undefined)

    __testing.setCachedState({ connected: true, estopped: false, fault: 'servo overheat', dry_run: false })
    assert.match(guard({ name: 'robot_say', arguments: { instruction: 'up' } }), /fault/)

    __testing.setCachedState({ connected: true, estopped: false, fault: null, dry_run: true })
    assert.match(guard({ name: 'robot_say', arguments: { instruction: 'up' } }), /dry-run/)

    __testing.setCachedState({ connected: false })
    assert.match(guard({ name: 'robot_play_motion', arguments: { name: 'x' } }), /not connected/)

    __testing.setCachedState(null)
  })
})

test('the /robot prefix route proxies /robot/state with auth and no-store', async () => {
  await withPlugin({ connection: { requestRejection: () => undefined } }, async (ctx) => {
    const route = ctx.routes.find((item) => item.path === '/robot' && item.kind === 'prefix')
    assert.ok(route, '/robot prefix route should be registered')

    const chunks = []
    const response = new Writable({
      write(chunk, _encoding, callback) {
        chunks.push(Buffer.from(chunk))
        callback()
      },
    })
    response.writeHead = (status, headers) => {
      response.statusCode = status
      response.headers = headers
    }
    const finished = once(response, 'finish')
    route.handler({
      method: 'GET',
      url: '/robot/state',
      headers: {},
      socket: { remoteAddress: '127.0.0.1' },
      on() {},
    }, response)
    await finished
    assert.equal(response.statusCode, 200)
    assert.match(response.headers['content-type'], /application\/json/)
    assert.equal(response.headers['cache-control'], 'no-store')
    const body = JSON.parse(Buffer.concat(chunks).toString('utf8'))
    assert.equal(body.connected, true)

    const denied = new Writable({
      write(_chunk, _encoding, callback) {
        callback()
      },
    })
    denied.writeHead = (status, headers) => {
      denied.statusCode = status
      denied.headers = headers
    }
    const deniedDone = once(denied, 'finish')
    route.handler({
      method: 'GET',
      url: '/robot/state',
      headers: {},
      socket: { remoteAddress: '10.0.0.5' },
      on() {},
    }, denied)
    await deniedDone
    // The plugin's injected connection accepted everything; the loopback rule
    // is only a fallback, so this request still succeeds. A rejecting
    // connection is exercised by a separate plugin instance below.
    assert.equal(denied.statusCode, 200)
  })
})

test('/robot rejects a connection service refusal', async () => {
  await withPlugin({ connection: { requestRejection: () => 401 } }, async (ctx) => {
    const route = ctx.routes.find((item) => item.path === '/robot')
    assert.ok(route)
    const chunks = []
    const response = new Writable({
      write(chunk, _encoding, callback) {
        chunks.push(Buffer.from(chunk))
        callback()
      },
    })
    response.writeHead = (status, headers) => {
      response.statusCode = status
      response.headers = headers
    }
    const finished = once(response, 'finish')
    route.handler({
      method: 'GET',
      url: '/robot/state',
      headers: {},
      socket: { remoteAddress: '127.0.0.1' },
      on() {},
    }, response)
    await finished
    assert.equal(response.statusCode, 401)
    assert.equal(Buffer.concat(chunks).toString('utf8'), 'unauthorized')
  })
})

test('the /robot prefix route forwards POST /robot/play and previews it', { skip: liveReason }, async () => {
  await withPlugin({}, async (ctx) => {
    const route = ctx.routes.find((item) => item.path === '/robot' && item.kind === 'prefix')
    assert.ok(route, '/robot prefix route should be registered')

    const chunks = []
    const response = new Writable({
      write(chunk, _encoding, callback) {
        chunks.push(Buffer.from(chunk))
        callback()
      },
    })
    response.writeHead = (status, headers) => {
      response.statusCode = status
      response.headers = headers
    }
    const finished = once(response, 'finish')
    const request = new EventEmitter()
    request.method = 'POST'
    request.url = '/robot/play'
    request.headers = { 'content-type': 'application/json' }
    request.socket = { remoteAddress: '127.0.0.1' }
    request.complete = true
    route.handler(request, response)
    setImmediate(() => {
      request.emit('data', Buffer.from(JSON.stringify({ name: 'nero-pick-demo', speed: 0.5, execute: false })))
      request.emit('end')
    })
    await finished

    assert.equal(response.statusCode, 200)
    const body = JSON.parse(Buffer.concat(chunks).toString('utf8'))
    assert.notEqual(body.executed, true, 'a preview must not move the arm')
    assert.equal(body.ok, true)
    assert.ok(body.play_time_s > 0)
    assert.ok(body.motion && body.motion.name === 'nero-pick-demo')
  })
})

// -- arm skills ------------------------------------------------------------------
const ARM_ROWS = [
  {
    id: 'nero', name: 'AgileX NERO', vendor: 'AgileX Robotics', vendor_zh: '松灵',
    dof_label: { zh: '七轴', en: '7-DoF' },
    summary: { zh: '七轴协作机械臂', en: '7-DoF arm' },
    source: 'builtin', joints: 7, motions: ['nero-pick-demo'],
  },
  {
    id: 'piper', name: 'AgileX Piper', vendor: 'AgileX Robotics', vendor_zh: '松灵',
    dof_label: { zh: '六轴', en: '6-DoF' },
    summary: { zh: '六轴轻量机械臂', en: '6-DoF arm' },
    source: 'builtin', joints: 6, motions: ['piper-short-3s'],
  },
]

async function startArmStub() {
  const seen = { select: [], importBytes: 0 }
  const server = http.createServer((req, res) => {
    const url = new URL(req.url || '/', 'http://127.0.0.1')
    if (url.pathname === '/api/state') {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ connected: true, q_deg: [0, 0, 0, 0, 0, 0, 0], model: 'nero' }))
      return
    }
    if (url.pathname === '/api/arms') {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ arms: ARM_ROWS, enabled: ['nero'] }))
      return
    }
    if (url.pathname === '/api/arms/nero/skill') {
      res.writeHead(200, { 'content-type': 'text/markdown; charset=utf-8' })
      res.end('---\nname: nero-arm\ndescription: NERO guide.\n---\n\n# NERO\n')
      return
    }
    if (url.pathname === '/api/arms/nero/icon') {
      const svg = Buffer.from('<svg xmlns="http://www.w3.org/2000/svg"/>')
      res.writeHead(200, { 'content-type': 'image/svg+xml', 'content-length': String(svg.length) })
      res.end(svg)
      return
    }
    if (url.pathname === '/api/arms/select' && req.method === 'POST') {
      const chunks = []
      req.on('data', (chunk) => chunks.push(chunk))
      req.on('end', () => {
        const body = JSON.parse(Buffer.concat(chunks).toString('utf8') || '{}')
        seen.select.push(body)
        const enabled = body.action === 'none' ? [] : (Array.isArray(body.ids) && body.ids.length
          ? body.ids
          : ARM_ROWS.map((arm) => arm.id))
        res.writeHead(200, { 'content-type': 'application/json' })
        res.end(JSON.stringify({ ok: true, enabled, arms: ARM_ROWS }))
      })
      return
    }
    if (url.pathname === '/api/arms/demo-arm/remove' && req.method === 'POST') {
      res.writeHead(200, { 'content-type': 'application/json' })
      res.end(JSON.stringify({ ok: true, enabled: [], arms: ARM_ROWS }))
      return
    }
    if (url.pathname === '/api/arms/import' && req.method === 'POST') {
      const chunks = []
      req.on('data', (chunk) => chunks.push(chunk))
      req.on('end', () => {
        seen.importBytes = Buffer.concat(chunks).length
        res.writeHead(200, { 'content-type': 'application/json' })
        res.end(JSON.stringify({
          ok: true,
          arm: { id: 'demo-arm', name: 'Demo Arm', vendor_zh: '演示', dof_label: { zh: '二轴', en: '2-DoF' }, source: 'imported' },
          arms: armRowsWithDemo(),
          enabled: ['nero'],
        }))
      })
      return
    }
    res.writeHead(404, { 'content-type': 'application/json' })
    res.end(JSON.stringify({ error: 'not found' }))
  })
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve))
  return { server, seen, baseUrl: `http://127.0.0.1:${server.address().port}` }
}

function armRowsWithDemo() {
  return ARM_ROWS.concat([{
    id: 'demo-arm', name: 'Demo Arm', vendor: 'Demo Vendor', vendor_zh: '演示',
    dof_label: { zh: '二轴', en: '2-DoF' }, summary: { zh: '演示臂', en: 'demo arm' },
    source: 'imported', joints: 2, motions: [],
  }])
}

async function callRoute(route, { method = 'GET', url = '/robot/arms', body, headers = {} } = {}) {
  const chunks = []
  const response = new Writable({
    write(chunk, _encoding, callback) {
      chunks.push(Buffer.from(chunk))
      callback()
    },
  })
  response.writeHead = (status, responseHeaders) => {
    response.statusCode = status
    response.headers = responseHeaders
  }
  const finished = once(response, 'finish')
  let request
  if (body === undefined) {
    request = { method, url, headers, socket: { remoteAddress: '127.0.0.1' }, on() {}, complete: true }
  } else {
    request = new EventEmitter()
    request.method = method
    request.url = url
    request.headers = headers
    request.socket = { remoteAddress: '127.0.0.1' }
    request.complete = true
  }
  route.handler(request, response)
  if (body !== undefined) {
    setImmediate(() => {
      request.emit('data', Buffer.isBuffer(body) ? body : Buffer.from(body))
      request.emit('end')
    })
  }
  await finished
  return { status: response.statusCode, headers: response.headers, body: Buffer.concat(chunks) }
}

test('robot_skills lists compact rows without approval', async (t) => {
  const stub = await startArmStub()
  try {
    await withPlugin({ baseUrl: stub.baseUrl }, async (ctx) => {
      const value = await (await tool(ctx, 'robot_skills')).execute({}, execution())
      assert.deepEqual(value.enabled, ['nero'])
      const nero = value.available.find((arm) => arm.id === 'nero')
      assert.equal(nero.vendor_zh, '松灵')
      assert.deepEqual(nero.dof_label, { zh: '七轴', en: '7-DoF' })
      assert.equal(nero.enabled, true)
      assert.equal(value.available.find((arm) => arm.id === 'piper').enabled, false)
      assert.equal(ctx.approval.requests.length, 0, 'listing skills must not ask for approval')
    })
  } finally {
    await new Promise((resolve) => stub.server.close(resolve))
  }
})

test('robot_load_skill returns the guide only for an enabled skill', async (t) => {
  const stub = await startArmStub()
  try {
    await withPlugin({ baseUrl: stub.baseUrl }, async (ctx) => {
      const definition = await tool(ctx, 'robot_load_skill')
      const loaded = await definition.execute({ id: 'nero' }, execution({ arguments: { id: 'nero' } }))
      assert.equal(loaded.ok, true)
      assert.match(loaded.skill, /name: nero-arm/)
      const rendered = definition.output.render({ id: 'nero' }, loaded)
      assert.ok(Array.isArray(rendered) && rendered[0].type === 'text')
      assert.match(rendered[0].text, /name: nero-arm/)

      const refused = await definition.execute({ id: 'piper' }, execution({ arguments: { id: 'piper' } }))
      assert.equal(refused.ok, false)
      assert.match(refused.error, /not enabled/)
      assert.equal(ctx.approval.requests.length, 0)
    })
  } finally {
    await new Promise((resolve) => stub.server.close(resolve))
  }
})

test('robot_select_skills posts the action and returns the refreshed list', async (t) => {
  const stub = await startArmStub()
  try {
    await withPlugin({ baseUrl: stub.baseUrl }, async (ctx) => {
      const definition = await tool(ctx, 'robot_select_skills')
      const value = await definition.execute(
        { action: 'set', ids: ['piper'] },
        execution({ arguments: { action: 'set', ids: ['piper'] } }),
      )
      assert.deepEqual(stub.seen.select[0], { action: 'set', ids: ['piper'] })
      assert.deepEqual(value.enabled, ['piper'])
      assert.equal(ctx.approval.requests.length, 0, 'selection must not ask for approval')
    })
  } finally {
    await new Promise((resolve) => stub.server.close(resolve))
  }
})

test('the /robot proxy serves arm lists, icons, skills and imports', async (t) => {
  const stub = await startArmStub()
  try {
    await withPlugin({ baseUrl: stub.baseUrl }, async (ctx) => {
      const route = ctx.routes.find((item) => item.path === '/robot' && item.kind === 'prefix')
      assert.ok(route)

      const list = await callRoute(route, { url: '/robot/arms' })
      assert.equal(list.status, 200)
      assert.match(list.headers['content-type'], /application\/json/)
      assert.equal(list.headers['cache-control'], 'no-store')
      assert.deepEqual(JSON.parse(list.body.toString('utf8')).enabled, ['nero'])

      const icon = await callRoute(route, { url: '/robot/arms/nero/icon' })
      assert.equal(icon.status, 200)
      assert.equal(icon.headers['content-type'], 'image/svg+xml')
      assert.match(icon.body.toString('utf8'), /<svg/)

      
      const skill = await callRoute(route, { url: '/robot/arms/nero/skill' })
      assert.equal(skill.status, 200)
      assert.match(skill.headers['content-type'], /text\/markdown/)
      assert.match(skill.body.toString('utf8'), /nero-arm/)

      const selected = await callRoute(route, {
        method: 'POST',
        url: '/robot/arms/select',
        headers: { 'content-type': 'application/json' },
        body: JSON.stringify({ action: 'set', ids: ['piper'] }),
      })
      assert.equal(selected.status, 200)
      assert.deepEqual(stub.seen.select[0], { action: 'set', ids: ['piper'] })

      const zip = Buffer.from('PKdemo')
      const imported = await callRoute(route, {
        method: 'POST',
        url: '/robot/arms/import',
        headers: { 'content-type': 'application/zip' },
        body: zip,
      })
      assert.equal(imported.status, 200)
      assert.equal(stub.seen.importBytes, zip.length)
      assert.equal(JSON.parse(imported.body.toString('utf8')).arm.id, 'demo-arm')

      const removed = await callRoute(route, {
        method: 'POST',
        url: '/robot/arms/demo-arm/remove',
        headers: { 'content-type': 'application/json' },
        body: JSON.stringify({}),
      })
      assert.equal(removed.status, 200)
    })
  } finally {
    await new Promise((resolve) => stub.server.close(resolve))
  }
})
