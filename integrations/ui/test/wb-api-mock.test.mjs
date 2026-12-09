/**
 * (3) The ?mock=1 layer must return the shapes declared in
 * .venv/delegate/workbench-contract.md for /api/algos, /api/programs, /api/logs
 * and the chat events.
 *
 * Contract excerpts under test:
 *   GET /api/algos    -> {algos: [AlgoRow], enabled: [ids]}
 *     AlgoRow = {id, name, kind: "vision"|"policy"|"builtin", vendor, version,
 *       license, summary: {zh,en}, tags: [..],
 *       status: "ready"|"missing-weights"|"missing-deps"|"interface-only"|"error",
 *       status_detail, enabled, source: "builtin"|"imported", has_icon, error?}
 *   GET /api/programs -> {programs: [{name, source: "example"|"user", updated}]}
 *   GET /api/programs/<name> -> {name, source, program, workspace}
 *   GET /api/logs     -> {logs: [...]} ring buffer of the same records the SSE
 *     stream carries: {type:"log", ts, level: "info"|"warn"|"error",
 *     source: "broker"|"job"|"chat"|"camera"|"ui", text}
 *   POST /api/chat    -> {session, turn}; the turn streams over /api/events as
 *     {type:"chat_delta", session, turn, text}
 *     {type:"chat_tool", session, turn, call:{id,name,args}, result}
 *     {type:"chat_pending", session, turn, action:{id, tool, args, preview}}
 *     {type:"chat_done", session, turn} | {type:"chat_error", session, turn, error}
 */

import test from 'node:test'
import assert from 'node:assert/strict'

import { loadWorkbench, plain, waitFor } from './helpers/env.mjs'

const { WB } = loadWorkbench()
WB.mock = true

const ALGO_KINDS = new Set(['vision', 'policy', 'builtin'])
const ALGO_STATUSES = new Set(['ready', 'missing-weights', 'missing-deps', 'interface-only', 'error'])
const ALGO_SOURCES = new Set(['builtin', 'imported'])
const LOG_LEVELS = new Set(['info', 'warn', 'error'])
const LOG_SOURCES = new Set(['broker', 'job', 'chat', 'camera', 'ui'])
const CHAT_EVENT_TYPES = new Set([
  'chat_delta', 'chat_tool', 'chat_pending', 'chat_done', 'chat_error',
])

function checkAlgoRow(row, label, violations) {
  const need = (ok, message) => { if (!ok) violations.push(`${label}: ${message}`) }
  need(typeof row.id === 'string' && row.id.length > 0, 'id must be a non-empty string')
  need(typeof row.name === 'string', 'name must be a string')
  need(ALGO_KINDS.has(row.kind), `kind ${JSON.stringify(row.kind)} not in ${[...ALGO_KINDS]}`)
  need(typeof row.vendor === 'string', 'vendor must be a string')
  need(typeof row.version === 'string', 'version must be a string')
  need(typeof row.license === 'string', 'license must be a string')
  need(row.summary && typeof row.summary.zh === 'string' && typeof row.summary.en === 'string',
    'summary must be {zh, en} strings')
  need(Array.isArray(row.tags) && row.tags.every((tag) => typeof tag === 'string'),
    'tags must be an array of strings')
  need(ALGO_STATUSES.has(row.status), `status ${JSON.stringify(row.status)} not in ${[...ALGO_STATUSES]}`)
  need(typeof row.status_detail === 'string', 'status_detail must be a string')
  need(typeof row.enabled === 'boolean', 'enabled must be a boolean')
  need(ALGO_SOURCES.has(row.source), `source ${JSON.stringify(row.source)} not in ${[...ALGO_SOURCES]}`)
  need(typeof row.has_icon === 'boolean', 'has_icon must be a boolean')
  if ('error' in row) need(typeof row.error === 'string', 'error must be a string when present')
}

test('GET /api/algos matches the contract AlgoRow shape', async () => {
  const payload = await WB.api.algos()
  assert.deepEqual(Object.keys(payload).sort(), ['algos', 'enabled'])
  assert.ok(Array.isArray(payload.algos) && payload.algos.length > 0)
  assert.ok(Array.isArray(payload.enabled))

  const violations = []
  const ids = new Set()
  payload.algos.forEach((row, index) => {
    checkAlgoRow(row, `algos[${index}]`, violations)
    if (ids.has(row.id)) violations.push(`algos[${index}]: duplicate id ${row.id}`)
    ids.add(row.id)
    const listed = payload.enabled.includes(row.id)
    if (row.enabled !== listed) {
      violations.push(`algos[${index}] (${row.id}): row.enabled=${row.enabled} disagrees with enabled list`)
    }
  })
  for (const id of payload.enabled) {
    if (!ids.has(id)) violations.push(`enabled lists unknown id ${id}`)
  }
  assert.deepEqual(violations, [])
})

test('GET /api/programs matches the contract program-list shape', async () => {
  const payload = await WB.api.programs()
  assert.deepEqual(Object.keys(payload), ['programs'])
  assert.ok(Array.isArray(payload.programs) && payload.programs.length > 0)

  const violations = []
  const names = new Set()
  payload.programs.forEach((row, index) => {
    const label = `programs[${index}]`
    if (typeof row.name !== 'string' || !row.name) violations.push(`${label}: name must be a non-empty string`)
    if (row.source !== 'example' && row.source !== 'user') {
      violations.push(`${label}: source ${JSON.stringify(row.source)} not in ["example","user"]`)
    }
    if (!('updated' in row)) violations.push(`${label}: missing updated`)
    else if (row.updated !== null && typeof row.updated !== 'number') {
      violations.push(`${label}: updated must be a number or null`)
    }
    if (names.has(row.name)) violations.push(`${label}: duplicate name ${row.name}`)
    names.add(row.name)
  })
  assert.deepEqual(violations, [])
  for (const name of ['square', 'blind-distance', 'pick-if-seen', 'turn-and-return']) {
    assert.ok(names.has(name), `examples listing must include ${name}`)
  }
})

test('GET /api/programs/<name> matches the contract program shape', async () => {
  const payload = await WB.api.program('square')
  assert.deepEqual(Object.keys(payload).sort(), ['name', 'program', 'source', 'workspace'])
  assert.equal(payload.name, 'square')
  assert.equal(payload.source, 'example')
  assert.equal(payload.program.version, 1)
  assert.ok(Array.isArray(payload.program.blocks))
  assert.equal(payload.workspace, null)
})

test('GET /api/logs records match the contract log record shape', async () => {
  const payload = await WB.api.logs(200)
  assert.deepEqual(Object.keys(payload), ['logs'])
  assert.ok(Array.isArray(payload.logs) && payload.logs.length > 0)

  const violations = []
  payload.logs.forEach((row, index) => {
    const label = `logs[${index}]`
    // Contract: the ring buffer holds the same records the SSE stream carries,
    // i.e. {type:"log", ts, level, source, text}.
    if (row.type !== 'log') {
      violations.push(`${label}: type === ${JSON.stringify(row.type)}, expected "log"`)
    }
    if (typeof row.ts !== 'number') violations.push(`${label}: ts must be a number`)
    if (!LOG_LEVELS.has(row.level)) {
      violations.push(`${label}: level ${JSON.stringify(row.level)} not in ${[...LOG_LEVELS]}`)
    }
    if (!LOG_SOURCES.has(row.source)) {
      violations.push(`${label}: source ${JSON.stringify(row.source)} not in ${[...LOG_SOURCES]}`)
    }
    if (typeof row.text !== 'string') violations.push(`${label}: text must be a string`)
  })

  assert.deepEqual(violations, [])
})

test('POST /api/chat returns {session, turn} and streams contract-shaped events', async () => {
  const events = []
  const subscriptions = [...CHAT_EVENT_TYPES].map((type) => WB.bus.on(type, (payload) => {
    events.push({ channel: type, payload })
  }))
  try {
    const response = await WB.api.chatSend('把方块向左移动 20 毫米 / move the block 20 mm left')
    assert.equal(typeof response.session, 'string')
    assert.equal(typeof response.turn, 'number')

    await waitFor(() => events.some((event) => event.channel === 'chat_done'), 8000)
    assert.ok(events.length >= 4, `expected a full turn, saw ${events.length} events`)

    const violations = []
    for (const { channel, payload } of events) {
      const label = channel
      if (!CHAT_EVENT_TYPES.has(channel)) violations.push(`${label}: undeclared event type`)
      if (payload.type !== channel) {
        violations.push(`${label}: payload.type === ${JSON.stringify(payload.type)}, expected ${JSON.stringify(channel)}`)
      }
      if (typeof payload.session !== 'string') violations.push(`${label}: session must be a string`)
      if (typeof payload.turn !== 'number') violations.push(`${label}: turn must be a number`)

      if (channel === 'chat_delta') {
        if (typeof payload.text !== 'string') violations.push(`${label}: text must be a string`)
      }
      if (channel === 'chat_tool') {
        const call = payload.call
        if (!call || typeof call.id !== 'string' || typeof call.name !== 'string' || typeof call.args !== 'object') {
          violations.push(`${label}: call must be {id: string, name: string, args: object}`)
        }
        if (!('result' in payload)) violations.push(`${label}: missing result`)
      }
      if (channel === 'chat_pending') {
        const action = payload.action
        if (!action || typeof action.id !== 'string' || typeof action.tool !== 'string') {
          violations.push(`${label}: action must be {id: string, tool: string, args, preview}`)
        } else {
          if (typeof action.args !== 'object' || action.args === null) violations.push(`${label}: action.args must be an object`)
          if (typeof action.preview !== 'object' || action.preview === null) {
            violations.push(`${label}: action.preview must be an object`)
          }
        }
      }
      if (channel === 'chat_error' && typeof payload.error !== 'string') {
        violations.push(`${label}: error must be a string`)
      }
    }

    assert.deepEqual(violations, [])
  } finally {
    subscriptions.forEach((unsubscribe) => unsubscribe())
  }
})

test('the mock layer hands /api/algos and /api/programs to itself without fetch', async () => {
  // Guards the harness: if a request ever escaped to fetch() the test would
  // fail with "network is disabled in tests".
  assert.equal(WB.mockApi.handles('/api/algos?x=1'), true)
  assert.equal(WB.mockApi.handles('/api/programs/square'), true)
  assert.equal(WB.mockApi.handles('/api/logs?limit=200'), true)
  assert.equal(WB.mockApi.handles('/api/chat/confirm'), true)
  const rows = plain(await WB.api.programs())
  assert.ok(rows.programs.length >= 5)
})
