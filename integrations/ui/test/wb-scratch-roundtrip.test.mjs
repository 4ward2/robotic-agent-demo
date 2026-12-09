/**
 * (1) Round-trip: program JSON -> workspace serialization (programToState) ->
 * fake Blockly workspace -> program (generate) must be equivalent.
 *
 * Every examples/blocks/*.json program except *-scene.json is exercised.
 */

import test from 'node:test'
import assert from 'node:assert/strict'
import { readdirSync, readFileSync } from 'node:fs'
import { join } from 'node:path'

import { EXAMPLES_DIR, loadWorkbench, plain } from './helpers/env.mjs'
import { generateFromProgram, loadWorkspaceState, makeFakeBlockly } from './helpers/fake-blockly.mjs'

const { WB } = loadWorkbench()
const scratch = WB.editorFactory.scratch

const exampleFiles = readdirSync(EXAMPLES_DIR)
  .filter((name) => name.endsWith('.json') && !name.endsWith('-scene.json'))
  .sort()

function loadExample(name) {
  return JSON.parse(readFileSync(join(EXAMPLES_DIR, name), 'utf8'))
}

/** Normalize away generator-filled defaults (absent then/else/do mean []). */
function normalizeStep(step) {
  const copy = { ...step }
  if ('if' in copy) {
    copy.then = Array.isArray(copy.then) ? copy.then.map(normalizeStep) : []
    copy.else = Array.isArray(copy.else) ? copy.else.map(normalizeStep) : []
  }
  if ('until' in copy) {
    copy['do'] = Array.isArray(copy['do']) ? copy['do'].map(normalizeStep) : []
  }
  return copy
}

function normalizeProgram(program) {
  return {
    version: program.version,
    blocks: (program.blocks || []).map(normalizeStep),
  }
}

test('scratch editor exposes the generator and the loader', () => {
  assert.equal(typeof scratch.generate, 'function')
  assert.equal(typeof scratch.programToState, 'function')
})

test('example programs cover the expected names', () => {
  for (const name of ['square', 'blind-distance', 'pick-if-seen', 'turn-and-return']) {
    assert.ok(exampleFiles.includes(`${name}.json`), `missing examples/blocks/${name}.json`)
  }
  assert.ok(!exampleFiles.some((name) => name.endsWith('-scene.json')), 'scene files must be skipped')
})

test('program -> workspace serialization -> program round-trips for every example', async (t) => {
  assert.ok(exampleFiles.length > 0)
  for (const file of exampleFiles) {
    await t.test(file, () => {
      const original = loadExample(file)

      // -- program -> workspace serialization --------------------------------
      const state = scratch.programToState(original)
      const serialized = plain(state)
      assert.equal(serialized.blocks.languageVersion, 0)
      assert.equal(serialized.blocks.blocks.length, 1)
      assert.equal(serialized.blocks.blocks[0].type, 'wb_start')

      // -- serialization -> fake workspace -> program ------------------------
      const workspace = loadWorkspaceState(state)
      const result = scratch.generate(workspace)
      assert.deepEqual([...result.errors], [], `generate() rejected ${file}`)
      assert.deepEqual([...result.warnings], [], `generate() warned on ${file}`)

      // -- equivalence after normalizing defaults ---------------------------
      const actual = plain(result.program)
      assert.deepEqual(normalizeProgram(actual), normalizeProgram(original))
    })
  }
})

test('empty program round-trips to an empty program under a start hat', () => {
  const original = { version: 1, blocks: [] }
  const result = generateFromProgram(scratch, original)
  assert.deepEqual([...result.errors], [])
  assert.deepEqual(plain(result.program), { version: 1, blocks: [] })
})

test('loader state can be rebuilt through the fake Blockly serialization API', () => {
  const original = loadExample('square.json')
  const state = scratch.programToState(original)
  const Blockly = makeFakeBlockly()
  const workspace = Blockly.serialization.workspaces.load(state, null)
  const result = scratch.generate(workspace)
  assert.deepEqual([...result.errors], [])
  assert.deepEqual(
    normalizeProgram(plain(result.program)),
    normalizeProgram(original),
  )
})
