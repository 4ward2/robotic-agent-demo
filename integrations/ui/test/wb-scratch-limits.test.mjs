/**
 * (2) The generator must reject or flag values outside the schema limits
 * documented in docs/blocks.md ("Validation before motion") and in the header
 * of wb-editor-scratch.js:
 *   - nest at most 8 levels
 *   - visit at most 128 blocks on any execution path
 *   - every max_steps in 1..64 (whole numbers)
 *   - positive distances/degrees/step sizes, tolerance < distance
 *   - min_confidence in 0..1, names 1..64 characters
 *   - one "when start" hat, missing numbers are flagged
 */

import test from 'node:test'
import assert from 'node:assert/strict'

import { loadWorkbench } from './helpers/env.mjs'
import {
  FakeBlock,
  FakeWorkspace,
  generateFromProgram,
} from './helpers/fake-blockly.mjs'

const { WB } = loadWorkbench()
const scratch = WB.editorFactory.scratch

const NESTING_ERROR = 'at most eight nesting levels'
const VISIT_ERROR = 'the program exceeds 128 block visits'

function problems(result) {
  return [...result.errors].join('\n')
}

function expectError(result, fragment) {
  assert.ok(
    result.errors.some((message) => message.includes(fragment)),
    `expected an error containing ${JSON.stringify(fragment)}, got: ${problems(result) || '(none)'}`,
  )
}

function expectClean(result) {
  assert.deepEqual([...result.errors], [], `unexpected errors: ${problems(result)}`)
}

function programOf(...blocks) {
  return { version: 1, blocks }
}

function nestIfs(depth) {
  let body = [{ move: 'forward', mm: 1 }]
  for (let i = 0; i < depth; i += 1) {
    body = [{ if: { near_waypoint: 'p', mm: 5 }, then: body, else: [] }]
  }
  return programOf(...body)
}

function nestUntils(depth) {
  // max_steps 1 keeps the visit budget tiny (depth + 1) so this helper only
  // exercises the nesting limit.
  let body = [{ move: 'forward', mm: 1 }]
  for (let i = 0; i < depth; i += 1) {
    body = [{ until: { near_object: 'o', mm: 5 }, do: body, max_steps: 1 }]
  }
  return programOf(...body)
}

// -- max_steps 1..64 ---------------------------------------------------------

test('max_steps outside 1..64 is rejected (approach)', () => {
  for (const value of [0, -1, 65, 100]) {
    const result = generateFromProgram(scratch, programOf({
      approach: { waypoint: 'pre' },
      distance_mm: 3, tolerance_mm: 0.3, step_mm: 5, max_steps: value,
    }))
    assert.ok(
      result.errors.some((m) => /must be at least 1|must be at most 64/.test(m)),
      `max_steps=${value} should be rejected, got: ${problems(result) || '(none)'}`,
    )
  }
})

test('max_steps outside 1..64 is rejected (until)', () => {
  for (const value of [0, 65]) {
    const result = generateFromProgram(scratch, programOf({
      until: { near_object: 'o', mm: 5 },
      do: [{ move: 'forward', mm: 1 }],
      max_steps: value,
    }))
    assert.ok(
      result.errors.some((m) => /must be at least 1|must be at most 64/.test(m)),
      `until max_steps=${value} should be rejected, got: ${problems(result) || '(none)'}`,
    )
  }
})

test('non-integer max_steps is rejected', () => {
  const result = generateFromProgram(scratch, programOf({
    approach: { waypoint: 'pre' },
    distance_mm: 3, tolerance_mm: 0.3, step_mm: 5, max_steps: 2.5,
  }))
  expectError(result, 'must be a whole number')
})

test('max_steps at the boundaries 1 and 64 is accepted', () => {
  for (const value of [1, 64]) {
    const result = generateFromProgram(scratch, programOf({
      approach: { waypoint: 'pre' },
      distance_mm: 3, tolerance_mm: 0.3, step_mm: 5, max_steps: value,
    }))
    expectClean(result)
  }
})

// -- positive numbers, tolerance < distance ----------------------------------

test('non-positive move/turn distances are rejected', () => {
  for (const value of [0, -5]) {
    expectError(
      generateFromProgram(scratch, programOf({ move: 'forward', mm: value })),
      'must be greater than 0',
    )
    expectError(
      generateFromProgram(scratch, programOf({ turn: 'left', deg: value })),
      'must be greater than 0',
    )
  }
})

test('non-positive approach distance/tolerance/step is rejected', () => {
  for (const field of ['distance_mm', 'tolerance_mm', 'step_mm']) {
    const step = {
      approach: { waypoint: 'pre' },
      distance_mm: 3, tolerance_mm: 0.3, step_mm: 5, max_steps: 6,
    }
    step[field] = -1
    expectError(generateFromProgram(scratch, programOf(step)), 'must be greater than 0')
    step[field] = 0
    expectError(generateFromProgram(scratch, programOf(step)), 'must be greater than 0')
  }
})

test('tolerance must be smaller than the approach distance', () => {
  for (const [distance, tolerance] of [[3, 3], [3, 5]]) {
    const result = generateFromProgram(scratch, programOf({
      approach: { waypoint: 'pre' },
      distance_mm: distance, tolerance_mm: tolerance, step_mm: 5, max_steps: 6,
    }))
    expectError(result, 'tolerance must be smaller than distance')
  }
})

test('non-numeric numbers are flagged as invalid', () => {
  const result = generateFromProgram(scratch, programOf({ move: 'forward', mm: 'abc' }))
  expectError(result, 'invalid number')
})

test('missing numbers are flagged', () => {
  // A wb_move without an MM input is what a broken/deserialized workspace holds.
  const workspace = new FakeWorkspace()
  const hat = new FakeBlock('wb_start')
  const move = new FakeBlock('wb_move')
  move.fields.DIR = 'forward'
  hat.next = move
  move.prev = hat
  workspace.topBlocks = [hat]
  expectError(scratch.generate(workspace), 'a number is missing')
})

// -- confidence and names ----------------------------------------------------

test('min_confidence outside 0..1 is rejected', () => {
  for (const value of [-0.1, 1.5]) {
    const result = generateFromProgram(scratch, programOf({
      if: { recognized: 'part_a', min_confidence: value },
      then: [{ move: 'forward', mm: 1 }],
      else: [],
    }))
    assert.ok(
      result.errors.some((m) => /must be at least 0|must be at most 1/.test(m)),
      `min_confidence=${value} should be rejected, got: ${problems(result) || '(none)'}`,
    )
  }
})

test('min_confidence 0 and 1 are accepted', () => {
  for (const value of [0, 1]) {
    const result = generateFromProgram(scratch, programOf({
      if: { recognized: 'part_a', min_confidence: value },
      then: [{ move: 'forward', mm: 1 }],
      else: [],
    }))
    expectClean(result)
  }
})

test('empty and over-long names are flagged', () => {
  expectError(generateFromProgram(scratch, programOf({ goto: '' })), 'the name is empty')
  expectError(
    generateFromProgram(scratch, programOf({ goto: 'x'.repeat(65) })),
    'names are limited to 64 characters',
  )
  expectClean(generateFromProgram(scratch, programOf({ goto: 'x'.repeat(64) })))
})

// -- block-visit budget ------------------------------------------------------

test('programs visiting more than 128 blocks are rejected', () => {
  const tooLong = programOf(...Array.from({ length: 129 }, () => ({ move: 'forward', mm: 1 })))
  expectError(generateFromProgram(scratch, tooLong), VISIT_ERROR)

  const atLimit = programOf(...Array.from({ length: 128 }, () => ({ move: 'forward', mm: 1 })))
  expectClean(generateFromProgram(scratch, atLimit))
})

test('unrolled until loops count against the visit budget', () => {
  // 1 (until) + 64 rounds * 3 body blocks = 193 > 128
  const result = generateFromProgram(scratch, programOf({
    until: { near_object: 'o', mm: 5 },
    do: [
      { move: 'forward', mm: 1 },
      { move: 'down', mm: 1 },
      { move: 'up', mm: 1 },
    ],
    max_steps: 64,
  }))
  expectError(result, VISIT_ERROR)
})

// -- nesting depth -----------------------------------------------------------

test('until nesting beyond 8 levels is rejected', () => {
  expectClean(generateFromProgram(scratch, nestUntils(8)))
  expectError(generateFromProgram(scratch, nestUntils(9)), NESTING_ERROR)
})

test('if nesting beyond 8 levels is rejected', () => {
  const result = generateFromProgram(scratch, nestIfs(12))
  expectError(result, NESTING_ERROR)
})

// -- hats and free-floating blocks -------------------------------------------

test('a "when start" hat is required', () => {
  const result = scratch.generate(new FakeWorkspace())
  expectError(result, 'a "when start" hat block is required')
})

test('only one start block is allowed', () => {
  const workspace = new FakeWorkspace()
  workspace.topBlocks = [new FakeBlock('wb_start'), new FakeBlock('wb_start')]
  expectError(scratch.generate(workspace), 'only one start block is allowed')
})

test('blocks not connected to the start are flagged as warnings', () => {
  const workspace = new FakeWorkspace()
  const hat = new FakeBlock('wb_start')
  const loose = new FakeBlock('wb_goto')
  loose.fields.NAME = 'pick'
  workspace.topBlocks = [hat, loose]
  const result = scratch.generate(workspace)
  expectClean(result)
  assert.deepEqual([...result.warnings], ['有积木没有连接到开始 / a block is not connected to the start'])
})

test('a missing workspace is reported as not ready', () => {
  const result = scratch.generate(null)
  expectError(result, 'the block editor is not ready')
})
