/**
 * Arm sim model selection.
 *
 * The 3D viewer must pick the mesh of the CONNECTED arm model (/api/state
 * state.model, e.g. "nero") through that arm skill's "model3d" field. It must
 * not depend on whether the arm skill is enabled — in this build both arm
 * skills are installed but disabled while the connected model is "nero" — and
 * it must never silently render another arm's mesh when the connected model has
 * no 3D asset.
 */

import test from 'node:test'
import assert from 'node:assert/strict'

import { loadWorkbench, plain } from './helpers/env.mjs'

const { WB } = loadWorkbench()
const arm = WB.editorFactory.arm

const ROWS = [
  { id: 'piper', model: 'piper', model3d: 'piper.glb', enabled: false },
  { id: 'nero', model: 'nero', model3d: 'nero.glb', enabled: false },
]

test('the arm editor exposes the model picker', () => {
  assert.equal(typeof arm.pickArmRow, 'function')
})

test('picks the connected model even though the skill is disabled', () => {
  const pick = arm.pickArmRow(ROWS, 'nero')
  assert.ok(pick, 'expected a row for nero')
  assert.equal(pick.id, 'nero')
  assert.equal(pick.model3d, 'nero.glb')
  assert.equal(pick.enabled, false)
})

test('matches on the row model as well as the row id', () => {
  const rows = [{ id: 'skill-7', model: 'nero', model3d: 'nero.glb', enabled: false }]
  assert.equal(arm.pickArmRow(rows, 'nero').id, 'skill-7')
})

test('never substitutes another arm when the connected model has no 3D asset', () => {
  const rows = [
    { id: 'nero', model: 'nero', model3d: null, enabled: true },
    { id: 'piper', model: 'piper', model3d: 'piper.glb', enabled: false },
  ]
  assert.equal(arm.pickArmRow(rows, 'nero'), null)
})

test('skips rows whose model failed to build', () => {
  const rows = [
    { id: 'nero', model: 'nero', model3d: 'nero.glb', enabled: false, error: 'missing mesh' },
    { id: 'piper', model: 'piper', model3d: 'piper.glb', enabled: false },
  ]
  assert.equal(arm.pickArmRow(rows, 'nero'), null)
  assert.equal(arm.pickArmRow(rows, 'piper').id, 'piper')
})

test('falls back to the first usable row before /api/state arrives', () => {
  const pick = arm.pickArmRow(ROWS, null)
  assert.equal(pick.id, 'piper')
  assert.equal(arm.pickArmRow([], null), null)
  assert.deepEqual(plain(arm.pickArmRow(null, 'nero')), null)
})
