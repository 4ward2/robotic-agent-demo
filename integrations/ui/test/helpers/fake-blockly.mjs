/**
 * FAKE Blockly: just enough of the workspace/block API for the generator
 * (workspace -> program) and the loader (program -> Blockly serialization).
 *
 * The loader (WB.editorFactory.scratch.programToState) is a pure function over
 * serialization JSON; this module builds a fake workspace out of that JSON the
 * same way `Blockly.serialization.workspaces.load()` would materialize it:
 * statement chains via `next`, value/statement inputs via `inputs.NAME`, shadow
 * blocks standing in for unconnected inputs.
 *
 * Blocks here only implement what generate()/readStep() touch:
 *   type, getFieldValue, getInputTargetBlock, getNextBlock, getPreviousBlock
 * plus setWarningText (used by checkFieldRange, harmless here).
 */

export class FakeBlock {
  constructor(type) {
    this.type = type
    this.fields = {}
    this.inputs = {}
    this.next = null
    this.prev = null
    this.disposed = false
  }

  getFieldValue(name) {
    return Object.prototype.hasOwnProperty.call(this.fields, name) ? this.fields[name] : null
  }

  getInputTargetBlock(name) {
    return this.inputs[name] || null
  }

  getNextBlock() {
    return this.next
  }

  getPreviousBlock() {
    return this.prev
  }

  setWarningText(text) {
    this.warningText = text
  }
}

export class FakeWorkspace {
  constructor() {
    this.topBlocks = []
  }

  getTopBlocks(_ordered) {
    return this.topBlocks.slice()
  }

  getAllBlocks() {
    const out = []
    const seen = new Set()
    const visit = (block) => {
      if (!block || seen.has(block)) return
      seen.add(block)
      out.push(block)
      for (const name of Object.keys(block.inputs)) visit(block.inputs[name])
      visit(block.next)
    }
    this.topBlocks.forEach(visit)
    return out
  }

  getBlockById() {
    return null
  }
}

function connectionToBlock(connection) {
  if (!connection || typeof connection !== 'object') return null
  // Real Blockly prefers the real block over the shadow for an input.
  const spec = connection.block || connection.shadow || null
  return spec ? buildBlock(spec) : null
}

/** Materialize one serialization block spec (recursively). */
export function buildBlock(spec) {
  const block = new FakeBlock(spec.type)
  if (spec.fields) {
    for (const [name, value] of Object.entries(spec.fields)) block.fields[name] = value
  }
  if (spec.inputs) {
    for (const [name, connection] of Object.entries(spec.inputs)) {
      const target = connectionToBlock(connection)
      if (target) block.inputs[name] = target
    }
  }
  if (spec.next) {
    const next = connectionToBlock(spec.next)
    if (next) {
      next.prev = block
      block.next = next
    }
  }
  return block
}

/**
 * Fake `Blockly.serialization.workspaces.load(state, workspace)`:
 * `state` is `{ blocks: { languageVersion, blocks: [topSpec, ...] } }`.
 */
export function loadWorkspaceState(state) {
  const workspace = new FakeWorkspace()
  const specs = state && state.blocks && Array.isArray(state.blocks.blocks)
    ? state.blocks.blocks
    : []
  for (const spec of specs) workspace.topBlocks.push(buildBlock(spec))
  return workspace
}

/** Minimal fake Blockly object (loader + the few extras generate() ignores). */
export function makeFakeBlockly() {
  return {
    serialization: {
      workspaces: {
        load(state, _workspace) {
          return loadWorkspaceState(state)
        },
        save(workspace) {
          return { blocks: { languageVersion: 0, blocks: workspace.topBlocks.slice() } }
        },
      },
    },
    common: {
      defineBlocksWithJsonArray() {},
    },
    inject() {
      return new FakeWorkspace()
    },
  }
}

/** program JSON -> serialization -> fake workspace -> generate() result. */
export function generateFromProgram(scratchApi, program) {
  const state = scratchApi.programToState(program)
  const workspace = loadWorkspaceState(state)
  return scratchApi.generate(workspace)
}
