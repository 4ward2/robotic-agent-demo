#!/usr/bin/env node
/**
 * Generate client.js for dsh-robot-agent.
 *
 *   node integrations/dsh/dsh-robot-agent/build.mjs
 *
 * Reads the built shared core (integrations/ui/dist/robot-ui.{css,js}) and
 * inlines it into client.template.js, so the DSH pane and tool cards render
 * exactly like the Codex panel and the console. Node built-ins only; the
 * generated client.js is committed because DSH users never run Node.
 */

import { readFile, writeFile } from 'node:fs/promises'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const HERE = dirname(fileURLToPath(import.meta.url))
const REPO = resolve(HERE, '..', '..', '..')
const DIST = join(REPO, 'integrations', 'ui', 'dist')
const TEMPLATE = join(HERE, 'client.template.js')
const OUTPUT = join(HERE, 'client.js')
const GLOBAL_EXPR = "(typeof globalThis !== 'undefined' ? globalThis : window)"

const BANNER = `/*
 * GENERATED FILE — do not edit.
 * Source: integrations/dsh/dsh-robot-agent/client.template.js
 *         + integrations/ui/dist/robot-ui.{js,css}
 * Rebuild: node integrations/dsh/dsh-robot-agent/build.mjs
 */
`

async function main() {
  const [template, css, core] = await Promise.all([
    readFile(TEMPLATE, 'utf8'),
    readFile(join(DIST, 'robot-ui.css'), 'utf8'),
    readFile(join(DIST, 'robot-ui.js'), 'utf8'),
  ])

  for (const token of ['__CORE_CSS_JSON__', '/* __CORE_JS__ */']) {
    if (!template.includes(token)) throw new Error(`client.template.js is missing ${token}`)
  }
  if (!core.includes(GLOBAL_EXPR)) {
    throw new Error('robot-ui.js does not end with the expected global expression; rebuild integrations/ui first')
  }

  const inlinedCore = core.replace(GLOBAL_EXPR, '(__RA_GLOBAL__)')
  const withCss = template.replace('__CORE_CSS_JSON__', () => JSON.stringify(css))
  const output = BANNER + withCss.replace('/* __CORE_JS__ */', () => inlinedCore)

  await writeFile(OUTPUT, output, 'utf8')
  process.stdout.write(
    `dsh-robot-agent/client.js: ${(output.length / 1024).toFixed(1)} KiB `
    + `(core ${(core.length / 1024).toFixed(1)} KiB, css ${(css.length / 1024).toFixed(1)} KiB)\n`,
  )
}

main().catch((error) => {
  process.stderr.write(`build failed: ${error && error.stack ? error.stack : error}\n`)
  process.exitCode = 1
})
