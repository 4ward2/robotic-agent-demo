#!/usr/bin/env node
/**
 * Regenerate the Codex plugin's arm skills from examples/arms.
 *
 *   node integrations/codex/sync.mjs
 *
 * For every package in examples/arms/<id>/ with arm.json + SKILL.md it writes
 *   plugins/robot-agent/skills/<id>-arm/SKILL.md
 *   plugins/robot-agent/skills/<id>-arm/assets/<id>-small.svg
 * The hand-written skills/robot-agent/ guide is left alone. Node built-ins only.
 */

import { copyFile, mkdir, readFile, readdir, rm, stat, writeFile } from 'node:fs/promises'
import { dirname, join, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const HERE = dirname(fileURLToPath(import.meta.url))
const REPO = resolve(HERE, '..', '..')
const ARMS = join(REPO, 'examples', 'arms')
const SKILLS = join(HERE, 'plugins', 'robot-agent', 'skills')

function frontmatterName(text) {
  const match = /^---\r?\n([\s\S]*?)\r?\n---/.exec(text)
  if (!match) return null
  const name = /^name:\s*(.+)$/m.exec(match[1])
  return name ? name[1].trim() : null
}

async function isDirectory(path) {
  try {
    return (await stat(path)).isDirectory()
  } catch {
    return false
  }
}

async function syncArm(id) {
  const source = join(ARMS, id)
  const [armJson, skillText] = await Promise.all([
    readFile(join(source, 'arm.json'), 'utf8').then(JSON.parse),
    readFile(join(source, 'SKILL.md'), 'utf8'),
  ])
  const name = frontmatterName(skillText)
  if (!name) throw new Error(`${id}/SKILL.md has no frontmatter name`)
  const expectedFolder = `${id}-arm`
  if (name !== expectedFolder) {
    throw new Error(`${id}/SKILL.md frontmatter name is ${name}, expected ${expectedFolder}`)
  }

  const target = join(SKILLS, expectedFolder)
  await rm(target, { recursive: true, force: true })
  await mkdir(join(target, 'assets'), { recursive: true })
  await writeFile(join(target, 'SKILL.md'), skillText, 'utf8')

  const icon = typeof armJson.icon === 'string' && armJson.icon ? armJson.icon : null
  if (icon) {
    const iconPath = join(source, icon)
    if (!(iconPath.toLowerCase().endsWith('.svg'))) {
      throw new Error(`${id} icon ${icon} is not an SVG; Codex skills expect assets/<id>-small.svg`)
    }
    await copyFile(iconPath, join(target, 'assets', `${id}-small.svg`))
  }
  return expectedFolder
}

async function main() {
  const entries = await readdir(ARMS)
  const generated = []
  for (const id of entries.sort()) {
    const dir = join(ARMS, id)
    if (!(await isDirectory(dir))) continue
    try {
      await stat(join(dir, 'arm.json'))
      await stat(join(dir, 'SKILL.md'))
    } catch {
      continue
    }
    generated.push(await syncArm(id))
  }
  if (generated.length === 0) throw new Error('no arm packages found in examples/arms')

  await mkdir(SKILLS, { recursive: true })
  const present = await readdir(SKILLS)
  const stale = present.filter((name) => name.endsWith('-arm') && !generated.includes(name))
  for (const name of stale) {
    await rm(join(SKILLS, name), { recursive: true, force: true })
  }

  process.stdout.write(
    `codex skills: ${generated.join(', ')}`
    + (stale.length ? ` (removed ${stale.join(', ')})` : '')
    + '\n',
  )
}

main().catch((error) => {
  process.stderr.write(`sync failed: ${error && error.stack ? error.stack : error}\n`)
  process.exitCode = 1
})
