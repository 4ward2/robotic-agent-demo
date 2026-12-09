/**
 * (4) The markdown renderer must never turn model or package text into live
 * HTML: no <script> elements, no event-handler attributes (onerror=...), no
 * javascript:/data: links. It builds DOM nodes with textContent only, so the
 * assertions below walk the produced tree structurally.
 */

import test from 'node:test'
import assert from 'node:assert/strict'

import { collectElements, loadWorkbench, textOf } from './helpers/env.mjs'

const { WB, document } = loadWorkbench()
const markdown = WB.markdown

const FORBIDDEN_TAGS = new Set([
  'script', 'iframe', 'object', 'embed', 'style', 'link', 'meta', 'base',
  'form', 'input', 'button', 'img', 'video', 'audio', 'svg', 'math', 'template',
])

/** Structural XSS audit of a rendered tree. Returns a list of violations. */
function audit(root) {
  const violations = []
  for (const element of collectElements(root)) {
    const tag = element.nodeName
    if (FORBIDDEN_TAGS.has(tag)) violations.push(`forbidden element <${tag}>`)

    for (const [name, value] of Object.entries(element.attributes)) {
      if (/^on/i.test(name)) violations.push(`event handler attribute ${name} on <${tag}>`)
      if ((name === 'href' || name === 'src') && !/^https?:\/\//i.test(value)) {
        violations.push(`unsafe ${name}=${JSON.stringify(value)} on <${tag}>`)
      }
    }
    // wb-markdown sets link.href as a property, not an attribute.
    if (element.href && !/^https?:\/\//i.test(element.href)) {
      violations.push(`unsafe href property ${JSON.stringify(element.href)} on <${tag}>`)
    }
    if (element.src && !/^https?:\/\//i.test(element.src)) {
      violations.push(`unsafe src property ${JSON.stringify(element.src)} on <${tag}>`)
    }
  }
  return violations
}

function render(source) {
  return markdown.render(source)
}

test('renderer builds a DOM tree without parsing HTML', () => {
  const fragment = render('# Title\n\nHello *world*')
  assert.equal(fragment.nodeType, 11)
  assert.ok(collectElements(fragment).length > 0)
  assert.ok(textOf(fragment).includes('Hello'))
})

test('<script> markup is kept as text, never as an element', () => {
  const sources = [
    '<script>alert(1)</script>',
    'para with <script>alert(1)</script> inside',
    '# heading <script>alert(1)</script>',
    '> quote <script>alert(1)</script>',
    '- item <script>alert(1)</script>',
    '```\ncode <script>alert(1)</script>\n```',
    '| a | b |\n| --- | --- |\n| <script>alert(1)</script> | x |',
    '**bold <script>alert(1)</script>**',
  ]
  for (const source of sources) {
    const fragment = render(source)
    const tags = collectElements(fragment).map((element) => element.nodeName)
    assert.ok(!tags.includes('script'), `source ${JSON.stringify(source)} created a <script> element`)
    assert.deepEqual(audit(fragment), [], `source ${JSON.stringify(source)}`)
    assert.ok(
      textOf(fragment).includes('<script>'),
      `source ${JSON.stringify(source)} should keep the literal text, got ${JSON.stringify(textOf(fragment))}`,
    )
  }
})

test('onerror= handlers never become attributes or elements', () => {
  const sources = [
    '<img src=x onerror=alert(1)>',
    'text <img src=x onerror=alert(1)> more',
    '[click](x" onerror="alert(1))',
    '| onerror=alert(1) | b |\n| --- | --- |\n| c | d |',
  ]
  for (const source of sources) {
    const fragment = render(source)
    const tags = collectElements(fragment).map((element) => element.nodeName)
    assert.ok(!tags.includes('img'), `source ${JSON.stringify(source)} created an <img> element`)
    for (const element of collectElements(fragment)) {
      for (const name of Object.keys(element.attributes)) {
        assert.ok(!/^on/i.test(name), `source ${JSON.stringify(source)} produced attribute ${name}`)
      }
    }
    assert.deepEqual(audit(fragment), [], `source ${JSON.stringify(source)}`)
  }
})

test('javascript: and data: links are dropped to plain text', () => {
  const sources = [
    '[click](javascript:alert(1))',
    '[click](JaVaScRiPt:alert(1))',
    '[click](data:text/html,<script>alert(1)</script>)',
    '[click](vbscript:msgbox(1))',
    '[click](//evil.example/steal)',
  ]
  for (const source of sources) {
    const fragment = render(source)
    const links = collectElements(fragment).filter((element) => element.nodeName === 'a')
    assert.equal(links.length, 0, `source ${JSON.stringify(source)} created an <a> element`)
    assert.ok(textOf(fragment).includes('click'), `source ${JSON.stringify(source)} lost its label text`)
    assert.deepEqual(audit(fragment), [], `source ${JSON.stringify(source)}`)
  }
})

test('http(s) links still render, with safe rel/target attributes', () => {
  const fragment = render('[ok](https://example.com/x) and [ok2](http://example.com)')
  const links = collectElements(fragment).filter((element) => element.nodeName === 'a')
  assert.equal(links.length, 2)
  assert.equal(links[0].href, 'https://example.com/x')
  assert.equal(links[0].target, '_blank')
  assert.equal(links[0].rel, 'noopener noreferrer')
  assert.equal(links[0].textContent, 'ok')
  assert.deepEqual(audit(fragment), [])
})

test('HTML in link labels and code spans stays inert', () => {
  const fragment = render('[<img src=x onerror=alert(1)>](https://example.com) and `<script>x</script>`')
  const tags = collectElements(fragment).map((element) => element.nodeName)
  assert.ok(!tags.includes('img'))
  assert.ok(!tags.includes('script'))
  assert.ok(textOf(fragment).includes('<script>x</script>'))
  assert.deepEqual(audit(fragment), [])
})

test('markdown markup cannot inject attributes through link URLs', () => {
  const fragment = render('[x](https://ok.example/a" onclick="alert(1))')
  // The URL pattern stops at whitespace/`)`, so this either renders a clean
  // https link or falls back to text — never an onclick attribute.
  for (const element of collectElements(fragment)) {
    for (const name of Object.keys(element.attributes)) {
      assert.notEqual(name.toLowerCase(), 'onclick')
    }
  }
  assert.deepEqual(audit(fragment), [])
})

test('renderInto writes the tree through DOM nodes only', () => {
  const host = document.createElement('div')
  markdown.renderInto(host, '<script>alert(1)</script> [x](javascript:alert(2))')
  assert.deepEqual(audit(host), [])
  assert.ok(textOf(host).includes('<script>alert(1)</script>'))
})

test('front matter and tables do not smuggle HTML through', () => {
  const source = '---\nlayout: <script>alert(1)</script>\n---\n\n'
    + '| a | b |\n| --- | --- |\n| <b>x</b> | [y](javascript:alert(1)) |'
  const fragment = render(source)
  const tags = collectElements(fragment).map((element) => element.nodeName)
  assert.ok(!tags.includes('script'))
  assert.ok(!tags.includes('b'))
  assert.deepEqual(audit(fragment), [])
})
