/**
 * Small markdown renderer for chat replies and algorithm documents.
 * Paragraphs, headings, lists, fenced code, inline code, bold, links.
 * Everything is built as DOM nodes, so model or package text is never parsed
 * as HTML.
 */

WB.markdown = (function () {
  function inline(text) {
    var frag = document.createDocumentFragment()
    var pattern = /(`[^`]+`|\*\*[^*]+\*\*|\[[^\]]+\]\([^)\s]+\)|\*[^*]+\*)/g
    var index = 0
    var match
    while ((match = pattern.exec(text)) !== null) {
      if (match.index > index) frag.appendChild(document.createTextNode(text.slice(index, match.index)))
      var token = match[0]
      if (token.charAt(0) === '`') {
        frag.appendChild(WB.util.mono(token.slice(1, -1)))
      } else if (token.indexOf('**') === 0) {
        var strong = document.createElement('strong')
        strong.appendChild(inline(token.slice(2, -2)))
        frag.appendChild(strong)
      } else if (token.charAt(0) === '[') {
        var split = token.indexOf('](')
        var label = token.slice(1, split)
        var href = token.slice(split + 2, -1)
        if (/^https?:\/\//i.test(href)) {
          var link = document.createElement('a')
          link.href = href
          link.target = '_blank'
          link.rel = 'noopener noreferrer'
          link.textContent = label
          frag.appendChild(link)
        } else {
          frag.appendChild(document.createTextNode(label))
        }
      } else {
        var em = document.createElement('em')
        em.appendChild(inline(token.slice(1, -1)))
        frag.appendChild(em)
      }
      index = pattern.lastIndex
    }
    if (index < text.length) frag.appendChild(document.createTextNode(text.slice(index)))
    return frag
  }

  function stripFrontMatter(text) {
    return String(text || '').replace(/^\uFEFF?---\r?\n[\s\S]*?\r?\n---\r?\n/, '')
  }

  function tableRow(line) {
    return line.replace(/^\s*\|/, '').replace(/\|\s*$/, '').split('|').map(function (cell) {
      return cell.trim()
    })
  }

  function render(source) {
    var text = stripFrontMatter(source).replace(/\r\n/g, '\n')
    var lines = text.split('\n')
    var root = document.createDocumentFragment()
    var paragraph = []
    var i = 0

    function flushParagraph() {
      if (!paragraph.length) return
      var p = document.createElement('p')
      p.appendChild(inline(paragraph.join(' ')))
      root.appendChild(p)
      paragraph = []
    }

    while (i < lines.length) {
      var line = lines[i]
      if (/^```/.test(line)) {
        flushParagraph()
        var lang = line.slice(3).trim()
        var codeLines = []
        i += 1
        while (i < lines.length && !/^```/.test(lines[i])) {
          codeLines.push(lines[i])
          i += 1
        }
        i += 1
        var pre = document.createElement('pre')
        var code = document.createElement('code')
        if (lang) code.setAttribute('data-lang', lang)
        code.textContent = codeLines.join('\n')
        pre.appendChild(code)
        root.appendChild(pre)
        continue
      }
      var heading = /^(#{1,6})\s+(.*)$/.exec(line)
      if (heading) {
        flushParagraph()
        var level = Math.min(4, heading[1].length)
        var h = document.createElement('h' + level)
        h.appendChild(inline(heading[2].trim()))
        root.appendChild(h)
        i += 1
        continue
      }
      if (/^\s*(---+|\*\*\*+)\s*$/.test(line)) {
        flushParagraph()
        root.appendChild(document.createElement('hr'))
        i += 1
        continue
      }
      if (/^\s*>\s?/.test(line)) {
        flushParagraph()
        var quote = document.createElement('blockquote')
        quote.appendChild(inline(line.replace(/^\s*>\s?/, '')))
        root.appendChild(quote)
        i += 1
        continue
      }
      var bullet = /^(\s*)([-*+])\s+(.*)$/.exec(line)
      var numbered = /^(\s*)(\d+)[.)]\s+(.*)$/.exec(line)
      if (bullet || numbered) {
        flushParagraph()
        var ordered = Boolean(numbered)
        var list = document.createElement(ordered ? 'ol' : 'ul')
        while (i < lines.length) {
          var item = ordered
            ? /^(\s*)(\d+)[.)]\s+(.*)$/.exec(lines[i])
            : /^(\s*)([-*+])\s+(.*)$/.exec(lines[i])
          if (!item) break
          var li = document.createElement('li')
          li.appendChild(inline(item[3]))
          list.appendChild(li)
          i += 1
        }
        root.appendChild(list)
        continue
      }
      if (line.indexOf('|') >= 0 && i + 1 < lines.length && /^\s*\|?[\s:|-]+\|[\s:|-]*$/.test(lines[i + 1])) {
        flushParagraph()
        var header = tableRow(line)
        var table = document.createElement('table')
        var thead = document.createElement('thead')
        var headRow = document.createElement('tr')
        header.forEach(function (cell) {
          var th = document.createElement('th')
          th.textContent = cell
          headRow.appendChild(th)
        })
        thead.appendChild(headRow)
        table.appendChild(thead)
        var tbody = document.createElement('tbody')
        i += 2
        while (i < lines.length && lines[i].indexOf('|') >= 0 && lines[i].trim()) {
          var row = document.createElement('tr')
          tableRow(lines[i]).forEach(function (cell) {
            var td = document.createElement('td')
            td.textContent = cell
            row.appendChild(td)
          })
          tbody.appendChild(row)
          i += 1
        }
        table.appendChild(tbody)
        root.appendChild(table)
        continue
      }
      if (!line.trim()) {
        flushParagraph()
        i += 1
        continue
      }
      paragraph.push(line.trim())
      i += 1
    }
    flushParagraph()
    return root
  }

  function renderInto(node, source) {
    WB.util.clear(node)
    node.appendChild(render(source))
    return node
  }

  return { render: render, renderInto: renderInto }
})()
