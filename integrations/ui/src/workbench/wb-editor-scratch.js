/**
 * Scratch-style block editor (Blockly + zelos renderer).
 *
 * Program JSON schema (docs/blocks.md, robot_agent/agent/blocks.py):
 *   {version: 1, blocks: [ move | turn | goto | approach | if | until ]}
 * Conditions: near_waypoint, recognized, near_object.
 *
 * The generator builds that JSON from the workspace; the loader opens program
 * JSON back into the workspace. Every number is validated against the schema
 * limits (positive distances, tolerance < distance, max_steps 1..64).
 */

WB.editorFactory.scratch = (function () {
  var el = WB.util.el
  var BLOCKLY_BASE = '/static/vendor/blockly/'
  var COLOURS = {
    motion: '#4C97FF',
    control: '#FFAB19',
    sensing: '#5CB1D6',
    gripper: '#9966FF',
    points: '#FF8C1A',
    operators: '#59C059',
  }
  var DIRECTIONS = [
    { value: 'forward', zh: '前进', en: 'forward' },
    { value: 'back', zh: '后退', en: 'back' },
    { value: 'left', zh: '左移', en: 'left' },
    { value: 'right', zh: '右移', en: 'right' },
    { value: 'up', zh: '上升', en: 'up' },
    { value: 'down', zh: '下降', en: 'down' },
  ]
  var TURNS = [
    { value: 'left', zh: '左转', en: 'left' },
    { value: 'right', zh: '右转', en: 'right' },
  ]
  var APPROACH_SOURCES = [
    { value: 'waypoint', zh: '示教点', en: 'waypoint' },
    { value: 'range', zh: '测距', en: 'range' },
  ]

  var blocklyPromise = null
  var blocksDefined = false

  function loadScript(src) {
    return new Promise(function (resolve, reject) {
      var existing = document.querySelector('script[data-wb-src="' + src + '"]')
      if (existing) {
        if (existing.getAttribute('data-loaded') === 'true') resolve()
        else existing.addEventListener('load', function () { resolve() })
        return
      }
      var script = document.createElement('script')
      script.src = src
      script.async = false
      script.setAttribute('data-wb-src', src)
      script.addEventListener('load', function () {
        script.setAttribute('data-loaded', 'true')
        resolve()
      })
      script.addEventListener('error', function () {
        reject(new Error('无法加载 / could not load ' + src))
      })
      document.head.appendChild(script)
    })
  }

  function ensureBlockly() {
    if (blocklyPromise) return blocklyPromise
    blocklyPromise = new Promise(function (resolve, reject) {
      var messages = typeof RobotUI !== 'undefined' && RobotUI.getLocale && RobotUI.getLocale() === 'en'
        ? 'en' : 'zh-hans'
      var core = window.Blockly ? Promise.resolve() : loadScript(BLOCKLY_BASE + 'blockly_compressed.js')
      core
        .then(function () { return loadScript(BLOCKLY_BASE + 'blocks_compressed.js') })
        .then(function () { return loadScript(BLOCKLY_BASE + 'msg/' + messages + '.js') })
        .catch(function () { /* messages are optional */ })
        .then(function () {
          if (!window.Blockly) throw new Error('Blockly 未加载 / Blockly did not load')
          if (typeof Blockly.setLocale === 'function' && Blockly.Msg) {
            try { Blockly.setLocale(Blockly.Msg) } catch (error) { /* keep English */ }
          }
          defineBlocks()
          resolve(window.Blockly)
        })
        .catch(reject)
    })
    return blocklyPromise
  }

  function dropdown(name, options) {
    return {
      type: 'field_dropdown',
      name: name,
      options: options.map(function (option) {
        return [option.zh + ' / ' + option.en, option.value]
      }),
    }
  }

  function defineBlocks() {
    if (blocksDefined) return
    blocksDefined = true
    var blocks = [
      {
        type: 'wb_start',
        message0: '当 ▶ 开始 / when start',
        nextStatement: null,
        hat: 'cap',
        colour: COLOURS.control,
        tooltip: '程序从这里开始 / The program starts here',
      },
      {
        type: 'wb_move',
        message0: '移动 / move %1 %2 毫米 / mm',
        args0: [
          dropdown('DIR', DIRECTIONS),
          { type: 'input_value', name: 'MM', check: 'Number' },
        ],
        previousStatement: null,
        nextStatement: null,
        inputsInline: true,
        colour: COLOURS.motion,
        tooltip: '保持姿态，在基座坐标系里平移 / Orientation-preserving move in the base frame',
      },
      {
        type: 'wb_turn',
        message0: '旋转 / turn %1 %2 度 / deg',
        args0: [
          dropdown('DIR', TURNS),
          { type: 'input_value', name: 'DEG', check: 'Number' },
        ],
        previousStatement: null,
        nextStatement: null,
        inputsInline: true,
        colour: COLOURS.motion,
        tooltip: '相对 J1 转动；俯视时左转是逆时针 / Relative J1 rotation; left is counter-clockwise from above',
      },
      {
        type: 'wb_approach',
        message0: '接近 / approach %1 %2\n距离 / distance %3 毫米 容差 / tolerance %4\n步长 / step %5 最大步数 / max steps %6',
        args0: [
          dropdown('SRC', APPROACH_SOURCES),
          { type: 'field_input', name: 'NAME', text: 'pre_grasp' },
          { type: 'input_value', name: 'DIST', check: 'Number' },
          { type: 'input_value', name: 'TOL', check: 'Number' },
          { type: 'input_value', name: 'STEP', check: 'Number' },
          { type: 'input_value', name: 'STEPS', check: 'Number' },
        ],
        previousStatement: null,
        nextStatement: null,
        colour: COLOURS.motion,
        tooltip: '每走一步重新测量，直到进入容差带 / Re-measure after each step until the gap is inside the tolerance band',
      },
      {
        type: 'wb_goto',
        message0: '去示教点 / go to point %1',
        args0: [{ type: 'field_input', name: 'NAME', text: 'pick' }],
        previousStatement: null,
        nextStatement: null,
        colour: COLOURS.points,
        tooltip: '回到示教时记录的 7 轴位姿 / Move to a taught 7-joint pose',
      },
      {
        type: 'wb_if',
        message0: '如果 / if %1',
        args0: [{ type: 'input_value', name: 'COND', check: 'WbCondition' }],
        message1: '那么 / then %1',
        args1: [{ type: 'input_statement', name: 'THEN' }],
        message2: '否则 / else %1',
        args2: [{ type: 'input_statement', name: 'ELSE' }],
        previousStatement: null,
        nextStatement: null,
        colour: COLOURS.control,
        tooltip: '读取一次观测，执行其中一个分支 / Read one observation and run one branch',
      },
      {
        type: 'wb_until',
        message0: '重复直到 / repeat until %1\n最大步数 / max steps %2',
        args0: [
          { type: 'input_value', name: 'COND', check: 'WbCondition' },
          { type: 'input_value', name: 'STEPS', check: 'Number' },
        ],
        message1: '执行 / do %1',
        args1: [{ type: 'input_statement', name: 'DO' }],
        previousStatement: null,
        nextStatement: null,
        colour: COLOURS.control,
        tooltip: '先检查条件，再执行积木；超过最大步数就停止 / Check first, then run the body; stop after max_steps',
      },
      {
        type: 'wb_cond_waypoint',
        message0: '靠近示教点 / near waypoint %1 在 / within %2 毫米',
        args0: [
          { type: 'field_input', name: 'NAME', text: 'pick' },
          { type: 'input_value', name: 'MM', check: 'Number' },
        ],
        output: 'WbCondition',
        inputsInline: true,
        colour: COLOURS.sensing,
        tooltip: '末端到示教点的 3D 距离 / 3-D distance from link7 to the taught pose',
      },
      {
        type: 'wb_cond_recognized',
        message0: '识别到 / recognized %1 置信度 / confidence ≥ %2',
        args0: [
          { type: 'field_input', name: 'NAME', text: 'part_a' },
          { type: 'input_value', name: 'CONF', check: 'Number' },
        ],
        output: 'WbCondition',
        inputsInline: true,
        colour: COLOURS.sensing,
        tooltip: '来自感知观测文件 / From the perception observation file',
      },
      {
        type: 'wb_cond_object',
        message0: '接近物体 / near object %1 在 / within %2 毫米',
        args0: [
          { type: 'field_input', name: 'NAME', text: 'part_a' },
          { type: 'input_value', name: 'MM', check: 'Number' },
        ],
        output: 'WbCondition',
        inputsInline: true,
        colour: COLOURS.sensing,
        tooltip: '使用标定后的工具到目标距离 / Calibrated tool-to-target distance',
      },
    ]
    if (Blockly.common && typeof Blockly.common.defineBlocksWithJsonArray === 'function') {
      Blockly.common.defineBlocksWithJsonArray(blocks)
    } else {
      Blockly.defineBlocksWithJsonArray(blocks)
    }
  }

  function numberShadow(value) {
    return { shadow: { type: 'math_number', fields: { NUM: value } } }
  }

  function wholeShadow(value) {
    return { shadow: { type: 'math_whole_number', fields: { NUM: value } } }
  }

  function conditionShadow() {
    return {
      shadow: {
        type: 'wb_cond_waypoint',
        fields: { NAME: 'pick' },
        inputs: { MM: numberShadow(5) },
      },
    }
  }

  function toolbox() {
    return {
      kind: 'categoryToolbox',
      contents: [
        {
          kind: 'category',
          name: '运动 / Motion',
          colour: COLOURS.motion,
          contents: [
            { kind: 'block', type: 'wb_move', inputs: { MM: numberShadow(20) } },
            { kind: 'block', type: 'wb_turn', inputs: { DEG: numberShadow(5) } },
            {
              kind: 'block',
              type: 'wb_approach',
              inputs: {
                DIST: numberShadow(3),
                TOL: numberShadow(0.3),
                STEP: numberShadow(5),
                STEPS: wholeShadow(6),
              },
            },
          ],
        },
        {
          kind: 'category',
          name: '控制 / Control',
          colour: COLOURS.control,
          contents: [
            { kind: 'block', type: 'wb_start' },
            {
              kind: 'block',
              type: 'wb_if',
              inputs: { COND: conditionShadow() },
            },
            {
              kind: 'block',
              type: 'wb_until',
              inputs: { COND: conditionShadow(), STEPS: wholeShadow(4) },
            },
          ],
        },
        {
          kind: 'category',
          name: '感知 / Sensing',
          colour: COLOURS.sensing,
          contents: [
            { kind: 'block', type: 'wb_cond_waypoint', inputs: { MM: numberShadow(5) } },
            { kind: 'block', type: 'wb_cond_recognized', inputs: { CONF: numberShadow(0.9) } },
            { kind: 'block', type: 'wb_cond_object', inputs: { MM: numberShadow(20) } },
          ],
        },
        {
          kind: 'category',
          name: '夹爪 / Gripper',
          colour: COLOURS.gripper,
          contents: [
            { kind: 'label', text: '程序格式 v1 没有夹爪步骤 / program format v1 has no gripper step' },
            { kind: 'label', text: '先用机械臂技能里的夹爪动作 / use an arm-skill gripper motion' },
          ],
        },
        {
          kind: 'category',
          name: '示教点 / Points',
          colour: COLOURS.points,
          contents: [{ kind: 'block', type: 'wb_goto' }],
        },
        {
          kind: 'category',
          name: '运算 / Operators',
          colour: COLOURS.operators,
          contents: [
            { kind: 'block', type: 'math_number', fields: { NUM: 10 } },
            { kind: 'block', type: 'math_whole_number', fields: { NUM: 4 } },
          ],
        },
      ],
    }
  }

  function theme() {
    var dark = WB.theme !== 'light'
    var styles = dark
      ? {
        workspaceBackgroundColour: '#1f1f1f',
        toolboxBackgroundColour: '#181818',
        toolboxForegroundColour: '#cccccc',
        flyoutBackgroundColour: '#252526',
        flyoutForegroundColour: '#cccccc',
        flyoutOpacity: 1,
        scrollbarColour: '#424242',
        scrollbarOpacity: 0.7,
        insertionMarkerColour: '#ffffff',
        insertionMarkerOpacity: 0.35,
        cursorColour: '#0078d4',
        markerColour: '#0078d4',
      }
      : {
        workspaceBackgroundColour: '#ffffff',
        toolboxBackgroundColour: '#f8f8f8',
        toolboxForegroundColour: '#3b3b3b',
        flyoutBackgroundColour: '#f3f3f3',
        flyoutForegroundColour: '#3b3b3b',
        flyoutOpacity: 1,
        scrollbarColour: '#c9c9c9',
        scrollbarOpacity: 0.8,
        insertionMarkerColour: '#1f1f1f',
        insertionMarkerOpacity: 0.28,
        cursorColour: '#005fb8',
        markerColour: '#005fb8',
      }
    var name = 'wb-' + (dark ? 'dark' : 'light')
    try {
      if (Blockly.Theme.defineTheme) {
        return Blockly.Theme.defineTheme(name, {
          base: Blockly.Themes.Classic,
          componentStyles: styles,
        })
      }
    } catch (error) {
      /* fall back to the built-in theme */
    }
    return Blockly.Themes.Classic
  }

  // -- generator --------------------------------------------------------------
  function trimName(value) {
    return typeof value === 'string' ? value.trim() : ''
  }

  function readName(block, field, errors) {
    var value = trimName(block.getFieldValue(field))
    if (!value) {
      errors.push('名称为空 / the name is empty')
      return ''
    }
    if (value.length > 64) {
      errors.push('名称最多 64 个字符 / names are limited to 64 characters')
      return value.slice(0, 64)
    }
    return value
  }

  function inputNumber(block, input, errors, options) {
    var opts = options || {}
    var target = block.getInputTargetBlock(input)
    if (!target) {
      errors.push('缺少数值 / a number is missing')
      return null
    }
    var value = Number(target.getFieldValue('NUM'))
    if (!Number.isFinite(value)) {
      errors.push('数值无效 / invalid number')
      return null
    }
    if (opts.integer && !Number.isInteger(value)) {
      errors.push('必须是整数 / must be a whole number')
      return null
    }
    if (opts.positive && value <= 0) {
      errors.push('必须大于 0 / must be greater than 0')
      return null
    }
    if (typeof opts.min === 'number' && value < opts.min) {
      errors.push('不能小于 ' + opts.min + ' / must be at least ' + opts.min)
      return null
    }
    if (typeof opts.max === 'number' && value > opts.max) {
      errors.push('不能大于 ' + opts.max + ' / must be at most ' + opts.max)
      return null
    }
    return value
  }

  function conditionOf(block, errors) {
    var target = block.getInputTargetBlock('COND')
    if (!target) {
      errors.push('缺少条件 / a condition is missing')
      return null
    }
    if (target.type === 'wb_cond_waypoint') {
      return { near_waypoint: readName(target, 'NAME', errors), mm: inputNumber(target, 'MM', errors, { positive: true }) }
    }
    if (target.type === 'wb_cond_recognized') {
      return {
        recognized: readName(target, 'NAME', errors),
        min_confidence: inputNumber(target, 'CONF', errors, { min: 0, max: 1 }),
      }
    }
    if (target.type === 'wb_cond_object') {
      return { near_object: readName(target, 'NAME', errors), mm: inputNumber(target, 'MM', errors, { positive: true }) }
    }
    errors.push('未知条件积木 / unknown condition block: ' + target.type)
    return null
  }

  function sequenceOf(block, input, errors, depth) {
    var first = block.getInputTargetBlock(input)
    return readSequence(first, errors, depth)
  }

  function readSequence(first, errors, depth) {
    var out = []
    var current = first
    var guard = 0
    while (current && guard < 500) {
      guard += 1
      var step = readStep(current, errors, depth)
      if (step) out.push(step)
      current = current.getNextBlock()
    }
    return out
  }

  function readStep(block, errors, depth) {
    if (depth > 8) {
      errors.push('最多嵌套 8 层 / at most eight nesting levels')
      return null
    }
    var type = block.type
    if (type === 'wb_move') {
      return { move: block.getFieldValue('DIR'), mm: inputNumber(block, 'MM', errors, { positive: true }) }
    }
    if (type === 'wb_turn') {
      return { turn: block.getFieldValue('DIR'), deg: inputNumber(block, 'DEG', errors, { positive: true }) }
    }
    if (type === 'wb_goto') {
      return { goto: readName(block, 'NAME', errors) }
    }
    if (type === 'wb_approach') {
      var sourceKind = block.getFieldValue('SRC')
      var source = {}
      source[sourceKind === 'range' ? 'range' : 'waypoint'] = readName(block, 'NAME', errors)
      var distance = inputNumber(block, 'DIST', errors, { positive: true })
      var tolerance = inputNumber(block, 'TOL', errors, { positive: true })
      var step = inputNumber(block, 'STEP', errors, { positive: true })
      var steps = inputNumber(block, 'STEPS', errors, { integer: true, min: 1, max: 64 })
      if (distance !== null && tolerance !== null && tolerance >= distance) {
        errors.push('容差必须小于距离 / tolerance must be smaller than distance')
      }
      return { approach: source, distance_mm: distance, tolerance_mm: tolerance, step_mm: step, max_steps: steps }
    }
    if (type === 'wb_if') {
      var cond = conditionOf(block, errors)
      return {
        if: cond,
        then: sequenceOf(block, 'THEN', errors, depth + 1),
        else: sequenceOf(block, 'ELSE', errors, depth + 1),
      }
    }
    if (type === 'wb_until') {
      var untilCond = conditionOf(block, errors)
      var body = readSequence(block.getInputTargetBlock('DO'), errors, depth + 1)
      if (!body.length) errors.push('重复直到需要至少一个积木 / until needs a body')
      return {
        until: untilCond,
        do: body,
        max_steps: inputNumber(block, 'STEPS', errors, { integer: true, min: 1, max: 64 }),
      }
    }
    if (type === 'controls_if' || type === 'math_number' || type === 'math_whole_number') {
      errors.push('这个积木不在程序格式 v1 里 / this block is not part of program format v1')
      return null
    }
    errors.push('未知积木 / unknown block: ' + type)
    return null
  }

  function estimate(blocks) {
    var cost = 0
    blocks.forEach(function (block) {
      cost += 1
      if (block.approach) cost += Number(block.max_steps) || 0
      else if (block.if) cost += Math.max(estimate(block.then || []), estimate(block.else || []))
      else if (block.until) cost += (Number(block.max_steps) || 0) * estimate(block['do'] || [])
    })
    return cost
  }

  function generate(workspace) {
    var errors = []
    var warnings = []
    if (!workspace) return { program: { version: 1, blocks: [] }, errors: ['积木编辑器还没准备好 / the block editor is not ready'], warnings: warnings }
    var tops = workspace.getTopBlocks(true)
    var hats = tops.filter(function (block) { return block.type === 'wb_start' })
    var others = tops.filter(function (block) { return block.type !== 'wb_start' })
    if (!hats.length) errors.push('需要“当 ▶ 开始”积木 / a "when start" hat block is required')
    if (hats.length > 1) errors.push('只能有一个“当 ▶ 开始”积木 / only one start block is allowed')
    others.forEach(function (block) {
      if (!block.getPreviousBlock()) {
        warnings.push('有积木没有连接到开始 / a block is not connected to the start')
      }
    })
    var blocks = hats.length ? readSequence(hats[0].getNextBlock(), errors, 0) : []
    var program = { version: 1, blocks: blocks }
    if (blocks.length && estimate(blocks) > 128) {
      errors.push('超过 128 次积木访问 / the program exceeds 128 block visits')
    }
    return { program: program, errors: errors, warnings: warnings }
  }

  // -- loader: program JSON -> Blockly serialization --------------------------
  function numState(value, whole) {
    return { block: { type: whole ? 'math_whole_number' : 'math_number', fields: { NUM: value } } }
  }

  function condState(cond) {
    if (!cond || typeof cond !== 'object') return null
    if ('recognized' in cond) {
      return {
        block: {
          type: 'wb_cond_recognized',
          fields: { NAME: String(cond.recognized) },
          inputs: { CONF: numState(Number(cond.min_confidence)) },
        },
      }
    }
    if ('near_waypoint' in cond) {
      return {
        block: {
          type: 'wb_cond_waypoint',
          fields: { NAME: String(cond.near_waypoint) },
          inputs: { MM: numState(Number(cond.mm)) },
        },
      }
    }
    if ('near_object' in cond) {
      return {
        block: {
          type: 'wb_cond_object',
          fields: { NAME: String(cond.near_object) },
          inputs: { MM: numState(Number(cond.mm)) },
        },
      }
    }
    return null
  }

  function chain(blocks) {
    if (!Array.isArray(blocks) || !blocks.length) return null
    var next = null
    for (var i = blocks.length - 1; i >= 0; i -= 1) {
      var state = blockState(blocks[i])
      if (!state) continue
      if (next) state.next = { block: next }
      next = state
    }
    return next
  }

  function blockState(block) {
    if (!block || typeof block !== 'object') return null
    if ('move' in block) {
      return { type: 'wb_move', fields: { DIR: String(block.move) }, inputs: { MM: numState(Number(block.mm)) } }
    }
    if ('turn' in block) {
      return { type: 'wb_turn', fields: { DIR: String(block.turn) }, inputs: { DEG: numState(Number(block.deg)) } }
    }
    if ('goto' in block) {
      return { type: 'wb_goto', fields: { NAME: String(block.goto) } }
    }
    if ('approach' in block) {
      var source = block.approach || {}
      var isRange = 'range' in source
      return {
        type: 'wb_approach',
        fields: { SRC: isRange ? 'range' : 'waypoint', NAME: String(source[isRange ? 'range' : 'waypoint'] || '') },
        inputs: {
          DIST: numState(Number(block.distance_mm)),
          TOL: numState(Number(block.tolerance_mm)),
          STEP: numState(Number(block.step_mm)),
          STEPS: numState(Number(block.max_steps), true),
        },
      }
    }
    if ('if' in block) {
      var condition = condState(block.if)
      var inputs = {}
      if (condition) inputs.COND = condition
      var thenState = chain(block.then)
      var elseState = chain(block.else)
      if (thenState) inputs.THEN = { block: thenState }
      if (elseState) inputs.ELSE = { block: elseState }
      return { type: 'wb_if', inputs: inputs }
    }
    if ('until' in block) {
      var untilCondition = condState(block.until)
      var untilInputs = { STEPS: numState(Number(block.max_steps), true) }
      if (untilCondition) untilInputs.COND = untilCondition
      var bodyState = chain(block['do'])
      if (bodyState) untilInputs.DO = { block: bodyState }
      return { type: 'wb_until', inputs: untilInputs }
    }
    return null
  }

  function programToState(program) {
    var blocks = program && Array.isArray(program.blocks) ? program.blocks : []
    var first = chain(blocks)
    var hat = { type: 'wb_start', x: 40, y: 40 }
    if (first) hat.next = { block: first }
    return { blocks: { languageVersion: 0, blocks: [hat] } }
  }

  // -- field warnings ---------------------------------------------------------
  function checkFieldRange(block) {
    if (!block || block.disposed) return
    var warnings = []
    function number(input, options) {
      var label = options && options.label ? options.label + ': ' : ''
      var target = block.getInputTargetBlock(input)
      if (!target) return null
      var value = Number(target.getFieldValue('NUM'))
      if (!Number.isFinite(value)) {
        warnings.push(label + '数值无效 / invalid number')
        return null
      }
      if (options && options.positive && value <= 0) warnings.push(label + '必须大于 0 / must be greater than 0')
      if (options && options.integer && !Number.isInteger(value)) warnings.push(label + '必须是整数 / must be a whole number')
      if (options && typeof options.min === 'number' && value < options.min) warnings.push(label + '最小 / min ' + options.min)
      if (options && typeof options.max === 'number' && value > options.max) warnings.push(label + '最大 / max ' + options.max)
      return value
    }
    if (block.type === 'wb_move') number('MM', { positive: true, label: '毫米 / mm' })
    if (block.type === 'wb_turn') number('DEG', { positive: true, label: '角度 / deg' })
    if (block.type === 'wb_approach') {
      var distance = number('DIST', { positive: true, label: '距离 / distance' })
      var tolerance = number('TOL', { positive: true, label: '容差 / tolerance' })
      number('STEP', { positive: true, label: '步长 / step' })
      number('STEPS', { integer: true, min: 1, max: 64, label: '最大步数 / max steps' })
      if (distance !== null && tolerance !== null && tolerance >= distance) {
        warnings.push('容差必须小于距离 / tolerance must be smaller than distance')
      }
    }
    if (block.type === 'wb_until') number('STEPS', { integer: true, min: 1, max: 64, label: '最大步数 / max steps' })
    if (block.type === 'wb_cond_recognized') number('CONF', { min: 0, max: 1, label: '置信度 / confidence' })
    if (block.type === 'wb_cond_waypoint' || block.type === 'wb_cond_object') {
      number('MM', { positive: true, label: '毫米 / mm' })
    }
    if (block.type === 'wb_goto' || block.type === 'wb_cond_waypoint'
      || block.type === 'wb_cond_object' || block.type === 'wb_cond_recognized') {
      var name = block.getFieldValue('NAME')
      if (typeof name === 'string' && (!name.trim() || name.length > 64)) {
        warnings.push('名称需为 1..64 个字符 / name must be 1..64 characters')
      }
    }
    try {
      block.setWarningText(warnings.length ? warnings.join('\n') : null)
    } catch (error) {
      /* block is leaving the workspace */
    }
  }

  // -- editor instance --------------------------------------------------------
  function create(spec, context) {
    var payload = spec.payload || {}
    var state = {
      name: payload.name || 'scratch',
      source: payload.source || 'user',
      scene: payload.scene || '',
      scenes: [],
      workspace: null,
      workspaceState: payload.workspace || null,
      program: payload.program || null,
      dirty: false,
      busy: false,
      ready: false,
      loading: false,
      fitted: false,
      disposed: false,
      lastBudget: null,
      job: null,
      jobTimer: null,
      jobEvents: 0,
      context: context || {},
    }

    var root = el('div', 'wb-scratch')
    var toolbar = el('div', 'wb-scratch-toolbar')
    toolbar.setAttribute('role', 'toolbar')
    toolbar.setAttribute('aria-label', '积木工具 / Block tools')

    var nameInput = document.createElement('input')
    nameInput.className = 'wb-input wb-name'
    nameInput.value = state.name
    nameInput.setAttribute('aria-label', '程序名 / Program name')
    nameInput.title = '程序名 / Program name (保存时使用 / used when saving)'
    toolbar.appendChild(nameInput)

    function toolButton(icon, label, primary, handler) {
      var button = el('button', primary ? 'wb-btn wb-btn-primary' : 'wb-btn')
      button.type = 'button'
      button.title = label
      button.appendChild(WB.util.icon(icon, 15))
      button.appendChild(document.createTextNode(label))
      button.addEventListener('click', handler)
      toolbar.appendChild(button)
      return button
    }

    var validateBtn = toolButton('check', '校验 / Validate', false, function () { validate() })
    var sceneSelect = document.createElement('select')
    sceneSelect.className = 'wb-select wb-scene'
    sceneSelect.setAttribute('aria-label', '仿真场景 / Simulation scene')
    sceneSelect.title = '仿真场景 / Simulation scene'
    var noneOption = document.createElement('option')
    noneOption.value = ''
    noneOption.textContent = '场景：无 / Scene: none'
    sceneSelect.appendChild(noneOption)
    toolbar.appendChild(sceneSelect)
    var simulateBtn = toolButton('play', '仿真 / Simulate', false, function () { simulate() })
    var executeBtn = toolButton('play', '执行 / Execute', true, function () { execute() })
    var saveBtn = toolButton('save', '保存 / Save', false, function () { save() })
    var exportBtn = toolButton('download', '导出 JSON / Export', false, function () { exportJson() })
    toolbar.appendChild(el('span', 'wb-spacer'))
    var fitBtn = el('button', 'wb-icon-btn')
    fitBtn.type = 'button'
    fitBtn.title = '缩放到全部积木 / Zoom to fit'
    fitBtn.setAttribute('aria-label', '缩放到全部积木 / Zoom to fit')
    fitBtn.appendChild(WB.util.icon('fit'))
    fitBtn.addEventListener('click', function () {
      if (state.workspace) state.workspace.zoomToFit()
    })
    toolbar.appendChild(fitBtn)
    root.appendChild(toolbar)

    var blocklyHost = el('div', 'wb-blockly')
    var loading = el('div', 'wb-blockly-loading', '正在加载 Blockly… / Loading Blockly…')
    blocklyHost.appendChild(loading)
    root.appendChild(blocklyHost)

    var meta = el('div', 'wb-scratch-meta')
    var metaState = el('span', null, '就绪 / Ready')
    var metaName = el('span', null, state.name)
    var metaBudget = el('span', null, '')
    meta.appendChild(metaState)
    meta.appendChild(metaName)
    meta.appendChild(metaBudget)
    root.appendChild(meta)

    var buttons = [validateBtn, simulateBtn, executeBtn, saveBtn, exportBtn, fitBtn]
    function setBusy(next) {
      state.busy = next
      buttons.forEach(function (button) { button.disabled = next })
      nameInput.disabled = next
      sceneSelect.disabled = next
    }
    setBusy(true)

    function setMeta(text, tone) {
      metaState.textContent = text
      metaState.style.color = tone === 'warn' ? 'var(--wb-warn)'
        : tone === 'error' ? 'var(--wb-error)'
          : tone === 'ok' ? 'var(--wb-ok)' : ''
      metaName.textContent = state.name
      metaBudget.textContent = state.lastBudget ? '最坏访问 / max visits ' + state.lastBudget : ''
    }

    function markDirty() {
      if (state.dirty) return
      state.dirty = true
      setMeta('未保存 / Unsaved', 'warn')
      if (state.context.tab) WB.layout.updateTab(state.context.tab.id, { dirty: true })
      scheduleSaveDraft()
    }

    var draftTimer = null
    function scheduleSaveDraft() {
      if (draftTimer) clearTimeout(draftTimer)
      draftTimer = setTimeout(function () {
        if (state.disposed) return
        WB.util.store.set('draft:' + state.context.tab.id, snapshot())
      }, 800)
    }

    function syncTitle() {
      if (!state.context.tab) return
      WB.layout.updateTab(state.context.tab.id, { title: state.name, dirty: state.dirty })
    }

    nameInput.addEventListener('input', function () {
      state.name = nameInput.value
      syncTitle()
      markDirty()
    })

    sceneSelect.addEventListener('change', function () {
      state.scene = sceneSelect.value
    })

    // -- Blockly lifecycle ----------------------------------------------------
    function inject(Blockly) {
      if (state.disposed) return
      state.workspace = Blockly.inject(blocklyHost, {
        toolbox: toolbox(),
        renderer: 'zelos',
        theme: theme(),
        media: BLOCKLY_BASE + 'media/',
        trashcan: false,
        sounds: false,
        rtl: false,
        grid: {
          spacing: 24,
          length: 3,
          colour: WB.theme === 'light' ? '#e5e5e5' : '#2b2b2b',
          snap: false,
        },
        move: { scrollbars: true, drag: true, wheel: false },
        zoom: { controls: true, wheel: true, startScale: 0.72, maxScale: 1.6, minScale: 0.3, scaleSpeed: 1.1 },
      })
      loading.hidden = true
      state.ready = true
      setBusy(false)
      loadWorkspace()
      if (!state.dirty) setMeta('就绪 / Ready')
      state.workspace.addChangeListener(onChange)
      if (typeof ResizeObserver === 'function') {
        state.resizeObserver = new ResizeObserver(function () {
          if (state.workspace && typeof Blockly.svgResize === 'function') Blockly.svgResize(state.workspace)
        })
        state.resizeObserver.observe(blocklyHost)
      }
      setTimeout(function () { fitAll() }, 120)
    }

    function fitAll() {
      if (!state.workspace) return
      var ws = state.workspace
      var metrics = null
      try { metrics = typeof ws.getMetrics === 'function' ? ws.getMetrics() : null } catch (error) { metrics = null }
      // A hidden tab has no size: running zoomToFit/scroll against a 0x0 view
      // would leave the first block clipped under the toolbox. Wait for onShow.
      if (!metrics || Number(metrics.viewWidth) < 40 || Number(metrics.viewHeight) < 40) return
      try {
        if (typeof ws.zoomToFit === 'function') ws.zoomToFit()
      } catch (error) { /* older Blockly */ }
      var hat = ws.getTopBlocks(true)[0]
      if (!hat) {
        state.fitted = true
        return
      }
      try {
        var scale = Number(ws.scale) || 1
        var xy = hat.getRelativeToSurfaceXY()
        // Pin the hat block 24 px inside the visible canvas and 20 px below the
        // top edge, to the right of the toolbox strip (never under the flyout).
        ws.scroll(24 - xy.x * scale, 20 - xy.y * scale)
        state.fitted = true
      } catch (error) {
        try { ws.scrollCenter() } catch (ignore) { /* not movable */ }
        state.fitted = true
      }
    }

    function onChange(event) {
      if (state.disposed || state.suppressDirty) return
      if (!event) return
      if (event.isUiEvent === true) return
      if (event.element === 'warning') return
      if (['create', 'delete', 'change', 'move'].indexOf(event.type) < 0) return
      markDirty()
      var ids = []
      if (event.blockId) ids.push(event.blockId)
      if (event.type === 'change' && event.element === 'field_name') {
        /* block id is in event.blockId */
      }
      if (event.type === 'move') {
        var scanned = state.workspace.getAllBlocks(false)
        scanned.forEach(function (block) { checkFieldRange(block) })
      } else {
        ids.forEach(function (id) {
          var block = state.workspace.getBlockById(id)
          if (block) checkFieldRange(block)
        })
      }
      updateMetaFromWorkspace()
    }

    function updateMetaFromWorkspace() {
      if (!state.ready || !state.workspace) return
      var result = generate(state.workspace)
      var count = 0
      state.workspace.getAllBlocks(false).forEach(function (block) {
        if (block.type !== 'wb_start') count += 1
      })
      metaBudget.textContent = count ? count + ' 个积木 / blocks' : ''
      void result
    }

    function loadWorkspace() {
      var Blockly = window.Blockly
      if (!state.workspace || !Blockly) return
      state.suppressDirty = true
      state.fitted = false
      try {
        loadWorkspaceInner(Blockly)
        if (state.workspace) {
          state.workspace.getAllBlocks(false).forEach(function (block) { checkFieldRange(block) })
        }
      } finally {
        // Blockly lays blocks out asynchronously after a load; ignore those
        // events so a freshly opened example is not marked unsaved.
        if (state.settleTimer) clearTimeout(state.settleTimer)
        state.settleTimer = setTimeout(function () {
          state.settleTimer = null
          if (state.disposed) return
          state.suppressDirty = false
          fitAll()
        }, 900)
      }
    }

    function loadWorkspaceInner(Blockly) {
      var draft = state.context.tab ? WB.util.store.get('draft:' + state.context.tab.id, null) : null
      if (draft && draft.workspace) {
        try {
          Blockly.serialization.workspaces.load(draft.workspace, state.workspace)
          state.dirty = true
          setMeta('草稿已恢复 / Draft restored', 'warn')
          updateMetaFromWorkspace()
          fitAll()
          return
        } catch (error) { /* fall through to the served workspace */ }
      }
      if (state.workspaceState) {
        try {
          Blockly.serialization.workspaces.load(state.workspaceState, state.workspace)
          state.workspaceState = null
          updateMetaFromWorkspace()
          fitAll()
          return
        } catch (error) {
          state.workspaceState = null
        }
      }
      if (state.program) {
        Blockly.serialization.workspaces.load(programToState(state.program), state.workspace)
      } else {
        Blockly.serialization.workspaces.load(programToState({ version: 1, blocks: [] }), state.workspace)
      }
      updateMetaFromWorkspace()
      fitAll()
    }

    function applyTheme() {
      if (!state.workspace || !window.Blockly) return
      try {
        state.workspace.setTheme(theme())
      } catch (error) { /* older renderer */ }
    }

    var unsubscribeTheme = WB.bus.on('theme', applyTheme)

    // -- scenes ---------------------------------------------------------------
    function loadScenes() {
      var index = WB.api.blocksIndex().then(function (payload) {
        var rows = payload && Array.isArray(payload.programs) ? payload.programs : []
        return rows.filter(function (row) { return row.has_scene }).map(function (row) { return row.name + '-scene' })
      }).catch(function () { return [] })
      index.then(function (scenes) {
        if (state.disposed) return
        state.scenes = scenes
        scenes.forEach(function (scene) {
          var option = document.createElement('option')
          option.value = scene
          option.textContent = scene
          sceneSelect.appendChild(option)
        })
        var preferred = payload.scene
          || (state.name && scenes.indexOf(state.name + '-scene') >= 0 ? state.name + '-scene' : '')
        if (preferred && (scenes.indexOf(preferred) >= 0 || preferred === (state.name + '-scene'))) {
          sceneSelect.value = preferred
          if (scenes.indexOf(preferred) < 0) {
            var extra = document.createElement('option')
            extra.value = preferred
            extra.textContent = preferred
            sceneSelect.appendChild(extra)
            sceneSelect.value = preferred
          }
          state.scene = preferred
        }
      })
    }

    // -- API actions ----------------------------------------------------------
    function outputResult(kind, result, fallbackTitle) {
      var entry = { status: 'ok', title: fallbackTitle }
      if (result && result.mode === 'validate') {
        entry.title = '校验通过 / Validation passed'
        entry.facts = [
          { label: '模式 / Mode', value: 'validate' },
          { label: '最坏访问 / Max visits', value: String(result.max_block_visits) },
        ]
        state.lastBudget = result.max_block_visits
      } else if (result && result.mode === 'simulate') {
        entry.title = '仿真完成 / Simulation finished'
        var finalDeg = Array.isArray(result.final_deg)
          ? result.final_deg.map(function (v) { return WB.util.fixed(v, 1) }).join(', ')
          : '—'
        entry.facts = [
          { label: '模式 / Mode', value: 'simulate' },
          { label: '关节 / Final', value: finalDeg + '°' },
        ]
        if (result.play_time_s !== undefined) {
          entry.facts.push({ label: '时长 / Time', value: WB.util.fixed(result.play_time_s, 1) + ' s' })
        }
        entry.json = result
      } else if (result && result.mode === 'execute') {
        entry.title = result.ok === false ? '执行失败 / Execution failed' : '执行完成 / Execution finished'
        entry.status = result.ok === false ? 'error' : 'ok'
        entry.json = result
      }
      if (result && Array.isArray(result.warnings) && result.warnings.length) entry.warnings = result.warnings
      if (result && Array.isArray(result.problems) && result.problems.length) {
        entry.error = result.problems.join('; ')
        entry.status = 'error'
      }
      WB.panel.output(kind, entry)
      setMeta(entry.status === 'error' ? '失败 / Failed' : '已就绪 / Ready', entry.status === 'error' ? 'error' : 'ok')
      syncTitle()
    }

    function currentProgram(label) {
      var result = generate(state.workspace)
      if (result.errors.length) {
        WB.panel.output(label, {
          status: 'error',
          title: '程序校验失败 / Program check failed',
          bullets: result.errors,
          warnings: result.warnings,
        })
        setMeta('校验失败 / Check failed', 'error')
        return null
      }
      return result
    }

    function validate() {
      var result = currentProgram('validate')
      if (!result) return
      setBusy(true)
      WB.api.runBlocks({ program: result.program, mode: 'validate' }).then(function (payload) {
        outputResult('validate', payload, '校验通过 / Validation passed')
      }).catch(function (error) {
        WB.panel.output('validate', { status: 'error', title: '校验失败 / Validation failed', error: endpointError(error) })
        setMeta('校验失败 / Check failed', 'error')
      }).then(function () { setBusy(false) })
    }

    function simulate() {
      var result = currentProgram('simulate')
      if (!result) return
      var scene = sceneSelect.value
      if (!scene) {
        WB.panel.output('simulate', {
          status: 'error',
          title: '先选择仿真场景 / Pick a simulation scene first',
          error: '场景下拉框里选一个 *-scene.json；没有场景的示例只能校验。 / Choose a matching *-scene.json; examples without a scene can only be validated.',
        })
        return
      }
      // The console's inline simulate mode wants the scene object; the named
      // mode loads examples/blocks/<name>-scene.json by itself, so an untouched
      // example takes that path. Edited programs can still validate.
      var cleanExample = state.source === 'example' && !state.dirty && scene === state.name + '-scene'
      var body = cleanExample
        ? { name: state.name, mode: 'simulate' }
        : { program: result.program, mode: 'simulate' }
      setBusy(true)
      WB.api.runBlocks(body, 120000).then(function (payload) {
        outputResult('simulate', payload, '仿真完成 / Simulation finished')
      }).catch(function (error) {
        var message = endpointError(error)
        if (!cleanExample && /scene/i.test(message)) {
          message = '编辑过的程序需要场景内容，控制台目前只为未修改的示例按名称加载场景。 / '
            + 'Edited programs need inline scene content; the console only loads scenes by name for unmodified examples. '
            + '先校验，或恢复示例后再仿真。 / Validate instead, or revert to the example before simulating.'
        }
        WB.panel.output('simulate', {
          status: 'error',
          title: '仿真失败 / Simulation failed',
          error: message,
          facts: [{ label: '场景 / Scene', value: scene }],
        })
      }).then(function () { setBusy(false) })
    }

    function execute() {
      var result = currentProgram('execute')
      if (!result) return
      setBusy(true)
      WB.api.runBlocks({ program: result.program, mode: 'validate' }).then(function (validation) {
        state.lastBudget = validation && validation.max_block_visits
        setBusy(false)
        return WB.layout.dialog({
          title: '执行积木程序 / Execute the block program',
          message: '机械臂会按程序实际运动，每一步都会校验。现在开始？ / The arm will move and every step is verified. Run it now?',
          facts: [
            { label: '积木 / Blocks', value: String(result.program.blocks.length) },
            { label: '最坏访问 / Max visits', value: validation && validation.max_block_visits !== undefined ? String(validation.max_block_visits) : '—' },
          ],
          bullets: result.warnings.concat(Array.isArray(validation && validation.problems) ? validation.problems : []),
          confirmLabel: '执行 / Run',
          cancelLabel: '取消 / Cancel',
          danger: true,
        })
      }).catch(function (error) {
        setBusy(false)
        WB.panel.output('execute', {
          status: 'error',
          title: '执行前的校验失败 / Pre-run validation failed',
          error: endpointError(error),
        })
        return false
      }).then(function (approved) {
        if (!approved) return
        return WB.api.runBlocks({ program: result.program, mode: 'execute' }, 120000).then(function (payload) {
          var jobId = payload && payload.job !== undefined ? payload.job : null
          WB.panel.output('execute', {
            status: 'ok',
            title: '已下发执行 / Execution started',
            facts: [{ label: '任务 / Job', value: jobId === null ? '—' : String(jobId) }],
          })
          WB.layout.updateJob({ id: jobId, label: state.name, kind: 'blocks', running: true })
          watchJob(jobId)
        }).catch(function (error) {
          WB.panel.output('execute', { status: 'error', title: '执行失败 / Execution failed', error: endpointError(error) })
        })
      })
    }

    function watchJob(jobId) {
      if (jobId === null || jobId === undefined) return
      state.job = jobId
      state.jobEvents = 0
      if (state.jobTimer) clearTimeout(state.jobTimer)
      var started = Date.now()
      function tick() {
        if (state.disposed) return
        WB.api.getJob(jobId).then(function (payload) {
          var job = payload && payload.job
          if (!job || job.running) {
            if (job) {
              WB.layout.updateJob({ id: jobId, label: job.label || state.name, kind: 'blocks', running: true, step: job.step, steps: job.steps })
              if (job.step) state.jobEvents = job.step
            }
            if (Date.now() - started > 10 * 60 * 1000) {
              WB.layout.updateJob(null)
              return
            }
            state.jobTimer = setTimeout(tick, 600)
            return
          }
          WB.layout.updateJob(null)
          var result = job.result || {}
          if (result.ok === false || result.error) {
            WB.panel.output('execute', {
              status: 'error',
              title: '执行结束，有错误 / Execution failed',
              error: WB.util.localeText(result.error) || String(result.error),
              json: result,
            })
            setMeta('执行失败 / Failed', 'error')
          } else {
            WB.panel.output('execute', {
              status: 'ok',
              title: '执行完成 / Execution finished',
              facts: [{ label: '任务 / Job', value: String(jobId) }, { label: '步骤 / Steps', value: String(state.jobEvents || '—') }],
            })
            setMeta('已执行 / Executed', 'ok')
          }
        }).catch(function () {
          state.jobTimer = setTimeout(tick, 1000)
        })
      }
      state.jobTimer = setTimeout(tick, 400)
    }

    function endpointError(error) {
      var status = error && error.status
      if (status === 404) {
        return '控制台还没有积木接口 / The console does not serve the block endpoint yet. 用 ?mock=1 预览。/ Add ?mock=1 to preview.'
      }
      if (status === 503) return '接口暂不可用，稍后再试 / The endpoint is temporarily unavailable.'
      var message = String(error && error.message || error)
      if (status === 400 && /no such file|not found|name/i.test(message)) {
        return '控制台还不支持直接提交积木 JSON / the console does not accept inline block JSON yet: ' + message
      }
      return message
    }

    function save() {
      var name = nameInput.value.trim()
      state.name = name
      if (!/^[\p{L}\p{N}_-]{1,64}$/u.test(name)) {
        WB.panel.output('save', {
          status: 'error',
          title: '程序名无效 / Invalid program name',
          error: '名称需为 1..64 个字母、数字、下划线或短横线 / 1..64 letters, digits, _ or -',
        })
        return
      }
      var result = currentProgram('save')
      if (!result) return
      var Blockly = window.Blockly
      var workspace = Blockly && state.workspace ? Blockly.serialization.workspaces.save(state.workspace) : null
      setBusy(true)
      WB.api.saveProgram(name, { program: result.program, workspace: workspace }).then(function () {
        state.dirty = false
        state.source = 'user'
        syncTitle()
        setMeta('已保存 / Saved', 'ok')
        WB.panel.output('save', {
          status: 'ok',
          title: '已保存 / Saved',
          facts: [{ label: '程序 / Program', value: name }, { label: '积木 / Blocks', value: String(result.program.blocks.length) }],
        })
        if (WB.views && WB.views.programs) {
          var view = WB.views.programs()
          if (view && typeof view.refresh === 'function') view.refresh()
        }
      }).catch(function (error) {
        WB.panel.output('save', { status: 'error', title: '保存失败 / Save failed', error: endpointError(error) })
      }).then(function () { setBusy(false) })
    }

    function exportJson() {
      var result = currentProgram('export')
      if (!result) return
      WB.util.download(state.name + '.json', JSON.stringify(result.program, null, 2))
      WB.panel.output('export', {
        status: 'ok',
        title: '已导出 JSON / JSON exported',
        facts: [{ label: '文件 / File', value: state.name + '.json' }],
        json: result.program,
      })
    }

    // -- snapshot & API -------------------------------------------------------
    function snapshot() {
      var Blockly = window.Blockly
      var workspace = null
      if (Blockly && state.workspace) {
        try {
          workspace = Blockly.serialization.workspaces.save(state.workspace)
        } catch (error) {
          workspace = null
        }
      }
      var program = state.program
      if (state.workspace) {
        var result = generate(state.workspace)
        if (result.errors.length === 0) program = result.program
      }
      return {
        name: state.name,
        source: state.source,
        scene: state.scene,
        program: program,
        workspace: workspace,
      }
    }

    // Restore a local draft when the tab was not saved before a reload.
    if (!state.workspaceState && state.context.tab) {
      var draft = WB.util.store.get('draft:' + state.context.tab.id, null)
      if (draft && draft.workspace) {
        state.program = draft.program || state.program
        state.name = draft.name || state.name
        state.scene = draft.scene || state.scene
        nameInput.value = state.name
      }
    }

    setMeta('正在加载 / Loading…')
    loadScenes()
    ensureBlockly().then(function (Blockly) {
      inject(Blockly)
    }).catch(function (error) {
      loading.textContent = '无法加载 Blockly / Blockly could not load: ' + String(error && error.message || error)
      setMeta('加载失败 / Blockly failed to load', 'error')
      setBusy(false)
    })

    return {
      element: root,
      onShow: function () {
        if (!state.workspace || !window.Blockly) return
        setTimeout(function () {
          if (state.disposed || !state.workspace) return
          window.Blockly.svgResize(state.workspace)
          if (!state.fitted) fitAll()
        }, 30)
      },
      onHide: function () {},
      dispose: function () {
        state.disposed = true
        if (state.settleTimer) clearTimeout(state.settleTimer)
        unsubscribeTheme()
        if (state.jobTimer) clearTimeout(state.jobTimer)
        if (draftTimer) clearTimeout(draftTimer)
        if (state.resizeObserver) state.resizeObserver.disconnect()
        if (state.workspace) {
          try { state.workspace.dispose() } catch (error) { /* already gone */ }
          state.workspace = null
        }
        if (state.context.tab) WB.util.store.remove('draft:' + state.context.tab.id)
      },
      snapshot: snapshot,
      save: save,
      validate: validate,
    }
  }

  var api = {
    create: create,
    generate: generate,
    programToState: programToState,
    preload: function () { return ensureBlockly() },
    COLUMNS: COLOURS,
  }
  return api
})()
