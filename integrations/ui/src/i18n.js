/**
 * Bilingual strings for the robot panel and the tool cards.
 *
 * Short labels stay bilingual in both dictionaries ("中文 / English", Chinese
 * first) so a mixed-language session reads the same everywhere.  Long
 * sentences (hints, confirmations) follow the active locale instead.
 *
 * Plain script: it shares one scope with the other sources and is bundled by
 * integrations/ui/build.mjs.  No imports, no dependencies.
 */

var RA_TEXT = {
  zh: {
    'app.title': '机械臂 / Robot',

    'status.ready': '就绪 / Ready',
    'status.dry': '只读 / Dry run',
    'status.stopped': '已停止 / Stopped',
    'status.estop': '急停 / E-stop',
    'status.offline': '未连接 / Offline',

    'action.stop': '停止 / Stop',
    'action.resume': '恢复 / Resume',
    'action.estop': '急停 / E-stop',

    'camera.title': '相机 / Camera',
    'camera.color': '彩色 / Color',
    'camera.depth': '深度 / Depth',
    'camera.waiting': '等待画面…',
    'camera.offline': '相机未连接：启动 ra-camera-replay 或 ra-camera 后会自动出现画面。',
    'camera.error': '相机读取失败，稍后会自动重试。',
    'camera.alt': '机械臂相机画面 / Robot camera frame',

    'joints.title': '关节 / Joints',
    'joints.empty': '没有关节数据 / No joint data',

    'eef.title': '末端位置 / End effector',
    'eef.unit': 'mm',

    'motions.title': '动作 / Motions',
    'motions.empty': '没有动作 / No motions',
    'motions.noArm': '先在机械臂技能里勾选型号 / Select an arm skill first',
    'motions.robot': '机械臂 / Robot',
    'motions.duration': '时长 / Duration',
    'motions.play': '播放 / Play',
    'motions.loading': '正在预览…',
    'motions.previewFailed': '预览失败，动作未下发。',
    'motions.confirm': '播放会让机械臂实际运动，确认现在开始？',
    'motions.confirmYes': '确认播放 / Yes, play',
    'motions.confirmNo': '取消 / Cancel',
    'motions.started': '已开始播放 / Playback started',
    'motions.playFailed': '播放失败，请查看预览中的问题。',
    'motions.playTime': '播放时长 / Play time',
    'motions.approach': '接近变化 / Approach',
    'motions.warnings': '警告 / Warnings',
    'motions.problems': '问题 / Problems',
    'motions.speed': '速度 / Speed',
    'motions.close': '收起 / Close',

    'arms.title': '机械臂技能 / Arm skills',
    'arms.search': '筛选技能 / Filter skills',
    'arms.import': '导入 / Import',
    'arms.selectAll': '全选 / Select all',
    'arms.deselectAll': '取消选择 / Deselect all',
    'arms.invert': '反选 / Invert',
    'arms.imported': '导入 / Imported',
    'arms.remove': '移除 / Remove',
    'arms.removeConfirm': '移除这个技能包？ / Remove this arm skill?',
    'arms.removeYes': '确认移除 / Remove',
    'arms.removeNo': '取消 / Cancel',
    'arms.empty': '没有机械臂技能 / No arm skills',
    'arms.noMatch': '没有匹配的技能 / No matching skills',
    'arms.importFailed': '导入失败 / Import failed',
    'arms.removeFailed': '移除失败 / Remove failed',
    'arms.selectFailed': '更新选择失败 / Could not update the selection',
    'arms.importUnsupported': '这个宿主不支持导入 / This host cannot import arm skills',
    'arms.removeUnsupported': '这个宿主不支持移除 / This host cannot remove arm skills',

    'kind.say': '指令 / Instruction',
    'kind.play': '动作 / Motion',
    'kind.blocks': '程序 / Program',
    'kind.look': '相机 / Camera',
    'kind.state': '状态 / State',
    'kind.stop': '停止 / Stop',
    'kind.estop': '急停 / E-stop',
    'kind.unknown': '工具 / Tool',

    'result.executed': '已执行 / Executed',
    'result.preview': '仅预览 / Preview only',
    'result.declined': '已拒绝 / Declined',
    'result.failed': '失败 / Failed',
    'result.running': '运行中 / Running',

    'metric.baseDelta': '位移 / Δ',
    'metric.maxJoint': '最大关节变化 / Max joint change',
    'metric.positionError': '位置误差 / Position error',
    'metric.endError': '终点误差 / End error',
    'metric.jointError': '关节误差 / Joint error',
    'metric.visits': '块访问 / Block visits',
    'metric.mode': '模式 / Mode',
    'metric.timeScale': '时间倍率 / Time scale',
    'metric.warnings': '警告 / Warnings',
    'metric.problems': '问题 / Problems',
    'metric.image': '图片 / Image',
    'metric.error': '错误 / Error',
    'metric.noImage': '没有图片 / No image',
  },
  en: {},
}

// Short labels are identical in both dictionaries (bilingual), so copy them
// and then override the long sentences for English.
RA_TEXT.en = Object.assign({}, RA_TEXT.zh, {
  'camera.waiting': 'Waiting for a frame…',
  'camera.offline': 'Camera offline — start ra-camera-replay or ra-camera and the frame returns.',
  'camera.error': 'Camera read failed; retrying automatically.',
  'motions.loading': 'Previewing…',
  'motions.previewFailed': 'Preview failed, nothing was sent to the arm.',
  'motions.confirm': 'Playback moves the real arm. Start it now?',
  'motions.started': 'Playback started',
  'motions.playFailed': 'Playback failed — see the preview problems.',
})

// Localize one backend warning/problem string.  The broker and the motion
// checker speak English; the panel shows the same sentence bilingually and
// falls back to the raw text for anything it does not know.
var RA_MESSAGE_PATTERNS = [
  {
    re: /^J(\d+) range \[([-\d.]+), ([-\d.]+)\] deg leaves soft limits \[([-\d.]+), ([-\d.]+)\] by ([-\d.]+) deg; clipped to the soft limit$/,
    make: function (m) {
      var n = m[1]
      var over = m[6]
      return 'J' + n + ' 录制范围超出软限位 ' + over + '°，回放时贴着软限位 / '
        + 'J' + n + ' range exceeds the soft limit by ' + over + '°, clipped'
    },
  },
  {
    re: /^J(\d+) range \[([-\d.]+), ([-\d.]+)\] deg leaves soft limits \[([-\d.]+), ([-\d.]+)\]$/,
    make: function (m) {
      return 'J' + m[1] + ' 录制范围超出软限位 / J' + m[1] + ' range exceeds the soft limit'
    },
  },
  {
    re: /^motion is for a (\d+)-joint arm \(([^)]+)\), the connected arm reports (\d+) joints$/,
    make: function (m) {
      return '动作录制为 ' + m[1] + ' 轴（' + m[2] + '），当前机械臂是 ' + m[3] + ' 轴 / '
        + 'Motion is for a ' + m[1] + '-DoF arm (' + m[2] + '), the connected arm reports '
        + m[3] + ' joints'
    },
  },
  {
    re: /^J(\d+) target ([-\d.]+)°? differs from measured ([-\d.]+)°? by ([-\d.]+)°?$/,
    make: function (m) {
      return 'J' + m[1] + ' 目标 ' + m[2] + '° 与实测 ' + m[3] + '° 相差 ' + m[4] + '° / '
        + 'J' + m[1] + ' target ' + m[2] + '° differs from measured ' + m[3] + '° by ' + m[4] + '°'
    },
  },
]

function raLocalizeMessage(text) {
  var raw = String(text === undefined || text === null ? '' : text)
  for (var i = 0; i < RA_MESSAGE_PATTERNS.length; i += 1) {
    var match = RA_MESSAGE_PATTERNS[i].re.exec(raw)
    if (match) return RA_MESSAGE_PATTERNS[i].make(match)
  }
  return raw
}

var RA_LOCALE = 'zh'

/** Normalise a locale tag: 'zh-CN' -> 'zh', 'en-US' -> 'en', junk -> default. */
function raResolveLocale(tag) {
  var value = typeof tag === 'string' ? tag.trim().toLowerCase() : ''
  if (value.indexOf('zh') === 0) return 'zh'
  if (value.indexOf('en') === 0) return 'en'
  if (!value && typeof navigator !== 'undefined' && navigator && typeof navigator.language === 'string') {
    return raResolveLocale(navigator.language)
  }
  return 'zh'
}

function setLocale(tag) {
  RA_LOCALE = raResolveLocale(tag)
  return RA_LOCALE
}

function getLocale() {
  return RA_LOCALE
}

function t(key) {
  var table = RA_TEXT[RA_LOCALE] || RA_TEXT.zh
  if (typeof table[key] === 'string') return table[key]
  if (typeof RA_TEXT.zh[key] === 'string') return RA_TEXT.zh[key]
  return String(key)
}
