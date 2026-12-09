/**
 * Host plugin for the Robot Agent console.
 *
 * The plugin never talks to robot hardware. It only calls the local Python
 * console HTTP API, previews every motion, asks the human through the DSH
 * approval service, and refuses motion while the cached robot state is unsafe.
 *
 * Built for DSH. Not affiliated with the Robot Agent project.
 */

import { Readable } from 'node:stream'

const DEFAULT_BASE_URL = 'http://127.0.0.1:8080'
const DEFAULT_TIMEOUT_MS = 15000
const JOB_POLL_MS = 300

/**
 * Resolve DSH's tool helper without making the module unimportable in a test or
 * a host that has no package tree. A plain object definition is already the
 * shape `ctx.tools.register` accepts, so the identity fallback keeps tests and
 * lightweight hosts working while real DSH installations get argument
 * validation.
 */
let defineTool
try {
  ;({ defineTool } = await import('@deepseek-ai/dsh-tools'))
} catch {
  defineTool = (definition) => definition
}

/** Resolve the schema library the 0.1.5 DSH packages use. */
let z
try {
  const schemastery = await import('@deepseek-ai/schemastery')
  z = schemastery.default ?? schemastery
} catch {
  z = undefined
}

const fallbackConfigSchema = {
  '~standard': {
    version: 1,
    vendor: 'dsh-robot-agent',
    validate(value) {
      const raw = value && typeof value === 'object' ? value : {}
      const timeout = Number(raw.requestTimeoutMs)
      return {
        value: {
          baseUrl: typeof raw.baseUrl === 'string' && raw.baseUrl.trim()
            ? raw.baseUrl.trim()
            : DEFAULT_BASE_URL,
          requestTimeoutMs: Number.isFinite(timeout) && timeout > 0 ? timeout : DEFAULT_TIMEOUT_MS,
        },
      }
    },
  },
}

/** Plugin configuration: console base URL and one request timeout. */
export const Config = z
  ? z.object({
    baseUrl: z.string().default(DEFAULT_BASE_URL),
    requestTimeoutMs: z.natural().default(DEFAULT_TIMEOUT_MS),
  })
  : fallbackConfigSchema

export const name = 'robot-agent'

/** Services required to register tools, ask humans, serve routes, and save images. */
export const inject = ['tools', 'approval', 'webServer', 'attachments']

/** The cached safety state read by the monotonic motion guard. */
let cachedState = null

/**
 * Test-only state injection. Production code only reads `cachedState` from the
 * 1 Hz poller; the host test injects an unsafe snapshot directly without
 * touching the real emergency-stop endpoint (which latches the simulator).
 */
export const __testing = {
  setCachedState(next) {
    cachedState = next
  },
  getCachedState() {
    return cachedState
  },
}

const MOTION_TOOLS = new Set(['robot_say', 'robot_play_motion'])

function normalizeBaseUrl(value) {
  return String(value || DEFAULT_BASE_URL).replace(/\/+$/, '')
}

function rounded(value, digits = 2) {
  if (typeof value !== 'number' || !Number.isFinite(value)) return null
  const factor = 10 ** digits
  return Math.round(value * factor) / factor
}

function formatVector(vector, digits = 1) {
  if (!Array.isArray(vector)) return '—'
  return vector.map((value) => {
    const number = rounded(Number(value), digits)
    if (number === null) return '—'
    return number > 0 ? `+${number}` : String(number)
  }).join(',')
}

function maxJointChange(start, target) {
  if (!Array.isArray(start) || !Array.isArray(target)) return null
  const length = Math.min(start.length, target.length)
  let max = 0
  for (let index = 0; index < length; index += 1) {
    const delta = Math.abs(Number(target[index]) - Number(start[index]))
    if (Number.isFinite(delta) && delta > max) max = delta
  }
  return rounded(max, 2)
}

function previewProblem(preview) {
  if (!preview || typeof preview !== 'object') return 'the robot console returned no preview'
  if (preview.error) return String(preview.error)
  if (Array.isArray(preview.problems) && preview.problems.length > 0) {
    return preview.problems.map(String).join('; ')
  }
  if (preview.ok === false) return 'the robot console preview is not ok'
  return undefined
}

function isMotionPreview(preview) {
  return Boolean(preview) && Array.isArray(preview.start_deg) && Array.isArray(preview.target_deg)
}

function resultIsOk(result) {
  if (!result || typeof result !== 'object') return true
  if (result.ok === false) return false
  if (result.error) return false
  if (typeof result.code === 'number' && result.code !== 0) return false
  return true
}

function abortReason(signal) {
  if (signal?.reason instanceof Error) return signal.reason
  const error = new Error('robot-agent: the robot operation was aborted')
  error.name = 'AbortError'
  return error
}

function abortableSleep(milliseconds, signal) {
  return new Promise((resolve, reject) => {
    if (signal?.aborted) {
      reject(abortReason(signal))
      return
    }
    const timer = setTimeout(() => {
      cleanup()
      resolve()
    }, milliseconds)
    const onAbort = () => {
      cleanup()
      reject(abortReason(signal))
    }
    const cleanup = () => {
      clearTimeout(timer)
      signal?.removeEventListener?.('abort', onAbort)
    }
    signal?.addEventListener?.('abort', onAbort, { once: true })
  })
}

/** One backend failure with the URL, status, and actionable startup advice. */
class BackendError extends Error {
  constructor(message, status, body) {
    super(message)
    this.name = 'BackendError'
    this.status = status
    this.body = body
  }
}

function unreachableMessage(url, timeoutMs, cause) {
  const detail = cause instanceof Error ? cause.message : String(cause ?? 'unknown error')
  return `robot-agent: cannot reach the robot console at ${url} (timeout ${timeoutMs} ms): ${detail}. `
    + 'Start `ra-console` and `ra-armd --backend sim` (and `ra-camera-replay` for camera frames), then retry.'
}

const toolText = (text) => [{ type: 'text', text }]

function jsonText(value) {
  try {
    return JSON.stringify(value, null, 2)
  } catch {
    return String(value)
  }
}

function compact(object) {
  const result = {}
  for (const [key, value] of Object.entries(object)) {
    if (value !== undefined) result[key] = value
  }
  return result
}

function motionStatus(value) {
  if (value?.executed) return value.ok ? 'executed' : 'failed'
  if (value?.decision) return 'declined'
  if (value?.error) return 'failed'
  return 'preview'
}

function motionMeta(tool, value) {
  const preview = value?.preview ?? {}
  const result = value?.result ?? {}
  const maxJointDeg = maxJointChange(preview.start_deg, preview.target_deg)
  return compact({
    tool,
    status: motionStatus(value),
    ok: value?.ok === true,
    executed: value?.executed === true,
    decision: value?.decision,
    instruction: preview.instruction,
    name: value?.name ?? preview.motion?.name,
    speed_percent: preview.speed_percent,
    speed: preview.speed,
    mode: value?.mode,
    base_delta_mm: preview.base_delta_mm ?? result.base_delta_mm,
    max_joint_deg: maxJointDeg,
    play_time_s: preview.play_time_s,
    approach_max_deg: preview.approach_max_deg,
    position_error_mm: result.position_error_mm,
    end_error_deg: result.end_error_deg,
    joint_error_deg: result.joint_error_deg,
    max_block_visits: preview.max_block_visits,
    warnings: preview.warnings ?? result.warnings,
    problems: preview.problems ?? result.problems,
    error: value?.error,
    message: result.message ?? value?.message,
  })
}

function renderMotion(tool, title, value) {
  const lines = []
  const preview = value?.preview ?? {}
  const result = value?.result ?? {}
  const maxJointDeg = maxJointChange(preview.start_deg, preview.target_deg)
  if (value?.executed) {
    lines.push(resultIsOk(result) ? `${title}: executed / 已执行` : `${title}: executed with a problem / 已执行但有异常`)
  } else if (value?.decision) {
    lines.push(`${title}: declined, no motion was sent / 已拒绝，未发送动作（${value.decision}）`)
  } else if (value?.error) {
    lines.push(`${title}: failed / 失败 — ${value.error}`)
  } else {
    lines.push(`${title}: preview only, no motion was sent / 仅预览，未发送动作`)
  }
  if (preview.base_delta_mm) lines.push(`base_delta_mm: (${formatVector(preview.base_delta_mm)}) mm`)
  if (maxJointDeg !== null) lines.push(`max joint change: ${maxJointDeg} deg / 最大关节变化 ${maxJointDeg}°`)
  if (preview.speed_percent !== undefined) lines.push(`speed: ${preview.speed_percent}%`)
  if (preview.speed !== undefined) lines.push(`speed scale: ×${preview.speed}`)
  if (preview.play_time_s !== undefined) lines.push(`play_time_s: ${preview.play_time_s}`)
  if (preview.approach_max_deg !== undefined) lines.push(`approach_max_deg: ${preview.approach_max_deg}`)
  if (result.position_error_mm !== undefined) lines.push(`position_error_mm: ${result.position_error_mm}`)
  if (result.end_error_deg !== undefined) lines.push(`end_error_deg: ${result.end_error_deg}`)
  if (preview.max_block_visits !== undefined) lines.push(`max_block_visits: ${preview.max_block_visits}`)
  if (result.message) lines.push(result.message)
  const warnings = preview.warnings ?? result.warnings
  if (Array.isArray(warnings) && warnings.length > 0) {
    lines.push(`warnings: ${warnings.map(String).join('; ')}`)
  }
  const problems = preview.problems ?? result.problems
  if (Array.isArray(problems) && problems.length > 0) {
    lines.push(`problems: ${problems.map(String).join('; ')}`)
  }
  if (value?.error && (value?.executed || value?.decision)) lines.push(`error: ${value.error}`)
  return toolText(lines.join('\n'))
}

export function apply(ctx, config) {
  const baseUrl = normalizeBaseUrl(config?.baseUrl)
  const requestTimeoutMs = Number(config?.requestTimeoutMs) > 0
    ? Number(config.requestTimeoutMs)
    : DEFAULT_TIMEOUT_MS

  async function fetchBackend(url, init = {}, options = {}) {
    const timeoutMs = Number(options.timeoutMs) > 0 ? Number(options.timeoutMs) : requestTimeoutMs
    const timeoutSignal = AbortSignal.timeout(timeoutMs)
    const callerSignal = options.signal
    const signal = callerSignal && typeof AbortSignal.any === 'function'
      ? AbortSignal.any([callerSignal, timeoutSignal])
      : callerSignal ?? timeoutSignal
    try {
      return await fetch(url, { ...init, signal })
    } catch (error) {
      if (callerSignal?.aborted) throw abortReason(callerSignal)
      throw new BackendError(unreachableMessage(url, timeoutMs, error), 0)
    }
  }

  async function backendRequest(path, options = {}) {
    const method = options.method ?? 'GET'
    const url = `${baseUrl}${path}`
    const headers = {}
    let body
    if (options.body !== undefined) {
      headers['content-type'] = 'application/json'
      body = JSON.stringify(options.body)
    }
    const response = await fetchBackend(url, { method, headers, body }, { signal: options.signal })
    const text = await response.text()
    let payload = null
    if (text.trim()) {
      try {
        payload = JSON.parse(text)
      } catch {
        payload = text
      }
    }
    if (!response.ok) {
      const detail = payload && typeof payload === 'object'
        ? payload.error ?? payload.message ?? jsonText(payload)
        : payload
      throw new BackendError(
        `robot-agent: ${method} ${url} failed with HTTP ${response.status}: ${String(detail || response.statusText).trim()}. `
          + 'If the console is not running, start `ra-console` and `ra-armd --backend sim`.',
        response.status,
        payload,
      )
    }
    return payload
  }

  async function backendBytes(path, options = {}) {
    const url = `${baseUrl}${path}`
    const response = await fetchBackend(url, { cache: 'no-store' }, { signal: options.signal })
    const contentType = (response.headers.get('content-type') || '').split(';')[0].trim().toLowerCase()
    if (!response.ok) {
      const text = await response.text()
      let detail = text
      try {
        const parsed = JSON.parse(text)
        detail = parsed.error ?? parsed.message ?? text
      } catch {
        // keep the raw text
      }
      const suffix = response.status === 503
        ? ' The camera has no frame yet; start `ra-camera-replay` (or `ra-camera`) and retry.'
        : ' Start `ra-console` and `ra-armd --backend sim` if the console is not running.'
      throw new BackendError(
        `robot-agent: GET ${url} failed with HTTP ${response.status}: ${String(detail).trim()}.${suffix}`,
        response.status,
        text,
      )
    }
    const bytes = new Uint8Array(await response.arrayBuffer())
    return { bytes, contentType }
  }

  async function backendText(path, options = {}) {
    const url = `${baseUrl}${path}`
    const response = await fetchBackend(url, { cache: 'no-store' }, { signal: options.signal })
    const text = await response.text()
    if (!response.ok) {
      let detail = text
      try {
        const parsed = JSON.parse(text)
        detail = parsed.error ?? parsed.message ?? text
      } catch {
        // keep the raw text
      }
      throw new BackendError(
        `robot-agent: GET ${url} failed with HTTP ${response.status}: ${String(detail).trim()}. `
          + 'Start `ra-console` and `ra-armd --backend sim` if the console is not running.',
        response.status,
        text,
      )
    }
    return {
      text,
      contentType: (response.headers.get('content-type') || '').split(';')[0].trim().toLowerCase(),
    }
  }

  /** Compact arm-skill rows shared by robot_skills and robot_select_skills. */
  function skillSummary(payload) {
    const rows = Array.isArray(payload?.arms) ? payload.arms : []
    const enabled = Array.isArray(payload?.enabled) ? payload.enabled.slice() : []
    return {
      enabled,
      available: rows.map((arm) => compact({
        id: arm.id,
        name: arm.name,
        vendor: arm.vendor,
        vendor_zh: arm.vendor_zh,
        dof_label: arm.dof_label,
        summary: arm.summary,
        enabled: enabled.includes(arm.id),
        source: arm.source,
        motions: Array.isArray(arm.motions) ? arm.motions : [],
      })),
    }
  }

  async function waitForJob(jobId, signal) {
    try {
      for (;;) {
        const payload = await backendRequest(`/api/job?id=${encodeURIComponent(String(jobId))}`, { signal })
        const job = payload?.job ?? payload
        if (!job || job.running !== true) return job ?? null
        await abortableSleep(JOB_POLL_MS, signal)
      }
    } catch (error) {
      if (signal?.aborted) {
        try {
          await backendRequest('/api/job/stop', { method: 'POST', body: {} })
        } catch {
          // the caller is already aborting; the stop attempt is best effort
        }
        throw abortReason(signal)
      }
      throw error
    }
  }

  async function askApproval(exec, toolName, reason) {
    let outcome
    try {
      outcome = await ctx.approval.request({
        agent: exec.agent,
        toolName,
        callId: exec.callId,
        signal: exec.signal,
        reason,
      })
    } catch (error) {
      return {
        allowed: false,
        decision: 'unavailable',
        error: error instanceof Error ? error.message : String(error),
      }
    }
    return { allowed: outcome === 'allowed-once', decision: outcome }
  }

  async function executeJob(path, body, exec) {
    const started = await backendRequest(path, { method: 'POST', body, signal: exec.signal })
    const jobId = started?.job
    if (jobId === undefined || jobId === null) {
      throw new BackendError(`robot-agent: POST ${baseUrl}${path} did not return a job id`, 0, started)
    }
    return waitForJob(jobId, exec.signal)
  }

  async function runApprovedMotion(exec, toolName, preview, reason, start) {
    const problem = previewProblem(preview)
    if (problem) {
      return { ok: false, executed: false, preview, error: problem }
    }
    const approval = await askApproval(exec, toolName, reason)
    if (!approval.allowed) {
      return compact({
        ok: false,
        executed: false,
        decision: approval.decision,
        preview,
        error: approval.error ?? `robot-agent: approval ${approval.decision}; no motion was sent`,
      })
    }
    const job = await start()
    const result = job?.result ?? job
    return {
      ok: resultIsOk(result),
      executed: true,
      preview,
      result,
    }
  }

  function approvalReasonForSay(preview, instruction) {
    const maxJointDeg = maxJointChange(preview.start_deg, preview.target_deg)
    const delta = preview.base_delta_mm ? `(${formatVector(preview.base_delta_mm)})` : '(—)'
    const speed = preview.speed_percent ?? 10
    const zh = `${instruction}：末端 Δ${delta} mm，最大关节变化 ${maxJointDeg ?? '—'}°，速度 ${speed}%`
    const en = `instruction "${instruction}": end-effector Δ${delta} mm, max joint change ${maxJointDeg ?? '—'}°, speed ${speed}%`
    return `${zh} / ${en}`
  }

  function approvalReasonForPlay(preview) {
    const name = preview.motion?.name ?? preview.name ?? 'motion'
    const speed = preview.speed ?? 0.5
    const time = preview.play_time_s ?? '—'
    const approach = preview.approach_max_deg ?? '—'
    return `动作 ${name}：预计 ${time} 秒，接近最大关节变化 ${approach}°，速度 ×${speed} / motion ${name}: about ${time} s, approach max joint change ${approach}°, speed ×${speed}`
  }

  function approvalReasonForBlocks(name, preview) {
    const visits = preview?.max_block_visits
    const suffix = visits === undefined ? '' : `，最大块访问 ${visits} 次 / max block visits ${visits}`
    return `积木程序 ${name}：模式 execute，验证通过，机械臂将移动${suffix} / block program ${name}: mode execute, validation passed, the arm will move${visits === undefined ? '' : `, max block visits ${visits}`}`
  }

  // Keep the guard's snapshot fresh for the lifetime of the plugin. The timer
  // is unref'd so a host shutdown is never held open by this poller, and the
  // effect disposer clears it when the plugin unloads.
  ctx.effect(() => {
    let disposed = false
    const refresh = () => {
      if (disposed) return
      backendRequest('/api/state')
        .then((state) => {
          cachedState = state
        })
        .catch((error) => {
          cachedState = {
            connected: false,
            error: error instanceof Error ? error.message : String(error),
          }
        })
    }
    refresh()
    const timer = setInterval(refresh, 1000)
    if (typeof timer.unref === 'function') timer.unref()
    return () => {
      disposed = true
      clearInterval(timer)
    }
  }, 'robot-agent: poll /api/state every 1000 ms')

  // Monotonic deny: later policy listeners cannot undo this refusal.
  ctx.tools.guard((execution) => {
    if (!MOTION_TOOLS.has(execution.name) && execution.name !== 'robot_run_blocks') return undefined
    if (execution.name === 'robot_run_blocks') {
      const mode = execution.arguments && typeof execution.arguments === 'object'
        ? execution.arguments.mode
        : undefined
      if (mode !== 'execute') return undefined
    }
    const state = cachedState
    if (!state || state.connected !== true) {
      return `robot-agent guard: refusing ${execution.name} because the robot console is not connected. `
        + 'Start `ra-console` and `ra-armd --backend sim`, then retry.'
    }
    if (state.estopped === true) {
      return `robot-agent guard: refusing ${execution.name} because the arm is in E-STOP. Clear the stop at the robot before retrying.`
    }
    if (state.fault) {
      return `robot-agent guard: refusing ${execution.name} because the arm reports a fault (${String(state.fault)}).`
    }
    if (state.dry_run === true) {
      return `robot-agent guard: refusing ${execution.name} because the broker is in dry-run mode. Switch the broker out of dry-run before moving.`
    }
    return undefined
  })

  const toolDefinitions = [
    defineTool({
      name: 'robot_state',
      description:
        'Read the live robot state. Joint angles are degrees; soft limits are [min,max] degrees; '
        + 'link7_xyz_mm is the end-effector position in millimetres. Read-only: this tool never moves the arm.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/state', { signal: exec.signal })
      },
    }),
    defineTool({
      name: 'robot_motions',
      description:
        'List loaded motion programs with their robot model, joint count, duration in seconds, and description. '
        + 'Read-only: this tool never moves the arm.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/motions', { signal: exec.signal })
      },
    }),
    defineTool({
      name: 'robot_points',
      description:
        'List saved teach points (named joint poses). Read-only: this tool never moves the arm.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/points', { signal: exec.signal })
      },
    }),
    defineTool({
      name: 'robot_skills',
      description:
        'List arm skill packages: the enabled ids and compact rows (id, name, vendor, DoF, summary). '
        + 'Read-only: this tool never moves the arm and no SKILL.md text is included.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return skillSummary(await backendRequest('/api/arms', { signal: exec.signal }))
      },
    }),
    defineTool({
      name: 'robot_load_skill',
      description:
        'Load the SKILL.md guide of one enabled arm skill (limits, safe workflow, caveats). '
        + 'This is the only way the arm guide enters the model context. Refuses when the skill is not '
        + 'enabled; enable it with robot_select_skills first. Does not move the arm.',
      parameters: {
        id: {
          type: 'string',
          required: true,
          description: 'Arm skill id from robot_skills, e.g. "nero" or "piper".',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(
          typeof value?.skill === 'string' ? value.skill : jsonText(value),
        ),
      },
      async execute(args, exec) {
        const listing = await backendRequest('/api/arms', { signal: exec.signal })
        const enabled = Array.isArray(listing?.enabled) ? listing.enabled : []
        if (!enabled.includes(args.id)) {
          return {
            ok: false,
            id: args.id,
            error: `arm skill "${args.id}" is not enabled. Enable it with robot_select_skills, then load it again.`,
          }
        }
        const loaded = await backendText(`/api/arms/${encodeURIComponent(args.id)}/skill`, { signal: exec.signal })
        return { ok: true, id: args.id, skill: loaded.text }
      },
    }),
    defineTool({
      name: 'robot_select_skills',
      description:
        'Enable or disable arm skills. action=set replaces the enabled set with ids; enable/disable '
        + 'adds or removes ids; all/none/invert ignore ids. Returns the refreshed compact list. '
        + 'Does not move the arm and needs no approval.',
      parameters: {
        action: {
          type: 'string',
          enum: ['set', 'enable', 'disable', 'all', 'none', 'invert'],
          default: 'set',
          description: 'set (default), enable, disable, all, none or invert.',
        },
        ids: {
          type: 'array',
          description: 'Arm skill ids for set / enable / disable (ignored by all / none / invert).',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(args, exec) {
        const result = await backendRequest('/api/arms/select', {
          method: 'POST',
          body: {
            action: typeof args.action === 'string' ? args.action : 'set',
            ids: Array.isArray(args.ids) ? args.ids : [],
          },
          signal: exec.signal,
        })
        return skillSummary(result)
      },
    }),
    defineTool({
      name: 'robot_look',
      description:
        'Capture one JPEG frame from the robot camera. stream=color is the RGB image; stream=depth is the '
        + 'depth visualization. The frame is saved as a DSH image attachment. Does not move the arm.',
      parameters: {
        stream: {
          type: 'string',
          enum: ['color', 'depth'],
          default: 'color',
          description: 'Camera stream: color (default) or depth.',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => {
          const blocks = []
          if (value?.image) blocks.push({ type: 'image', attachment: value.image })
          blocks.push(...toolText(value?.text ?? 'Camera frame captured. / 已获取相机画面。'))
          return blocks
        },
        presentationMeta: (_args, value) => compact({
          status: value?.ok === false ? 'failed' : 'executed',
          stream: value?.stream,
          text: value?.text,
          width: value?.width,
          height: value?.height,
          bytes: value?.bytes,
        }),
      },
      async execute(args, exec) {
        const stream = args.stream === 'depth' ? 'depth' : 'color'
        const frame = await backendBytes(`/camera.jpg?stream=${stream}`, { signal: exec.signal })
        if (!frame.contentType.startsWith('image/')) {
          throw new BackendError(
            `robot-agent: camera returned ${frame.contentType || 'no content type'} instead of an image`,
            0,
          )
        }
        const mediaType = frame.contentType === 'image/png' ? 'image/png' : 'image/jpeg'
        const image = await ctx.attachments.saveImage({
          data: frame.bytes,
          mediaType,
          name: `robot-camera-${stream}.${mediaType === 'image/png' ? 'png' : 'jpg'}`,
        })
        return {
          ok: true,
          stream,
          image,
          width: image.width,
          height: image.height,
          bytes: image.bytes,
          text: `Camera ${stream} frame captured: ${image.width}×${image.height} px, ${image.bytes} bytes. / 已获取${stream === 'depth' ? '深度' : '彩色'}相机画面：${image.width}×${image.height} 像素，${image.bytes} 字节。`,
        }
      },
    }),
    defineTool({
      name: 'robot_say',
      description:
        'Send a natural-language motion instruction to the robot (for example "向上 2 厘米"). '
        + 'speed_percent is joint speed in percent, 1 to 30 (default 10). The console first previews the plan; '
        + 'this tool then asks the human for approval and only moves after an explicit allow. '
        + 'Problems or unsafe states stop the call before any motion. Never use this as an emergency stop.',
      parameters: {
        instruction: {
          type: 'string',
          required: true,
          description: 'Natural-language instruction, e.g. "向上 2 厘米" (up 2 cm) or "转到 30 度" (turn 30 degrees).',
        },
        speed_percent: {
          type: 'number',
          default: 10,
          description: 'Joint speed in percent of normal speed, 1 to 30. Default 10.',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => renderMotion('robot_say', 'robot_say', value),
        presentationMeta: (_args, value) => motionMeta('robot_say', value),
      },
      async execute(args, exec) {
        const speed = args.speed_percent === undefined ? 10 : Number(args.speed_percent)
        if (!Number.isFinite(speed) || speed < 1 || speed > 30) {
          throw new RangeError('speed_percent must be between 1 and 30')
        }
        const preview = await backendRequest('/api/say', {
          method: 'POST',
          body: { text: args.instruction, speed, execute: false },
          signal: exec.signal,
        })
        preview.instruction = args.instruction
        if (!isMotionPreview(preview)) {
          return {
            ok: true,
            executed: false,
            preview,
            message: 'The instruction produced no motion plan; nothing was executed. / 该指令没有产生运动计划，未执行。',
          }
        }
        return runApprovedMotion(
          exec,
          'robot_say',
          preview,
          approvalReasonForSay(preview, args.instruction),
          async () => {
            const started = await backendRequest('/api/say', {
              method: 'POST',
              body: { text: args.instruction, speed, execute: true },
              signal: exec.signal,
            })
            const jobId = started?.job
            if (jobId === undefined || jobId === null) {
              throw new BackendError('robot-agent: /api/say did not return a job id', 0, started)
            }
            return waitForJob(jobId, exec.signal)
          },
        )
      },
    }),
    defineTool({
      name: 'robot_play_motion',
      description:
        'Play a named recorded motion program. speed is a time scale from 0.1 to 1.5 '
        + '(0.5 = half speed, 1.0 = recorded speed). The console previews the motion; joint-count or '
        + 'soft-limit problems are returned without asking. A clean preview always asks the human before moving.',
      parameters: {
        name: {
          type: 'string',
          required: true,
          description: 'Motion program name from robot_motions.',
        },
        speed: {
          type: 'number',
          default: 0.5,
          description: 'Playback time scale, 0.1 to 1.5. Default 0.5 (half speed).',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => renderMotion('robot_play_motion', 'robot_play_motion', value),
        presentationMeta: (_args, value) => motionMeta('robot_play_motion', value),
      },
      async execute(args, exec) {
        const speed = args.speed === undefined ? 0.5 : Number(args.speed)
        if (!Number.isFinite(speed) || speed < 0.1 || speed > 1.5) {
          throw new RangeError('speed must be between 0.1 and 1.5')
        }
        const preview = await backendRequest('/api/play', {
          method: 'POST',
          body: { name: args.name, speed, execute: false },
          signal: exec.signal,
        })
        const value = await runApprovedMotion(
          exec,
          'robot_play_motion',
          preview,
          approvalReasonForPlay(preview),
          async () => {
            const started = await backendRequest('/api/play', {
              method: 'POST',
              body: { name: args.name, speed, execute: true },
              signal: exec.signal,
            })
            const jobId = started?.job
            if (jobId === undefined || jobId === null) {
              throw new BackendError('robot-agent: /api/play did not return a job id', 0, started)
            }
            return waitForJob(jobId, exec.signal)
          },
        )
        value.name = args.name
        return value
      },
    }),
    defineTool({
      name: 'robot_run_blocks',
      description:
        'Run a named block program. mode=validate checks the program, mode=simulate runs the offline '
        + 'kinematic scene, and mode=execute runs on the arm. validate and simulate never move hardware. '
        + 'execute first validates, then always asks the human before moving.',
      parameters: {
        name: {
          type: 'string',
          required: true,
          description: 'Block program name from the console block list.',
        },
        mode: {
          type: 'string',
          enum: ['validate', 'simulate', 'execute'],
          required: true,
          description: 'validate (no motion), simulate (offline scene), or execute (asks approval, then moves).',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => {
          if (value?.mode === 'validate' || value?.mode === 'simulate') {
            return renderMotion('robot_run_blocks', `robot_run_blocks (${value.mode})`, {
              ...value,
              preview: value.preview ?? value,
            })
          }
          return renderMotion('robot_run_blocks', 'robot_run_blocks', value)
        },
        presentationMeta: (_args, value) => motionMeta('robot_run_blocks', value),
      },
      async execute(args, exec) {
        if (args.mode !== 'validate' && args.mode !== 'simulate' && args.mode !== 'execute') {
          throw new RangeError('mode must be validate, simulate or execute')
        }
        if (args.mode !== 'execute') {
          const result = await backendRequest('/api/blocks', {
            method: 'POST',
            body: { name: args.name, mode: args.mode },
            signal: exec.signal,
          })
          return {
            ok: resultIsOk(result),
            executed: false,
            mode: args.mode,
            name: args.name,
            preview: result,
            result,
          }
        }
        const validation = await backendRequest('/api/blocks', {
          method: 'POST',
          body: { name: args.name, mode: 'validate' },
          signal: exec.signal,
        })
        if (validation?.error || validation?.valid === false || validation?.ok === false) {
          return {
            ok: false,
            executed: false,
            mode: args.mode,
            name: args.name,
            preview: validation,
            error: validation?.error ?? 'block program validation failed',
          }
        }
        const value = await runApprovedMotion(
          exec,
          'robot_run_blocks',
          validation,
          approvalReasonForBlocks(args.name, validation),
          () => executeJob('/api/blocks', { name: args.name, mode: 'execute' }, exec),
        )
        value.mode = args.mode
        value.name = args.name
        return value
      },
    }),
    defineTool({
      name: 'robot_teach',
      description:
        'Save the current joint pose as a named teach point. It only reads the current pose and does not move '
        + 'the arm, so it asks for no approval.',
      parameters: {
        name: {
          type: 'string',
          required: true,
          description: 'Name for the new teach point.',
        },
      },
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(args, exec) {
        return backendRequest('/api/teach', {
          method: 'POST',
          body: { name: args.name },
          signal: exec.signal,
        })
      },
    }),
    defineTool({
      name: 'robot_stop',
      description:
        'Stop the current job and command the arm to stop immediately. This never asks for approval, '
        + 'because a stop must be fast. Use it whenever motion looks wrong.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/stop', { method: 'POST', body: {}, signal: exec.signal })
      },
    }),
    defineTool({
      name: 'robot_resume',
      description:
        'Clear a normal stop and let the arm accept motion again. This never asks for approval. It does not '
        + 'clear a latched emergency stop; clear that at the robot or broker first.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/resume', { method: 'POST', body: {}, signal: exec.signal })
      },
    }),
    defineTool({
      name: 'robot_estop',
      description:
        'Emergency-stop the arm and stop the current job. This never asks for approval. The stop is latched; '
        + 'the plugin will refuse further motion until the robot is explicitly cleared and reports a safe state.',
      parameters: {},
      output: {
        schema: { type: 'json' },
        render: (_args, value) => toolText(jsonText(value)),
      },
      async execute(_args, exec) {
        return backendRequest('/api/estop', { method: 'POST', body: {}, signal: exec.signal })
      },
    }),
  ]

  for (const definition of toolDefinitions) {
    ctx.tools.register(definition)
  }

  // Browser transport: a raw prefix route on the web server. DSH's connection
  // service owns the browser cookie/Host fence; use it when composed. Without
  // it (headless tests, non-web hosts) only loopback requests are accepted.
  ctx.effect(() => ctx.webServer.register({
    kind: 'prefix',
    path: '/robot',
    handler: (req, res) => {
      void proxyRobotRequest(req, res)
    },
  }), 'robot-agent: /robot proxy route')

  function authorize(req) {
    const connection = typeof ctx.get === 'function' ? ctx.get('connection') : undefined
    if (connection && typeof connection.requestRejection === 'function') {
      return connection.requestRejection(req)
    }
    const address = req.socket?.remoteAddress
    if (address === '127.0.0.1' || address === '::1' || address === '::ffff:127.0.0.1') return undefined
    return 401
  }

  function mapRobotPath(pathname, search) {
    switch (pathname) {
      case '/robot/state': return `/api/state${search}`
      case '/robot/job': return `/api/job${search}`
      case '/robot/motions': return `/api/motions${search}`
      case '/robot/camera.jpg': return `/camera.jpg${search}`
      case '/robot/play': return `/api/play${search}`
      case '/robot/stop': return `/api/stop${search}`
      case '/robot/resume': return `/api/resume${search}`
      case '/robot/estop': return `/api/estop${search}`
      case '/robot/arms': return `/api/arms${search}`
      case '/robot/arms/select': return `/api/arms/select${search}`
      case '/robot/arms/import': return `/api/arms/import${search}`
      default: break
    }
    const read = /^\/robot\/arms\/([a-z0-9][a-z0-9-]{0,40})\/(icon|skill)$/.exec(pathname)
    if (read) return `/api/arms/${read[1]}/${read[2]}${search}`
    const remove = /^\/robot\/arms\/([a-z0-9][a-z0-9-]{0,40})\/remove$/.exec(pathname)
    if (remove) return `/api/arms/${remove[1]}/remove${search}`
    return undefined
  }

  // The panel's Play button posts {name, speed, execute}. Only the fields the
  // console accepts are forwarded; execute must be explicit.
  function readJsonBody(req, limit = 65536) {
    return new Promise((resolve) => {
      if (!req || typeof req.on !== 'function') {
        resolve({})
        return
      }
      const chunks = []
      let size = 0
      req.on('data', (chunk) => {
        size += chunk.length
        if (size > limit) {
          resolve({})
          return
        }
        chunks.push(chunk)
      })
      req.on('end', () => {
        if (!chunks.length) {
          resolve({})
          return
        }
        try {
          const parsed = JSON.parse(Buffer.concat(chunks).toString('utf8'))
          resolve(parsed && typeof parsed === 'object' ? parsed : {})
        } catch {
          resolve({})
        }
      })
      req.on('error', () => resolve({}))
    })
  }

  /** Raw request bytes for the arm-skill .zip import. */
  function readRawBody(req, limit = 20 * 1024 * 1024) {
    return new Promise((resolve) => {
      if (!req || typeof req.on !== 'function') {
        resolve({ data: Buffer.alloc(0), contentType: '', tooBig: false })
        return
      }
      const chunks = []
      let size = 0
      let tooBig = false
      req.on('data', (chunk) => {
        size += chunk.length
        if (size > limit) {
          tooBig = true
          return
        }
        chunks.push(chunk)
      })
      req.on('end', () => {
        resolve({
          data: tooBig ? Buffer.alloc(0) : Buffer.concat(chunks),
          contentType: String((req.headers && req.headers['content-type']) || ''),
          tooBig,
        })
      })
      req.on('error', () => resolve({ data: Buffer.alloc(0), contentType: '', tooBig: false }))
    })
  }

  async function proxyRobotRequest(req, res) {
    const rejection = authorize(req)
    if (rejection !== undefined) {
      res.writeHead(rejection, { 'content-type': 'text/plain; charset=utf-8', 'cache-control': 'no-store' })
      res.end(rejection === 401 ? 'unauthorized' : 'forbidden')
      return
    }
    let parsed
    try {
      parsed = new URL(req.url || '/', 'http://127.0.0.1')
    } catch {
      parsed = new URL('/robot', 'http://127.0.0.1')
    }
    const targetPath = mapRobotPath(parsed.pathname, parsed.search)
    if (!targetPath) {
      res.writeHead(404, { 'content-type': 'application/json; charset=utf-8', 'cache-control': 'no-store' })
      res.end(JSON.stringify({ ok: false, error: 'robot route not found' }))
      return
    }
    const method = (req.method || 'GET').toUpperCase()
    const isPlay = parsed.pathname === '/robot/play'
    const isImport = parsed.pathname === '/robot/arms/import'
    const isSelect = parsed.pathname === '/robot/arms/select'
    const isRemove = /^\/robot\/arms\/[^/]+\/remove$/.test(parsed.pathname)
    const isPost = parsed.pathname === '/robot/stop'
      || parsed.pathname === '/robot/resume'
      || parsed.pathname === '/robot/estop'
      || isPlay
      || isImport
      || isSelect
      || isRemove
    if (isPost ? method !== 'POST' : method !== 'GET' && method !== 'HEAD') {
      res.writeHead(405, { 'content-type': 'application/json; charset=utf-8', 'cache-control': 'no-store' })
      res.end(JSON.stringify({ ok: false, error: 'method not allowed' }))
      return
    }

    let requestBody
    let requestHeaders
    if (isPlay) {
      const body = await readJsonBody(req)
      requestBody = JSON.stringify({
        name: typeof body.name === 'string' ? body.name : '',
        speed: body.speed,
        execute: body.execute === true,
      })
      requestHeaders = { 'content-type': 'application/json' }
    } else if (isSelect || isRemove) {
      const body = await readJsonBody(req)
      requestBody = JSON.stringify(body)
      requestHeaders = { 'content-type': 'application/json' }
    } else if (isImport) {
      const raw = await readRawBody(req, 20 * 1024 * 1024)
      if (raw.tooBig) {
        res.writeHead(413, { 'content-type': 'application/json; charset=utf-8', 'cache-control': 'no-store' })
        res.end(JSON.stringify({ ok: false, error: 'arm skill zip is larger than 20 MB' }))
        return
      }
      requestBody = raw.data
      requestHeaders = { 'content-type': raw.contentType || 'application/zip' }
    } else if (isPost) {
      requestBody = '{}'
      requestHeaders = { 'content-type': 'application/json' }
    }

    const controller = new AbortController()
    const timer = setTimeout(() => controller.abort(), Math.max(requestTimeoutMs, 30000))
    if (typeof timer.unref === 'function') timer.unref()
    if (typeof req.on === 'function') {
      req.on('close', () => {
        // A normal request stream closes once its body is consumed; only a
        // client that vanished before that should cancel the upstream call.
        if (!res.writableEnded && req.complete !== true) controller.abort()
      })
    }
    const target = `${baseUrl}${targetPath}`
    try {
      const upstream = await fetchBackend(target, {
        method,
        headers: requestHeaders,
        body: isPost ? requestBody : undefined,
      }, { signal: controller.signal, timeoutMs: Math.max(requestTimeoutMs, 30000) })
      const headers = { 'cache-control': 'no-store' }
      const contentType = upstream.headers.get('content-type')
      if (contentType) headers['content-type'] = contentType
      const length = upstream.headers.get('content-length')
      if (length) headers['content-length'] = length
      res.writeHead(upstream.status, headers)
      if (!upstream.body || method === 'HEAD') {
        res.end()
        return
      }
      const stream = Readable.fromWeb(upstream.body)
      stream.on('error', () => {
        if (!res.writableEnded) res.destroy()
      })
      stream.pipe(res)
    } catch (error) {
      if (res.writableEnded || res.destroyed) return
      const message = error?.name === 'AbortError'
        ? `robot-agent: timed out proxying ${target}`
        : error instanceof BackendError ? error.message : unreachableMessage(target, Math.max(requestTimeoutMs, 30000), error)
      res.writeHead(502, { 'content-type': 'application/json; charset=utf-8', 'cache-control': 'no-store' })
      res.end(JSON.stringify({ ok: false, error: message }))
    } finally {
      clearTimeout(timer)
    }
  }
}
