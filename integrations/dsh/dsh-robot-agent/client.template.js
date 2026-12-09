/**
 * DSH web client bundle for dsh-robot-agent (source template).
 *
 * Generated into client.js by build.mjs, which inlines the shared Robot UI core
 * from integrations/ui/dist. Do not edit client.js by hand: edit this template,
 * the core in integrations/ui/src, then run `node build.mjs`.
 *
 * Registers one right-sidebar tab (the shared panel with the arm-skill sidebar)
 * and the tool cards, which all render through RobotUI.renderToolCard.
 *
 * Built for DSH. Not affiliated with the Robot Agent project.
 */
window.__ModuleLoader__.load({
  id: 'dsh-robot-agent',
  factory(require) {
    const React = require('react')

    const NS = 'robot'
    const TAB_ID = 'dsh-robot-agent'
    const TAB_KIND = 'robot'

    const zh = {
      'tab.title': '机械臂 / Robot',
      'tab.description': '查看机械臂状态、相机、机械臂技能与安全控制 / Robot state, camera, arm skills and safety controls',
    }

    // Bilingual in both dictionaries, as everywhere else in this project.
    const en = { ...zh }

    function translate(key) {
      return zh[key] ?? key
    }

    const CORE_CSS = __CORE_CSS_JSON__

    // Shared core: the built IIFE fills __RA_GLOBAL__.RobotUI.
    const __RA_GLOBAL__ = {}
    ;/* __CORE_JS__ */
    const RobotUI = __RA_GLOBAL__.RobotUI

    const HOST_CSS = `
.robotMount { min-width: 0; }
.robotToolSlot { min-width: 0; }
`

    function RobotGlyph({ size = 16, className = 'robotGlyph' }) {
      return React.createElement('svg', {
        className,
        width: size,
        height: size,
        viewBox: '0 0 24 24',
        fill: 'none',
        stroke: 'currentColor',
        strokeWidth: 1.7,
        strokeLinecap: 'round',
        strokeLinejoin: 'round',
        'aria-hidden': 'true',
      },
      React.createElement('path', { d: 'M4 20.5h6' }),
      React.createElement('path', { d: 'M7 20.5V15l4.2-4.2' }),
      React.createElement('circle', { cx: 7, cy: 14.7, r: 1.55 }),
      React.createElement('path', { d: 'M11.2 10.8 16 6.2' }),
      React.createElement('circle', { cx: 11.2, cy: 10.8, r: 1.55 }),
      React.createElement('path', { d: 'M16 6.2V3.8' }),
      React.createElement('path', { d: 'M14.2 3.8h3.6' }),
      React.createElement('path', { d: 'M18 15.5v-3.2l-2.5-2.4' }),
      React.createElement('path', { d: 'M16.2 15.5h3.6' }),
      React.createElement('path', { d: 'M18 15.5v2.2' }),
      React.createElement('path', { d: 'm17 18.2 1 1.1 1-1.1' }))
    }

    function RobotTitle(props) {
      const t = typeof props.t === 'function' ? props.t : translate
      let title = t('tab.title')
      if (typeof props.useTabInfo === 'function') {
        const info = props.useTabInfo()
        if (info && info.tab && typeof info.tab.title === 'string' && info.tab.title) title = info.tab.title
      }
      return React.createElement('span', { className: 'robotTitle' },
        React.createElement(RobotGlyph, { size: 14 }),
        React.createElement('span', null, title))
    }

    function localeOf(props) {
      if (props && typeof props.locale === 'string' && props.locale) return props.locale
      return typeof navigator !== 'undefined' ? navigator.language : undefined
    }

    /** Right-sidebar body: the shared panel, including the arm-skill sidebar. */
    function RobotPanel(props) {
      const t = typeof props.t === 'function' ? props.t : translate
      const ref = React.useRef(null)
      const locale = localeOf(props)

      React.useEffect(() => {
        if (!ref.current) return undefined
        const api = RobotUI.httpApi('', { routes: 'robot' })
        const mounted = RobotUI.mountPanel(ref.current, { api, host: 'dsh', locale })
        return () => {
          if (mounted && typeof mounted.unmount === 'function') mounted.unmount()
          else RobotUI.unmountPanel(ref.current)
        }
      }, [locale])

      return React.createElement('div', {
        className: 'robotMount',
        ref,
        'data-robot-panel-mount': '',
        'data-robot-title': t('tab.title'),
      })
    }

    function blockArgs(block) {
      const raw = block && block.kind === 'tool-result'
        ? (block.call && block.call.argsRaw)
        : (block && block.argsRaw)
      if (typeof raw !== 'string' || raw.trim() === '') return {}
      try {
        const parsed = JSON.parse(raw)
        return parsed && typeof parsed === 'object' ? parsed : {}
      } catch {
        return {}
      }
    }

    function blockMeta(block) {
      if (!block || block.kind !== 'tool-result' || block.isError) return null
      return block.meta && typeof block.meta === 'object' ? block.meta : null
    }

    /**
     * One tool card, rendered by the shared core. The React wrapper only owns
     * the DOM node and resolves DSH image attachments to an object URL, which
     * the card shows like the Codex/console panel does.
     */
    function ToolCardView(props) {
      const tool = props.tool
      const block = props.block
      const ref = React.useRef(null)
      const [image, setImage] = React.useState(null)
      const attachment = block && Array.isArray(block.content)
        ? block.content.find((item) => item && item.type === 'image' && item.attachment)
        : null

      React.useEffect(() => {
        setImage(null)
        if (!attachment || typeof props.loadImage !== 'function') return undefined
        let live = true
        Promise.resolve(props.loadImage(attachment)).then((url) => {
          if (live && typeof url === 'string') setImage(url)
        }).catch(() => {})
        return () => {
          live = false
        }
      }, [attachment, props.loadImage])

      const meta = blockMeta(block)
      const phase = block && block.kind === 'tool-result' ? 'result' : 'running'
      const locale = localeOf(props)

      React.useEffect(() => {
        if (!ref.current) return undefined
        RobotUI.renderToolCard(ref.current, {
          tool,
          args: blockArgs(block),
          phase,
          locale,
          result: block
            ? {
                content: block.content,
                meta,
                isError: Boolean(block.isError),
                status: meta && typeof meta.status === 'string' ? meta.status : undefined,
                image: image || undefined,
              }
            : null,
        })
        return () => RobotUI.unmountToolCard(ref.current)
      }, [tool, block, image, phase, locale])

      return React.createElement('div', {
        className: 'robotToolSlot',
        ref,
        'data-robot-tool-card': tool,
      })
    }

    const TOOL_CARDS = [
      'robot_say',
      'robot_play_motion',
      'robot_run_blocks',
      'robot_look',
    ]

    const inject = ['slots', 'locale', 'sidebarRightTabs']

    function apply(ctx) {
      ctx.effect(() => {
        if (typeof document === 'undefined') return undefined
        const tag = document.createElement('style')
        tag.dataset.plugin = 'dsh-robot-agent'
        tag.dataset.pluginCss = 'dsh-robot-agent/panel.css'
        tag.textContent = `${CORE_CSS}\n${HOST_CSS}`
        document.head.appendChild(tag)
        return () => {
          tag.remove()
        }
      }, 'robot-agent: shared panel styles')

      ctx.effect(() => ctx.locale.register(NS, { zh, en }), 'robot-agent: locale dictionaries')
      const t = ctx.locale.bind(NS)

      ctx.effect(() => ctx.sidebarRightTabs.register({
        id: TAB_ID,
        kind: TAB_KIND,
        priority: 'extension',
        title: () => t('tab.title'),
        guide: [{
          order: 40,
          title: () => t('tab.title'),
          description: () => t('tab.description'),
          icon: RobotGlyph,
        }],
      }), 'robot-agent: robot sidebar tab type')

      ctx.effect(() => ctx.slots.inject('sidebar.right.pane.tab', () => ctx.slots.register({
        name: 'sidebar.right.pane.tab',
        key: TAB_ID,
        locale: NS,
      }, RobotPanel)), 'robot-agent: robot tab body')

      ctx.effect(() => ctx.slots.inject('sidebar.right.pane.tab.title', () => ctx.slots.register({
        name: 'sidebar.right.pane.tab.title',
        key: TAB_ID,
        locale: NS,
      }, RobotTitle)), 'robot-agent: robot tab title')

      for (const tool of TOOL_CARDS) {
        ctx.slots.inject('tool.call.toolview', () => ctx.slots.register({
          name: 'tool.call.toolview',
          key: tool,
          locale: NS,
        }, (props) => React.createElement(ToolCardView, { ...props, tool })))
      }
    }

    return { inject, apply, robotUi: RobotUI, coreCss: CORE_CSS }
  },
})
