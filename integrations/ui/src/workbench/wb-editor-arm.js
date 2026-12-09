/**
 * Arm simulation editor tab: live joint view for the connected arm.
 *
 * 2D fallback: the shared VECTOR-7 ArmRenderer (apps/game_ui/js/arm) driven by
 * state.q_deg / target_deg, with orbit, zoom and reset.
 *
 * 3D: vendored three.js + GLTFLoader rendering arm.json's "model3d" .glb
 * (served by GET /api/arms/<id>/model). While the model has not been built the
 * tab keeps the 2D renderer and shows a small "3D 模型未生成" note.
 */

WB.editorFactory.arm = (function () {
  var el = WB.util.el
  var FRAME_MS = 1000 / 60
  var SHARED = '/shared/js/arm'
  var THREE_BASE = '/static/vendor/three'
  var DEG = Math.PI / 180

  function pad7(values) {
    var out = []
    var i = 0
    for (i = 0; i < 7; i += 1) out.push(Number(values && values[i]) || 0)
    return out
  }

  function finite(value) {
    return typeof value === 'number' && isFinite(value)
  }

  // The connected model comes from /api/state (state.model). The 3D asset is
  // the matching arm's skill "model3d" (GET /api/arms), independent of whether
  // that skill is enabled. When the connected model is known we never
  // substitute another arm's mesh.
  function pickArmRow(arms, want) {
    var usable = (arms || []).filter(function (row) { return row && row.model3d && !row.error })
    if (want) {
      for (var i = 0; i < usable.length; i += 1) {
        var row = usable[i]
        if (row.id === want || row.model === want) return row
      }
      return null
    }
    return usable[0] || null
  }

  function create(spec) {
    var state = {
      running: false,
      disposed: false,
      mode: 'loading',
      q: [],
      target: null,
      soft: null,
      modelName: null,
      armId: null,
      armModel: null,
      modelWaiters: [],
      showTarget: true,
      showGrid: true,
      wireframe: false,
      showLabels: true,
      lastTick: 0,
      raf: 0,
      prevQ: null,
      prevT: 0,
      loading3d: false,
      contextLost: false,
      retryAt: 0,
      modelUrl: null,
    }

    // -- DOM -----------------------------------------------------------------
    var root = el('div', 'wb-arm')
    var toolbar = el('div', 'wb-editor-toolbar')
    toolbar.setAttribute('role', 'toolbar')
    toolbar.setAttribute('aria-label', '机械臂仿真工具 / Arm simulation tools')

    function toolButton(label, glyph, handler) {
      var button = el('button', 'wb-icon-btn')
      button.type = 'button'
      button.title = label
      button.setAttribute('aria-label', label)
      button.appendChild(WB.util.icon(glyph))
      button.addEventListener('click', handler)
      toolbar.appendChild(button)
      return button
    }

    function toggleButton(label, glyph, pressed, handler) {
      var button = toolButton(label, glyph, function () {
        var next = button.getAttribute('aria-pressed') !== 'true'
        button.setAttribute('aria-pressed', String(next))
        handler(next)
      })
      button.setAttribute('aria-pressed', String(Boolean(pressed)))
      return button
    }

    var resetBtn = toolButton('重置视角 / Reset view', 'refresh', function () {
      if (view3d) view3d.reset()
      if (renderer2d) renderer2d.resetCamera()
    })
    var targetBtn = toggleButton('显示目标 / Show target', 'target', true, function (on) {
      state.showTarget = on
      applyTargetVisibility()
    })
    var gridBtn = toggleButton('网格 / Grid', 'grid', true, function (on) {
      state.showGrid = on
      if (view3d) view3d.grid(on)
    })
    var wireBtn = toggleButton('线框 / Wireframe', 'wireframe', false, function (on) {
      state.wireframe = on
      if (view3d) view3d.wireframe(on)
    })
    var labelBtn = toggleButton('关节标签 / Joint labels', 'tag', true, function (on) {
      state.showLabels = on
      applyLabelVisibility()
    })
    toolbar.appendChild(el('span', 'wb-spacer'))
    var viewNote = el('span', 'wb-arm-note')
    viewNote.textContent = '3D 加载中… / Loading 3D…'
    toolbar.appendChild(viewNote)
    root.appendChild(toolbar)

    var stage = el('div', 'wb-arm-stage')
    var canvas2d = document.createElement('canvas')
    canvas2d.className = 'wb-arm-canvas2d'
    canvas2d.setAttribute('aria-label', '机械臂 2D 视图 / Arm 2D view')
    canvas2d.hidden = true
    var host3d = el('div', 'wb-arm-3d')
    host3d.hidden = true
    var labelLayer = el('div', 'wb-arm-labels')
    labelLayer.hidden = true
    var loadingBox = el('div', 'wb-arm-loading')
    loadingBox.appendChild(el('div', 'wb-arm-spinner'))
    loadingBox.appendChild(el('div', 'wb-arm-loading-text', '3D 加载中… / Loading 3D…'))
    var empty = el('div', 'wb-empty')
    empty.hidden = true
    var emptyTitle = el('div', 'wb-empty-title', '视图不可用 / View unavailable')
    var emptyHint = el('div', 'wb-empty-hint', '')
    empty.appendChild(WB.util.icon('arms', 40))
    empty.appendChild(emptyTitle)
    empty.appendChild(emptyHint)
    stage.appendChild(canvas2d)
    stage.appendChild(host3d)
    stage.appendChild(labelLayer)
    stage.appendChild(loadingBox)
    stage.appendChild(empty)
    root.appendChild(stage)

    function setNote(text) {
      viewNote.textContent = text
      viewNote.title = text
    }

    function setMode(mode) {
      state.mode = mode
      root.setAttribute('data-arm-mode', mode)
      var is3d = mode === '3d'
      canvas2d.hidden = mode !== '2d'
      host3d.hidden = !is3d
      loadingBox.hidden = mode !== 'loading'
      empty.hidden = mode !== 'empty'
      ;[gridBtn, wireBtn, labelBtn].forEach(function (button) {
        button.disabled = !is3d
      })
      applyLabelVisibility()
      applyTargetVisibility()
    }

    function applyTargetVisibility() {
      if (view3d) view3d.ghost(state.showTarget)
    }

    function applyLabelVisibility() {
      labelLayer.hidden = !(state.mode === '3d' && state.showLabels && view3d)
    }

    // -- live state ------------------------------------------------------------
    function updateModel(payload) {
      if (!payload || state.disposed) return
      state.q = Array.isArray(payload.q_deg) ? payload.q_deg.map(Number) : []
      state.target = Array.isArray(payload.target_deg) ? payload.target_deg.map(Number) : null
      state.soft = Array.isArray(payload.soft_limits_deg) ? payload.soft_limits_deg : null
      if (payload.model) state.modelName = String(payload.model)
      if (state.modelName && state.modelWaiters.length) {
        var waiters = state.modelWaiters.slice()
        state.modelWaiters.length = 0
        waiters.forEach(function (resolve) { resolve(state.modelName) })
      }
      if (kin && shim) {
        var q7 = pad7(state.q)
        var t7 = pad7(state.target || state.q)
        shim.joints = q7
        shim.targets = t7
        shim.fk = kin.computeFK(q7)
        if (state.showTarget && state.target) {
          shim.targetFk = kin.computeFK(t7)
          var a = shim.fk.tcp
          var b = shim.targetFk.tcp
          shim.tcpError = Math.sqrt(
            (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z)
          ) * 1000
        } else {
          shim.targetFk = {
            points: null,
            tcp: shim.fk.tcp,
            toolAxis: shim.fk.toolAxis,
            fingerAxis: shim.fk.fingerAxis,
          }
          shim.tcpError = 0
        }
        var now = Date.now()
        if (state.prevQ && state.prevT && now > state.prevT) {
          var dt = (now - state.prevT) / 1000
          shim.velocities = q7.map(function (value, index) {
            return (value - (state.prevQ[index] || 0)) / Math.max(dt, 0.001)
          })
        }
        state.prevQ = q7.slice()
        state.prevT = now
      }
      if (view3d) view3d.joints(state)
      if (view3d && state.armModel && state.modelName
        && state.armModel !== state.modelName && !state.loading3d) {
        // the broker reconnected with a different arm model
        view3d.dispose()
        view3d = null
        state.armId = null
        state.armModel = null
        state.modelUrl = null
        state.retryAt = 0
        setMode('loading')
        setNote('3D 加载中… / Loading 3D…')
      }
      if (!state.loading3d && state.mode !== '3d') ensure3d()
    }

    // -- 2D VECTOR-7 fallback -------------------------------------------------
    var kin = null
    var renderer2d = null
    var shim = {
      joints: pad7(state.q),
      targets: pad7(state.q),
      velocities: [0, 0, 0, 0, 0, 0, 0],
      gripper: 1,
      tcpError: 0,
      fk: { points: [], tcp: { x: 0, y: 0, z: 0 }, toolAxis: { x: 0, y: 0, z: 1 }, fingerAxis: { x: 1, y: 0, z: 0 } },
      targetFk: { points: null, tcp: { x: 0, y: 0, z: 0 }, toolAxis: { x: 0, y: 0, z: 1 }, fingerAxis: { x: 1, y: 0, z: 0 } },
    }

    function ensure2d(reason) {
      if (state.disposed || state.mode === '2d' || state.mode === '3d') return Promise.resolve(renderer2d)
      if (typeof console !== 'undefined' && console.info) {
        console.info('[wb-arm] 2D fallback:', reason)
      }
      setMode('2d')
      setNote('2D · ' + reason)
      return Promise.all([
        import(SHARED + '/kinematics.js'),
        import(SHARED + '/renderer.js'),
      ]).then(function (mods) {
        if (state.disposed) return
        kin = mods[0]
        shim.fk = kin.computeFK(pad7(state.q))
        shim.targetFk = kin.computeFK(pad7(state.target || state.q))
        renderer2d = new mods[1].ArmRenderer(canvas2d, shim)
        bind2dInput()
        return renderer2d
      }).catch(function (error) {
        if (state.disposed) return
        setMode('empty')
        emptyTitle.textContent = '2D 视图不可用 / 2D view unavailable'
        emptyHint.textContent = String((error && error.message) || error)
        setNote('视图不可用 / view unavailable')
      })
    }

    function bind2dInput() {
      var drag = null
      canvas2d.style.touchAction = 'none'
      canvas2d.addEventListener('pointerdown', function (event) {
        drag = { x: event.clientX, y: event.clientY }
        canvas2d.setPointerCapture(event.pointerId)
      })
      canvas2d.addEventListener('pointermove', function (event) {
        if (!drag || !renderer2d) return
        renderer2d.orbit(event.clientX - drag.x, event.clientY - drag.y)
        drag = { x: event.clientX, y: event.clientY }
      })
      canvas2d.addEventListener('pointerup', function (event) {
        drag = null
        try { canvas2d.releasePointerCapture(event.pointerId) } catch (ignore) { /* stale id */ }
      })
      canvas2d.addEventListener('pointercancel', function () { drag = null })
      canvas2d.addEventListener('wheel', function (event) {
        if (!renderer2d) return
        event.preventDefault()
        renderer2d.zoom(event.deltaY)
      }, { passive: false })
      canvas2d.addEventListener('dblclick', function () {
        if (renderer2d) renderer2d.resetCamera()
      })
    }

    // -- 3D textured viewer ---------------------------------------------------
    var view3d = null

    function webglAvailable() {
      try {
        var probe = document.createElement('canvas')
        return Boolean(
          probe.getContext('webgl2')
          || probe.getContext('webgl')
          || probe.getContext('experimental-webgl')
        )
      } catch (error) {
        return false
      }
    }

    function fallbackNote(reason) {
      ensure2d(reason)
    }

    var MODEL_WAIT_MS = 4000

    function waitForModel() {
      if (state.modelName) return Promise.resolve(state.modelName)
      return new Promise(function (resolve) {
        state.modelWaiters.push(resolve)
        setTimeout(function () {
          var index = state.modelWaiters.indexOf(resolve)
          if (index >= 0) state.modelWaiters.splice(index, 1)
          resolve(state.modelName)
        }, MODEL_WAIT_MS)
      })
    }

    function ensure3d() {
      if (state.loading3d || state.mode === '3d' || state.disposed) return
      if (Date.now() < state.retryAt) return
      if (!webglAvailable()) {
        state.retryAt = Date.now() + 60000
        fallbackNote('WebGL 不可用 / WebGL unavailable')
        return
      }
      state.loading3d = true
      setMode('loading')
      setNote('3D 加载中… / Loading 3D…')
      waitForModel().then(function () {
        if (state.disposed) return
        // raw /api/arms: the shared RobotUI adapter drops the model3d field
        return WB.api.get('/api/arms').then(function (payload) {
          var arms = (payload && payload.arms) || []
          var pick = pickArmRow(arms, state.modelName)
          if (!pick) {
            state.loading3d = false
            state.retryAt = Date.now() + 30000
            fallbackNote(state.modelName
              ? '无 ' + state.modelName + ' 的 3D 模型 / no 3D model for ' + state.modelName
              : '无 3D 模型 / no 3D model')
            return
          }
          state.armId = pick.id
          state.armModel = pick.model || pick.id
          var modelUrl = '/api/arms/' + encodeURIComponent(pick.id) + '/model'
          state.modelUrl = modelUrl
          return fetch(modelUrl, { cache: 'no-store' })
            .then(function (res) {
              if (!res.ok) throw new Error('model HTTP ' + res.status)
              return res.arrayBuffer()
            })
            .then(function (buffer) {
              return boot3d(buffer, pick)
            })
            .catch(function (error) {
              state.loading3d = false
              state.retryAt = Date.now() + 30000
              fallbackNote('模型加载失败 / model load failed: ' + String((error && error.message) || error))
            })
        }).catch(function (error) {
          state.loading3d = false
          state.retryAt = Date.now() + 30000
          fallbackNote('读取机械臂失败 / arms list failed: ' + String((error && error.message) || error))
        })
      })
    }

    function boot3d(buffer, armRow) {
      return Promise.all([
        import(THREE_BASE + '/three.module.min.js'),
        import(THREE_BASE + '/GLTFLoader.js'),
        import(THREE_BASE + '/OrbitControls.js'),
      ]).then(function (mods) {
        if (state.disposed) return
        var THREE = mods[0]
        var GLTFLoader = mods[1].GLTFLoader
        var OrbitControls = mods[2].OrbitControls
        return new Promise(function (resolve, reject) {
          new GLTFLoader().parse(buffer, '', function (gltf) {
            try {
              view3d = buildView3d(THREE, GLTFLoader, OrbitControls, gltf)
              state.contextLost = false
              setMode('3d')
              state.loading3d = false
              setNote('3D · ' + (armRow.model3d || armRow.id))
              resolve(view3d)
            } catch (error) {
              reject(error)
            }
          }, reject)
        })
      }).catch(function (error) {
        state.loading3d = false
        state.retryAt = Date.now() + 30000
        if (state.disposed) return
        fallbackNote('3D 载入失败 / 3D load failed: ' + String((error && error.message) || error))
      })
    }

    function themeColor(THREE, dark, light) {
      var mode = WB.layout && WB.layout.themeMode ? WB.layout.themeMode() : WB.theme
      if (mode !== 'dark' && mode !== 'light') {
        mode = WB.theme === 'light' ? 'light' : 'dark'
      }
      return new THREE.Color(mode === 'light' ? light : dark)
    }

    function buildView3d(THREE, GLTFLoader, OrbitControls, gltf) {
      var canvas = document.createElement('canvas')
      canvas.className = 'wb-arm-webgl'
      host3d.appendChild(canvas)
      var renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true })
      renderer.outputColorSpace = THREE.SRGBColorSpace
      renderer.toneMapping = THREE.ACESFilmicToneMapping
      renderer.toneMappingExposure = 1.05
      renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))

      var scene = new THREE.Scene()
      scene.background = themeColor(THREE, 0x1e1e1e, 0xf3f3f3)
      var camera = new THREE.PerspectiveCamera(38, 1, 0.05, 60)
      var homePos = new THREE.Vector3(1.7, 1.35, 1.5)
      var homeTarget = new THREE.Vector3(0, 0.45, 0)
      camera.position.copy(homePos)

      var hemi = new THREE.HemisphereLight(0xdfe8f0, 0x2b2f33, 0.85)
      scene.add(hemi)
      var key = new THREE.DirectionalLight(0xffffff, 2.3)
      key.position.set(2.4, 3.4, 2.6)
      scene.add(key)
      var fill = new THREE.DirectionalLight(0xbcd7ff, 0.85)
      fill.position.set(-2.8, 1.5, 1.3)
      scene.add(fill)
      var rim = new THREE.DirectionalLight(0xfff2dd, 1.15)
      rim.position.set(-0.8, 2.0, -2.8)
      scene.add(rim)

      // soft contact-shadow ground (radial gradient plane) + subtle grid
      var groundTex = makeContactTexture(THREE)
      var ground = new THREE.Mesh(
        new THREE.CircleGeometry(1.35, 48),
        new THREE.MeshBasicMaterial({
          map: groundTex, transparent: true, depthWrite: false, opacity: 0.55,
        })
      )
      ground.rotation.x = -Math.PI / 2
      ground.position.y = 0.001
      scene.add(ground)
      var grid = new THREE.GridHelper(2.6, 26, 0x5a6570, 0x3a424a)
      grid.position.y = 0.002
      grid.material.transparent = true
      grid.material.opacity = 0.35
      scene.add(grid)

      var armRoot = new THREE.Group()
      armRoot.rotation.x = -Math.PI / 2  // Z-up model -> Y-up world
      scene.add(armRoot)
      gltf.scene.traverse(function (node) {
        if (node.isMesh) {
          if (node.material) node.material = node.material.clone()
          node.castShadow = false
          node.receiveShadow = false
        }
      })
      armRoot.add(gltf.scene)
      var joints = collectJoints(THREE, gltf.scene)

      // Frame the arm: fit its bounding sphere instead of using a fixed camera
      // distance, so the textured model fills the pane at any arm size.
      armRoot.updateMatrixWorld(true)
      var bounds = new THREE.Box3().setFromObject(armRoot)
      if (!bounds.isEmpty()) {
        var boundsSize = bounds.getSize(new THREE.Vector3())
        var boundsCenter = bounds.getCenter(new THREE.Vector3())
        var radius = Math.max(boundsSize.x, boundsSize.y, boundsSize.z) * 0.5
        if (radius > 0.02) {
          var halfFov = (camera.fov * DEG) / 2
          var fitHeight = radius / Math.sin(halfFov)
          var fitWidth = fitHeight / Math.max(camera.aspect, 0.75)
          var distance = Math.min(6, Math.max(1.0, Math.max(fitHeight, fitWidth) * 1.15))
          homeTarget.copy(boundsCenter)
          homePos.set(0.55, 0.42, 0.72).normalize().multiplyScalar(distance).add(boundsCenter)
          camera.position.copy(homePos)
        }
      }

      var ghostRoot = new THREE.Group()
      ghostRoot.rotation.x = -Math.PI / 2
      ghostRoot.visible = false
      scene.add(ghostRoot)
      var ghostScene = gltf.scene.clone(true)
      var ghostMat = new THREE.MeshStandardMaterial({
        color: 0xffb01f, transparent: true, opacity: 0.3, depthWrite: false,
        roughness: 0.65, metalness: 0.0, side: THREE.DoubleSide,
      })
      ghostScene.traverse(function (node) {
        if (node.isMesh) node.material = ghostMat
      })
      ghostRoot.add(ghostScene)
      var ghostJoints = collectJoints(THREE, ghostScene)

      var controls = new OrbitControls(camera, renderer.domElement)
      controls.target.copy(homeTarget)
      controls.enableDamping = true
      controls.dampingFactor = 0.08
      controls.minDistance = 0.7
      controls.maxDistance = 6
      controls.maxPolarAngle = 0.92 * Math.PI
      controls.update()

      var labels = joints.map(function (joint, index) {
        var node = el('div', 'wb-arm-joint-label', 'J' + (index + 1))
        labelLayer.appendChild(node)
        return node
      })
      labelLayer.hidden = !state.showLabels

      function resize() {
        var rect = host3d.getBoundingClientRect()
        var w = Math.max(1, Math.floor(rect.width))
        var h = Math.max(1, Math.floor(rect.height))
        renderer.setSize(w, h, false)
        camera.aspect = w / Math.max(1, h)
        camera.updateProjectionMatrix()
      }
      resize()
      var ro = new ResizeObserver(resize)
      ro.observe(host3d)

      var scratchQ = new THREE.Quaternion()
      var scratchV = new THREE.Vector3()

      function applyPose(jointList, qDeg, soft, tint) {
        jointList.forEach(function (joint, index) {
          if (!joint) return
          var measured = Number(qDeg[index])
          if (!finite(measured)) measured = 0
          var q = measured * DEG
          scratchQ.setFromAxisAngle(joint.axis, q).multiply(joint.rest)
          joint.node.quaternion.copy(scratchQ)
          if (tint) {
            var limits = Array.isArray(soft && soft[index]) ? soft[index] : null
            var lo = limits && finite(Number(limits[0])) ? Number(limits[0]) : null
            var hi = limits && finite(Number(limits[1])) ? Number(limits[1]) : null
            if (lo === null && joint.lower !== null) lo = joint.lower / DEG
            if (hi === null && joint.upper !== null) hi = joint.upper / DEG
            var out = (lo !== null && measured < lo - 0.01) || (hi !== null && measured > hi + 0.01)
            tintJoint(THREE, joint, out)
          }
        })
      }

      function frame() {
        var gl = renderer.getContext()
        if (gl && typeof gl.isContextLost === 'function' && gl.isContextLost()) {
          if (!state.contextLost) {
            state.contextLost = true
            setTimeout(function () {
              if (state.disposed || state.mode !== '3d') return
              if (view3d) view3d.dispose()
              view3d = null
              state.armId = null
              state.armModel = null
              setMode('loading')
              state.retryAt = Date.now() + 60000
              fallbackNote('WebGL 上下文丢失 / WebGL context lost')
            }, 0)
          }
          return
        }
        controls.update()
        renderer.render(scene, camera)
        if (!labelLayer.hidden) {
          var rect = host3d.getBoundingClientRect()
          joints.forEach(function (joint, index) {
            var node = labels[index]
            if (!joint || !node) return
            joint.node.getWorldPosition(scratchV)
            scratchV.project(camera)
            var x = (scratchV.x * 0.5 + 0.5) * rect.width
            var y = (-scratchV.y * 0.5 + 0.5) * rect.height
            node.style.transform = 'translate(' + x.toFixed(1) + 'px,' + y.toFixed(1) + 'px)'
          })
        }
      }

      var api = {
        joints: function (next) {
          applyPose(joints, next.q, next.soft, true)
          var diff = 0
          var q = pad7(next.q)
          var t = pad7(next.target || next.q)
          for (var i = 0; i < 7; i += 1) diff = Math.max(diff, Math.abs(q[i] - t[i]))
          var visible = state.showTarget && Boolean(next.target) && diff > 0.5
          ghostRoot.visible = visible
          if (visible) applyPose(ghostJoints, next.target, null, false)
        },
        ghost: function (on) {
          if (!on) ghostRoot.visible = false
          else api.joints(state)
        },
        grid: function (on) { grid.visible = Boolean(on) },
        wireframe: function (on) {
          armRoot.traverse(function (node) {
            if (node.isMesh && node.material) node.material.wireframe = Boolean(on)
          })
        },
        reset: function () {
          camera.position.copy(homePos)
          controls.target.copy(homeTarget)
          controls.update()
        },
        frame: frame,
        resize: resize,
        debug: function () {
          return {
            camera: camera.position.toArray(),
            target: controls.target.toArray(),
            aspect: camera.aspect,
            canvas: [renderer.domElement.width, renderer.domElement.height],
            armVisible: armRoot.visible,
            bounds: [bounds.min.toArray(), bounds.max.toArray()],
          }
        },
        theme: function () {
          scene.background = themeColor(THREE, 0x1e1e1e, 0xf3f3f3)
        },
        dispose: function () {
          ro.disconnect()
          controls.dispose()
          scene.traverse(function (node) {
            if (node.isMesh) {
              if (node.geometry) node.geometry.dispose()
              var mats = Array.isArray(node.material) ? node.material : [node.material]
              mats.forEach(function (mat) {
                if (!mat) return
                if (mat.map) mat.map.dispose()
                mat.dispose()
              })
            }
          })
          ghostMat.dispose()
          groundTex.dispose()
          renderer.dispose()
          if (canvas.parentNode) canvas.parentNode.removeChild(canvas)
        },
      }
      return api
    }

    function makeContactTexture(THREE) {
      var size = 128
      var canvas = document.createElement('canvas')
      canvas.width = size
      canvas.height = size
      var ctx = canvas.getContext('2d')
      var gradient = ctx.createRadialGradient(size / 2, size / 2, 4, size / 2, size / 2, size / 2)
      gradient.addColorStop(0, 'rgba(0,0,0,0.5)')
      gradient.addColorStop(0.55, 'rgba(0,0,0,0.18)')
      gradient.addColorStop(1, 'rgba(0,0,0,0)')
      ctx.fillStyle = gradient
      ctx.fillRect(0, 0, size, size)
      return new THREE.CanvasTexture(canvas)
    }

    function collectJoints(THREE, root) {
      var list = []
      root.traverse(function (node) {
        var match = /^joint(\d+)$/.exec(node.name || '')
        if (!match) return
        var index = parseInt(match[1], 10) - 1
        var extras = node.userData || {}
        if (extras && extras.extras && typeof extras.extras === 'object') extras = extras.extras
        var axis = Array.isArray(extras.axis) ? extras.axis : [0, 0, 1]
        var ax = Number(axis[0]) || 0
        var ay = Number(axis[1]) || 0
        var az = Number(axis[2]) || 0
        var norm = Math.sqrt(ax * ax + ay * ay + az * az) || 1
        list[index] = {
          node: node,
          rest: node.quaternion.clone(),
          axis: new THREE.Vector3(ax / norm, ay / norm, az / norm),
          lower: finite(Number(extras.lower)) ? Number(extras.lower) : null,
          upper: finite(Number(extras.upper)) ? Number(extras.upper) : null,
          meshes: [],
        }
      })
      var defined = list.filter(Boolean)
      root.traverse(function (node) {
        if (!node.isMesh) return
        var owner = null
        defined.forEach(function (joint) {
          if (joint.node === node || isDescendant(joint.node, node)) {
            if (!owner || isDescendant(owner.node, joint.node)) owner = joint
          }
        })
        if (owner) owner.meshes.push(node)
      })
      return list
    }

    function isDescendant(ancestor, node) {
      var current = node && node.parent
      while (current) {
        if (current === ancestor) return true
        current = current.parent
      }
      return false
    }

    function tintJoint(THREE, joint, out) {
      joint.meshes.forEach(function (mesh) {
        var mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
        mats.forEach(function (mat) {
          if (!mat || !mat.emissive) return
          if (out) mat.emissive.setHex(0x8b1111)
          else mat.emissive.setHex(0x000000)
        })
      })
    }

    // -- render loop -----------------------------------------------------------
    function tick(now) {
      if (state.disposed || !state.running) return
      state.raf = requestAnimationFrame(tick)
      if (document.hidden) return
      if (now - state.lastTick < FRAME_MS - 1) return
      state.lastTick = now
      if (state.mode === '3d' && view3d) view3d.frame()
      else if (renderer2d) renderer2d.draw()
    }

    function start() {
      if (state.running) return
      state.running = true
      state.lastTick = 0
      state.raf = requestAnimationFrame(tick)
    }

    function stop() {
      state.running = false
      if (state.raf) cancelAnimationFrame(state.raf)
      state.raf = 0
    }

    function onVisibility() {
      if (document.hidden) {
        if (state.raf) cancelAnimationFrame(state.raf)
        state.raf = 0
      } else if (state.running && !state.raf) {
        state.raf = requestAnimationFrame(tick)
      }
    }

    document.addEventListener('visibilitychange', onVisibility)
    var unsubscribeState = WB.bus.on('state', updateModel)
    var unsubscribeTheme = WB.bus.on('theme', function () {
      if (view3d) view3d.theme()
    })

    // Small read-only handle for the CDP probes / screenshots.
    root.__wbArmDebug = {
      state: state,
      view: function () { return view3d },
      renderer: function () { return renderer2d },
    }

    setMode('loading')
    WB.api.state().then(updateModel).catch(function () {})
    ensure3d()

    return {
      element: root,
      onShow: function () {
        start()
        if (renderer2d) renderer2d.resize()
        if (view3d) view3d.resize()
      },
      onHide: stop,
      dispose: function () {
        state.disposed = true
        stop()
        document.removeEventListener('visibilitychange', onVisibility)
        unsubscribeState()
        unsubscribeTheme()
        if (renderer2d && renderer2d.ro) renderer2d.ro.disconnect()
        renderer2d = null
        if (view3d) view3d.dispose()
        view3d = null
      },
    }
  }

  return { create: create, pickArmRow: pickArmRow }
})()
