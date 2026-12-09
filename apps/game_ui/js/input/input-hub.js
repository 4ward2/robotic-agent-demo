import { ACTIONS, ACTION_BY_ID } from "../data/actions.js";
import { detectFamily, padAxisLabel, padButtonLabel, keyLabel, bindingLabel } from "./glyphs.js";

const KEYBOARD_GAME_CODES = new Set([
  "Space", "Tab", "Backspace", "Delete", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight",
  "F1", "F2", "BracketLeft", "BracketRight", "KeyW", "KeyA", "KeyS", "KeyD", "KeyQ", "KeyE",
  "KeyR", "KeyF", "KeyT", "KeyG", "KeyZ", "KeyC", "KeyO", "KeyP", "KeyK", "KeyH", "KeyY",
  "KeyM", "KeyN", "KeyV",
]);

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

function deadzone(value, dz = 0.1) {
  const abs = Math.abs(value);
  if (abs <= dz) return 0;
  return Math.sign(value) * ((abs - dz) / (1 - dz));
}

function isTextField(target) {
  if (!target) return false;
  const tag = target.tagName;
  return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable;
}

export class InputHub {
  constructor(mappingStore) {
    this.store = mappingStore;
    this.keys = new Set();
    this.keyEdges = new Set();
    this.mouse = {
      buttons: new Set(),
      pressedEdges: new Set(),
      releasedEdges: new Set(),
      dx: 0,
      dy: 0,
      wheel: 0,
      lastX: 0,
      lastY: 0,
      inside: false,
    };
    this.pending = { dx: 0, dy: 0, wheel: 0 };
    this.pads = new Map();
    this.primaryPadIndex = null;
    this.vsticks = { lx: 0, ly: 0, rx: 0, ry: 0, lt: 0, rt: 0, lb: 0, rb: 0 };
    this.mouseMode = false;
    this.motionAllowed = true;
    this.actionValues = {};
    this.actionPressed = {};
    this.prevPressed = {};
    this.pressStartedAt = {};
    this.justPressed = new Set();
    this.justReleased = new Set();
    this.capture = null;
    this.lastEvent = null;
    this.handlers = {
      onEvent: null,
      onGamepadConnect: null,
      onGamepadDisconnect: null,
      onPointerLockChange: null,
    };
    this._bound = false;
    this._rafAttached = false;
    this._lastCapturePoll = 0;
  }

  setHandlers(handlers) {
    Object.assign(this.handlers, handlers);
  }

  attach() {
    if (this._bound) return;
    this._bound = true;

    window.addEventListener("keydown", (e) => this.onKeyDown(e), { passive: false });
    window.addEventListener("keyup", (e) => this.onKeyUp(e), { passive: false });
    window.addEventListener("mousedown", (e) => this.onMouseDown(e), true);
    window.addEventListener("mouseup", (e) => this.onMouseUp(e), true);
    window.addEventListener("mousemove", (e) => this.onMouseMove(e), { passive: true });
    window.addEventListener("wheel", (e) => this.onWheel(e), { passive: false });
    window.addEventListener("blur", () => this.clearHeld());
    document.addEventListener("pointerlockchange", () => {
      this.handlers.onPointerLockChange?.(document.pointerLockElement);
    });
    window.addEventListener("gamepadconnected", (e) => {
      this.emit("pad", `gamepad ${e.gamepad.index}`, "已连接", "good");
      this.refreshGamepads(true);
    });
    window.addEventListener("gamepaddisconnected", (e) => {
      this.handlePadDisconnect(e.gamepad.index);
    });
    this.refreshGamepads(true);
  }

  emit(source, input, label, level = "info") {
    const event = { source, input, label, level, at: performance.now() };
    this.lastEvent = event;
    this.handlers.onEvent?.(event);
  }

  // ------------------------------- keyboard -------------------------------
  onKeyDown(e) {
    if (e.repeat) {
      if (KEYBOARD_GAME_CODES.has(e.code)) e.preventDefault();
      return;
    }
    if (isTextField(e.target)) return;

    if (this.capture && e.code !== "Escape") {
      e.preventDefault();
      e.stopPropagation();
      e.stopImmediatePropagation();
      this.finishCapture({
        source: "kb",
        input: e.code,
        kind: "key",
        scale: 1,
      });
      return;
    }
    if (this.capture && e.code === "Escape") {
      e.preventDefault();
      e.stopPropagation();
      e.stopImmediatePropagation();
      this.cancelCapture();
      return;
    }

    if (KEYBOARD_GAME_CODES.has(e.code) && !e.metaKey && !e.ctrlKey && !e.altKey) {
      e.preventDefault();
    }
    if (e.metaKey || e.ctrlKey || e.altKey) return;

    this.keys.add(e.code);
    this.keyEdges.add(e.code);
    this.emit("kb", e.code, keyLabel(e.code));
  }

  onKeyUp(e) {
    this.keys.delete(e.code);
  }

  onMouseDown(e) {
    if (isTextField(e.target)) return;

    if (this.capture) {
      if (e.target?.closest?.("[data-capture-ignore]")) return;
      e.preventDefault();
      e.stopPropagation();
      const idx = e.button;
      const now = performance.now();
      if (now - (this.capture.startedAt || 0) < 180) return;
      this.finishCapture({
        source: "mouse",
        input: `b${idx}`,
        kind: "button",
        scale: 1,
      });
      return;
    }

    this.mouse.buttons.add(e.button);
    this.mouse.pressedEdges.add(e.button);
    if (e.target?.closest?.(".mapping-screen, .modal-layer, .tutorial-layer")) return;
    this.emit("mouse", `b${e.button}`, ["左键", "中键", "右键"][e.button] || `鼠标 ${e.button}`);
  }

  onMouseUp(e) {
    this.mouse.buttons.delete(e.button);
    this.mouse.releasedEdges.add(e.button);
  }

  onMouseMove(e) {
    const dx = e.movementX || 0;
    const dy = e.movementY || 0;
    this.pending.dx += dx;
    this.pending.dy += dy;
  }

  onWheel(e) {
    if (this.capture) {
      e.preventDefault();
      e.stopPropagation();
      this.finishCapture({
        source: "mouse",
        input: "wheel",
        kind: "wheel",
        scale: 1,
      });
      return;
    }
    if (e.target?.closest?.(".mapping-screen, .modal-layer")) return;
    this.pending.wheel += e.deltaY;
    if (Math.abs(e.deltaY) > 0.5) {
      this.emit("mouse", "wheel", "滚轮");
    }
  }

  clearHeld() {
    this.keys.clear();
    this.mouse.buttons.clear();
    this.vsticks.lt = 0;
    this.vsticks.rt = 0;
    this.vsticks.lb = 0;
    this.vsticks.rb = 0;
  }

  // ------------------------------- gamepads -------------------------------
  refreshGamepads(forceConnect = false) {
    let list = [];
    try {
      list = navigator.getGamepads?.() || [];
    } catch {
      list = [];
    }

    const seen = new Set();
    for (const pad of list) {
      if (!pad) continue;
      seen.add(pad.index);
      const existing = this.pads.get(pad.index);
      if (!existing || !existing.connected) {
        const snapshot = this.snapshotPad(pad);
        this.pads.set(pad.index, snapshot);
        if (this.primaryPadIndex === null) this.primaryPadIndex = pad.index;
        this.handlers.onGamepadConnect?.(snapshot);
        if (forceConnect) this.emit("pad", `pad${pad.index}`, `手柄已连接：${pad.id.slice(0, 42)}`, "good");
      } else {
        this.updatePad(existing, pad);
      }
    }

    for (const [index, pad] of this.pads) {
      if (!seen.has(index) || pad.connected === false) {
        this.handlePadDisconnect(index);
      }
    }
  }

  snapshotPad(pad) {
    return {
      index: pad.index,
      id: pad.id,
      family: detectFamily(pad.id),
      mapping: pad.mapping,
      connected: pad.connected !== false,
      axes: Array.from(pad.axes || []).map((v) => deadzone(v)),
      rawAxes: Array.from(pad.axes || []),
      buttons: Array.from(pad.buttons || []).map((b) => ({ pressed: b.pressed, value: b.value })),
      prevButtons: Array.from(pad.buttons || []).map(() => false),
      pad,
    };
  }

  updatePad(snapshot, pad) {
    const prev = snapshot.buttons;
    snapshot.pad = pad;
    snapshot.id = pad.id;
    snapshot.family = detectFamily(pad.id);
    snapshot.connected = pad.connected !== false;
    snapshot.axes = Array.from(pad.axes || []).map((v) => deadzone(v));
    snapshot.rawAxes = Array.from(pad.axes || []);
    snapshot.buttons = Array.from(pad.buttons || []).map((b) => ({ pressed: b.pressed, value: b.value }));

    snapshot.buttons.forEach((btn, i) => {
      const was = prev[i]?.pressed;
      if (btn.pressed && !was) {
        const label = padButtonLabel(i, snapshot.family);
        this.emit("pad", `b${i}`, label);
      }
    });
    snapshot.prevButtons = snapshot.buttons.map((b) => b.pressed);
  }

  handlePadDisconnect(index) {
    const snapshot = this.pads.get(index);
    if (!snapshot) return;
    this.pads.delete(index);
    if (this.primaryPadIndex === index) {
      this.primaryPadIndex = this.pads.size ? this.pads.keys().next().value : null;
    }
    this.vsticks.lt = 0;
    this.vsticks.rt = 0;
    this.vsticks.lb = 0;
    this.vsticks.rb = 0;
    this.emit("pad", `pad${index}`, "手柄断开", "bad");
    this.handlers.onGamepadDisconnect?.(snapshot);
  }

  get primaryPad() {
    if (this.primaryPadIndex === null) return null;
    return this.pads.get(this.primaryPadIndex) || null;
  }

  get padFamily() {
    return this.primaryPad?.family || this.store.family || "xbox";
  }

  get padConnected() {
    return this.pads.size > 0;
  }

  // ------------------------------- virtual sticks -------------------------------
  setVirtualStick(name, x, y) {
    if (name === "left") {
      this.vsticks.lx = clamp(x, -1, 1);
      this.vsticks.ly = clamp(y, -1, 1);
    } else if (name === "right") {
      this.vsticks.rx = clamp(x, -1, 1);
      this.vsticks.ry = clamp(y, -1, 1);
    }
  }

  setVirtualTrigger(name, value) {
    this.vsticks[name] = clamp(value, 0, 1);
  }  // ------------------------------- binding evaluation -------------------------------
  rawBindingValue(binding) {
    const { source, input, kind } = binding;
    if (source === "pad") {
      const pad = this.primaryPad;
      if (!pad) return 0;
      if (kind === "axis" || input.startsWith("axis")) {
        const idx = Number(String(input).replace("axis", ""));
        return pad.axes[idx] || 0;
      }
      const idx = Number(String(input).replace("b", ""));
      return pad.buttons[idx]?.value || 0;
    }
    if (source === "kb") {
      return this.keys.has(input) ? 1 : 0;
    }
    if (source === "mouse") {
      if (!this.mouseMode) return 0;
      if (input === "dx") return clamp(this.mouse.dx * 0.008, -1, 1);
      if (input === "dy") return clamp(this.mouse.dy * 0.008, -1, 1);
      if (input === "wheel") return clamp(this.mouse.wheel / 100, -1, 1);
      const idx = Number(String(input).replace("b", ""));
      return this.mouse.buttons.has(idx) ? 1 : 0;
    }
    if (source === "vstick") {
      return this.vsticks[input] || 0;
    }
    return 0;
  }

  bindingValue(binding) {
    return this.rawBindingValue(binding) * (binding.scale === -1 ? -1 : 1);
  }

  computeActionValues() {
    const values = {};
    for (const action of ACTIONS) {
      let value = 0;
      for (const b of this.store.forAction(action.id)) {
        value += this.bindingValue(b);
      }
      values[action.id] = clamp(value, -1, 1);
    }
    return values;
  }

  // ------------------------------- frame poll -------------------------------
  poll(dt = 1 / 60) {
    this.refreshGamepads(false);

    this.mouse.dx = this.pending.dx;
    this.mouse.dy = this.pending.dy;
    this.mouse.wheel = this.pending.wheel;
    this.pending.dx = 0;
    this.pending.dy = 0;
    this.pending.wheel = 0;

    this.justPressed.clear();
    this.justReleased.clear();
    const now = performance.now();
    const values = this.computeActionValues();

    for (const action of ACTIONS) {
      const pressed = values[action.id] > 0.5;
      const prev = this.prevPressed[action.id] || false;
      if (pressed && !prev) {
        this.justPressed.add(action.id);
        this.pressStartedAt[action.id] = now;
      }
      if (!pressed && prev) {
        this.justReleased.add(action.id);
        delete this.pressStartedAt[action.id];
      }
      this.prevPressed[action.id] = pressed;
    }

    this.actionValues = values;
    this.actionPressed = Object.fromEntries(ACTIONS.map((a) => [a.id, values[a.id] > 0.5]));
    this.mouse.pressedEdges.clear();
    this.mouse.releasedEdges.clear();
    this.keyEdges.clear();

    if (this.capture) this.pollCapture(now);
  }

  heldMs(actionId) {
    const start = this.pressStartedAt[actionId];
    return start ? performance.now() - start : 0;
  }

  isPressed(actionId) {
    return Boolean(this.actionPressed[actionId]);
  }

  value(actionId) {
    return this.actionValues[actionId] || 0;
  }

  // ------------------------------- capture -------------------------------
  startCapture(callback, onCancel = null) {
    this.capture = {
      callback,
      cancel: onCancel,
      startedAt: performance.now(),
      mouseAccX: 0,
      mouseAccY: 0,
      prevButtons: (this.primaryPad?.buttons || []).map((b) => b.pressed),
    };
  }

  cancelCapture() {
    if (!this.capture) return;
    const cb = this.capture.cancel;
    this.capture = null;
    cb?.();
  }

  finishCapture(descriptor) {
    if (!this.capture) return;
    const cb = this.capture.callback;
    this.capture = null;
    cb?.(descriptor);
  }

  pollCapture(now) {
    if (!this.capture) return;
    if (now - this.capture.startedAt < 180) return;

    const pad = this.primaryPad;
    if (!pad) return;

    for (let i = 0; i < pad.buttons.length; i += 1) {
      const btn = pad.buttons[i];
      const was = this.capture.prevButtons[i];
      if (btn.value > 0.6 && !was) {
        this.finishCapture({
          source: "pad",
          input: `b${i}`,
          kind: i === 6 || i === 7 ? "trigger" : "button",
          scale: 1,
        });
        return;
      }
      this.capture.prevButtons[i] = btn.pressed;
    }

    for (let i = 0; i < pad.axes.length; i += 1) {
      if (Math.abs(pad.axes[i]) > 0.65) {
        this.finishCapture({
          source: "pad",
          input: `axis${i}`,
          kind: "axis",
          scale: 1,
        });
        return;
      }
    }
  }

  // ------------------------------- utilities -------------------------------
  rawAxes() {
    const pad = this.primaryPad;
    return [
      { label: "LS X", value: pad?.axes[0] || 0 },
      { label: "LS Y", value: pad?.axes[1] || 0 },
      { label: "RS X", value: pad?.axes[2] || 0 },
      { label: "RS Y", value: pad?.axes[3] || 0 },
      { label: "LT", value: pad?.buttons[6]?.value || 0 },
      { label: "RT", value: pad?.buttons[7]?.value || 0 },
      { label: "V·LX", value: this.vsticks.lx },
      { label: "V·LY", value: this.vsticks.ly },
    ];
  }

  rawButtons() {
    const pad = this.primaryPad;
    const buttons = [];
    for (let i = 0; i < 17; i += 1) {
      buttons.push({ index: i, value: pad?.buttons[i]?.value || 0, label: padButtonLabel(i, this.padFamily) });
    }
    return buttons;
  }

  deviceSummary() {
    const pad = this.primaryPad;
    return {
      pad: pad
        ? { connected: true, name: pad.id.replace(/\s*\(.*?\)\s*/g, " ").trim(), family: pad.family, axes: pad.axes.length, buttons: pad.buttons.length }
        : { connected: false, name: "未连接", family: "xbox", axes: 0, buttons: 0 },
      keyboard: { connected: true, name: "标准键盘" },
      mouse: { connected: true, name: "指针设备" },
      vstick: { connected: true, name: "双虚拟摇杆" },
    };
  }

  pulse(duration = 45, strong = 0.35, weak = 0.18) {
    const pad = this.primaryPad?.pad;
    const actuator = pad?.vibrationActuator;
    if (!actuator) return;
    try {
      actuator.playEffect("dual-rumble", {
        startDelay: 0,
        duration,
        strongMagnitude: strong,
        weakMagnitude: weak,
      }).catch?.(() => {});
    } catch {
      /* noop */
    }
  }

  describeBinding(binding) {
    return bindingLabel(binding, this.padFamily);
  }

  actionLabel(actionId) {
    return ACTION_BY_ID[actionId]?.label || actionId;
  }
}
