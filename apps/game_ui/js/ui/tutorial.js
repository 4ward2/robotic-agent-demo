import { ACTION_BY_ID } from "../data/actions.js";
import { TUTORIAL_KEY, tutorialStepsFor } from "../data/tutorial.js";
import { bindingLabel, padButtonLabel } from "../input/glyphs.js";

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

const DEVICE_META = {
  gamepad: { icon: "i-gamepad", label: "手柄" },
  keyboard: { icon: "i-keyboard", label: "键盘" },
  mouse: { icon: "i-mouse", label: "鼠标" },
  vstick: { icon: "i-stick", label: "虚拟摇杆" },
  combo: { icon: "i-target", label: "组合输入" },
};

function formatTime(seconds) {
  const s = Math.max(0, Math.floor(seconds));
  return `${String(Math.floor(s / 60)).padStart(2, "0")}:${String(s % 60).padStart(2, "0")}`;
}

export class TutorialController {
  constructor(options) {
    this.input = options.input;
    this.store = options.store;
    this.virtualPad = options.virtualPad;
    this.deviceRigs = options.deviceRigs;
    this.onCue = options.onCue || (() => {});
    this.onEvent = options.onEvent || (() => {});
    this.onComplete = options.onComplete || (() => {});
    this.onProgress = options.onProgress || (() => {});
    this.onExit = options.onExit || (() => {});
    this.active = false;
    this.mode = "step";
    this.steps = [];
    this.index = 0;
    this.hold = 0;
    this.mouseAcc = 0;
    this.startedAt = 0;
    this.stepStartedAt = 0;
    this.lastProgress = 0;
    this.done = new Set();
    this.skipped = new Set();
    this.bind();
  }

  get layer() {
    return document.getElementById("screen-tutorial");
  }

  get step() {
    return this.steps[this.index] || null;
  }

  bind() {
    document.getElementById("tutorial-back")?.addEventListener("click", () => this.exit());
    document.getElementById("tutorial-skip")?.addEventListener("click", () => this.skipAll());
    document.getElementById("tut-skip-step")?.addEventListener("click", () => this.skipStep());
    document.getElementById("tut-prev")?.addEventListener("click", () => this.prevStep());
    document.getElementById("tut-next")?.addEventListener("click", () => this.nextAction());
  }

  start() {
    this.steps = tutorialStepsFor(this.input.padConnected);
    this.index = 0;
    this.mode = "step";
    this.hold = 0;
    this.done.clear();
    this.skipped.clear();
    this.active = true;
    this.startedAt = performance.now();
    this.layer.hidden = false;
    this.buildProgress();
    this.renderStep();
    this.onEvent("tutorial", this.input.padConnected ? "全设备训练开始" : "键鼠训练开始（未检测到手柄）", "info");
    this.onCue("open");
  }

  exit() {
    if (!this.active) return;
    this.active = false;
    this.layer.hidden = true;
    this.virtualPad?.clearExpected();
    this.deviceRigs?.setExpected(null);
    this.onEvent("tutorial", "训练已退出，进度已保留", "info");
    this.onExit();
  }

  skipAll() {
    this.active = false;
    this.layer.hidden = true;
    this.virtualPad?.clearExpected();
    this.deviceRigs?.setExpected(null);
    this.onEvent("tutorial", "训练已跳过，可随时从顶部「训练」重新开始", "warn");
    this.onExit();
  }

  forceStop() {
    this.active = false;
    this.mode = "step";
    this.layer.hidden = true;
    this.virtualPad?.clearExpected();
    this.deviceRigs?.setExpected(null);
  }

  restart() {
    this.steps = tutorialStepsFor(this.input.padConnected);
    this.index = 0;
    this.mode = "step";
    this.hold = 0;
    this.done.clear();
    this.skipped.clear();
    this.startedAt = performance.now();
    this.buildProgress();
    this.renderStep();
  }

  nextAction() {
    if (this.mode === "summary") {
      this.exit();
      return;
    }
    this.completeStep();
  }

  skipStep() {
    if (this.mode !== "step" || !this.step) return;
    this.skipped.add(this.step.id);
    this.onEvent("tutorial", `已跳过：${this.step.title}`, "warn");
    this.advance();
  }

  prevStep() {
    if (this.mode === "summary") {
      this.restart();
      return;
    }
    if (this.index <= 0) return;
    this.skipped.delete(this.steps[this.index - 1]?.id);
    this.index -= 1;
    this.resetStepState();
    this.renderStep();
  }

  resetStepState() {
    this.hold = 0;
    this.mouseAcc = 0;
    this.stepStartedAt = performance.now();
    this.lastProgress = 0;
  }

  completeStep() {
    if (!this.step) return;
    this.done.add(this.step.id);
    this.onCue("step");
    this.input.pulse(45, 0.45, 0.2);
    this.onEvent("tutorial", `完成：${this.step.title}`, "good");
    this.advance();
  }

  advance() {
    this.index += 1;
    if (this.index >= this.steps.length) {
      this.finish();
      return;
    }
    this.resetStepState();
    this.renderStep();
    this.onProgress(this.index, this.steps.length);
  }

  finish() {
    this.mode = "summary";
    this.onCue("complete");
    this.input.pulse(160, 0.6, 0.4);
    const record = {
      completedAt: new Date().toISOString(),
      steps: Array.from(this.done),
      skipped: Array.from(this.skipped),
      total: this.steps.length,
    };
    try {
      localStorage.setItem(TUTORIAL_KEY, JSON.stringify(record));
    } catch {
      /* noop */
    }
    this.renderSummary();
    this.onProgress(this.steps.length, this.steps.length);
    this.onComplete(record);
  }

  buildProgress() {
    const el = document.getElementById("tut-progress");
    if (!el) return;
    el.innerHTML = "";
    for (let i = 0; i < this.steps.length; i += 1) {
      const seg = document.createElement("i");
      seg.dataset.index = i;
      el.appendChild(seg);
    }
  }

  updateProgress() {
    const el = document.getElementById("tut-progress");
    if (!el) return;
    Array.from(el.children).forEach((seg, i) => {
      seg.classList.toggle("is-done", i < this.index || this.skipped.has(this.steps[i]?.id));
      seg.classList.toggle("is-current", i === this.index && this.mode === "step");
    });
    const label = document.getElementById("tut-step-label");
    if (label) {
      label.textContent = `${String(Math.min(this.index + 1, this.steps.length)).padStart(2, "0")} / ${String(this.steps.length).padStart(2, "0")}`;
    }
    const track = document.getElementById("tut-track-label");
    if (track) track.textContent = this.input.padConnected ? "全设备" : "键鼠";
  }

  renderStep() {
    const step = this.step;
    if (!step) return;
    this.updateProgress();
    const meta = DEVICE_META[step.device] || DEVICE_META.gamepad;
    const badge = document.getElementById("tut-device-badge");
    if (badge) {
      badge.innerHTML = `<svg><use href="#${meta.icon}"/></svg><span>${meta.label}</span>`;
    }
    const count = document.getElementById("tut-coach-count");
    if (count) count.textContent = `STEP ${String(this.index + 1).padStart(2, "0")}`;
    const title = document.getElementById("tut-title");
    if (title) title.textContent = step.title;
    const detail = document.getElementById("tut-detail");
    if (detail) {
      const noPad = step.device === "gamepad" && !this.input.padConnected;
      detail.textContent = noPad ? `${step.detail} 未检测到手柄：连接后可补训，或跳过此步。` : step.detail;
    }

    const action = ACTION_BY_ID[step.action];
    const binding = this.findBinding(step.expected);
    const mapEl = document.getElementById("tut-mapping");
    if (mapEl) {
      mapEl.textContent = action ? `${action.tag} / ${action.label}` : "未映射";
    }
    const inputEl = document.getElementById("tut-input");
    if (inputEl) {
      if (step.expected?.kind === "combo") {
        inputEl.textContent = "安全杆 + 左摇杆 ↑";
      } else {
        const label = binding
          ? bindingLabel(binding, this.input.padFamily)
          : (step.expected?.label || "—");
        inputEl.textContent = label;
      }
    }

    const glyph = document.getElementById("tut-glyph");
    const core = glyph?.querySelector(".glyph-core");
    if (core) {
      let text = "•";
      if (step.expected?.kind === "axis" || step.expected?.kind === "vstick") {
        text = step.expected.dir > 0 ? "→" : "↑";
      } else if (step.expected?.kind === "trigger") {
        text = "RT";
      } else if (step.expected?.kind === "key") {
        text = step.expected.label;
      } else if (step.expected?.kind === "mouse" || step.expected?.kind === "mouseaxis") {
        text = step.expected.kind === "mouse" ? "RMB" : "↗";
      } else if (step.expected?.kind === "button") {
        text = step.device === "gamepad" ? padButtonLabel(Number(String(step.expected.input).replace("b", "")), this.input.padFamily) : step.expected.label;
      } else if (step.expected?.kind === "combo") {
        text = "▶";
      }
      core.textContent = text;
    }
    glyph?.classList.remove("is-live");

    const tip = document.getElementById("tut-tip");
    if (tip) {
      tip.innerHTML = step.device === "gamepad" && !this.input.padConnected
        ? "未检测到手柄 · 可跳过此步"
        : "<kbd>Esc</kbd> 随时退出训练";
    }

    const skip = document.getElementById("tut-skip-step");
    if (skip) skip.hidden = false;
    const prev = document.getElementById("tut-prev");
    if (prev) {
      prev.hidden = false;
      prev.textContent = "上一步";
      prev.disabled = this.index === 0;
    }
    const next = document.getElementById("tut-next");
    if (next) next.hidden = true;

    const live = document.getElementById("tut-live-fill");
    if (live) live.style.width = "0%";
    const liveText = document.getElementById("tut-live-text");
    if (liveText) liveText.textContent = step.device === "gamepad" && !this.input.padConnected ? "等待手柄 · 可跳过" : "等待输入";

    this.virtualPad?.setExpected(step.expected);
    this.deviceRigs?.setExpected(step.expected);
    this.onProgress(this.index, this.steps.length);

    const total = document.getElementById("tut-total-time");
    if (total) total.textContent = "00:00";
  }

  renderSummary() {
    this.updateProgress();
    const badge = document.getElementById("tut-device-badge");
    if (badge) badge.innerHTML = `<svg><use href="#i-shield"/></svg><span>校准完成</span>`;
    const count = document.getElementById("tut-coach-count");
    if (count) count.textContent = "COMPLETE";
    const title = document.getElementById("tut-title");
    if (title) title.textContent = "控制链路已校准";
    const detail = document.getElementById("tut-detail");
    if (detail) {
      detail.textContent = `你已完成 ${this.done.size} 个输入确认。现在可以按住安全杆，开始自由操控机械臂。`;
    }
    const mapEl = document.getElementById("tut-mapping");
    if (mapEl) mapEl.textContent = `${this.steps.length} 个步骤 / 已保存`;
    const inputEl = document.getElementById("tut-input");
    if (inputEl) inputEl.textContent = "PROFILE READY";
    const core = document.querySelector("#tut-glyph .glyph-core");
    if (core) core.textContent = "✓";
    document.getElementById("tut-glyph")?.classList.add("is-live");
    const live = document.getElementById("tut-live-fill");
    if (live) live.style.width = "100%";
    const liveText = document.getElementById("tut-live-text");
    if (liveText) liveText.textContent = "训练完成";
    document.getElementById("tut-skip-step").hidden = true;
    const prev = document.getElementById("tut-prev");
    if (prev) {
      prev.hidden = false;
      prev.disabled = false;
      prev.textContent = "重播训练";
    }
    const next = document.getElementById("tut-next");
    if (next) {
      next.hidden = false;
      next.textContent = "进入自由操控";
    }
    const tip = document.getElementById("tut-tip");
    if (tip) tip.innerHTML = "训练记录已写入本地 · 可随时在映射界面调整键位";
    this.virtualPad?.clearExpected();
    this.deviceRigs?.setExpected(null);
  }

  findBinding(expected) {
    if (!expected) return null;
    const bindings = this.store.bindings;
    if (expected.kind === "button" || expected.kind === "trigger") {
      return bindings.find((b) => b.source === "pad" && b.input === expected.input)
        || bindings.find((b) => b.source === "kb" && ((expected.input === "b4" && b.input === "Space") || false))
        || null;
    }
    if (expected.kind === "axis") {
      return bindings.find((b) => b.source === "pad" && b.input === expected.input) || null;
    }
    if (expected.kind === "key") {
      return bindings.find((b) => b.source === "kb" && b.input === expected.input) || null;
    }
    if (expected.kind === "mouse") {
      return bindings.find((b) => b.source === "mouse" && b.input === expected.input) || null;
    }
    if (expected.kind === "mouseaxis") {
      return bindings.find((b) => b.source === "mouse" && (b.input === "dx" || b.input === "dy")) || null;
    }
    if (expected.kind === "vstick") {
      return bindings.find((b) => b.source === "vstick" && b.input === expected.input) || null;
    }
    if (expected.kind === "combo") {
      const dead = bindings.find((b) => b.action === "deadman");
      const j2 = bindings.find((b) => b.action === "j2" && (b.source === "pad" || b.source === "kb"));
      return dead || j2 || null;
    }
    return null;
  }

  padButton(index) {
    const pad = this.input.primaryPad;
    if (!pad) return 0;
    const b = pad.buttons[index];
    return b ? Math.max(b.value, b.pressed ? 1 : 0) : 0;
  }

  axis(index, dir) {
    const pad = this.input.primaryPad;
    if (!pad) return 0;
    const v = pad.axes[index] || 0;
    return dir < 0 ? Math.max(0, -v) : Math.max(0, v);
  }

  key(code) {
    return this.input.keys.has(code) ? 1 : 0;
  }

  mouseButton(index) {
    return this.input.mouse.buttons.has(index) ? 1 : 0;
  }

  vstick(name, dir) {
    const v = this.input.vsticks[name] || 0;
    return dir < 0 ? Math.max(0, -v) : Math.max(0, v);
  }

  mouseMoveProgress() {
    const m = this.input.mouse;
    this.mouseAcc += Math.abs(m.dx) + Math.abs(m.dy);
    return clamp(this.mouseAcc / 180, 0, 1);
  }

  comboProgress() {
    const pad = this.input.primaryPad;
    const dead = Boolean(
      pad?.buttons[4]?.pressed ||
      this.input.keys.has("Space") ||
      this.input.mouse.buttons.has(2) ||
      this.input.vsticks.lb > 0.4 ||
      this.input.vsticks.lt > 0.4,
    );
    const move = Math.max(
      0,
      -(pad?.axes[1] || 0),
      -(this.input.vsticks.ly || 0),
      this.input.keys.has("KeyW") ? 1 : 0,
    );
    return dead ? move : 0;
  }

  update(dt) {
    if (!this.active || this.mode !== "step" || !this.step) return;
    const step = this.step;
    const raw = clamp(step.value(this), 0, 1);
    this.lastProgress = raw;
    const threshold = step.threshold ?? 0.62;

    if (raw >= threshold) {
      this.hold += dt;
    } else {
      this.hold = Math.max(0, this.hold - dt * 2.5);
    }

    const holdRatio = step.holdMs ? clamp((this.hold * 1000) / step.holdMs, 0, 1) : raw;
    const progress = clamp(Math.max(raw * 0.55, holdRatio), 0, 1);
    const fill = document.getElementById("tut-live-fill");
    if (fill) fill.style.width = `${Math.round(progress * 100)}%`;
    const text = document.getElementById("tut-live-text");
    if (text) {
      if (step.device === "gamepad" && !this.input.padConnected) {
        text.textContent = "未检测到手柄 · 可跳过此步";
      } else if (holdRatio > 0) {
        text.textContent = `保持输入 ${Math.round(holdRatio * 100)}%`;
      } else {
        text.textContent = raw > 0.05 ? `信号 ${Math.round(raw * 100)}%` : "等待输入";
      }
    }
    document.getElementById("tut-glyph")?.classList.toggle("is-live", raw > 0.08);

    const total = document.getElementById("tut-total-time");
    if (total) total.textContent = formatTime((performance.now() - this.startedAt) / 1000);

    this.updateProgress();

    if (this.hold * 1000 >= step.holdMs) {
      this.completeStep();
    }
  }

  isLiveStep() {
    return this.active && this.mode === "step" && this.step?.mode === "live";
  }

  currentStepId() {
    return this.step?.id;
  }
}
