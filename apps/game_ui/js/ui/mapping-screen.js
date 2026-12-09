import { ACTIONS, ACTION_BY_ID, ACTION_GROUPS } from "../data/actions.js";
import { planDefaultBindings } from "../input/auto-planner.js";
import { bindingLabel, bindingSourceLabel, familyName, padButtonLabel } from "../input/glyphs.js";

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

function esc(value) {
  return String(value).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}

function shortTag(action) {
  if (/^j\d$/.test(action.tag)) return action.tag;
  const map = { GRIP: "GR", HOME: "HM", SYNC: "SY", SAFE: "SAFE", FINE: "FINE", STOP: "STOP", "E-STOP": "ESTOP", "SPD+": "SP+", "SPD−": "SP−", MOUSE: "MS", MAP: "MAP", TRAIN: "TRN", CAM: "CAM", PAD: "PAD" };
  return map[action.tag] || action.tag.slice(0, 4);
}

export class MappingScreen {
  constructor(options) {
    this.store = options.store;
    this.input = options.input;
    this.toast = options.toast || (() => {});
    this.onCue = options.onCue || (() => {});
    this.onEvent = options.onEvent || (() => {});
    this.onRequestClose = options.onRequestClose || (() => {});
    this.screen = document.getElementById("screen-mapping");
    this.deviceList = document.getElementById("map-device-list");
    this.groupsEl = document.getElementById("action-groups");
    this.emptyEl = document.getElementById("map-empty");
    this.searchEl = document.getElementById("map-search");
    this.filterEl = document.getElementById("map-filters");
    this.planName = document.getElementById("plan-name");
    this.planDesc = document.getElementById("plan-desc");
    this.planCount = document.getElementById("plan-count");
    this.planConflicts = document.getElementById("plan-conflicts");
    this.versionEl = document.getElementById("map-version");
    this.autosaveEl = document.getElementById("autosave");
    this.monitorDevice = document.getElementById("monitor-device");
    this.axisMonitor = document.getElementById("axis-monitor");
    this.buttonMonitor = document.getElementById("button-monitor");
    this.monitorLog = document.getElementById("monitor-log");
    this.monitorRate = document.getElementById("monitor-rate");
    this.captureLayer = document.getElementById("capture-layer");
    this.captureTitle = document.getElementById("capture-action");
    this.captureHint = document.getElementById("capture-hint");
    this.captureLive = document.getElementById("capture-live");
    this.captureWave = document.querySelector(".capture-wave");
    this.captureProgress = document.getElementById("capture-progress");
    this.conflictModal = document.getElementById("conflict-modal");
    this.conflictLine = document.getElementById("conflict-line");
    this.conflictHeading = this.conflictModal.querySelector("h3");
    this.conflictBody = this.conflictModal.querySelector("p");
    this.confirmBtn = document.getElementById("conflict-confirm");

    this.filter = "all";
    this.search = "";
    this.isOpen = false;
    this.focusIndex = 0;
    this.capture = null;
    this.pending = null;
    this.confirmCallback = null;
    this.logs = [];
    this.eventTimes = [];
    this.prevPadButtons = [];
    this.axesRows = [];
    this.pips = [];

    this.bind();
    this.buildMonitor();
    this.store.subscribe(() => {
      if (this.isOpen) this.render({ preserveFocus: true });
    });
  }

  bind() {
    document.getElementById("mapping-back")?.addEventListener("click", () => this.close());
    document.getElementById("map-autoplan")?.addEventListener("click", () => this.autoPlan());
    document.getElementById("map-reset")?.addEventListener("click", () => this.confirmReset());
    document.getElementById("map-export")?.addEventListener("click", () => this.exportJSON());
    document.getElementById("map-import")?.addEventListener("click", () => this.importJSON());
    document.getElementById("map-scan")?.addEventListener("click", () => this.scan());
    this.searchEl?.addEventListener("input", (e) => {
      this.search = e.target.value.trim().toLowerCase();
      this.render({ preserveFocus: true });
    });
    this.filterEl?.addEventListener("click", (e) => {
      const btn = e.target.closest("[data-filter]");
      if (!btn) return;
      this.filter = btn.dataset.filter;
      this.filterEl.querySelectorAll("button").forEach((b) => b.classList.toggle("is-active", b === btn));
      this.render({ preserveFocus: true });
      this.onCue("tick");
    });

    this.groupsEl?.addEventListener("click", (e) => {
      const remove = e.target.closest("[data-remove]");
      if (remove) {
        e.stopPropagation();
        this.store.removeBinding(remove.dataset.remove);
        this.toast("已移除绑定", "info");
        this.onCue("tick");
        return;
      }
      const chip = e.target.closest("[data-binding-id]");
      if (chip) {
        e.stopPropagation();
        const binding = this.store.bindings.find((b) => b.id === chip.dataset.bindingId);
        if (binding) this.startCapture(binding.action, binding.id);
        return;
      }
      const add = e.target.closest(".binding-add");
      if (add) {
        e.stopPropagation();
        this.startCapture(add.dataset.action);
        return;
      }
      const reset = e.target.closest("[data-action-reset]");
      if (reset) {
        e.stopPropagation();
        this.store.resetAction(reset.dataset.actionReset);
        this.toast("该动作已恢复默认绑定", "good");
        this.onCue("tick");
        return;
      }
      const row = e.target.closest(".action-row");
      if (row) this.focusRowByAction(row.dataset.action);
    });

    this.captureLayer?.addEventListener("click", (e) => {
      if (e.target === this.captureLayer) this.cancelCapture();
    });
    document.getElementById("capture-cancel")?.addEventListener("click", () => this.cancelCapture());
    this.captureLayer?.querySelectorAll("[data-capture-mouse]").forEach((btn) => {
      btn.addEventListener("click", () => {
        if (!this.input.capture) return;
        this.input.finishCapture({
          source: "mouse",
          input: btn.dataset.captureMouse,
          kind: "mouseaxis",
          scale: 1,
        });
      });
    });
    this.confirmBtn?.addEventListener("click", () => {
      const cb = this.confirmCallback;
      this.confirmCallback = null;
      this.conflictModal.hidden = true;
      cb?.();
    });
    document.getElementById("conflict-cancel")?.addEventListener("click", () => {
      this.confirmCallback = null;
      this.conflictModal.hidden = true;
      this.onCue("tick");
    });
    window.addEventListener("keydown", (e) => this.onKeyDown(e));
  }

  buildMonitor() {
    this.axisMonitor.innerHTML = "";
    this.axesRows = ["LS X", "LS Y", "RS X", "RS Y", "LT", "RT", "V·LX", "V·LY"].map((label) => {
      const row = document.createElement("div");
      row.className = "axis-row";
      row.innerHTML = `<span>${label}</span><div class="axis-bar"><i></i></div><b>0.00</b>`;
      this.axisMonitor.appendChild(row);
      return { row, fill: row.querySelector("i"), value: row.querySelector("b") };
    });

    this.buttonMonitor.innerHTML = "";
    for (let i = 0; i < 17; i += 1) {
      const pip = document.createElement("span");
      pip.className = "btn-pip";
      pip.dataset.button = String(i);
      this.buttonMonitor.appendChild(pip);
      this.pips.push(pip);
    }
  }

  open() {
    this.isOpen = true;
    this.screen.hidden = false;
    this.render();
    this.onCue("open");
    setTimeout(() => this.focusRow(0), 30);
  }

  close() {
    if (this.input.capture) this.input.cancelCapture();
    this.capture = null;
    this.captureLayer.hidden = true;
    this.conflictModal.hidden = true;
    this.isOpen = false;
    this.screen.hidden = true;
    this.onRequestClose();
  }

  closeSilent() {
    if (this.input.capture) this.input.cancelCapture();
    this.capture = null;
    this.captureLayer.hidden = true;
    this.conflictModal.hidden = true;
    this.isOpen = false;
    this.screen.hidden = true;
  }

  render({ preserveFocus = false } = {}) {
    const family = this.input.padFamily;
    const focusAction = preserveFocus ? this.currentFocusAction() : null;
    this.renderDevices();
    this.renderPlan();
    this.renderActions(family);
    const stats = this.store.stats();
    this.versionEl.textContent = `PROFILE V1 · ${stats.total} BINDINGS · ${stats.conflicts} CONFLICTS`;
    this.updateMonitorDevice();
    if (focusAction) this.focusRowByAction(focusAction, false);
    else this.focusRow(0, false);
  }

  renderDevices() {
    const d = this.input.deviceSummary();
    const family = d.pad.family;
    const cards = [
      {
        id: "pad",
        icon: "i-gamepad",
        on: d.pad.connected,
        name: d.pad.connected ? familyName(family) : "手柄未连接",
        sub: d.pad.connected ? `${d.pad.buttons} 键 / ${d.pad.axes} 轴 / 标准映射` : "连接后自动预读取",
      },
      { id: "kb", icon: "i-keyboard", on: true, name: "标准键盘", sub: "任意键可捕获" },
      { id: "mouse", icon: "i-mouse", on: true, name: "指针设备", sub: "轴 / 键 / 滚轮" },
      { id: "vstick", icon: "i-stick", on: true, name: "双虚拟摇杆", sub: "鼠标或触控拖动" },
    ];
    this.deviceList.innerHTML = cards.map((c) => `
      <div class="device-card ${c.on ? "is-on" : ""}">
        <div class="device-ico"><svg><use href="#${c.icon}"/></svg></div>
        <div><b>${esc(c.name)}</b><span>${esc(c.sub)}</span></div>
        <i class="dev-state"></i>
      </div>
    `).join("");
  }

  renderPlan() {
    const stats = this.store.stats();
    const family = this.input.padFamily;
    this.planName.textContent = this.store.state.profileName || `${family.toUpperCase()} / CUSTOM`;
    this.planDesc.textContent = family === "switch"
      ? "安全优先：L/R 肩键作互锁，右摇杆控制肘部；标签自动使用任天堂丝印。"
      : family === "playstation"
        ? "安全优先：L1/R1 肩键互锁，摇杆连续轴，L2/R2 控制腕部。"
        : "安全优先：肩键作安全杆，摇杆连续轴，扳机控制腕部。";
    this.planCount.textContent = stats.total;
    this.planConflicts.textContent = stats.conflicts;
    this.planConflicts.style.color = stats.conflicts ? "var(--red)" : "";
  }

  renderActions(family) {
    const query = this.search;
    const groups = ACTION_GROUPS.map((group) => {
      if (this.filter !== "all" && this.filter !== group.id) return "";
      const actions = ACTIONS.filter((a) => {
        if (a.group !== group.id) return false;
        if (!query) return true;
        return `${a.label} ${a.en} ${a.tag} ${a.id}`.toLowerCase().includes(query);
      });
      if (!actions.length) return "";
      const rows = actions.map((action) => this.renderRow(action, family)).join("");
      return `
        <section class="action-group">
          <div class="action-group-head"><span>${group.label} / ${group.en}</span><i></i></div>
          ${rows}
        </section>
      `;
    }).join("");
    this.groupsEl.innerHTML = groups;
    this.emptyEl.hidden = Boolean(groups);
  }

  renderRow(action, family) {
    const bindings = this.store.forAction(action.id);
    const chips = bindings.map((b) => {
      const invert = b.scale === -1 && b.source !== "kb" ? `<span class="invert">↺</span>` : "";
      return `
        <span class="binding-chip" data-binding-id="${b.id}" title="点击替换此绑定">
          <span class="src">${bindingSourceLabel(b.source)}</span>
          ${esc(bindingLabel(b, family))}${invert}
          <button class="x" data-remove="${b.id}" title="移除">×</button>
        </span>
      `;
    }).join("");
    return `
      <div class="action-row" data-action="${action.id}" tabindex="0">
        <div class="action-id">${shortTag(action)}</div>
        <div class="action-copy"><b>${esc(action.label)}</b><span>${esc(action.en)} · ${action.type.toUpperCase()}</span></div>
        <div class="binding-list">${chips || '<span class="binding-chip" style="border-style:dashed;color:var(--dim)">未绑定</span>'}<button class="binding-add" data-action="${action.id}" title="添加绑定">+</button></div>
        <button class="action-reset" data-action-reset="${action.id}" title="恢复该动作默认绑定"><svg><use href="#i-reset"/></svg></button>
      </div>
    `;
  }

  currentFocusAction() {
    return document.querySelector(".action-row.is-focus")?.dataset.action || null;
  }

  focusRow(index, scroll = true) {
    const rows = Array.from(document.querySelectorAll(".action-row"));
    if (!rows.length) return;
    this.focusIndex = clamp(index, 0, rows.length - 1);
    rows.forEach((r, i) => r.classList.toggle("is-focus", i === this.focusIndex));
    if (scroll) rows[this.focusIndex].scrollIntoView({ block: "nearest" });
  }

  focusRowByAction(action, scroll = true) {
    const rows = Array.from(document.querySelectorAll(".action-row"));
    const index = rows.findIndex((r) => r.dataset.action === action);
    if (index >= 0) this.focusRow(index, scroll);
  }

  moveFocus(delta) {
    const rows = Array.from(document.querySelectorAll(".action-row"));
    if (!rows.length) return;
    this.focusRow((this.focusIndex + delta + rows.length) % rows.length);
    this.onCue("tick");
  }

  onKeyDown(e) {
    if (!this.isOpen) return;
    if (this.conflictModal.hidden === false) {
      if (e.code === "Escape") {
        e.preventDefault();
        this.confirmCallback = null;
        this.conflictModal.hidden = true;
      }
      return;
    }
    if (this.input.capture) return;
    if (e.target === this.searchEl) {
      if (e.code === "Escape") {
        this.searchEl.blur();
        e.preventDefault();
      }
      return;
    }
    if (e.code === "ArrowDown") {
      e.preventDefault();
      this.moveFocus(1);
    } else if (e.code === "ArrowUp") {
      e.preventDefault();
      this.moveFocus(-1);
    } else if (e.code === "Enter") {
      e.preventDefault();
      const action = this.currentFocusAction();
      if (action) this.startCapture(action);
    } else if (e.code === "Escape") {
      e.preventDefault();
      this.close();
    } else if (e.code === "ArrowLeft" || e.code === "ArrowRight") {
      const tabs = Array.from(this.filterEl.querySelectorAll("button"));
      const idx = tabs.findIndex((b) => b.classList.contains("is-active"));
      const next = clamp(idx + (e.code === "ArrowRight" ? 1 : -1), 0, tabs.length - 1);
      tabs[next]?.click();
    }
  }

  handleGamepad() {
    if (!this.isOpen) return;
    const pad = this.input.primaryPad;
    if (!pad) {
      this.prevPadButtons = [];
      return;
    }
    if (!this.conflictModal.hidden || this.input.capture) {
      this.prevPadButtons = pad.buttons.map((b) => b.pressed);
      return;
    }
    const pressed = (i) => Boolean(pad.buttons[i]?.pressed);
    const edge = (i) => pressed(i) && !this.prevPadButtons[i];
    if (edge(12)) this.moveFocus(-1);
    if (edge(13)) this.moveFocus(1);
    if (edge(14) || edge(15)) {
      const tabs = Array.from(this.filterEl.querySelectorAll("button"));
      const idx = tabs.findIndex((b) => b.classList.contains("is-active"));
      const next = clamp(idx + (edge(15) ? 1 : -1), 0, tabs.length - 1);
      tabs[next]?.click();
    }
    if (edge(0)) {
      const action = this.currentFocusAction();
      if (action) this.startCapture(action);
    }
    if (edge(1)) this.close();
    this.prevPadButtons = pad.buttons.map((b) => b.pressed);
  }

  startCapture(actionId, replaceId = null) {
    const action = ACTION_BY_ID[actionId];
    if (!action) return;
    this.capture = { action: actionId, replaceId };
    this.captureStartedAt = performance.now();
    this.captureTitle.textContent = `${action.tag} / ${action.label}`;
    this.captureHint.textContent = replaceId
      ? "按下新的输入以替换这条绑定；键、摇杆、扳机、鼠标按键/滚轮都可以。"
      : "按下任意键、扳机，或推动摇杆；鼠标轴请点下方按钮。";
    this.captureLayer.hidden = false;
    this.captureLive.querySelector("span").textContent = "LISTENING / 等待输入";
    this.captureWave.classList.remove("is-live");
    this.captureProgress.style.width = "0%";
    this.onCue("capture");
    this.input.startCapture(
      (descriptor) => this.onCaptured(descriptor),
      () => this.cancelCapture(),
    );
  }

  cancelCapture() {
    if (this.input.capture) this.input.cancelCapture();
    this.capture = null;
    this.captureLayer.hidden = true;
    this.onCue("tick");
  }

  onCaptured(descriptor) {
    const actionId = this.capture?.action;
    const replaceId = this.capture?.replaceId;
    this.captureLayer.hidden = true;
    this.capture = null;
    if (!actionId) return;

    const action = ACTION_BY_ID[actionId];
    const conflict = this.store.findInput(descriptor.source, descriptor.input, replaceId);
    if (conflict && conflict.action === actionId) {
      this.toast("这个输入已经绑定到该动作", "warn");
      return;
    }

    this.pending = { actionId, replaceId, descriptor };
    const line = `${bindingLabel({ ...descriptor, action: actionId }, this.input.padFamily)} → ${action.tag} / ${action.label}`
      + (conflict ? `（原：${ACTION_BY_ID[conflict.action]?.label || conflict.action}）` : "");

    if (action.safety || conflict) {
      this.showConfirm({
        heading: action.safety ? "安全动作重映射" : "输入冲突",
        line,
        body: action.safety
          ? "安全动作可改键，但真实机械臂仍需后端安全校验。确认将这个输入交给该安全动作？"
          : "继续会解除旧绑定，并把此输入交给新动作。是否替换？",
        confirmText: "确认绑定",
        onConfirm: () => this.applyPending(),
      });
      return;
    }
    this.applyPending();
  }

  applyPending() {
    const pending = this.pending;
    this.pending = null;
    if (!pending) return;
    const { actionId, replaceId, descriptor } = pending;
    if (replaceId) this.store.removeBinding(replaceId);
    const existing = this.store.findInput(descriptor.source, descriptor.input);
    if (existing) this.store.removeBinding(existing.id);
    const result = this.store.addBinding(actionId, descriptor.source, descriptor.input, {
      kind: descriptor.kind,
      scale: descriptor.scale,
      replace: false,
    });
    if (!result.ok) {
      this.toast("绑定失败：输入仍被占用", "bad");
      return;
    }
    const action = ACTION_BY_ID[actionId];
    this.toast(`已绑定 ${bindingLabel(result.binding, this.input.padFamily)} → ${action.tag} / ${action.label}`, "good");
    this.onCue("confirm");
    this.input.pulse(30, 0.25, 0.15);
    this.flashAutosave();
    this.render({ preserveFocus: true });
  }

  showConfirm({ heading, line, body, confirmText, onConfirm }) {
    this.conflictHeading.textContent = heading;
    this.conflictLine.textContent = line;
    this.conflictBody.textContent = body;
    this.confirmBtn.textContent = confirmText;
    this.confirmCallback = onConfirm;
    this.conflictModal.hidden = false;
    this.onCue("warn");
  }

  autoPlan() {
    const family = this.input.padFamily;
    const plan = planDefaultBindings(family);
    const profile = `${familyName(family)} / AUTO PLAN`;
    this.store.replaceAll(plan.bindings, profile);
    this.store.setFamily(family, profile);
    this.toast(`自动规划完成：${plan.bindings.length} 项绑定 · ${familyName(family)}`, "good");
    this.onEvent("mapping", "自动规划已应用", "good");
    this.onCue("confirm");
    this.flashAutosave();
    this.render({ preserveFocus: true });
  }

  scan() {
    this.onEvent("mapping", "请求预读取控制器", "info");
    if (!this.input.padConnected) {
      this.toast("未检测到手柄。键盘、鼠标和虚拟摇杆已就绪，可直接捕获。", "warn");
      return;
    }
    this.onCue("scan");
    document.dispatchEvent(new CustomEvent("vector7:scan-requested"));
  }

  confirmReset() {
    this.showConfirm({
      heading: "恢复默认映射",
      line: "ALL ACTIONS → AUTO PLAN",
      body: "这会覆盖当前所有自定义绑定，并重新生成一套安全优先的默认方案。",
      confirmText: "恢复默认",
      onConfirm: () => {
        this.store.resetAll();
        this.store.setFamily(this.input.padFamily);
        this.toast("已恢复默认映射", "good");
        this.onCue("confirm");
        this.render({ preserveFocus: true });
      },
    });
  }

  exportJSON() {
    const blob = new Blob([this.store.exportJSON()], { type: "application/json" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `vector7-mapping-${new Date().toISOString().slice(0, 10)}.json`;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 2000);
    this.toast("映射配置已导出", "good");
    this.onCue("confirm");
  }

  importJSON() {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = "application/json,.json";
    input.addEventListener("change", async () => {
      const file = input.files?.[0];
      if (!file) return;
      const text = await file.text();
      const result = this.store.importJSON(text);
      if (result.ok) {
        this.toast(`导入成功：${result.count} 项绑定`, "good");
        this.onCue("confirm");
        this.render({ preserveFocus: true });
      } else {
        this.toast(`导入失败：${result.reason}`, "bad");
      }
    });
    document.body.appendChild(input);
    input.click();
    input.remove();
  }

  flashAutosave() {
    this.autosaveEl.classList.add("is-live");
    this.autosaveEl.textContent = "● 已保存";
    clearTimeout(this.autosaveTimer);
    this.autosaveTimer = setTimeout(() => {
      this.autosaveEl.classList.remove("is-live");
      this.autosaveEl.textContent = "● 自动保存";
    }, 900);
  }

  updateMonitorDevice() {
    const d = this.input.deviceSummary();
    const name = d.pad.connected ? `${familyName(d.pad.family)} · ${d.pad.name.slice(0, 34)}` : "等待输入设备";
    this.monitorDevice.querySelector("b").textContent = name;
    this.monitorDevice.querySelector("em").textContent = d.pad.connected
      ? `${d.pad.buttons} 键 · ${d.pad.axes} 轴 · 实时`
      : "键盘 / 鼠标 / 虚拟摇杆已就绪";
    this.monitorDevice.querySelector(".signal-dot").style.background = d.pad.connected ? "var(--lime)" : "var(--amber)";
  }

  pushEvent(event) {
    this.logs.unshift(event);
    if (this.logs.length > 24) this.logs.pop();
    this.eventTimes.push(event.at || performance.now());
    this.eventTimes = this.eventTimes.filter((t) => performance.now() - t < 1000);
    if (this.isOpen) this.renderLogs();
  }

  renderLogs() {
    if (!this.monitorLog) return;
    this.monitorLog.innerHTML = this.logs.slice(0, 7).map((ev) => `
      <div class="${ev.level === "bad" ? "is-bad" : ""}">
        <b>${new Date().toLocaleTimeString("zh-CN", { hour12: false }).slice(0, 8)}</b>
        <span>${esc(ev.label)}</span>
      </div>
    `).join("");
    if (this.monitorRate) this.monitorRate.textContent = `${this.eventTimes.length} Hz`;
  }

  update(dt) {
    if (!this.isOpen) return;
    this.handleGamepad();
    const axes = this.input.rawAxes();
    axes.forEach((axis, i) => {
      const row = this.axesRows[i];
      if (!row) return;
      const v = clamp(axis.value, -1, 1);
      row.fill.style.left = v >= 0 ? "50%" : `${50 + v * 50}%`;
      row.fill.style.width = `${Math.abs(v) * 50}%`;
      row.fill.style.background = v >= 0 ? "var(--cyan)" : "var(--amber)";
      row.value.textContent = `${v >= 0 ? "+" : ""}${v.toFixed(2)}`;
    });
    const pad = this.input.primaryPad;
    this.pips.forEach((pip, i) => {
      const value = i === 6 ? pad?.buttons[6]?.value || 0 : i === 7 ? pad?.buttons[7]?.value || 0 : pad?.buttons[i]?.value || 0;
      pip.classList.toggle("is-on", value > 0.2);
      pip.textContent = padButtonLabel(i, this.input.padFamily).slice(0, 4);
    });

    if (this.captureLayer.hidden === false) {
      const level = Math.max(...axes.map((a) => Math.abs(a.value)), 0);
      this.captureWave.classList.toggle("is-live", level > 0.08);
      this.captureWave.querySelectorAll("i").forEach((bar, i) => {
        const a = axes[i] || { value: 0 };
        const h = 2 + Math.abs(a.value) * 36 * (0.65 + 0.35 * Math.sin(performance.now() / 120 + i));
        bar.style.height = `${h}px`;
      });
      this.captureProgress.style.width = `${Math.round(level * 100)}%`;
      if (this.input.lastEvent) {
        const fresh = this.input.lastEvent.at > (this.captureStartedAt || 0);
        this.captureLive.querySelector("span").textContent = fresh
          ? `DETECTED / ${this.input.lastEvent.label}`
          : "LISTENING / 等待输入";
      }
    }
    if (Math.random() < 0.04) this.renderLogs();
  }
}
