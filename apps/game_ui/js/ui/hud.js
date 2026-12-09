import { ACTIONS, ACTION_GROUPS, JOINT_LIMITS, SPEED_GEARS } from "../data/actions.js";
import { bindingLabel, familyName, glyphForAction } from "../input/glyphs.js";

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

function timeNow() {
  return new Date().toLocaleTimeString("zh-CN", { hour12: false });
}

export class HUD {
  constructor(options) {
    this.input = options.input;
    this.store = options.store;
    this.arm = options.arm;
    this.sound = options.sound;
    this.onResetEstop = options.onResetEstop || (() => {});
    this.onPlayCue = options.onPlayCue || (() => {});
    this.mission = { index: 0, total: 0, complete: false };
    this.linkState = null;
    this.events = [];
    this.lastUpdate = 0;
    this.jointRows = [];
    this.toastTimers = new Set();
    this.estopHold = null;

    this.el = {
      jointList: document.getElementById("joint-list"),
      deviceMiniList: document.getElementById("device-mini-list"),
      scopeBars: document.getElementById("scope-bars"),
      lastInputLabel: document.getElementById("last-input-label"),
      pose: {
        x: document.getElementById("pose-x"),
        y: document.getElementById("pose-y"),
        z: document.getElementById("pose-z"),
        rx: document.getElementById("pose-rx"),
        ry: document.getElementById("pose-ry"),
        rz: document.getElementById("pose-rz"),
      },
      tcpError: document.getElementById("tcp-error"),
      tcpErrorFill: document.getElementById("tcp-error-fill"),
      gripValue: document.getElementById("grip-value"),
      gripTag: document.getElementById("grip-tag"),
      gripFill: document.getElementById("grip-fill"),
      gripIcon: document.getElementById("grip-icon"),
      gripForce: document.getElementById("grip-force"),
      gripMode: document.getElementById("grip-mode"),
      trackErr: document.getElementById("track-err"),
      armStateTag: document.getElementById("arm-state-tag"),
      limitGuard: document.getElementById("limit-guard"),
      gearRow: document.getElementById("gear-row"),
      speedValue: document.getElementById("speed-value"),
      deadmanState: document.getElementById("deadman-state"),
      armedBy: document.getElementById("armed-by"),
      hintBar: document.getElementById("hint-bar"),
      eventList: document.getElementById("event-list"),
      missionTitle: document.getElementById("mission-title"),
      missionDesc: document.getElementById("mission-desc"),
      missionTag: document.getElementById("mission-tag"),
      missionFill: document.getElementById("mission-fill"),
      missionStep: document.getElementById("mission-step"),
      missionPct: document.getElementById("mission-pct"),
      linkChip: document.getElementById("link-chip"),
      linkLabel: document.getElementById("link-label"),
      healthLink: document.getElementById("health-link"),
      healthLoop: document.getElementById("health-loop"),
      healthBus: document.getElementById("health-bus"),
      healthTemp: document.getElementById("health-temp"),
      clock: document.getElementById("clock"),
      toastStack: document.getElementById("toast-stack"),
      helpModal: document.getElementById("help-modal"),
      helpGrid: document.getElementById("help-grid"),
      estopModal: document.getElementById("estop-modal"),
      estopHold: document.getElementById("estop-hold"),
      estopHoldFill: document.getElementById("estop-hold-fill"),
    };

    this.buildJoints();
    this.buildDeviceMini();
    this.buildScope();
    this.buildHints();
    this.bind();
    this.renderEvents();
    this.setTutorialProgress(0, 0, false);
    this.tickClock();
    setInterval(() => this.tickClock(), 1000);
    this.store.subscribe(() => {
      this.buildHints();
      this.refreshHelp();
      this.updateArmedBy();
    });
  }

  buildJoints() {
    this.el.jointList.innerHTML = "";
    this.jointRows = JOINT_LIMITS.map((limit, i) => {
      const row = document.createElement("div");
      row.className = "joint-row";
      row.dataset.joint = String(i + 1);
      row.innerHTML = `
        <span class="joint-name">J${i + 1}</span>
        <div class="joint-track">
          <i class="joint-zero"></i>
          <i class="joint-fill"></i>
          <i class="joint-target"></i>
        </div>
        <b class="joint-val">0.0°</b>
      `;
      this.el.jointList.appendChild(row);
      return {
        row,
        fill: row.querySelector(".joint-fill"),
        target: row.querySelector(".joint-target"),
        value: row.querySelector(".joint-val"),
        limit,
        range: Math.max(Math.abs(limit[0]), Math.abs(limit[1])),
      };
    });
  }

  buildDeviceMini() {
    const defs = [
      ["pad", "i-gamepad", "PAD"],
      ["kb", "i-keyboard", "KEYBOARD"],
      ["mouse", "i-mouse", "MOUSE"],
      ["vstick", "i-stick", "VSTICK"],
    ];
    this.el.deviceMiniList.innerHTML = defs.map(([id, icon, label]) => `
      <div class="device-mini" data-device="${id}">
        <svg><use href="#${icon}"/></svg>
        <b>${label}</b>
        <span>READY</span>
        <div class="dev-bar"><i></i></div>
      </div>
    `).join("");
    this.deviceMini = Object.fromEntries(defs.map(([id]) => [id, this.el.deviceMiniList.querySelector(`[data-device="${id}"]`)]));
  }

  buildScope() {
    if (!this.el.scopeBars) return;
    this.el.scopeBars.innerHTML = Array.from({ length: 26 }, () => "<i></i>").join("");
    this.scopeBars = Array.from(this.el.scopeBars.children);
  }

  buildHints() {
    if (this.linkState?.bridge === "nero-direct") {
      this.el.hintBar.innerHTML = [
        ["锁存", "方键"], ["软停", "L3"], ["归位", "Home"], ["调速", "+ / −"],
      ].map(([label, key]) => `<div class="hint"><span>${label}</span><kbd>${key}</kbd></div>`).join("");
      this.el.armedBy.textContent = "Home 左侧方键";
      return;
    }
    const defs = [
      ["deadman", "安全杆"],
      ["precision", "精度"],
      ["gripper", "夹爪"],
      ["softstop", "软停"],
      ["estop", "急停"],
      ["open-mapping", "映射"],
      ["open-tutorial", "训练"],
      ["mouse-mode", "鼠标接管"],
    ];
    const family = this.input.padFamily;
    this.el.hintBar.innerHTML = defs.map(([actionId, label]) => {
      const bindings = this.store.forAction(actionId);
      const binding = bindings.find((b) => b.source === "pad") || bindings.find((b) => b.source === "kb") || bindings[0];
      if (!binding) return "";
      return `
        <div class="hint" data-hint-action="${actionId}">
          <span class="hint-glyph">${glyphForAction(actionId)}</span>
          <span>${label}</span>
          <kbd>${bindingLabel(binding, family, { short: true })}</kbd>
        </div>
      `;
    }).join("");
    this.updateArmedBy();
  }

  updateArmedBy() {
    const binding = this.store.forAction("deadman")[0];
    this.el.armedBy.textContent = binding ? bindingLabel(binding, this.input.padFamily) : "未绑定";
  }

  bind() {
    document.getElementById("btn-help")?.addEventListener("click", () => this.showHelp());
    document.getElementById("help-close")?.addEventListener("click", () => this.hideHelp());
    this.el.helpModal?.addEventListener("click", (e) => {
      if (e.target === this.el.helpModal) this.hideHelp();
    });
    this.el.gearRow?.addEventListener("click", (e) => {
      const btn = e.target.closest("[data-gear]");
      if (!btn) return;
      this.arm.setGear(Number(btn.dataset.gear) - 1);
      this.onPlayCue("tick");
      this.updateGear();
    });
    document.getElementById("btn-vc-toggle")?.addEventListener("click", () => this.onPlayCue("toggle-vc"));
    document.getElementById("btn-estop")?.addEventListener("click", () => this.onPlayCue("estop-request"));
    this.el.estopHold?.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      this.el.estopHold.setPointerCapture(e.pointerId);
      this.startEstopReset();
    });
    const endEstop = () => this.cancelEstopReset();
    this.el.estopHold?.addEventListener("pointerup", endEstop);
    this.el.estopHold?.addEventListener("pointercancel", endEstop);
    this.el.estopHold?.addEventListener("lostpointercapture", endEstop);
  }

  showHelp() {
    this.refreshHelp();
    this.el.helpModal.hidden = false;
    this.onPlayCue("open");
  }

  hideHelp() {
    this.el.helpModal.hidden = true;
  }

  refreshHelp() {
    if (!this.el.helpGrid) return;
    const family = this.input.padFamily;
    const blocks = ACTION_GROUPS.map((group) => {
      const rows = ACTIONS.filter((a) => a.group === group.id).map((action) => {
        const bindings = this.store.forAction(action.id).slice(0, 3);
        const keys = bindings.map((b) => `<kbd>${bindingLabel(b, family, { short: true })}</kbd>`).join(" ");
        return `<div class="help-item"><b>${action.label}</b><span>${keys}</span></div>`;
      }).join("");
      return `<div class="help-group"><div class="side-title"><span>${group.id === "joint" ? "J" : group.id === "safety" ? "S" : group.id === "tool" ? "T" : "C"}</span>${group.label} / ${group.en}</div>${rows}</div>`;
    }).join("");
    this.el.helpGrid.innerHTML = `${blocks}<div class="help-note">安全杆必须持续按住；松开后目标不再推进。急停为长按动作，软件锁不替代现场物理急停。映射可在「映射」页任意修改。</div>`;
  }

  toast(message, level = "info", duration = 3400) {
    const el = document.createElement("div");
    el.className = `toast ${level === "good" ? "is-good" : level === "bad" ? "is-bad" : ""}`;
    el.innerHTML = message;
    this.el.toastStack.appendChild(el);
    while (this.el.toastStack.children.length > 3) {
      this.el.toastStack.firstElementChild?.remove();
    }
    const timer = setTimeout(() => {
      el.style.opacity = "0";
      el.style.transform = "translateX(12px)";
      el.style.transition = "180ms ease";
      setTimeout(() => el.remove(), 200);
      this.toastTimers.delete(timer);
    }, duration);
    this.toastTimers.add(timer);
  }

  pushEvent(text, level = "info") {
    this.events.unshift({ text, level, time: timeNow() });
    if (this.events.length > 7) this.events.pop();
    this.renderEvents();
  }

  renderEvents() {
    this.el.eventList.innerHTML = this.events.map((e) => `
      <li class="${e.level === "bad" ? "is-bad" : e.level === "hot" ? "is-hot" : ""}">
        <b>${e.time.slice(0, 5)}</b><span>${e.text}</span>
      </li>
    `).join("");
  }

  setLinkState(state) {
    const previousBridge = this.linkState?.bridge;
    this.linkState = state;
    const chip = this.el.linkChip;
    if (!chip) return;
    const direct = state?.bridge === "nero-direct";
    if (direct && previousBridge !== state.bridge) this.buildHints();
    chip.classList.toggle("is-clickable", Boolean(state) && !direct);
    chip.title = state
      ? `真实 NERO CAN · ${state.armStatus || "?"} · ${state.status || ""}${direct ? "" : " · 点击请求使能"}`
      : "SIM 模式";
  }

  setTutorialProgress(index, total, complete = false) {
    this.mission.index = index;
    this.mission.total = total;
    this.mission.complete = complete || (total > 0 && index >= total);
    const pct = total ? Math.round((index / total) * 100) : 0;
    if (this.mission.complete) {
      this.el.missionTag.textContent = "已校准";
      this.el.missionTag.className = "tag tag-lime";
      this.el.missionTitle.textContent = "自由操控";
      this.el.missionDesc.textContent = "输入链路已确认。按住安全杆，开始推进关节目标。";
      this.el.missionStep.textContent = "ALL INPUTS VERIFIED";
      this.el.missionFill.style.width = "100%";
      this.el.missionPct.textContent = "100%";
    } else {
      this.el.missionTag.textContent = total ? "校准中" : "待校准";
      this.el.missionTag.className = "tag tag-amber";
      this.el.missionTitle.textContent = "控制链路校准";
      this.el.missionDesc.textContent = "连接手柄后自动读取按键布局，按引导完成一次全设备训练。";
      this.el.missionStep.textContent = total ? `STEP ${index} / ${total}` : "等待操作员";
      this.el.missionFill.style.width = `${pct}%`;
      this.el.missionPct.textContent = `${pct}%`;
    }
  }

  updateGear() {
    const gear = this.arm.gear;
    this.el.gearRow.querySelectorAll("button").forEach((b, i) => b.classList.toggle("is-active", i === gear));
    this.el.speedValue.textContent = `${Math.round(SPEED_GEARS[gear] * 100)}%`;
  }

  tickClock() {
    if (this.el.clock) this.el.clock.textContent = timeNow();
  }

  update() {
    const now = performance.now();
    if (now - this.lastUpdate < 70) return;
    this.lastUpdate = now;
    const t = this.arm.telemetry();

    this.jointRows.forEach((jr, i) => {
      const value = t.joints[i];
      const target = t.targets[i];
      const pct = clamp(Math.abs(value) / jr.range, 0, 1) * 50;
      jr.fill.style.width = `${pct}%`;
      jr.fill.style.left = value >= 0 ? "50%" : `${50 - pct}%`;
      const targetPct = 50 + clamp(target / jr.range, -0.5, 0.5) * 100;
      jr.target.style.left = `${clamp(targetPct, 0, 100)}%`;
      jr.value.textContent = `${value >= 0 ? "" : ""}${value.toFixed(1)}°`;
      const moving = Math.abs(t.velocities[i]) > 2.2;
      jr.row.classList.toggle("is-moving", moving);
      jr.row.classList.toggle("is-hot", moving);
      jr.row.classList.toggle("is-locked", Boolean(t.j7Locked) && i === 6);
    });

    this.el.pose.x.textContent = Math.round(t.pose.x);
    this.el.pose.y.textContent = Math.round(t.pose.y);
    this.el.pose.z.textContent = Math.round(t.pose.z);
    this.el.pose.rx.textContent = t.pose.rx.toFixed(1);
    this.el.pose.ry.textContent = t.pose.ry.toFixed(1);
    this.el.pose.rz.textContent = t.pose.rz.toFixed(1);
    this.el.tcpError.textContent = `${t.tcpError.toFixed(1)} mm`;
    this.el.tcpErrorFill.style.width = `${clamp(t.tcpError / 8, 0, 1) * 100}%`;
    this.el.trackErr.textContent = `${t.maxError.toFixed(1)}°`;

    const gripMm = t.gripper * 70;
    this.el.gripValue.textContent = `${gripMm.toFixed(1)} mm`;
    this.el.gripFill.style.height = `${t.gripper * 100}%`;
    this.el.gripIcon.style.setProperty("--grip", gripMm);
    this.el.gripTag.textContent = t.gripper > 0.82 ? "OPEN" : t.gripper < 0.18 ? "CLOSED" : "MOVING";
    this.el.gripTag.className = `tag ${t.gripper > 0.82 ? "tag-cyan" : t.gripper < 0.18 ? "tag-amber" : ""}`;
    this.el.gripForce.textContent = `${(0.2 + (1 - t.gripper) * 0.8).toFixed(1)} N`;

    if (this.linkState && this.linkState.gripperAvailable === false) {
      this.el.gripTag.textContent = "N/A";
      this.el.gripTag.className = "tag tag-red";
      this.el.gripValue.textContent = "NO GRIPPER";
      this.el.gripFill.style.height = "0%";
      this.el.gripForce.textContent = "--";
      this.el.gripMode.textContent = "CAN 6-DOF";
    }

    const stateMap = {
      READY: ["READY", "tag-cyan"],
      SAFE: ["SAFE", "tag"],
      LIVE: ["LIVE", "tag-lime"],
      AUTO: ["AUTO", "tag-amber"],
      STOP: ["STOP", "tag-amber"],
      "E-STOP": ["LOCKED", "tag-red"],
    };
    const [stateText, stateClass] = stateMap[t.state] || ["SIM", "tag"];
    this.el.armStateTag.textContent = stateText;
    this.el.armStateTag.className = `tag ${stateClass}`;
    this.el.armStateTag.style.color = t.estop ? "var(--red)" : "";
    this.el.limitGuard.textContent = "ONLINE";

    const direct = this.linkState?.bridge === "nero-direct";
    const dead = direct ? Boolean(this.linkState.armed) : this.input.isPressed("deadman");
    this.el.deadmanState.classList.toggle("is-live", dead);
    this.el.deadmanState.querySelector("b").textContent = direct
      ? (dead ? "ARMED" : "DISARM") : (dead ? "LIVE" : "SAFE");
    if (direct) {
      document.getElementById("motion-gate-label").textContent = "手柄锁存";
      this.el.armedBy.textContent = "Home 左侧方键";
    }
    this.updateGear();
    if (!direct && this.linkState && Number.isFinite(Number(this.linkState.speed))) {
      this.el.speedValue.textContent = `${Math.round(this.arm.speedScale * 100)}% · CAP ${Math.round(Number(this.linkState.speed))}%`;
    }

    this.el.hintBar.querySelectorAll("[data-hint-action]").forEach((el) => {
      el.classList.toggle("is-active", this.input.isPressed(el.dataset.hintAction));
    });

    this.el.linkChip.classList.toggle("is-warn", t.estop);
    this.el.linkChip.classList.toggle("is-down", false);
    this.el.linkLabel.textContent = t.estop ? "LINK LOCKED" : "SIM LINK";

    this.updateInputMatrix();
    const seconds = performance.now() / 1000;
    this.el.healthLink.textContent = `${(11 + Math.sin(seconds * 0.7) * 2.5).toFixed(0)} ms`;
    this.el.healthLoop.textContent = "60 Hz";
    this.el.healthBus.textContent = "23.9 V";
    this.el.healthTemp.textContent = `${(38 + Math.sin(seconds * 0.21) * 1.4).toFixed(0)} °C`;

    if (this.linkState) {
      const s = this.linkState;
      const connected = Boolean(s.connected);
      const enabled = Boolean(s.enabled);
      const faults = Array.isArray(s.faults) ? s.faults : [];
      const status = String(s.status || "");
      const statusLabel = direct ? (s.estop ? "E-STOP" : !connected ? "DOWN" : s.armed ? "ARMED" : "DISARM")
        : s.estop ? "E-STOP"
        : !connected ? "DOWN"
          : !enabled ? "DISABLED"
            : status.startsWith("LIVE") ? "LIVE" : "ENABLED";
      this.el.linkLabel.textContent = !connected ? "NERO CAN · DOWN"
        : direct ? "NERO CAN · 直控" : enabled ? "NERO CAN · EN" : "NERO CAN · DIS";
      this.el.linkChip.classList.toggle("is-down", !connected);
      this.el.linkChip.classList.toggle("is-warn", !connected || !enabled || faults.length > 0 || Boolean(s.estop));
      this.el.armStateTag.textContent = statusLabel;
      this.el.armStateTag.className = `tag ${s.estop || !connected ? "tag-red" : enabled ? "tag-lime" : "tag-amber"}`;
      this.el.armStateTag.style.color = "";
      this.el.limitGuard.textContent = s.j7Hold ? "J7 HOLD" : "ONLINE";
      this.el.healthLink.textContent = "CAN 1M";
      this.el.healthLoop.textContent = "20 Hz";
      this.el.healthBus.textContent = direct ? "--" : "24.0 V";
      this.el.healthTemp.textContent = "--";
    }
    if (this.scopeBars?.length) {
      const pad = this.input.primaryPad;
      const values = [
        pad?.axes[0] || 0, pad?.axes[1] || 0, pad?.axes[2] || 0, pad?.axes[3] || 0,
        pad?.buttons[6]?.value || 0, pad?.buttons[7]?.value || 0,
        this.input.vsticks.lx, this.input.vsticks.ly, this.input.vsticks.rx, this.input.vsticks.ry,
        this.input.vsticks.lt, this.input.vsticks.rt, this.input.vsticks.lb, this.input.vsticks.rb,
        this.input.value("j1"), this.input.value("j2"), this.input.value("j3"), this.input.value("j4"),
        this.input.value("j5"), this.input.value("j6"), this.input.value("j7"),
        Math.min(1, this.input.keys.size / 2), this.input.mouse.buttons.size,
      ];
      const t = performance.now() / 90;
      this.scopeBars.forEach((bar, i) => {
        const v = Math.abs(values[i % values.length] || 0);
        const wave = (Math.sin(t + i * 0.55) * 0.5 + 0.5) * 0.25;
        const h = 2 + (v * 0.75 + wave) * 38;
        bar.style.height = `${h}px`;
        bar.classList.toggle("is-hot", v > 0.25);
      });
      const last = this.input.lastEvent;
      const fresh = last && performance.now() - last.at < 2600;
      this.el.lastInputLabel.textContent = fresh ? last.label : "STANDBY";
    }
  }

  updateInputMatrix() {
    if (!this.deviceMini) return;
    const d = this.input.deviceSummary();
    const pad = this.input.primaryPad;
    const set = (id, on, status, level) => {
      const el = this.deviceMini[id];
      if (!el) return;
      el.classList.toggle("is-on", on);
      el.querySelector("span").textContent = status;
      el.querySelector(".dev-bar i").style.width = `${Math.round(clamp(level, 0, 1) * 100)}%`;
    };
    const padLevel = pad ? Math.max(
      Math.abs(pad.axes[0] || 0),
      Math.abs(pad.axes[1] || 0),
      Math.abs(pad.axes[2] || 0),
      Math.abs(pad.axes[3] || 0),
      pad.buttons[6]?.value || 0,
      pad.buttons[7]?.value || 0,
    ) : 0;
    set("pad", d.pad.connected, d.pad.connected ? `${familyName(d.pad.family)} · ${d.pad.axes} AXIS` : "NO PAD", padLevel);
    const keyCount = this.input.keys.size;
    set("kb", true, keyCount ? `${keyCount} KEY` : "READY", clamp(keyCount / 3, 0, 1));
    const mouseLevel = this.input.mouse.buttons.size || Math.min(1, (Math.abs(this.input.mouse.dx) + Math.abs(this.input.mouse.dy)) / 60);
    set("mouse", true, this.input.mouse.buttons.size ? "BUTTON" : "READY", mouseLevel);
    const vs = this.input.vsticks;
    const vsLevel = Math.max(
      Math.abs(vs.lx), Math.abs(vs.ly), Math.abs(vs.rx), Math.abs(vs.ry),
      vs.lt, vs.rt, vs.lb, vs.rb,
    );
    set("vstick", true, vsLevel > 0.1 ? "ACTIVE" : "READY", vsLevel);
  }

  showEstop() {
    this.el.estopModal.hidden = false;
  }

  hideEstop() {
    this.el.estopModal.hidden = true;
    this.cancelEstopReset();
  }

  startEstopReset() {
    this.cancelEstopReset();
    const start = performance.now();
    const duration = 1500;
    const tick = () => {
      const p = clamp((performance.now() - start) / duration, 0, 1);
      this.el.estopHoldFill.style.width = `${p * 100}%`;
      if (p >= 1) {
        this.estopHold = null;
        this.onResetEstop();
        return;
      }
      this.estopHold = requestAnimationFrame(tick);
    };
    this.estopHold = requestAnimationFrame(tick);
  }

  cancelEstopReset() {
    if (this.estopHold) cancelAnimationFrame(this.estopHold);
    this.estopHold = null;
    if (this.el?.estopHoldFill) this.el.estopHoldFill.style.width = "0%";
  }
}
