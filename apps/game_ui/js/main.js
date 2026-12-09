import { TUTORIAL_KEY } from "./data/tutorial.js";
import { MappingStore } from "./mapping/store.js";
import { InputHub } from "./input/input-hub.js";
import { preReadProfile } from "./input/auto-planner.js";
import { familyName } from "./input/glyphs.js";
import { ArmModel } from "./arm/model.js";
import { ArmRenderer } from "./arm/renderer.js";
import { ArmLink } from "./arm/link.js";
import { VirtualPad } from "./ui/virtual-pad.js";
import { DeviceRigs } from "./ui/device-rigs.js";
import { HUD } from "./ui/hud.js";
import { MappingScreen } from "./ui/mapping-screen.js";
import { TutorialController } from "./ui/tutorial.js";
import { SoundEngine } from "./ui/sound.js";

const $ = (sel) => document.querySelector(sel);

const store = new MappingStore();
const sound = new SoundEngine();
const input = new InputHub(store);
const arm = new ArmModel({ onEvent: onArmEvent });
const canvas = $("#world");
const renderer = new ArmRenderer(canvas, arm);
const deviceRigs = new DeviceRigs();

let screen = "play";
let hud;
let mapping;
let tutorial;
let vcTutorial;
let vcMini;
let prereadPad = null;
let vcVisible = true;
let mouseMode = false;
let estopHoldFired = false;
let prereadTimer = null;
let prereadAnim = null;
let drag = null;
let welcomeDismissed = Boolean(localStorage.getItem(TUTORIAL_KEY));
let pendingPreread = null;
let link = null;
let linkActive = false;
let directControl = false;
let linkState = null;
let lastIntentAt = 0;
let linkEnabledNotified = false;
let linkDisabledNotified = false;
let linkFaultNotified = "";
let linkDownNotified = false;
let linkEstopNotified = false;
let linkFirstState = true;
let lastArmStatus = "";

$("#vc-mini").classList.add("is-visible");
$("#btn-vc-toggle")?.classList.add("is-on");

const virtualHandlers = {
  onVirtualStick: (side, x, y) => input.setVirtualStick(side, x, y),
  onVirtualTrigger: (name, value) => input.setVirtualTrigger(name, value),
};

vcTutorial = new VirtualPad($("#vc-tutorial"), {
  family: store.family,
  interactive: true,
  ...virtualHandlers,
});
vcMini = new VirtualPad($("#vc-mini"), {
  family: store.family,
  compact: true,
  interactive: true,
  ...virtualHandlers,
});

hud = new HUD({
  input,
  store,
  arm,
  sound,
  onResetEstop: () => resetEstop(),
  onPlayCue: (cue) => playCue(cue),
});

mapping = new MappingScreen({
  store,
  input,
  toast: (msg, level) => hud.toast(msg, level),
  onCue: (cue) => playCue(cue),
  onEvent: (source, msg, level) => hud.pushEvent(msg, level),
  onRequestClose: () => setScreen("play"),
});

tutorial = new TutorialController({
  input,
  store,
  virtualPad: vcTutorial,
  deviceRigs,
  onCue: (cue) => playCue(cue),
  onEvent: (source, msg, level) => hud.pushEvent(msg, level),
  onComplete: (record) => {
    hud.setTutorialProgress(record.total, record.total, true);
    hud.pushEvent("训练完成 · 控制链路已校准", "hot");
    hud.toast("校准完成。按住安全杆开始自由操控。", "good", 4200);
  },
  onProgress: (index, total) => hud.setTutorialProgress(index, total, false),
  onExit: () => {
    const complete = tutorial.mode === "summary" && tutorial.index >= tutorial.steps.length;
    hud.setTutorialProgress(tutorial.index, tutorial.steps.length, complete);
    setScreen("play");
  },
});

link = new ArmLink({
  onState: (state) => handleLinkState(state),
  onStatus: (status) => handleLinkStatus(status),
  onEvent: (msg, level) => hud.pushEvent(msg, level === "bad" ? "bad" : "info"),
});
initLink();

$("#link-chip")?.addEventListener("click", async () => {
  if (!linkActive || directControl) return;
  if (!linkState?.connected) {
    hud.toast("真实链路未连接，无法请求使能", "warn");
    return;
  }
  const result = await link.enable();
  if (result.ok) hud.toast("已请求桥接器使能", "good");
  else hud.toast(`使能失败：${result.error || "桥接器拒绝"}`, "bad", 5000);
});

async function initLink() {
  const ok = await link.detect();
  if (!ok) return;
  linkActive = true;
  directControl = link.health.bridge === "nero-direct";
  arm.linkMode = true;
  hud.setLinkState({
    bridge: link.health.bridge,
    connected: false,
    enabled: false,
    status: "CONNECTING",
    faults: [],
    j7Hold: true,
    gripperAvailable: false,
  });
  if (directControl) {
    hideWelcome();
    $("#preread-modal").hidden = true;
    $("#btn-estop").disabled = true;
    $("#btn-estop").hidden = true;
    $("#gear-row").querySelectorAll("button").forEach((button) => { button.disabled = true; });
    hud.pushEvent("实体手柄直控 · CAN 实测关节反馈", "hot");
    hud.toast("执行模式通过启动检查后自动使能 · 方键锁存 · L3 软停", "info", 6000);
    return;
  }
  hud.pushEvent("真实链路：NERO CAN 6-DOF", "hot");
  hud.toast("真实 NERO CAN 桥已连接。桥接器将在安全检查后自动使能。", "good", 5600);
  if (link.health && link.health.execute === false) {
    hud.toast("桥接器当前为 MONITOR（未 --execute），不会使能或运动。", "warn", 6000);
  }
}

function handleLinkState(state) {
  linkState = state;
  arm.applyRemoteState(state);
  if (linkFirstState && state.connected) {
    linkFirstState = false;
    renderer.clearTrail();
  }
  hud.setLinkState(state);
  if (state.armStatus && state.armStatus !== lastArmStatus) {
    lastArmStatus = state.armStatus;
    hud.pushEvent(
      `真实 arm_status: ${state.armStatus}`,
      state.armStatus === "NORMAL" ? "info" : "bad",
    );
  }

  if (state.estop) {
    if (directControl) hud.hideEstop();
    else hud.showEstop();
    if (!linkEstopNotified) {
      linkEstopNotified = true;
      if (directControl) hud.toast("NERO 急停锁定，恢复控制器后画面会自动回到待命", "bad", 6500);
      sound.play("alarm");
      input.pulse(220, 0.8, 0.5);
    }
  } else {
    if (directControl && linkEstopNotified && state.connected) {
      hud.hideEstop();
      hud.toast("控制器急停状态已解除", "good", 5000);
    }
    linkEstopNotified = false;
  }
  if (state.connected && linkDownNotified) {
    linkDownNotified = false;
    hud.toast("真实链路已恢复", "good");
  }
  if (!state.connected) {
    if (!linkDownNotified) {
      linkDownNotified = true;
      hud.toast("真实 NERO CAN 链路中断；已停止发送运动目标", "bad", 6000);
      sound.play("warn");
    }
  }
  if (directControl) return;
  if (state.enabled && !linkEnabledNotified) {
    linkEnabledNotified = true;
    linkDisabledNotified = false;
    hud.toast("真实驱动已使能。按住安全杆才会推进目标。", "good", 5200);
    hud.pushEvent("真实驱动已使能", "hot");
  }
  if (!state.enabled && state.connected && !linkDisabledNotified) {
    linkDisabledNotified = true;
    linkEnabledNotified = false;
    if (state.status && !String(state.status).startsWith("ENABL")) {
      hud.toast(`真实驱动未使能：${state.status || "等待"}`, "warn", 5000);
    }
  }
  const faultKey = (state.faults || []).join(",");
  if (faultKey && faultKey !== linkFaultNotified) {
    linkFaultNotified = faultKey;
    hud.pushEvent(`真实故障：${faultKey}`, "bad");
    hud.toast(`真实控制器故障：${faultKey}。不会自动清错或强制使能。`, "bad", 7000);
  }
  if (!faultKey) linkFaultNotified = "";
}

function handleLinkStatus(status) {
  if (status.phase !== "error") return;
  linkDownNotified = true;
  if (linkState) {
    linkState = { ...linkState, connected: false, armed: false, status: "LINK DOWN" };
    hud.setLinkState(linkState);
  }
  hud.toast("真实链路事件流断开，UI 已保持最后状态", "bad", 6000);
}

function sendLinkHold() {
  if (!linkActive || directControl || !linkState?.connected) return;
  link.sendIntent({
    deadman: false,
    precision: false,
    speed: arm.speedScale,
    jointsDeg: arm.targets.map((v) => Number(v.toFixed(3))),
    gripper: arm.gripperTarget,
  });
}

input.setHandlers({
  onEvent: (event) => mapping.pushEvent(event),
  onGamepadConnect: (pad) => onGamepadConnect(pad),
  onGamepadDisconnect: (pad) => onGamepadDisconnect(pad),
  onPointerLockChange: (element) => {
    if (mouseMode && !element) {
      mouseMode = false;
      input.mouseMode = false;
      document.body.classList.remove("mouse-control");
    }
  },
});
input.attach();

function playCue(cue) {
  if (["tick", "open", "scan", "capture", "confirm", "step", "complete", "warn", "alarm"].includes(cue)) {
    sound.play(cue);
    return;
  }
  if (cue === "toggle-vc") toggleVirtualPad();
  if (cue === "estop-request") triggerEstop("面板按钮");
}

function onArmEvent(type, msg, level = "info") {
  hud?.pushEvent(msg, level === "bad" ? "bad" : level === "warn" ? "hot" : "info");
  if (type === "home-denied" || type === "home-abort") hud?.toast(msg, "warn");
  if (type === "estop") {
    hud?.showEstop();
    sound.play("alarm");
    input.pulse(220, 0.8, 0.5);
  }
}

function onGamepadConnect(snapshot) {
  const profile = preReadProfile(snapshot.pad);
  if (snapshot.index !== input.primaryPadIndex) return;
  const family = profile.family;
  const seenKey = `vector7.preread.${family}`;
  const autoPlan = store.family !== family || !localStorage.getItem(seenKey);
  const familyChanged = store.family !== family;
  store.setFamily(family, familyChanged ? `${familyName(family)} / DEFAULT` : undefined);
  applyFamily(family);
  if (directControl) return;
  if (tutorial.active) {
    if (autoPlan) {
      mapping.autoPlan();
      localStorage.setItem(seenKey, "1");
    }
    hud.toast("手柄已连接。当前训练为键鼠模式，可退出后重开全设备训练。", "info", 4200);
    return;
  }
  if (!welcomeDismissed) {
    if (autoPlan) localStorage.setItem(seenKey, "1");
    pendingPreread = { profile, opts: { autoPlan } };
  } else {
    showPreread(profile, { autoPlan });
  }
}

function onGamepadDisconnect(snapshot) {
  if (input.padConnected) return;
  hud.toast("手柄断开 · 运动目标已停止", "bad", 4600);
  hud.pushEvent("手柄断开，输入矩阵降级", "bad");
  if (mouseMode) setMouseMode(false, true);
  mapping.render({ preserveFocus: true });
}

function applyFamily(family) {
  vcTutorial.setFamily(family);
  vcMini.setFamily(family);
  prereadPad?.setFamily(family);
}

function showPreread(profile, { autoPlan = false } = {}) {
  if (screen === "tutorial") {
    if (autoPlan) {
      mapping.autoPlan();
      localStorage.setItem(`vector7.preread.${profile.family}`, "1");
    }
    return;
  }
  const overlay = $("#preread-modal");
  const name = familyName(profile.family);
  const shortId = profile.id.replace(/\s*\(.*?\)\s*/g, " ").slice(0, 48);
  $("#preread-name").textContent = name;
  $("#preread-desc").textContent = autoPlan
    ? "已读取标准布局。正在生成安全优先的自动规划…"
    : "已读取标准布局。沿用当前已保存的映射方案。";
  $("#preread-status").textContent = "读取布局";
  $("#preread-plan").textContent = "DEVICE HANDSHAKE / 预读取";
  $("#preread-fill").style.width = "4%";
  $("#preread-lines").innerHTML = `
    <span>设备 <b>${shortId || name}</b></span>
    <span>布局 <b>${profile.standard ? "STANDARD" : "RAW MAP"}</b></span>
    <span>轴 <b>${profile.axes}</b></span>
    <span>按键 <b>${profile.buttons}</b></span>
    <span>扳机 <b>${profile.analogTriggers ? "ANALOG" : "DIGITAL"}</b></span>
    <span>家族 <b>${name}</b></span>
  `;
  if (!prereadPad) {
    prereadPad = new VirtualPad($("#preread-pad"), { family: profile.family, compact: true });
  } else {
    prereadPad.setFamily(profile.family);
  }
  overlay.hidden = false;
  playCue("scan");
  if (prereadTimer) clearTimeout(prereadTimer);
  if (prereadAnim) cancelAnimationFrame(prereadAnim);
  const start = performance.now();
  const total = 1500;
  const tick = () => {
    const t = Math.min(1, (performance.now() - start) / total);
    $("#preread-fill").style.width = `${4 + Math.round(t * 96)}%`;
    if (t > 0.45) $("#preread-status").textContent = "校验输入";
    if (t >= 1) {
      $("#preread-status").textContent = "规划完成";
      if (autoPlan) {
        mapping.autoPlan();
        $("#preread-desc").textContent = "已自动规划绑定：安全优先，肩键作安全杆，摇杆走连续轴。";
        $("#preread-plan").textContent = `AUTO PLAN / ${store.bindings.length} BINDINGS APPLIED`;
        localStorage.setItem(`vector7.preread.${profile.family}`, "1");
        hud.toast(`已识别 ${name} · 自动规划 ${store.bindings.length} 项绑定`, "good");
      } else {
        $("#preread-plan").textContent = `SAVED PROFILE / ${store.bindings.length} BINDINGS`;
      }
      applyFamily(profile.family);
      return;
    }
    prereadAnim = requestAnimationFrame(tick);
  };
  prereadAnim = requestAnimationFrame(tick);
  prereadTimer = setTimeout(() => {
    if (!overlay.hidden) overlay.hidden = true;
  }, 6000);
}

$("#preread-close")?.addEventListener("click", () => {
  $("#preread-modal").hidden = true;
  if (prereadTimer) clearTimeout(prereadTimer);
  playCue("tick");
});

function triggerEstop(source = "软件") {
  if (directControl) {
    return;
  }
  if (arm.estop) return;
  if (linkActive) link.estop().then((res) => {
    if (!res?.ok && res?.error) hud.toast(`桥接急停请求失败：${res.error}`, "bad", 5000);
  }).catch(() => {});
  arm.triggerEstop(source);
  hud.showEstop();
  sound.play("alarm");
  input.pulse(240, 0.85, 0.55);
}

function resetEstop() {
  if (directControl) return;
  if (linkActive) link.clearEstop().catch(() => {});
  arm.resetEstop();
  hud.hideEstop();
  hud.toast("软件急停锁已解除。请先确认现场安全；控制器故障仍需处理。", "good", 5000);
  playCue("confirm");
  estopHoldFired = false;
}

function toggleVirtualPad() {
  vcVisible = !vcVisible;
  $("#vc-mini").classList.toggle("is-visible", vcVisible);
  $("#btn-vc-toggle")?.classList.toggle("is-on", vcVisible);
  hud.toast(vcVisible ? "虚拟手柄已显示" : "虚拟手柄已隐藏", "info", 1800);
  playCue("tick");
}

function setMouseMode(on, silent = false) {
  if (on === mouseMode) return;
  if (on) {
    mouseMode = true;
    input.mouseMode = true;
    document.body.classList.add("mouse-control");
    try {
      const p = canvas.requestPointerLock?.();
      p?.catch?.(() => {});
    } catch {
      /* noop */
    }
    if (!silent) hud.toast("鼠标接管：移动鼠标控制 J1/J2，右键安全杆，Esc 退出", "good", 4600);
    playCue("open");
  } else {
    mouseMode = false;
    input.mouseMode = false;
    document.body.classList.remove("mouse-control");
    if (document.pointerLockElement) document.exitPointerLock?.();
    if (!silent) hud.toast("鼠标接管已退出", "info", 2400);
    playCue("tick");
  }
}

function setScreen(name) {
  if (name === screen && name === "play") return;
  if (name === "mapping") {
    tutorial.forceStop();
    mapping.open();
  } else if (name === "tutorial") {
    mapping.closeSilent();
    if (!tutorial.active) tutorial.start();
    tutorial.layer.hidden = false;
  } else {
    tutorial.forceStop();
    mapping.closeSilent();
  }
  screen = name;
  document.body.dataset.screen = name;
  renderer.centerXRatio = name === "tutorial" ? 0.38 : 0.505;
  document.querySelectorAll("[data-screen-nav]").forEach((btn) => {
    btn.classList.toggle("is-active", btn.dataset.screenNav === name);
  });
  if (name !== "play") {
    arm.pause();
    if (mouseMode) setMouseMode(false, true);
    sendLinkHold();
  } else {
    lastIntentAt = 0;
  }
  hideWelcome();
  playCue(name === "play" ? "tick" : "open");
}

document.querySelectorAll("[data-screen-nav]").forEach((btn) => {
  btn.addEventListener("click", () => setScreen(btn.dataset.screenNav));
});

window.addEventListener("keydown", (e) => {
  if (e.code === "F2") {
    e.preventDefault();
    hud.showHelp();
  }
  if (e.code === "Escape") {
    if (!$("#help-modal").hidden) {
      hud.hideHelp();
      return;
    }
    if ($("#welcome-modal").hidden === false) {
      hideWelcome();
      return;
    }
    if (mouseMode) setMouseMode(false);
  }
});

window.addEventListener("contextmenu", (e) => {
  if (screen === "tutorial" || mouseMode || e.target === canvas) e.preventDefault();
});

$("#btn-sound")?.addEventListener("click", () => {
  const on = sound.toggle();
  $("#btn-sound")?.classList.toggle("is-off", !on);
  hud.toast(on ? "声音已开启" : "声音已关闭", "info", 1600);
});

$("#help-train")?.addEventListener("click", () => {
  hud.hideHelp();
  setScreen("tutorial");
});
$("#help-map")?.addEventListener("click", () => {
  hud.hideHelp();
  setScreen("mapping");
});

$("#welcome-start")?.addEventListener("click", () => {
  pendingPreread = null;
  hideWelcome();
  setScreen("tutorial");
});
$("#welcome-skip")?.addEventListener("click", () => {
  hideWelcome();
  hud.toast("已进入自由操控。随时可从顶部「训练」重新开始。", "info", 4200);
  playCue("confirm");
  if (pendingPreread) {
    const next = pendingPreread;
    pendingPreread = null;
    setTimeout(() => showPreread(next.profile, next.opts), 260);
  }
});

function hideWelcome() {
  const el = $("#welcome-modal");
  if (el) el.hidden = true;
  welcomeDismissed = true;
}

document.addEventListener("vector7:scan-requested", () => {
  if (!input.primaryPad) return;
  showPreread(preReadProfile(input.primaryPad.pad), { autoPlan: false });
});

// ------------------------------- canvas camera -------------------------------
canvas.addEventListener("pointerdown", (e) => {
  if (e.button !== 0 || screen !== "play" || mouseMode) return;
  drag = { x: e.clientX, y: e.clientY };
  canvas.setPointerCapture?.(e.pointerId);
  canvas.style.cursor = "grabbing";
});
canvas.addEventListener("pointermove", (e) => {
  if (!drag) return;
  renderer.orbit(e.clientX - drag.x, e.clientY - drag.y);
  drag = { x: e.clientX, y: e.clientY };
});
const endDrag = () => {
  drag = null;
  canvas.style.cursor = "";
};
canvas.addEventListener("pointerup", endDrag);
canvas.addEventListener("pointercancel", endDrag);
canvas.addEventListener("wheel", (e) => {
  if (screen !== "play" || mouseMode) return;
  e.preventDefault();
  renderer.zoom(e.deltaY);
}, { passive: false });

// ------------------------------- action processing -------------------------------
function processActions() {
  if (directControl) return;
  if (screen !== "play") {
    estopHoldFired = false;
    return;
  }
  const pressed = input.justPressed;
  if (pressed.has("toggle-vc")) toggleVirtualPad();
  if (pressed.has("open-mapping")) { setScreen("mapping"); return; }
  if (pressed.has("open-tutorial")) { setScreen("tutorial"); return; }
  if (pressed.has("camera-reset")) renderer.resetCamera();
  if (pressed.has("speed-up")) {
    arm.gearUp();
    hud.updateGear();
    hud.toast(`速度档 ${Math.round(arm.speedScale * 100)}%`, "info", 1600);
    playCue("tick");
  }
  if (pressed.has("speed-down")) {
    arm.gearDown();
    hud.updateGear();
    hud.toast(`速度档 ${Math.round(arm.speedScale * 100)}%`, "info", 1600);
    playCue("tick");
  }
  if (pressed.has("gripper")) {
    if (linkActive && linkState?.gripperAvailable === false) {
      hud.toast("真实 NERO CAN 6-DOF 链路不控制夹爪", "warn", 2600);
    } else {
      arm.toggleGripper();
      input.pulse(35, 0.35, 0.2);
      playCue("tick");
    }
  }
  if (pressed.has("softstop")) {
    arm.softStop();
    hud.toast("软停：目标推进已停止", "warn", 2600);
    playCue("warn");
  }
  if (pressed.has("sync")) {
    arm.syncTarget();
    hud.toast("目标已同步到实测位置", "good", 2200);
    playCue("confirm");
  }
  if (pressed.has("home")) {
    arm.deadman = input.isPressed("deadman");
    if (arm.requestHome()) hud.toast("自动规划：平滑归位轨迹已生成", "good", 2600);
    else hud.toast("归位需要先按住安全杆", "warn", 2600);
  }
  if (pressed.has("mouse-mode")) setMouseMode(!mouseMode);
  if (input.isPressed("estop")) {
    if (!estopHoldFired && input.heldMs("estop") >= 1000) {
      estopHoldFired = true;
      triggerEstop("输入绑定");
    }
  } else {
    estopHoldFired = false;
  }
}

// ------------------------------- main loop -------------------------------
let lastFrame = performance.now();
function loop(now) {
  const dt = Math.min(0.05, (now - lastFrame) / 1000 || 0);
  lastFrame = now;

  input.poll(dt);
  if (screen === "play") {
    arm.deadman = input.isPressed("deadman");
  }
  processActions();

  const tutorialLive = tutorial.isLiveStep();
  const deadman = input.isPressed("deadman") && (screen === "play" || tutorialLive);
  const allowMotion = (screen === "play" || tutorialLive) && $("#preread-modal").hidden;
  if (!directControl) {
    arm.update(dt, input.actionValues, {
      deadman,
      precision: input.isPressed("precision"),
      allowMotion,
    });
  }

  if (linkActive && linkState?.connected && linkState?.execute !== false) {
    const canDrive = screen === "play" || tutorialLive;
    const nowMs = performance.now();
    if (canDrive && nowMs - lastIntentAt > 50) {
      lastIntentAt = nowMs;
      link.sendIntent({
        deadman: Boolean(deadman),
        precision: input.isPressed("precision"),
        speed: arm.speedScale,
        jointsDeg: arm.targets.map((v) => Number(v.toFixed(3))),
        gripper: arm.gripperTarget,
      });
    }
  }

  tutorial.update(dt);
  mapping.update(dt);

  hud.update();
  vcTutorial.update(input);
  vcMini.update(input);
  deviceRigs.update(input, tutorial.active ? tutorial.step?.expected : null);
  if (prereadPad) prereadPad.update(input);

  if (screen !== "mapping") renderer.draw();
  requestAnimationFrame(loop);
}

// ------------------------------- boot -------------------------------
const savedTutorial = (() => {
  try {
    return JSON.parse(localStorage.getItem(TUTORIAL_KEY) || "null");
  } catch {
    return null;
  }
})();

if (savedTutorial?.completedAt) {
  hud.setTutorialProgress(savedTutorial.total || 15, savedTutorial.total || 15, true);
} else {
  hud.setTutorialProgress(0, 0, false);
}

hud.updateGear();
hud.pushEvent("SIM LINK 建立", "hot");
hud.pushEvent("输入矩阵就绪：手柄 / 键盘 / 鼠标 / 虚拟摇杆", "info");
hud.pushEvent("安全杆默认锁定", "info");
hud.update();

// Dismiss the splash as soon as the console has booted. The fade itself is
// handled by the CSS transition on .boot-layer.is-done; gating the hand-off
// on a 1250 ms wall-clock timer left the splash up whenever the page was
// snapshotted or repainted before the timer fired (headless DOM dumps,
// throttled/background tabs).
$("#boot-layer")?.classList.add("is-done");

setTimeout(() => {
  if (!directControl && !savedTutorial?.completedAt && !welcomeDismissed && screen === "play") {
    $("#welcome-modal").hidden = false;
  }
}, 1650);

requestAnimationFrame(loop);

// test / automation surface
window.VECTOR7 = {
  store,
  input,
  arm,
  renderer,
  tutorial,
  mapping,
  hud,
  sound,
  setScreen,
  setMouseMode,
  triggerEstop,
  resetEstop,
  get screen() { return screen; },
};
