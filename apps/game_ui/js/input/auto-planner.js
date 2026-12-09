import { ACTIONS } from "../data/actions.js";
import { detectFamily } from "./glyphs.js";

let sequence = 0;

export function makeBinding(action, source, input, opts = {}) {
  return {
    id: opts.id || `b${Date.now().toString(36)}${(sequence++).toString(36)}`,
    action,
    source,
    input,
    kind: opts.kind || "button",
    scale: opts.scale ?? 1,
    note: opts.note || "",
  };
}

const GAMEPAD_PLAN = [
  ["deadman", "b4", { kind: "button", scale: 1, note: "肩键长按，安全杆不占用拇指摇杆。" }],
  ["precision", "b5", { kind: "button", scale: 1, note: "另一侧肩键作为精度互锁。" }],
  ["j1", "axis0", { kind: "axis", scale: -1, note: "左摇杆连续轴，控制基座回转。" }],
  ["j2", "axis1", { kind: "axis", scale: -1, note: "左摇杆纵向，控制肩部抬升。" }],
  ["j3", "axis2", { kind: "axis", scale: 1, note: "右摇杆横向，控制肘部偏航。" }],
  ["j4", "axis3", { kind: "axis", scale: 1, note: "右摇杆纵向，控制肘部俯仰。" }],
  ["j5", "b6", { kind: "trigger", scale: -1, note: "左扳机模拟量，腕部向下。" }],
  ["j5", "b7", { kind: "trigger", scale: 1, note: "右扳机模拟量，腕部向上。" }],
  ["j6", "b12", { kind: "button", scale: 1, note: "十字键上，腕部微调。" }],
  ["j6", "b13", { kind: "button", scale: -1, note: "十字键下，腕部微调。" }],
  ["j7", "b14", { kind: "button", scale: -1, note: "十字键左，法兰滚转。" }],
  ["j7", "b15", { kind: "button", scale: 1, note: "十字键右，法兰滚转。" }],
  ["gripper", "b0", { kind: "button", scale: 1, note: "主按键控制夹爪开合。" }],
  ["softstop", "b1", { kind: "button", scale: 1, note: "副按键软停，拇指回撤即可。" }],
  ["home", "b2", { kind: "button", scale: 1, note: "X 键请求自动归位轨迹。" }],
  ["sync", "b3", { kind: "button", scale: 1, note: "Y 键把目标同步到实测。" }],
  ["speed-up", "b10", { kind: "button", scale: 1, note: "左摇杆按下提升速度档。" }],
  ["mouse-mode", "b11", { kind: "button", scale: 1, note: "右摇杆按下切换鼠标接管。" }],
  ["open-mapping", "b8", { kind: "button", scale: 1, note: "View / 分享键打开映射。" }],
  ["open-tutorial", "b9", { kind: "button", scale: 1, note: "Menu / 选项键打开训练。" }],
  ["estop", "b16", { kind: "button", scale: 1, note: "Guide 长按 1 秒，防误触软件急停。" }],
];

const KEYBOARD_PLAN = [
  ["j1", "KeyA", -1], ["j1", "KeyD", 1],
  ["j2", "KeyW", -1], ["j2", "KeyS", 1],
  ["j3", "KeyQ", -1], ["j3", "KeyE", 1],
  ["j4", "KeyR", -1], ["j4", "KeyF", 1],
  ["j5", "KeyT", -1], ["j5", "KeyG", 1],
  ["j6", "KeyZ", -1], ["j6", "KeyC", 1],
  ["j7", "KeyO", -1], ["j7", "KeyP", 1],
  ["deadman", "Space", 1],
  ["precision", "ShiftLeft", 1],
  ["gripper", "KeyK", 1],
  ["softstop", "Backspace", 1],
  ["home", "KeyH", 1],
  ["sync", "KeyY", 1],
  ["speed-up", "BracketRight", 1],
  ["speed-down", "BracketLeft", 1],
  ["mouse-mode", "KeyM", 1],
  ["open-mapping", "Tab", 1],
  ["open-tutorial", "F1", 1],
  ["camera-reset", "KeyN", 1],
  ["toggle-vc", "KeyV", 1],
  ["estop", "Delete", 1],
];

const MOUSE_PLAN = [
  ["j1", "dx", { kind: "mouseaxis", scale: -1, note: "鼠标接管时，水平移动回转基座。" }],
  ["j2", "dy", { kind: "mouseaxis", scale: -1, note: "鼠标接管时，垂直移动控制肩部。" }],
  ["j4", "wheel", { kind: "wheel", scale: 1, note: "滚轮控制肘部俯仰。" }],
  ["gripper", "b0", { kind: "button", scale: 1, note: "鼠标左键开合夹爪。" }],
  ["softstop", "b1", { kind: "button", scale: 1, note: "鼠标中键软停。" }],
  ["deadman", "b2", { kind: "button", scale: 1, note: "按住右键才推进目标。" }],
];

const VSTICK_PLAN = [
  ["j1", "lx", { kind: "axis", scale: -1, note: "屏幕左摇杆横轴。" }],
  ["j2", "ly", { kind: "axis", scale: -1, note: "屏幕左摇杆纵轴。" }],
  ["j3", "rx", { kind: "axis", scale: 1, note: "屏幕右摇杆横轴。" }],
  ["j4", "ry", { kind: "axis", scale: 1, note: "屏幕右摇杆纵轴。" }],
  ["j5", "lt", { kind: "trigger", scale: -1, note: "屏幕扳机，腕部向下。" }],
  ["j5", "rt", { kind: "trigger", scale: 1, note: "屏幕扳机，腕部向上。" }],
  ["deadman", "lb", { kind: "button", scale: 1, note: "屏幕左肩键可作触控安全杆。" }],
  ["precision", "rb", { kind: "button", scale: 1, note: "屏幕右肩键可作触控精度键。" }],
];

export function planDefaultBindings(family = "xbox") {
  const bindings = [];
  for (const [action, input, opts] of GAMEPAD_PLAN) {
    bindings.push(makeBinding(action, "pad", input, { ...opts, note: opts.note }));
  }
  for (const [action, code, scale] of KEYBOARD_PLAN) {
    bindings.push(makeBinding(action, "kb", code, { kind: "key", scale }));
  }
  for (const [action, input, opts] of MOUSE_PLAN) {
    bindings.push(makeBinding(action, "mouse", input, opts));
  }
  for (const [action, input, opts] of VSTICK_PLAN) {
    bindings.push(makeBinding(action, "vstick", input, opts));
  }
  return {
    family,
    bindings,
    reasons: {
      deadman: "肩键可长按且不与摇杆联动，作为安全杆最稳。",
      precision: "另一侧肩键做精细模式，形成双手互锁。",
      j5: "模拟扳机适合腕部精细速度控制。",
      j6: "十字键做腕部离散微调，避免摇杆误触。",
      estop: "Guide 长按 1 秒，降低单次误触概率。",
      mouse: "鼠标轴只在接管并锁定指针后生效，避免和 UI 冲突。",
    },
    createdAt: Date.now(),
    familyDetected: family,
  };
}

export function preReadProfile(pad) {
  const family = detectFamily(pad.id);
  const standard = pad.mapping === "standard";
  return {
    id: pad.id,
    index: pad.index,
    family,
    standard,
    axes: pad.axes?.length || 0,
    buttons: pad.buttons?.length || 0,
    analogTriggers: Boolean(pad.buttons && pad.buttons.length > 7),
    timestamp: Date.now(),
  };
}

export function validatePlan(bindings) {
  const byInput = new Map();
  const conflicts = [];
  for (const b of bindings) {
    const key = `${b.source}:${b.input}`;
    if (byInput.has(key)) conflicts.push([byInput.get(key), b]);
    else byInput.set(key, b);
  }
  return conflicts;
}

export function describePlan(bindings) {
  const counts = { pad: 0, kb: 0, mouse: 0, vstick: 0 };
  for (const b of bindings) counts[b.source] = (counts[b.source] || 0) + 1;
  return counts;
}

export function actionCount() {
  return ACTIONS.length;
}
