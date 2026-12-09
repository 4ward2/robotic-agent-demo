const KEY_LABELS = {
  Space: "空格",
  ShiftLeft: "左 Shift",
  ShiftRight: "右 Shift",
  ControlLeft: "左 Ctrl",
  ControlRight: "右 Ctrl",
  AltLeft: "左 Alt",
  AltRight: "右 Alt",
  Backspace: "退格",
  Delete: "Delete",
  Tab: "Tab",
  Escape: "Esc",
  Enter: "Enter",
  ArrowUp: "↑",
  ArrowDown: "↓",
  ArrowLeft: "←",
  ArrowRight: "→",
  BracketLeft: "[",
  BracketRight: "]",
  Semicolon: ";",
  Quote: "'",
  Comma: ",",
  Period: ".",
  Slash: "/",
  Backslash: "\\",
  Backquote: "`",
  Minus: "-",
  Equal: "=",
  PageUp: "PgUp",
  PageDown: "PgDn",
  Home: "Home",
  End: "End",
  Insert: "Ins",
  CapsLock: "Caps",
};

const KEY_SHORT = {
  Space: "SPACE",
  ShiftLeft: "SHIFT",
  ShiftRight: "SHIFT",
  ControlLeft: "CTRL",
  ControlRight: "CTRL",
  Backspace: "BKSP",
  Delete: "DEL",
  BracketLeft: "[",
  BracketRight: "]",
};

const PAD_FAMILIES = {
  xbox: {
    name: "XBOX",
    buttons: {
      0: "A", 1: "B", 2: "X", 3: "Y",
      4: "LB", 5: "RB", 6: "LT", 7: "RT",
      8: "View", 9: "Menu", 10: "LS", 11: "RS",
      12: "D↑", 13: "D↓", 14: "D←", 15: "D→", 16: "Guide",
    },
  },
  playstation: {
    name: "PLAYSTATION",
    buttons: {
      0: "✕", 1: "○", 2: "□", 3: "△",
      4: "L1", 5: "R1", 6: "L2", 7: "R2",
      8: "分享", 9: "选项", 10: "L3", 11: "R3",
      12: "D↑", 13: "D↓", 14: "D←", 15: "D→", 16: "PS",
    },
  },
  switch: {
    name: "SWITCH PRO",
    buttons: {
      0: "B", 1: "A", 2: "Y", 3: "X",
      4: "L", 5: "R", 6: "ZL", 7: "ZR",
      8: "−", 9: "+", 10: "L3", 11: "R3",
      12: "D↑", 13: "D↓", 14: "D←", 15: "D→", 16: "HOME",
    },
  },
  generic: {
    name: "GENERIC PAD",
    buttons: Object.fromEntries(Array.from({ length: 17 }, (_, i) => [i, `B${i}`])),
  },
};

const PAD_AXES = {
  xbox: ["左摇杆 X", "左摇杆 Y", "右摇杆 X", "右摇杆 Y"],
  playstation: ["左摇杆 X", "左摇杆 Y", "右摇杆 X", "右摇杆 Y"],
  switch: ["左摇杆 X", "左摇杆 Y", "右摇杆 X", "右摇杆 Y"],
  generic: ["轴 0", "轴 1", "轴 2", "轴 3"],
};

const PAD_AXES_SHORT = ["LS·X", "LS·Y", "RS·X", "RS·Y"];

export function detectFamily(id = "") {
  const s = String(id).toLowerCase();
  if (/xbox|xinput|045e|microsoft/.test(s)) return "xbox";
  if (/dualsense|dualshock|playstation|wireless controller|054c|sony/.test(s)) return "playstation";
  if (/switch|joy-con|nintendo|057e|pro controller/.test(s)) return "switch";
  return "generic";
}

export function familyName(family) {
  return (PAD_FAMILIES[family] || PAD_FAMILIES.generic).name;
}

export function padButtonLabel(index, family = "xbox") {
  return (PAD_FAMILIES[family] || PAD_FAMILIES.generic).buttons[index] ?? `B${index}`;
}

export function padAxisLabel(index, family = "xbox", short = false) {
  if (short) return PAD_AXES_SHORT[index] || `AXIS ${index}`;
  return (PAD_AXES[family] || PAD_AXES.generic)[index] || `轴 ${index}`;
}

export function keyLabel(code, short = false) {
  if (short && KEY_SHORT[code]) return KEY_SHORT[code];
  if (KEY_LABELS[code]) return KEY_LABELS[code];
  if (code?.startsWith("Key")) return code.slice(3);
  if (code?.startsWith("Digit")) return code.slice(5);
  if (code?.startsWith("Numpad")) return `Num${code.slice(6)}`;
  if (code?.startsWith("F") && /^F\d{1,2}$/.test(code)) return code;
  return code || "—";
}

export function bindingLabel(binding, family = "xbox", opts = {}) {
  if (!binding) return "未绑定";
  const { short = false } = opts;
  const { source, input, kind, scale } = binding;

  if (source === "pad") {
    if (kind === "axis" || input.startsWith("axis")) {
      const idx = Number(String(input).replace("axis", ""));
      return padAxisLabel(idx, family, short);
    }
    const idx = Number(String(input).replace("b", ""));
    return padButtonLabel(idx, family);
  }

  if (source === "kb") {
    return keyLabel(input, short);
  }

  if (source === "mouse") {
    if (input === "dx") return short ? "MS·X" : "鼠标 X";
    if (input === "dy") return short ? "MS·Y" : "鼠标 Y";
    if (input === "wheel") return short ? "WHEEL" : "滚轮";
    if (input === "b0") return short ? "LMB" : "鼠标左键";
    if (input === "b1") return short ? "MMB" : "鼠标中键";
    if (input === "b2") return short ? "RMB" : "鼠标右键";
    return input.toUpperCase();
  }

  if (source === "vstick") {
    const map = {
      lx: "虚拟左摇杆 X",
      ly: "虚拟左摇杆 Y",
      rx: "虚拟右摇杆 X",
      ry: "虚拟右摇杆 Y",
      lt: "虚拟 LT",
      rt: "虚拟 RT",
      lb: "虚拟 LB",
      rb: "虚拟 RB",
    };
    return short ? input.toUpperCase() : map[input] || input;
  }

  if (source === "special") {
    return input === "lb+rb+b" ? "LB+RB+B" : input;
  }

  return scale === -1 ? `${input} (反向)` : input;
}

export function bindingSourceLabel(source) {
  return {
    pad: "PAD",
    kb: "KEY",
    mouse: "MSE",
    vstick: "VSTICK",
    special: "SYS",
  }[source] || source;
}

export function inputKindFor(source, input, gamepad) {
  if (source === "pad") {
    if (input.startsWith("axis")) return "axis";
    const idx = Number(input.replace("b", ""));
    if (gamepad && typeof gamepad.buttons?.[idx]?.value === "number" && (idx === 6 || idx === 7)) {
      return "trigger";
    }
    return idx === 6 || idx === 7 ? "trigger" : "button";
  }
  if (source === "kb") return "key";
  if (source === "mouse") {
    if (input === "dx" || input === "dy") return "mouseaxis";
    if (input === "wheel") return "wheel";
    return "button";
  }
  if (source === "vstick") {
    return input === "lt" || input === "rt" ? "trigger" : "axis";
  }
  return "button";
}

export function glyphForAction(actionId) {
  const map = {
    j1: "↺", j2: "↕", j3: "↔", j4: "↕", j5: "↕", j6: "↕", j7: "↻",
    gripper: "◀▶", home: "⌂", sync: "◎",
    deadman: "⏻", precision: "◉", softstop: "■", estop: "✕",
    "speed-up": "＋", "speed-down": "−", "mouse-mode": "↗",
    "open-mapping": "▦", "open-tutorial": "?", "camera-reset": "⌖", "toggle-vc": "▣",
  };
  return map[actionId] || "•";
}
