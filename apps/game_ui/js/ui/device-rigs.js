import { keyLabel } from "../input/glyphs.js";

const KEY_ROWS = [
  [
    ["KeyQ", 1], ["KeyW", 1], ["KeyE", 1], ["KeyR", 1], ["KeyT", 1], ["KeyO", 1], ["KeyP", 1], ["BracketLeft", 1], ["BracketRight", 1],
  ],
  [
    ["KeyA", 1.2], ["KeyS", 1], ["KeyD", 1], ["KeyF", 1], ["KeyG", 1], ["KeyH", 1], ["KeyK", 1], ["KeyY", 1], ["KeyM", 1],
  ],
  [
    ["KeyZ", 1.2], ["KeyX", 1], ["KeyC", 1], ["KeyV", 1], ["KeyB", 1], ["KeyN", 1.2],
  ],
  [
    ["ShiftLeft", 2.2], ["Space", 4], ["Tab", 1.1], ["F1", 1], ["Delete", 1.6],
  ],
];

export class DeviceRigs {
  constructor() {
    this.keyRefs = new Map();
    this.keyGrid = document.getElementById("key-grid");
    this.mouse = {
      dot: document.getElementById("mouse-dot"),
      left: document.querySelector(".mouse-l"),
      right: document.querySelector(".mouse-r"),
      wheel: document.querySelector(".mouse-wheel"),
      dx: document.getElementById("mouse-dx"),
      dy: document.getElementById("mouse-dy"),
      root: document.getElementById("mouse-rig"),
    };
    this.buildKeyboard();
  }

  buildKeyboard() {
    this.keyGrid.innerHTML = "";
    for (const row of KEY_ROWS) {
      const rowEl = document.createElement("div");
      rowEl.className = "key-row";
      for (const [code, width] of row) {
        const key = document.createElement("div");
        key.className = "key";
        key.dataset.code = code;
        key.style.setProperty("--w", width);
        key.textContent = keyLabel(code, true);
        rowEl.appendChild(key);
        this.keyRefs.set(code, key);
      }
      this.keyGrid.appendChild(rowEl);
    }
  }

  update(inputHub, expected = null) {
    for (const [code, el] of this.keyRefs) {
      const active = inputHub.keys.has(code);
      el.classList.toggle("is-active", active);
      el.classList.toggle("is-expected", expected?.kind === "key" && expected.input === code);
    }
    this.keyGrid.closest(".keyboard-rig")?.classList.toggle("is-expected", expected?.kind === "key");

    const m = this.mouse;
    const mouse = inputHub.mouse;
    const leftDown = mouse.buttons.has(0);
    const rightDown = mouse.buttons.has(2);
    m.left?.classList.toggle("is-active", leftDown);
    m.right?.classList.toggle("is-active", rightDown);
    m.wheel?.classList.toggle("is-active", Math.abs(mouse.wheel) > 1);
    const expectedMouse = expected?.kind === "mouse" ? expected.input : null;
    m.left?.classList.toggle("is-expected", expectedMouse === "b0");
    m.right?.classList.toggle("is-expected", expectedMouse === "b2");
    m.wheel?.classList.toggle("is-expected", expectedMouse === "wheel");
    if (m.dx) m.dx.textContent = `${mouse.dx > 0 ? "+" : ""}${Math.round(mouse.dx)}`;
    if (m.dy) m.dy.textContent = `${mouse.dy > 0 ? "+" : ""}${Math.round(mouse.dy)}`;
    if (m.dot) {
      const x = Math.max(-17, Math.min(17, mouse.dx * 0.5));
      const y = Math.max(-27, Math.min(27, mouse.dy * 0.5));
      m.dot.style.transform = `translate(calc(-50% + ${x}px), calc(-50% + ${y}px))`;
    }
    m.root?.classList.toggle("is-expected", expected?.kind === "mouse" || expected?.kind === "mouseaxis");
  }

  setExpected(expected) {
    for (const [code, el] of this.keyRefs) {
      el.classList.toggle("is-expected", expected?.kind === "key" && expected.input === code);
    }
  }
}
