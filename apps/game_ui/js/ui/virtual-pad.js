let padSequence = 0;

const FACE_TEXT = {
  xbox: { top: "Y", left: "X", right: "B", bottom: "A" },
  playstation: { top: "△", left: "□", right: "○", bottom: "✕" },
  switch: { top: "X", left: "Y", right: "A", bottom: "B" },
  generic: { top: "4", left: "3", right: "2", bottom: "1" },
};

const BUMPER_TEXT = {
  xbox: { l: "LB", r: "RB", lt: "LT", rt: "RT" },
  playstation: { l: "L1", r: "R1", lt: "L2", rt: "R2" },
  switch: { l: "L", r: "R", lt: "ZL", rt: "ZR" },
  generic: { l: "B4", r: "B5", lt: "B6", rt: "B7" },
};

const CENTER_TEXT = {
  xbox: { view: "⧉", menu: "☰", guide: "◉" },
  playstation: { view: "SH", menu: "OP", guide: "PS" },
  switch: { view: "−", menu: "+", guide: "⌂" },
  generic: { view: "V", menu: "M", guide: "G" },
};

function clamp(v, lo, hi) {
  return Math.min(hi, Math.max(lo, v));
}

export class VirtualPad {
  constructor(container, options = {}) {
    this.container = container;
    this.options = options;
    this.family = options.family || "xbox";
    this.interactive = Boolean(options.interactive);
    this.compact = Boolean(options.compact);
    this.id = `vcpad-${padSequence++}`;
    this.onVirtualStick = options.onVirtualStick || (() => {});
    this.onVirtualTrigger = options.onVirtualTrigger || (() => {});
    this.refs = {};
    this.render();
    this.setFamily(this.family);
  }

  render() {
    const gradId = `${this.id}-grad`;
    this.container.innerHTML = `
      <div class="vc ${this.compact ? "is-compact" : ""} ${this.interactive ? "is-interactive" : ""}" data-family="${this.family}">
        <svg class="vc-shell" viewBox="0 0 520 300" preserveAspectRatio="none" aria-hidden="true">
          <defs>
            <linearGradient id="${gradId}" x1="0" y1="0" x2="0" y2="1">
              <stop offset="0" stop-color="#142229"/>
              <stop offset="0.55" stop-color="#0c171b"/>
              <stop offset="1" stop-color="#081114"/>
            </linearGradient>
          </defs>
          <path class="vc-body" d="M150 52 C108 52 80 70 60 104 C34 148 24 208 44 250 C58 280 96 286 124 264 C148 246 160 220 178 212 L342 212 C360 220 372 246 396 264 C424 286 462 280 476 250 C496 208 486 148 460 104 C440 70 412 52 370 52 Z"/>
          <path class="vc-inset" d="M154 64 C116 64 91 80 73 110 C49 151 41 204 58 242 C69 266 98 270 120 252 C143 234 157 207 177 198 L343 198 C363 207 377 234 400 252 C422 270 451 266 462 242 C479 204 471 151 447 110 C429 80 404 64 366 64 Z"/>
          <path class="vc-accent" d="M198 76 H322" />
        </svg>
        <div class="vc-grip l"></div>
        <div class="vc-grip r"></div>

        <div class="vc-trigger l" data-trigger="lt"><i></i><span>LT</span></div>
        <div class="vc-trigger r" data-trigger="rt"><i></i><span>RT</span></div>
        <div class="vc-bumper l" data-button="4" data-bumper="lb"><i></i><span>LB</span></div>
        <div class="vc-bumper r" data-button="5" data-bumper="rb"><i></i><span>RB</span></div>

        <div class="vc-stick left" data-stick="left">
          <div class="vc-knob"></div>
          <span class="vc-stick-label">L3</span>
        </div>
        <div class="vc-stick right" data-stick="right">
          <div class="vc-knob"></div>
          <span class="vc-stick-label">R3</span>
        </div>

        <div class="vc-face">
          <button class="vc-btn top y" data-button="3" type="button">Y</button>
          <button class="vc-btn left x" data-button="2" type="button">X</button>
          <button class="vc-btn right b" data-button="1" type="button">B</button>
          <button class="vc-btn bottom a" data-button="0" type="button">A</button>
        </div>

        <div class="vc-dpad">
          <button class="up" data-button="12" type="button">↑</button>
          <button class="left" data-button="14" type="button">←</button>
          <span class="hub"></span>
          <button class="right" data-button="15" type="button">→</button>
          <button class="down" data-button="13" type="button">↓</button>
        </div>

        <div class="vc-center">
          <button data-button="8" type="button">⧉</button>
          <button data-button="9" type="button">☰</button>
        </div>
        <button class="vc-guide" data-button="16" type="button" aria-label="Guide">◉</button>

        <span class="vc-name">VECTOR-7 / INPUT SIM</span>
      </div>
    `;

    const root = this.container.querySelector(".vc");
    this.refs = {
      root,
      sticks: {
        left: root.querySelector('[data-stick="left"]'),
        right: root.querySelector('[data-stick="right"]'),
      },
      knobs: {
        left: root.querySelector('[data-stick="left"] .vc-knob'),
        right: root.querySelector('[data-stick="right"] .vc-knob'),
      },
      triggers: {
        lt: root.querySelector('[data-trigger="lt"]'),
        rt: root.querySelector('[data-trigger="rt"]'),
      },
      bumpers: {
        l: root.querySelector('[data-button="4"]'),
        r: root.querySelector('[data-button="5"]'),
      },
      buttons: new Map(),
      face: root.querySelector(".vc-face"),
      dpad: root.querySelector(".vc-dpad"),
      center: root.querySelector(".vc-center"),
      guide: root.querySelector(".vc-guide"),
    };
    root.querySelectorAll("[data-button]").forEach((el) => {
      this.refs.buttons.set(Number(el.dataset.button), el);
    });

    if (this.interactive) this.bindInput();
  }

  bindInput() {
    const bindStick = (element, side) => {
      let pid = null;
      const update = (e) => {
        const rect = element.getBoundingClientRect();
        const cx = rect.left + rect.width / 2;
        const cy = rect.top + rect.height / 2;
        const radius = rect.width * 0.34;
        const dx = clamp((e.clientX - cx) / radius, -1, 1);
        const dy = clamp((e.clientY - cy) / radius, -1, 1);
        this.onVirtualStick(side, dx, dy);
        this.setKnob(side, dx, dy);
      };
      element.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        e.stopPropagation();
        pid = e.pointerId;
        element.setPointerCapture(pid);
        element.classList.add("is-grabbed");
        update(e);
      });
      element.addEventListener("pointermove", (e) => {
        if (e.pointerId !== pid) return;
        e.preventDefault();
        e.stopPropagation();
        update(e);
      });
      const end = (e) => {
        if (e.pointerId !== pid) return;
        pid = null;
        element.classList.remove("is-grabbed");
        this.onVirtualStick(side, 0, 0);
        this.setKnob(side, 0, 0);
      };
      element.addEventListener("pointerup", end);
      element.addEventListener("pointercancel", end);
      element.addEventListener("lostpointercapture", end);
    };
    bindStick(this.refs.sticks.left, "left");
    bindStick(this.refs.sticks.right, "right");

    for (const [key, el] of Object.entries(this.refs.triggers)) {
      let pid = null;
      el.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        e.stopPropagation();
        pid = e.pointerId;
        el.setPointerCapture(pid);
        this.onVirtualTrigger(key, 1);
        el.style.setProperty("--v", 1);
        el.classList.add("is-active");
      });
      const end = (e) => {
        if (pid !== null && e.pointerId !== pid) return;
        pid = null;
        this.onVirtualTrigger(key, 0);
        el.style.setProperty("--v", 0);
        el.classList.remove("is-active");
      };
      el.addEventListener("pointerup", end);
      el.addEventListener("pointercancel", end);
      el.addEventListener("lostpointercapture", end);
    }

    const bindBumper = (el, key) => {
      let pid = null;
      el.addEventListener("pointerdown", (e) => {
        if (e.button !== 0) return;
        e.preventDefault();
        e.stopPropagation();
        pid = e.pointerId;
        el.setPointerCapture(pid);
        this.onVirtualTrigger(key, 1);
        el.classList.add("is-active");
      });
      const end = (e) => {
        if (pid !== null && e.pointerId !== pid) return;
        pid = null;
        this.onVirtualTrigger(key, 0);
        el.classList.remove("is-active");
      };
      el.addEventListener("pointerup", end);
      el.addEventListener("pointercancel", end);
      el.addEventListener("lostpointercapture", end);
    };
    bindBumper(this.refs.bumpers.l, "lb");
    bindBumper(this.refs.bumpers.r, "rb");
  }

  setFamily(family) {
    this.family = family;
    const face = FACE_TEXT[family] || FACE_TEXT.generic;
    const bump = BUMPER_TEXT[family] || BUMPER_TEXT.generic;
    const center = CENTER_TEXT[family] || CENTER_TEXT.generic;
    const root = this.refs.root;
    root.dataset.family = family;
    const faceButtons = [
      [3, face.top],
      [2, face.left],
      [1, face.right],
      [0, face.bottom],
    ];
    for (const [idx, text] of faceButtons) {
      const el = this.refs.buttons.get(idx);
      if (el) el.textContent = text;
    }
    const triggerL = this.refs.triggers.lt.querySelector("span");
    const triggerR = this.refs.triggers.rt.querySelector("span");
    if (triggerL) triggerL.textContent = bump.lt;
    if (triggerR) triggerR.textContent = bump.rt;
    const bumperL = this.refs.bumpers.l.querySelector("span");
    const bumperR = this.refs.bumpers.r.querySelector("span");
    if (bumperL) bumperL.textContent = bump.l;
    if (bumperR) bumperR.textContent = bump.r;
    const centerButtons = this.refs.center.querySelectorAll("button");
    if (centerButtons[0]) centerButtons[0].textContent = center.view;
    if (centerButtons[1]) centerButtons[1].textContent = center.menu;
    if (this.refs.guide) this.refs.guide.textContent = center.guide;
    const labels = root.querySelectorAll(".vc-stick-label");
    if (labels[0]) labels[0].textContent = family === "playstation" ? "L3" : "L3";
    if (labels[1]) labels[1].textContent = family === "playstation" ? "R3" : "R3";
    const name = root.querySelector(".vc-name");
    if (name) name.textContent = `${family.toUpperCase()} / INPUT SIM`;
  }

  setKnob(side, x, y) {
    const knob = this.refs.knobs[side];
    if (!knob) return;
    knob.style.setProperty("--x", x);
    knob.style.setProperty("--y", y);
    this.refs.sticks[side].classList.toggle("is-active", Math.hypot(x, y) > 0.15);
  }

  clearExpected() {
    this.refs.root.querySelectorAll(".is-expected").forEach((el) => el.classList.remove("is-expected"));
  }

  setExpected(expected) {
    this.clearExpected();
    if (!expected) return;
    const { kind, input } = expected;
    if (kind === "combo") {
      this.refs.sticks.left?.classList.add("is-expected");
      this.refs.bumpers.l?.classList.add("is-expected");
      return;
    }
    if (kind === "axis" || kind === "vstick") {
      if (input === "axis0" || input === "axis1" || input === "lx" || input === "ly") {
        this.refs.sticks.left?.classList.add("is-expected");
      } else if (input === "axis2" || input === "axis3" || input === "rx" || input === "ry") {
        this.refs.sticks.right?.classList.add("is-expected");
      }
      return;
    }
    if (kind === "trigger") {
      const el = input === "lt" || input === "b6" ? this.refs.triggers.lt : this.refs.triggers.rt;
      el?.classList.add("is-expected");
      return;
    }
    if (kind === "button") {
      if (input === "b6") this.refs.triggers.lt?.classList.add("is-expected");
      else if (input === "b7") this.refs.triggers.rt?.classList.add("is-expected");
      else if (input === "b4") this.refs.bumpers.l?.classList.add("is-expected");
      else if (input === "b5") this.refs.bumpers.r?.classList.add("is-expected");
      else if (input === "b8" || input === "b9") this.refs.center?.classList.add("is-expected");
      else if (input === "b16") this.refs.guide?.classList.add("is-expected");
      else {
        const el = this.refs.buttons.get(Number(String(input).replace("b", "")));
        el?.classList.add("is-expected");
      }
    }
  }

  update(inputHub) {
    const pad = inputHub.primaryPad;
    const vs = inputHub.vsticks;
    const axes = [
      pad && Math.abs(pad.axes[0] || 0) > 0.02 ? pad.axes[0] : vs.lx,
      pad && Math.abs(pad.axes[1] || 0) > 0.02 ? pad.axes[1] : vs.ly,
      pad && Math.abs(pad.axes[2] || 0) > 0.02 ? pad.axes[2] : vs.rx,
      pad && Math.abs(pad.axes[3] || 0) > 0.02 ? pad.axes[3] : vs.ry,
    ];
    this.setKnob("left", axes[0], axes[1]);
    this.setKnob("right", axes[2], axes[3]);

    const lt = pad?.buttons[6]?.value || 0;
    const rt = pad?.buttons[7]?.value || 0;
    this.setTrigger("lt", lt);
    this.setTrigger("rt", rt);

    for (const [idx, el] of this.refs.buttons) {
      let value = 0;
      if (idx === 6) value = lt;
      else if (idx === 7) value = rt;
      else value = pad?.buttons[idx]?.value || 0;
      const active = value > 0.22;
      el.classList.toggle("is-active", active);
    }
    this.refs.buttons.get(4)?.classList.toggle("is-active", Boolean(pad?.buttons[4]?.pressed) || inputHub.vsticks.lb > 0.2);
    this.refs.buttons.get(5)?.classList.toggle("is-active", Boolean(pad?.buttons[5]?.pressed) || inputHub.vsticks.rb > 0.2);
    this.refs.bumpers.l?.classList.toggle("is-active", Boolean(pad?.buttons[4]?.pressed) || inputHub.vsticks.lb > 0.2);
    this.refs.bumpers.r?.classList.toggle("is-active", Boolean(pad?.buttons[5]?.pressed) || inputHub.vsticks.rb > 0.2);
    this.refs.guide?.classList.toggle("is-active", Boolean(pad?.buttons[16]?.pressed));
    this.refs.center?.classList.toggle("is-active", Boolean(pad?.buttons[8]?.pressed || pad?.buttons[9]?.pressed));
    this.refs.dpad?.classList.toggle("is-active", Boolean(
      pad?.buttons[12]?.pressed || pad?.buttons[13]?.pressed || pad?.buttons[14]?.pressed || pad?.buttons[15]?.pressed,
    ));
  }

  setTrigger(side, value) {
    const el = this.refs.triggers[side];
    if (!el) return;
    el.style.setProperty("--v", clamp(value, 0, 1));
    el.classList.toggle("is-active", value > 0.2);
  }
}

export { FACE_TEXT, BUMPER_TEXT };
