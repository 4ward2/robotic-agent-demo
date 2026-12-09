const SOUND_KEY = "vector7.sound.v1";

export class SoundEngine {
  constructor() {
    this.enabled = localStorage.getItem(SOUND_KEY) !== "0";
    this.ctx = null;
    this.master = null;
    this.unlocked = false;
    const unlock = () => {
      this.unlocked = true;
      this.ensure();
    };
    document.addEventListener("pointerdown", unlock, { once: true, capture: true });
    document.addEventListener("keydown", unlock, { once: true, capture: true });
  }

  unlock() {
    this.unlocked = true;
    this.ensure();
  }

  ensure() {
    if (!this.enabled) return null;
    if (!this.unlocked && !navigator.userActivation?.hasBeenActive) return null;
    if (!this.ctx) {
      try {
        this.ctx = new (window.AudioContext || window.webkitAudioContext)();
        this.master = this.ctx.createGain();
        this.master.gain.value = 0.16;
        this.master.connect(this.ctx.destination);
      } catch {
        return null;
      }
    }
    if (this.ctx.state === "suspended") this.ctx.resume().catch(() => {});
    return this.ctx;
  }

  tone(freq, duration, type = "sine", gain = 0.2, delay = 0, slideTo = null) {
    const ctx = this.ensure();
    if (!ctx) return;
    const t0 = ctx.currentTime + delay;
    const osc = ctx.createOscillator();
    const g = ctx.createGain();
    osc.type = type;
    osc.frequency.setValueAtTime(freq, t0);
    if (slideTo) osc.frequency.exponentialRampToValueAtTime(slideTo, t0 + duration);
    g.gain.setValueAtTime(0.0001, t0);
    g.gain.exponentialRampToValueAtTime(gain, t0 + 0.012);
    g.gain.exponentialRampToValueAtTime(0.0001, t0 + duration);
    osc.connect(g);
    g.connect(this.master);
    osc.start(t0);
    osc.stop(t0 + duration + 0.02);
  }

  noise(duration = 0.05, gain = 0.12) {
    const ctx = this.ensure();
    if (!ctx) return;
    const buffer = ctx.createBuffer(1, ctx.sampleRate * duration, ctx.sampleRate);
    const data = buffer.getChannelData(0);
    for (let i = 0; i < data.length; i += 1) data[i] = (Math.random() * 2 - 1) * (1 - i / data.length);
    const src = ctx.createBufferSource();
    src.buffer = buffer;
    const g = ctx.createGain();
    g.gain.value = gain;
    src.connect(g);
    g.connect(this.master);
    src.start();
  }

  play(name) {
    switch (name) {
      case "tick":
        this.tone(920, 0.035, "square", 0.06);
        break;
      case "open":
        this.tone(240, 0.16, "sine", 0.16, 0, 480);
        this.noise(0.08, 0.04);
        break;
      case "scan":
        this.tone(520, 0.1, "triangle", 0.08);
        this.tone(780, 0.1, "triangle", 0.06, 0.09);
        break;
      case "capture":
        this.tone(680, 0.06, "square", 0.06);
        this.tone(980, 0.08, "square", 0.04, 0.07);
        break;
      case "confirm":
        this.tone(480, 0.1, "sine", 0.2, 0, 720);
        this.tone(960, 0.12, "sine", 0.1, 0.06);
        break;
      case "step":
        this.tone(660, 0.1, "sine", 0.2, 0, 990);
        this.tone(1320, 0.14, "sine", 0.07, 0.07);
        break;
      case "complete":
        this.tone(523, 0.16, "sine", 0.22);
        this.tone(659, 0.16, "sine", 0.2, 0.1);
        this.tone(784, 0.2, "sine", 0.2, 0.2);
        this.tone(1046, 0.32, "sine", 0.14, 0.3);
        break;
      case "warn":
        this.tone(220, 0.16, "sawtooth", 0.13);
        this.tone(180, 0.2, "sawtooth", 0.1, 0.12);
        break;
      case "alarm":
        this.tone(140, 0.5, "square", 0.18, 0, 70);
        this.tone(140, 0.5, "square", 0.18, 0.55, 70);
        break;
      default:
        break;
    }
  }

  toggle() {
    this.enabled = !this.enabled;
    localStorage.setItem(SOUND_KEY, this.enabled ? "1" : "0");
    if (this.enabled) this.play("confirm");
    return this.enabled;
  }
}
