const TAU = Math.PI * 2;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

function mix(a, b, t) {
  return a + (b - a) * t;
}

export class ArmRenderer {
  constructor(canvas, model) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.model = model;
    this.camera = {
      yaw: 108 * (Math.PI / 180),
      pitch: 17 * (Math.PI / 180),
      distance: 2.16,
      target: { x: 0, y: 0.04, z: 0.44 },
    };
    this.homeCamera = { ...this.camera, target: { ...this.camera.target } };
    this.trail = [];
    this.particles = [];
    this.time = 0;
    this.centerXRatio = 0.505;
    this.reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    this.dpr = 1;
    this.width = 0;
    this.height = 0;
    this.resize();
    this.makeParticles();
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(canvas);
  }

  resize() {
    const rect = this.canvas.getBoundingClientRect();
    this.dpr = Math.min(window.devicePixelRatio || 1, 2);
    this.width = Math.max(1, Math.floor(rect.width));
    this.height = Math.max(1, Math.floor(rect.height));
    this.canvas.width = Math.floor(this.width * this.dpr);
    this.canvas.height = Math.floor(this.height * this.dpr);
    this.ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);
  }

  makeParticles() {
    this.particles = Array.from({ length: this.reducedMotion ? 18 : 46 }, () => ({
      x: (Math.random() - 0.5) * 2.4,
      y: (Math.random() - 0.5) * 1.8,
      z: Math.random() * 1.4,
      size: 0.5 + Math.random() * 1.4,
      speed: 0.01 + Math.random() * 0.03,
      phase: Math.random() * TAU,
    }));
  }

  get basis() {
    const { yaw, pitch } = this.camera;
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const toCam = { x: cp * cy, y: cp * sy, z: sp };
    const forward = { x: -toCam.x, y: -toCam.y, z: -toCam.z };
    const worldUp = { x: 0, y: 0, z: 1 };
    const right = {
      x: forward.y * worldUp.z - forward.z * worldUp.y,
      y: forward.z * worldUp.x - forward.x * worldUp.z,
      z: forward.x * worldUp.y - forward.y * worldUp.x,
    };
    const rl = Math.hypot(right.x, right.y, right.z) || 1;
    right.x /= rl; right.y /= rl; right.z /= rl;
    const up = {
      x: right.y * forward.z - right.z * forward.y,
      y: right.z * forward.x - right.x * forward.z,
      z: right.x * forward.y - right.y * forward.x,
    };
    return { forward, right, up };
  }

  project(p, camera = this.camera) {
    const { forward, right, up } = this.basis;
    const dx = p.x - camera.target.x;
    const dy = p.y - camera.target.y;
    const dz = p.z - camera.target.z;
    const sx = dx * right.x + dy * right.y + dz * right.z;
    const sy = dx * up.x + dy * up.y + dz * up.z;
    const depth = camera.distance + dx * forward.x + dy * forward.y + dz * forward.z;
    const focal = Math.min(this.width, this.height) * 1.2;
    const scale = focal / Math.max(0.2, depth);
    const cx = this.width * this.centerXRatio;
    const cy = this.height * 0.5;
    return {
      x: cx + sx * scale,
      y: cy - sy * scale,
      depth,
      scale,
    };
  }

  orbit(dx, dy) {
    this.camera.yaw -= dx * 0.005;
    this.camera.pitch = clamp(this.camera.pitch + dy * 0.0035, 6 * (Math.PI / 180), 62 * (Math.PI / 180));
  }

  zoom(delta) {
    this.camera.distance = clamp(this.camera.distance * (1 + delta * 0.0011), 1.65, 4.4);
  }

  resetCamera() {
    this.camera.yaw = this.homeCamera.yaw;
    this.camera.pitch = this.homeCamera.pitch;
    this.camera.distance = this.homeCamera.distance;
    this.camera.target = { ...this.homeCamera.target };
  }

  clearTrail() {
    this.trail = [];
  }

  addTrailPoint() {
    const tcp = this.model.fk.tcp;
    const last = this.trail[this.trail.length - 1];
    if (!last || Math.hypot(tcp.x - last.x, tcp.y - last.y, tcp.z - last.z) > 0.0022) {
      this.trail.push({ x: tcp.x, y: tcp.y, z: tcp.z, at: this.time });
      if (this.trail.length > 130) this.trail.shift();
    }
  }

  draw() {
    const ctx = this.ctx;
    const w = this.width;
    const h = this.height;
    this.time += 1 / 60;
    this.addTrailPoint();

    ctx.clearRect(0, 0, w, h);
    this.drawBackdrop(ctx, w, h);
    this.drawFloor(ctx);
    this.drawCage(ctx);
    this.drawShadow(ctx);
    this.drawGhost(ctx);
    this.drawArm(ctx);
    this.drawTrail(ctx);
    this.drawGripper(ctx);
    this.drawCrosshairs(ctx);
    this.drawParticles(ctx);
    this.drawWorldLabels(ctx);
  }

  drawBackdrop(ctx, w, h) {
    const g = ctx.createLinearGradient(0, 0, 0, h);
    g.addColorStop(0, "#050b0e");
    g.addColorStop(0.44, "#081115");
    g.addColorStop(0.72, "#070e11");
    g.addColorStop(1, "#04080a");
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, w, h);

    const bx = this.project({ x: 0, y: 0, z: 0.4 });
    const glow = ctx.createRadialGradient(bx.x, bx.y, 0, bx.x, bx.y, Math.min(w, h) * 0.58);
    glow.addColorStop(0, "rgba(24, 63, 70, 0.22)");
    glow.addColorStop(0.45, "rgba(12, 34, 40, 0.1)");
    glow.addColorStop(1, "rgba(0, 0, 0, 0)");
    ctx.fillStyle = glow;
    ctx.fillRect(0, 0, w, h);

    // distant hangar arcs
    ctx.save();
    ctx.strokeStyle = "rgba(72, 120, 128, 0.075)";
    ctx.lineWidth = 1;
    for (let i = 1; i <= 4; i += 1) {
      ctx.beginPath();
      ctx.arc(bx.x, bx.y, Math.min(w, h) * (0.23 + i * 0.1), Math.PI * 0.08, Math.PI * 0.92);
      ctx.stroke();
    }
    ctx.restore();

    // horizon line
    const horizon = h * 0.635;
    const hg = ctx.createLinearGradient(0, 0, w, 0);
    hg.addColorStop(0, "rgba(80, 130, 138, 0)");
    hg.addColorStop(0.3, "rgba(80, 130, 138, 0.1)");
    hg.addColorStop(0.7, "rgba(80, 130, 138, 0.1)");
    hg.addColorStop(1, "rgba(80, 130, 138, 0)");
    ctx.fillStyle = hg;
    ctx.fillRect(0, horizon, w, 1);
  }

  drawFloor(ctx) {
    const R = 1.75;
    const step = 0.1;
    ctx.save();
    ctx.lineWidth = 1;
    for (let x = -R; x <= R + 1e-6; x += step) {
      const major = Math.abs(x % 0.5) < 1e-6;
      const p1 = this.project({ x, y: -R, z: 0 });
      const p2 = this.project({ x, y: R, z: 0 });
      if (p1.depth < 0.3 || p2.depth < 0.3) continue;
      ctx.strokeStyle = major ? "rgba(83, 136, 144, 0.14)" : "rgba(83, 136, 144, 0.055)";
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }
    for (let y = -R; y <= R + 1e-6; y += step) {
      const major = Math.abs(y % 0.5) < 1e-6;
      const p1 = this.project({ x: -R, y, z: 0 });
      const p2 = this.project({ x: R, y, z: 0 });
      if (p1.depth < 0.3 || p2.depth < 0.3) continue;
      ctx.strokeStyle = major ? "rgba(83, 136, 144, 0.14)" : "rgba(83, 136, 144, 0.055)";
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    }

    this.drawFloorRing(ctx, 0.62, "rgba(255, 176, 31, 0.26)", [4, 7]);
    this.drawFloorRing(ctx, 0.95, "rgba(79, 227, 255, 0.13)", [2, 8]);
    this.drawFloorRing(ctx, 1.35, "rgba(79, 227, 255, 0.055)", [1, 12]);
    ctx.restore();
  }

  drawFloorRing(ctx, radius, color, dash) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.setLineDash(dash);
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i <= 72; i += 1) {
      const a = (i / 72) * TAU;
      const p = this.project({ x: Math.cos(a) * radius, y: Math.sin(a) * radius, z: 0.002 });
      if (i === 0) ctx.moveTo(p.x, p.y);
      else ctx.lineTo(p.x, p.y);
    }
    ctx.stroke();
    ctx.restore();
  }

  drawCage(ctx) {
    const corners = [
      { x: -0.88, y: -0.62 },
      { x: 0.88, y: -0.62 },
      { x: 0.88, y: 0.98 },
      { x: -0.88, y: 0.98 },
    ];
    ctx.save();
    ctx.strokeStyle = "rgba(95, 143, 152, 0.09)";
    ctx.lineWidth = 1;
    for (const c of corners) {
      const a = this.project({ x: c.x, y: c.y, z: 0 });
      const b = this.project({ x: c.x, y: c.y, z: 1.15 });
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
      ctx.fillStyle = "rgba(255, 176, 31, 0.35)";
      ctx.fillRect(b.x - 1.5, b.y - 1.5, 3, 3);
    }
    ctx.strokeStyle = "rgba(95, 143, 152, 0.045)";
    for (let i = 0; i < 4; i += 1) {
      const a = this.project({ x: corners[i].x, y: corners[i].y, z: 1.15 });
      const b = this.project({ x: corners[(i + 1) % 4].x, y: corners[(i + 1) % 4].y, z: 1.15 });
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    ctx.restore();
  }

  drawShadow(ctx) {
    const fk = this.model.fk;
    ctx.save();
    const base = this.project({ x: 0, y: 0, z: 0 });
    const bg = ctx.createRadialGradient(base.x, base.y, 0, base.x, base.y, 120 * (base.scale / 420));
    bg.addColorStop(0, "rgba(0, 0, 0, 0.5)");
    bg.addColorStop(1, "rgba(0, 0, 0, 0)");
    ctx.fillStyle = bg;
    ctx.beginPath();
    ctx.ellipse(base.x, base.y, 150 * (base.scale / 460), 42 * (base.scale / 460), 0, 0, TAU);
    ctx.fill();

    ctx.fillStyle = "rgba(0, 0, 0, 0.22)";
    for (const p of fk.points) {
      if (p.z < 0.05) continue;
      const fp = this.project({ x: p.x * 0.92, y: p.y * 0.92, z: 0 });
      const alpha = clamp(0.26 - p.z * 0.12, 0.05, 0.22);
      ctx.globalAlpha = alpha;
      ctx.beginPath();
      ctx.ellipse(fp.x, fp.y, 10 * (fp.scale / 460), 4 * (fp.scale / 460), 0, 0, TAU);
      ctx.fill();
    }
    ctx.restore();
  }

  drawGhost(ctx) {
    const fk = this.model.targetFk;
    if (!fk?.points) return;
    ctx.save();
    ctx.strokeStyle = "rgba(255, 176, 31, 0.22)";
    ctx.lineWidth = 1;
    ctx.setLineDash([3, 6]);
    ctx.beginPath();
    for (let i = 1; i < fk.points.length; i += 1) {
      const a = this.project(fk.points[i - 1]);
      const b = this.project(fk.points[i]);
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
    }
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
  }

  drawArm(ctx) {
    const fk = this.model.fk;
    const pts = fk.points.map((p) => this.project(p));
    const widths = [0.11, 0.095, 0.065, 0.06, 0.05, 0.038, 0.032, 0.026];
    const moving = this.model.velocities.some((v) => Math.abs(v) > 2.5);

    // base pedestal
    const b0 = this.project({ x: 0, y: 0, z: 0 });
    const b1 = this.project({ x: 0, y: 0, z: 0.14 });
    const baseW = Math.max(10, 0.09 * b1.scale);
    ctx.save();
    ctx.fillStyle = "#0c171b";
    ctx.strokeStyle = "#2b444b";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(b0.x - baseW, b0.y);
    ctx.lineTo(b1.x - baseW * 0.78, b1.y);
    ctx.lineTo(b1.x + baseW * 0.78, b1.y);
    ctx.lineTo(b0.x + baseW, b0.y);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#122228";
    ctx.beginPath();
    ctx.ellipse(b1.x, b1.y, baseW * 0.78, baseW * 0.27, 0, 0, TAU);
    ctx.fill();
    ctx.stroke();
    ctx.strokeStyle = "rgba(255, 176, 31, 0.4)";
    ctx.beginPath();
    ctx.ellipse(b1.x, b1.y, baseW * 0.58, baseW * 0.18, 0, 0, TAU);
    ctx.stroke();
    ctx.restore();

    for (let i = 1; i < pts.length - 1; i += 1) {
      const a = pts[i];
      const b = pts[i + 1];
      const wpx = Math.max(4, widths[i] * ((a.scale + b.scale) / 2));
      const grad = ctx.createLinearGradient(a.x, a.y, b.x, b.y);
      grad.addColorStop(0, i < 4 ? "#3c555d" : "#334a51");
      grad.addColorStop(0.52, i < 4 ? "#243a41" : "#20343a");
      grad.addColorStop(1, "#16262c");
      ctx.save();
      ctx.lineCap = "round";
      ctx.strokeStyle = "#060d10";
      ctx.lineWidth = wpx + 5;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
      ctx.strokeStyle = grad;
      ctx.lineWidth = wpx;
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
      ctx.strokeStyle = "rgba(190, 222, 228, 0.12)";
      ctx.lineWidth = Math.max(1, wpx * 0.16);
      ctx.beginPath();
      ctx.moveTo(mix(a.x, b.x, 0.08), mix(a.y, b.y, 0.08));
      ctx.lineTo(mix(a.x, b.x, 0.92), mix(a.y, b.y, 0.92));
      ctx.stroke();
      ctx.restore();
    }

    for (let i = 1; i < pts.length - 1; i += 1) {
      const p = pts[i];
      const active = Math.abs(this.model.velocities[i - 1] || 0) > 2.5;
      const r = Math.max(3.5, 0.027 * p.scale);
      ctx.save();
      ctx.fillStyle = "#0b1519";
      ctx.strokeStyle = "#5f7d84";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, TAU);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = active ? "#ffb01f" : "#86a2a8";
      ctx.beginPath();
      ctx.arc(p.x, p.y, Math.max(1.5, r * 0.32), 0, TAU);
      ctx.fill();
      if (active) {
        ctx.strokeStyle = "rgba(255, 176, 31, 0.35)";
        ctx.beginPath();
        ctx.arc(p.x, p.y, r + 4, 0, TAU);
        ctx.stroke();
      }
      ctx.restore();
    }

    if (moving) {
      const tcp = pts[pts.length - 1];
      ctx.save();
      ctx.strokeStyle = "rgba(255, 176, 31, 0.18)";
      ctx.setLineDash([1, 6]);
      ctx.beginPath();
      ctx.arc(tcp.x, tcp.y, 28 + Math.sin(this.time * 4) * 3, 0, TAU);
      ctx.stroke();
      ctx.restore();
    }

    // base axes
    const origin = { x: 0, y: 0, z: 0.16 };
    const axisLen = 0.16;
    const axes = [
      { p: { x: axisLen, y: 0, z: 0.16 }, c: "rgba(255, 112, 104, 0.7)", label: "X" },
      { p: { x: 0, y: axisLen, z: 0.16 }, c: "rgba(140, 225, 106, 0.65)", label: "Y" },
      { p: { x: 0, y: 0, z: 0.16 + axisLen }, c: "rgba(101, 168, 255, 0.7)", label: "Z" },
    ];
    const o = this.project(origin);
    ctx.save();
    for (const ax of axes) {
      const q = this.project(ax.p);
      ctx.strokeStyle = ax.c;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(o.x, o.y);
      ctx.lineTo(q.x, q.y);
      ctx.stroke();
      ctx.fillStyle = ax.c;
      ctx.font = "8px Cascadia Mono, Consolas, monospace";
      ctx.fillText(ax.label, q.x + 3, q.y + 3);
    }
    ctx.restore();
  }

  drawTrail(ctx) {
    if (this.trail.length < 2) return;
    ctx.save();
    ctx.lineWidth = 1.4;
    ctx.lineCap = "round";
    const now = this.time;
    for (let i = 1; i < this.trail.length; i += 1) {
      const a = this.trail[i - 1];
      const b = this.trail[i];
      const age = now - b.at;
      const alpha = clamp(0.34 - age * 0.012, 0, 0.3);
      if (alpha <= 0) continue;
      const pa = this.project(a);
      const pb = this.project(b);
      ctx.strokeStyle = `rgba(255, 176, 31, ${alpha})`;
      ctx.beginPath();
      ctx.moveTo(pa.x, pa.y);
      ctx.lineTo(pb.x, pb.y);
      ctx.stroke();
    }
    ctx.restore();
    this.trail = this.trail.filter((p) => now - p.at < 24);
  }

  drawGripper(ctx) {
    const fk = this.model.fk;
    const tcp = fk.tcp;
    const grip = this.model.gripper;
    const opening = 0.014 + grip * 0.026;
    const base = {
      x: tcp.x - fk.toolAxis.x * 0.035,
      y: tcp.y - fk.toolAxis.y * 0.035,
      z: tcp.z - fk.toolAxis.z * 0.035,
    };
    const a = {
      x: base.x + fk.fingerAxis.x * opening + fk.toolAxis.x * 0.035,
      y: base.y + fk.fingerAxis.y * opening + fk.toolAxis.y * 0.035,
      z: base.z + fk.fingerAxis.z * opening + fk.toolAxis.z * 0.035,
    };
    const b = {
      x: base.x - fk.fingerAxis.x * opening + fk.toolAxis.x * 0.035,
      y: base.y - fk.fingerAxis.y * opening + fk.toolAxis.y * 0.035,
      z: base.z - fk.fingerAxis.z * opening + fk.toolAxis.z * 0.035,
    };
    const pa = this.project(a);
    const pb = this.project(b);
    const p0 = this.project(base);
    const pt = this.project(tcp);
    ctx.save();
    ctx.lineCap = "round";
    ctx.strokeStyle = "#0a1216";
    ctx.lineWidth = 8;
    ctx.beginPath();
    ctx.moveTo(pa.x, pa.y);
    ctx.lineTo(pt.x + (pa.x - pt.x) * 0.35, pt.y + (pa.y - pt.y) * 0.35);
    ctx.moveTo(pb.x, pb.y);
    ctx.lineTo(pt.x + (pb.x - pt.x) * 0.35, pt.y + (pb.y - pt.y) * 0.35);
    ctx.stroke();
    ctx.strokeStyle = "#8aa3a9";
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.moveTo(pa.x, pa.y);
    ctx.lineTo(pt.x + (pa.x - pt.x) * 0.35, pt.y + (pa.y - pt.y) * 0.35);
    ctx.moveTo(pb.x, pb.y);
    ctx.lineTo(pt.x + (pb.x - pt.x) * 0.35, pt.y + (pb.y - pt.y) * 0.35);
    ctx.stroke();
    ctx.fillStyle = "#4a666e";
    ctx.beginPath();
    ctx.arc(p0.x, p0.y, 5, 0, TAU);
    ctx.fill();
    ctx.restore();
  }

  drawCrosshairs(ctx) {
    const actual = this.project(this.model.fk.tcp);
    const target = this.project(this.model.targetFk.tcp);
    ctx.save();
    ctx.strokeStyle = "rgba(79, 227, 255, 0.8)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(actual.x, actual.y, 9, 0, TAU);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(actual.x - 15, actual.y); ctx.lineTo(actual.x - 5, actual.y);
    ctx.moveTo(actual.x + 5, actual.y); ctx.lineTo(actual.x + 15, actual.y);
    ctx.moveTo(actual.x, actual.y - 15); ctx.lineTo(actual.x, actual.y - 5);
    ctx.moveTo(actual.x, actual.y + 5); ctx.lineTo(actual.x, actual.y + 15);
    ctx.stroke();
    ctx.fillStyle = "rgba(79, 227, 255, 0.9)";
    ctx.fillRect(actual.x - 1.5, actual.y - 1.5, 3, 3);
    ctx.font = "8px Cascadia Mono, Consolas, monospace";
    ctx.fillStyle = "rgba(79, 227, 255, 0.7)";
    ctx.fillText("TCP", actual.x + 13, actual.y - 10);

    if (this.model.tcpError > 0.8) {
      ctx.strokeStyle = "rgba(255, 176, 31, 0.55)";
      ctx.setLineDash([2, 4]);
      ctx.strokeRect(target.x - 11, target.y - 11, 22, 22);
      ctx.setLineDash([]);
      ctx.strokeStyle = "rgba(255, 176, 31, 0.2)";
      ctx.beginPath();
      ctx.moveTo(actual.x, actual.y);
      ctx.lineTo(target.x, target.y);
      ctx.stroke();
    }
    ctx.restore();
  }

  drawParticles(ctx) {
    ctx.save();
    for (const p of this.particles) {
      const t = this.time * p.speed + p.phase;
      const wp = {
        x: p.x + Math.sin(t) * 0.06,
        y: p.y + Math.cos(t * 0.8) * 0.04,
        z: (p.z + this.time * p.speed * 0.5) % 1.4,
      };
      const sp = this.project(wp);
      if (sp.depth < 0.3) continue;
      ctx.fillStyle = `rgba(142, 196, 203, ${0.05 + (p.size / 2) * 0.1})`;
      ctx.fillRect(sp.x, sp.y, p.size, p.size);
    }
    ctx.restore();
  }

  drawWorldLabels(ctx) {
    const base = this.project({ x: 0, y: 0, z: 0 });
    ctx.save();
    ctx.font = "8px Cascadia Mono, Consolas, monospace";
    ctx.fillStyle = "rgba(112, 142, 148, 0.55)";
    ctx.fillText("ORIGIN / A-07", base.x + 18, base.y + 22);
    ctx.fillStyle = "rgba(255, 176, 31, 0.45)";
    ctx.fillText("R 0.86 m", base.x + 86, base.y + 7);
    ctx.fillStyle = "rgba(92, 130, 138, 0.36)";
    ctx.fillText("WORKCELL // SIMULATION", this.width * 0.505 - 86, this.height * 0.79);
    ctx.restore();
  }
}
