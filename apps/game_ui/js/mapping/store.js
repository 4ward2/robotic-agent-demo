import { ACTION_BY_ID, ACTIONS } from "../data/actions.js";
import { planDefaultBindings, validatePlan, makeBinding } from "../input/auto-planner.js";

const STORAGE_KEY = "vector7.mapping.v1";

function sanitizeBinding(raw) {
  if (!raw || typeof raw !== "object") return null;
  if (!ACTION_BY_ID[raw.action]) return null;
  if (!["pad", "kb", "mouse", "vstick", "special"].includes(raw.source)) return null;
  if (typeof raw.input !== "string" || !raw.input) return null;
  return {
    id: String(raw.id || `import-${Math.random().toString(36).slice(2)}`),
    action: raw.action,
    source: raw.source,
    input: raw.input,
    kind: raw.kind || "button",
    scale: raw.scale === -1 ? -1 : 1,
    note: String(raw.note || ""),
  };
}

export class MappingStore {
  constructor() {
    this.listeners = new Set();
    this.state = this.load();
  }

  load() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (raw) {
        const parsed = JSON.parse(raw);
        const bindings = Array.isArray(parsed.bindings) ? parsed.bindings.map(sanitizeBinding).filter(Boolean) : [];
        if (bindings.length) {
          return {
            version: 1,
            family: parsed.family || "xbox",
            profileName: parsed.profileName || "CUSTOM / OPERATOR",
            bindings,
            updatedAt: parsed.updatedAt || Date.now(),
          };
        }
      }
    } catch (err) {
      console.warn("[mapping] load failed", err);
    }
    const plan = planDefaultBindings("xbox");
    return {
      version: 1,
      family: "xbox",
      profileName: "XBOX / BALANCED",
      bindings: plan.bindings,
      updatedAt: Date.now(),
    };
  }

  save(silent = false) {
    this.state.updatedAt = Date.now();
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(this.state));
    } catch (err) {
      console.warn("[mapping] save failed", err);
    }
    if (!silent) this.emit();
  }

  subscribe(fn) {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  }

  emit() {
    for (const fn of this.listeners) {
      try { fn(this.state); } catch (err) { console.error(err); }
    }
  }

  setFamily(family, profileName) {
    this.state.family = family;
    if (profileName) this.state.profileName = profileName;
    this.save();
  }

  get bindings() {
    return this.state.bindings;
  }

  get family() {
    return this.state.family;
  }

  forAction(action) {
    return this.state.bindings.filter((b) => b.action === action);
  }

  findInput(source, input, excludeId = null) {
    return this.state.bindings.find(
      (b) => b.source === source && b.input === input && b.id !== excludeId,
    );
  }

  conflicts() {
    return validatePlan(this.state.bindings);
  }

  addBinding(action, source, input, opts = {}) {
    if (!ACTION_BY_ID[action]) return { ok: false, reason: "unknown-action" };
    const existing = this.findInput(source, input);
    if (existing && existing.action !== action && !opts.replace) {
      return { ok: false, reason: "conflict", conflict: existing };
    }
    if (existing && opts.replace) {
      this.state.bindings = this.state.bindings.filter((b) => b.id !== existing.id);
    }
    const binding = makeBinding(action, source, input, opts);
    this.state.bindings.push(binding);
    this.save();
    return { ok: true, binding };
  }

  removeBinding(id) {
    const before = this.state.bindings.length;
    this.state.bindings = this.state.bindings.filter((b) => b.id !== id);
    if (this.state.bindings.length !== before) this.save();
  }

  updateBinding(id, patch) {
    const binding = this.state.bindings.find((b) => b.id === id);
    if (!binding) return;
    Object.assign(binding, patch);
    this.save();
  }

  resetAction(action) {
    const plan = planDefaultBindings(this.state.family).bindings.filter((b) => b.action === action);
    this.state.bindings = this.state.bindings.filter((b) => b.action !== action);
    this.state.bindings.push(...plan);
    this.save();
  }

  resetAll() {
    const plan = planDefaultBindings(this.state.family);
    this.state.bindings = plan.bindings;
    this.state.profileName = `${this.state.family.toUpperCase()} / BALANCED`;
    this.save();
  }

  replaceAll(bindings, profileName = "CUSTOM / OPERATOR") {
    const clean = bindings.map(sanitizeBinding).filter(Boolean);
    if (!clean.length) return false;
    this.state.bindings = clean;
    this.state.profileName = profileName;
    this.save();
    return true;
  }

  exportJSON() {
    return JSON.stringify({
      format: "vector7.mapping",
      version: 1,
      exportedAt: new Date().toISOString(),
      family: this.state.family,
      profileName: this.state.profileName,
      bindings: this.state.bindings,
    }, null, 2);
  }

  importJSON(text) {
    try {
      const parsed = JSON.parse(text);
      const raw = Array.isArray(parsed) ? parsed : parsed.bindings;
      if (!Array.isArray(raw)) return { ok: false, reason: "格式错误：缺少 bindings 数组" };
      const clean = raw.map(sanitizeBinding).filter(Boolean);
      if (clean.length < 3) return { ok: false, reason: "有效绑定太少" };
      this.state.bindings = clean;
      if (parsed.family) this.state.family = parsed.family;
      this.state.profileName = parsed.profileName || "IMPORTED / OPERATOR";
      this.save();
      return { ok: true, count: clean.length };
    } catch (err) {
      return { ok: false, reason: `JSON 解析失败：${err.message}` };
    }
  }

  stats() {
    return {
      total: this.state.bindings.length,
      conflicts: this.conflicts().length,
      actions: new Set(this.state.bindings.map((b) => b.action)).size,
      totalActions: ACTIONS.length,
    };
  }
}

export { STORAGE_KEY };
