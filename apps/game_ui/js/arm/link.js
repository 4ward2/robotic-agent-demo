/**
 * Same-origin bridge client.
 *
 * Static server: /api/health -> 404, link stays inactive (SIM).
 * Real CAN bridge: /api/health -> {bridge:"nero-can"} and /api/events SSE.
 */
export class ArmLink {
  constructor(options = {}) {
    this.onState = options.onState || (() => {});
    this.onStatus = options.onStatus || (() => {});
    this.onEvent = options.onEvent || (() => {});
    this.active = false;
    this.health = null;
    this.state = null;
    this.source = null;
    this.lastError = null;
    this.lastSend = 0;
    this.sendErrors = 0;
  }

  async detect() {
    try {
      const res = await fetch("/api/health", { cache: "no-store" });
      if (!res.ok) return false;
      const health = await res.json();
      if (!health?.bridge || !String(health.bridge).startsWith("nero")) return false;
      this.active = true;
      this.health = health;
      this.source = health.bridge;
      this.openEvents();
      this.onStatus({ phase: "detected", health });
      return true;
    } catch {
      return false;
    }
  }

  openEvents() {
    if (this.events) this.events.close();
    try {
      this.events = new EventSource("/api/events");
      this.events.onopen = () => {
        this.lastError = null;
        this.onStatus({ phase: "open", health: this.health });
      };
      this.events.onmessage = (event) => {
        try {
          const state = JSON.parse(event.data);
          if (state?.type !== "state") return;
          this.state = state;
          this.onState(state);
        } catch (err) {
          this.lastError = String(err);
        }
      };
      this.events.onerror = () => {
        this.lastError = "SSE disconnected";
        this.onStatus({ phase: "error", error: this.lastError });
      };
    } catch (err) {
      this.lastError = String(err);
      this.onStatus({ phase: "error", error: this.lastError });
    }
  }

  async sendIntent(payload) {
    if (!this.active) return false;
    const now = performance.now();
    if (now - this.lastSend < 45) return true;
    this.lastSend = now;
    try {
      const res = await fetch("/api/intent", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({
          ...payload,
          source: "vector7",
          ts: Date.now(),
        }),
        cache: "no-store",
      });
      if (!res.ok) {
        this.sendErrors += 1;
        if (this.sendErrors <= 3) this.onEvent("intent rejected", "bad");
      } else {
        this.sendErrors = 0;
      }
      return res.ok;
    } catch (err) {
      this.sendErrors += 1;
      if (this.sendErrors <= 3) this.onEvent(`intent failed: ${err}`, "bad");
      return false;
    }
  }

  async estop() {
    if (!this.active) return { ok: false, error: "link inactive" };
    try {
      const res = await fetch("/api/estop", { method: "POST", cache: "no-store" });
      return await res.json();
    } catch (err) {
      return { ok: false, error: String(err) };
    }
  }

  async clearEstop() {
    if (!this.active) return { ok: false, error: "link inactive" };
    try {
      const res = await fetch("/api/clear-estop", { method: "POST", cache: "no-store" });
      return await res.json();
    } catch (err) {
      return { ok: false, error: String(err) };
    }
  }

  async enable() {
    if (!this.active) return { ok: false, error: "link inactive" };
    try {
      const res = await fetch("/api/enable", { method: "POST", cache: "no-store" });
      return await res.json();
    } catch (err) {
      return { ok: false, error: String(err) };
    }
  }

  close() {
    this.events?.close();
    this.events = null;
    this.active = false;
  }
}
