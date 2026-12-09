import { JOINT_LIMITS, HOME_POSE, SPEED_GEARS } from "../data/actions.js";
import { computeFK, poseMillimeters } from "./kinematics.js";

const INITIAL_POSE = [26, -8, 18, 84, -46, 10, 0];
const RATES = [48, 36, 42, 46, 56, 56, 70];
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
const smoothstep = (t) => t * t * (3 - 2 * t);

export class ArmModel {
  constructor(options = {}) {
    this.onEvent = options.onEvent || (() => {});
    this.joints = [...INITIAL_POSE];
    this.targets = [...INITIAL_POSE];
    this.velocities = [0, 0, 0, 0, 0, 0, 0];
    this.gripper = 1;
    this.gripperTarget = 1;
    this.gear = 1;
    this.precision = false;
    this.deadman = false;
    this.estop = false;
    this.homePlan = null;
    this.state = "READY";
    this.status = "SIM";
    this.linkMode = false;
    this.remoteEnabled = false;
    this.remoteStatus = null;
    this.remotePose = null;
    this.faults = [];
    this.j7Locked = false;
    this.gripperAvailable = true;
    this.lastRemoteAt = 0;
    this.lastUpdate = performance.now();
    this.fk = computeFK(this.joints);
    this.targetFk = computeFK(this.targets);
    this.pose = poseMillimeters(this.fk);
    this.targetPose = poseMillimeters(this.targetFk);
    this.tcpError = 0;
  }

  get speedScale() {
    return SPEED_GEARS[this.gear] || 0.35;
  }

  setGear(index) {
    this.gear = clamp(index, 0, SPEED_GEARS.length - 1);
    this.onEvent("gear", `速度档 ${this.gear + 1} / ${Math.round(this.speedScale * 100)}%`, "info");
  }

  gearUp() {
    if (this.gear < SPEED_GEARS.length - 1) this.setGear(this.gear + 1);
  }

  gearDown() {
    if (this.gear > 0) this.setGear(this.gear - 1);
  }

  syncTarget() {
    this.targets = [...this.joints];
    this.homePlan = null;
    this.state = "SAFE";
    this.onEvent("sync", "目标已同步到实测位置", "good");
  }

  pause() {
    this.targets = [...this.joints];
    this.homePlan = null;
    this.state = "SAFE";
  }

  softStop() {
    this.targets = [...this.joints];
    this.homePlan = null;
    this.state = "STOP";
    this.onEvent("softstop", "软停：目标推进已停止", "warn");
  }

  toggleGripper() {
    this.gripperTarget = this.gripperTarget > 0.5 ? 0 : 1;
    this.onEvent("grip", this.gripperTarget > 0.5 ? "夹爪打开" : "夹爪闭合", "info");
  }

  requestHome() {
    if (this.estop) return false;
    if (!this.deadman) {
      this.onEvent("home-denied", "归位需要按住安全杆", "warn");
      return false;
    }
    const from = [...this.targets];
    const to = [...HOME_POSE];
    if (this.j7Locked) to[6] = this.joints[6];
    this.homePlan = {
      from,
      to,
      t: 0,
      duration: 2.4,
    };
    this.state = "AUTO";
    this.onEvent("home", "AUTO PLAN · 平滑归位轨迹已生成", "good");
    return true;
  }

  applyRemoteState(state) {
    const q = Array.isArray(state?.jointsDeg) ? state.jointsDeg : null;
    if (!q || q.length < 7 || !q.every((v) => Number.isFinite(Number(v)))) return false;
    const now = performance.now();
    const dt = Math.max(0.02, (now - (this.lastRemoteAt || now - 50)) / 1000);
    const prev = this.joints;
    this.linkMode = true;
    this.lastRemoteAt = now;
    this.joints = q.slice(0, 7).map(Number);
    this.remoteEnabled = Boolean(state.enabled);
    this.remoteStatus = state.status || state.mode || "LINK";
    this.faults = Array.isArray(state.faults) ? state.faults.slice() : [];
    this.j7Locked = Boolean(state.j7Hold);
    this.gripperAvailable = state.gripperAvailable !== false;
    this.remotePose = state.pose && Number.isFinite(Number(state.pose.x)) ? state.pose : null;
    this.velocities = this.joints.map((v, i) => (v - (prev[i] ?? v)) / dt);
    if (state.bridge === "nero-direct") {
      const target = state.targetsDeg;
      this.targets = Array.isArray(target) && target.length === 7 && target.every(Number.isFinite)
        ? [...target] : [...this.joints];
      const gear = SPEED_GEARS.indexOf(state.speed / 100);
      if (gear >= 0) this.gear = gear;
    } else if (!this.deadman || this.targets.length !== 7) {
      this.targets = [...this.joints];
    }
    if (this.j7Locked) this.targets[6] = this.joints[6];
    this.fk = computeFK(this.joints);
    this.targetFk = computeFK(this.targets);
    this.pose = this.remotePose
      ? {
          x: Number(this.remotePose.x), y: Number(this.remotePose.y), z: Number(this.remotePose.z),
          rx: Number(this.remotePose.rx), ry: Number(this.remotePose.ry), rz: Number(this.remotePose.rz),
        }
      : poseMillimeters(this.fk);
    this.targetPose = poseMillimeters(this.targetFk);
    this.tcpError = Math.hypot(
      this.pose.x - this.targetPose.x,
      this.pose.y - this.targetPose.y,
      this.pose.z - this.targetPose.z,
    );
    this.estop = Boolean(state.estop);
    if (this.estop) this.state = "E-STOP";
    else if (!state.connected) this.state = "LINK DOWN";
    else if (this.remoteEnabled) this.state = "ENABLED";
    else this.state = "DISABLED";
    this.status = "LINK";
    return true;
  }

  triggerEstop(source = "software") {
    if (this.estop) return;
    this.estop = true;
    this.homePlan = null;
    this.targets = [...this.joints];
    this.state = "E-STOP";
    this.onEvent("estop", `急停锁止 (${source})`, "bad");
  }

  resetEstop() {
    this.estop = false;
    this.targets = [...this.joints];
    this.state = "SAFE";
    this.onEvent("estop-reset", "软件急停锁已解除", "good");
  }

  setPrecision(value) {
    this.precision = Boolean(value);
  }

  update(dt, actions, opts = {}) {
    const allowMotion = opts.allowMotion !== false;
    const deadman = Boolean(opts.deadman);
    this.deadman = deadman;
    this.precision = Boolean(opts.precision);

    if (this.linkMode) {
      this.updateLink(dt, actions, allowMotion, deadman);
      return;
    }

    if (this.estop) {
      this.targets = [...this.joints];
      this.homePlan = null;
      this.state = "E-STOP";
    } else if (this.homePlan) {
      if (!deadman || !allowMotion) {
        this.homePlan = null;
        this.targets = [...this.joints];
        this.state = "SAFE";
        this.onEvent("home-abort", "归位中止：安全杆已释放", "warn");
      } else {
        this.homePlan.t += dt;
        const t = clamp(this.homePlan.t / this.homePlan.duration, 0, 1);
        const e = smoothstep(t);
        this.targets = this.homePlan.from.map((v, i) => v + (this.homePlan.to[i] - v) * e);
        this.state = "AUTO";
        if (t >= 1) {
          this.homePlan = null;
          this.state = "SAFE";
          this.onEvent("home-done", "归位完成，目标已锁定", "good");
        }
      }
    } else if (allowMotion && deadman) {
      const scale = this.speedScale * (this.precision ? 0.35 : 1);
      for (let i = 0; i < 7; i += 1) {
        const value = actions[`j${i + 1}`] || 0;
        if (value) {
          this.targets[i] += value * RATES[i] * scale * dt;
        }
        const [lo, hi] = JOINT_LIMITS[i];
        this.targets[i] = clamp(this.targets[i], lo + 0.8, hi - 0.8);
      }
      this.state = "LIVE";
      void scale;
    } else {
      this.targets = [...this.joints];
      this.state = this.state === "STOP" ? "STOP" : "SAFE";
    }

    const follow = 1 - Math.exp(-dt * 9);
    for (let i = 0; i < 7; i += 1) {
      const before = this.joints[i];
      this.joints[i] += (this.targets[i] - this.joints[i]) * follow;
      this.velocities[i] = (this.joints[i] - before) / Math.max(dt, 1e-4);
    }

    this.gripper += (this.gripperTarget - this.gripper) * (1 - Math.exp(-dt * 12));

    this.fk = computeFK(this.joints);
    this.targetFk = computeFK(this.targets);
    this.pose = poseMillimeters(this.fk);
    this.targetPose = poseMillimeters(this.targetFk);
    this.tcpError = Math.hypot(
      this.pose.x - this.targetPose.x,
      this.pose.y - this.targetPose.y,
      this.pose.z - this.targetPose.z,
    );
  }

  updateLink(dt, actions, allowMotion, deadman) {
    if (this.estop) {
      this.targets = [...this.joints];
      this.homePlan = null;
      this.state = "E-STOP";
    } else if (this.homePlan) {
      if (!deadman || !allowMotion) {
        this.homePlan = null;
        this.targets = [...this.joints];
        this.state = "SAFE";
        this.onEvent("home-abort", "归位中止：安全杆已释放", "warn");
      } else {
        this.homePlan.t += dt;
        const t = clamp(this.homePlan.t / this.homePlan.duration, 0, 1);
        const e = smoothstep(t);
        this.targets = this.homePlan.from.map((v, i) => v + (this.homePlan.to[i] - v) * e);
        this.state = "AUTO";
        if (t >= 1) {
          this.homePlan = null;
          this.onEvent("home-done", "归位轨迹已下发，等待真实到位", "good");
        }
      }
    } else if (allowMotion && deadman) {
      const scale = this.speedScale * (this.precision ? 0.35 : 1);
      for (let i = 0; i < 7; i += 1) {
        const value = actions[`j${i + 1}`] || 0;
        if (value) this.targets[i] += value * RATES[i] * scale * dt;
        const [lo, hi] = JOINT_LIMITS[i];
        this.targets[i] = clamp(this.targets[i], lo + 0.8, hi - 0.8);
      }
      this.state = "LIVE";
    } else {
      this.targets = [...this.joints];
      this.state = this.remoteEnabled ? "ENABLED" : "DISABLED";
    }
    if (this.j7Locked) this.targets[6] = this.joints[6];
    this.fk = computeFK(this.joints);
    this.targetFk = computeFK(this.targets);
    if (!this.remotePose) this.pose = poseMillimeters(this.fk);
    this.targetPose = poseMillimeters(this.targetFk);
    this.tcpError = Math.hypot(
      this.pose.x - this.targetPose.x,
      this.pose.y - this.targetPose.y,
      this.pose.z - this.targetPose.z,
    );
  }

  telemetry() {
    return {
      joints: this.joints,
      targets: this.targets,
      velocities: this.velocities,
      pose: this.pose,
      gripper: this.gripper,
      gripperTarget: this.gripperTarget,
      gear: this.gear,
      speedScale: this.speedScale,
      state: this.state,
      estop: this.estop,
      tcpError: this.tcpError,
      status: this.status,
      fk: this.fk,
      targetFk: this.targetFk,
      maxError: Math.max(...this.joints.map((v, i) => Math.abs(v - this.targets[i]))),
      linkMode: this.linkMode,
      remoteEnabled: this.remoteEnabled,
      remoteStatus: this.remoteStatus,
      faults: this.faults,
      j7Locked: this.j7Locked,
      gripperAvailable: this.gripperAvailable,
    };
  }
}

export { INITIAL_POSE, RATES };
