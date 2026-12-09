import test from "node:test";
import assert from "node:assert/strict";

import { ACTIONS } from "../js/data/actions.js";
import { planDefaultBindings, validatePlan } from "../js/input/auto-planner.js";
import { bindingLabel, detectFamily, keyLabel } from "../js/input/glyphs.js";
import { computeFK, poseMillimeters } from "../js/arm/kinematics.js";
import { ArmModel } from "../js/arm/model.js";
import { tutorialStepsFor } from "../js/data/tutorial.js";

test("auto plan covers every action without input conflicts", () => {
  const plan = planDefaultBindings("xbox");
  assert.equal(validatePlan(plan.bindings).length, 0);
  assert.equal(new Set(plan.bindings.map((b) => b.action)).size, ACTIONS.length);
  assert.ok(plan.bindings.length > 40);
});

test("auto plan includes all four input device families", () => {
  const plan = planDefaultBindings("playstation");
  const sources = new Set(plan.bindings.map((b) => b.source));
  assert.deepEqual([...sources].sort(), ["kb", "mouse", "pad", "vstick"]);
  const padInputs = plan.bindings.filter((b) => b.source === "pad").map((b) => b.input);
  for (const expected of ["axis0", "axis1", "axis2", "axis3", "b4", "b5", "b6", "b7"]) {
    assert.ok(padInputs.includes(expected), `missing ${expected}`);
  }
});

test("input conflict detector catches duplicate source/input pairs", () => {
  const plan = planDefaultBindings("xbox");
  const dup = { ...plan.bindings[0], id: "dup", action: "j7" };
  const conflicts = validatePlan([...plan.bindings, dup]);
  assert.equal(conflicts.length, 1);
});

test("family detection and labels adapt to controller families", () => {
  assert.equal(detectFamily("Xbox Wireless Controller"), "xbox");
  assert.equal(detectFamily("DualSense Wireless Controller"), "playstation");
  assert.equal(detectFamily("Nintendo Switch Pro Controller"), "switch");
  assert.equal(bindingLabel({ source: "pad", input: "b0", kind: "button", scale: 1 }, "xbox"), "A");
  assert.equal(bindingLabel({ source: "pad", input: "b0", kind: "button", scale: 1 }, "playstation"), "✕");
  assert.equal(bindingLabel({ source: "pad", input: "b0", kind: "button", scale: 1 }, "switch"), "B");
  assert.equal(keyLabel("Space"), "空格");
});

test("simulated arm has a plausible forward-kinematics pose", () => {
  const fk = computeFK([26, -8, 18, 84, -46, 10, 0]);
  const pose = poseMillimeters(fk);
  assert.ok(Number.isFinite(pose.x) && Number.isFinite(pose.y) && Number.isFinite(pose.z));
  assert.ok(pose.z > 500 && pose.z < 1200, `unexpected Z ${pose.z}`);
  assert.ok(Math.hypot(pose.x, pose.y, pose.z) < 1500);
  assert.equal(fk.points.length, 9);
});

test("tutorial adapts to gamepad availability", () => {
  const full = tutorialStepsFor(true);
  const kb = tutorialStepsFor(false);
  assert.equal(full.length, 15);
  assert.equal(kb.length, 7);
  assert.ok(full.some((s) => s.id === "left-forward"));
  assert.ok(!kb.some((s) => s.device === "gamepad"));
  assert.ok(full.every((s) => typeof s.value === "function"));
});

test("link state holds J7 and exposes remote enable/fault fields", () => {
  const arm = new ArmModel();
  const ok = arm.applyRemoteState({
    connected: true,
    enabled: true,
    status: "ENABLED / SAFE",
    jointsDeg: [0, 30, -20, 10, 0, 0, 44.5],
    faults: [],
    j7Hold: true,
    gripperAvailable: false,
    estop: false,
  });
  assert.equal(ok, true);
  assert.equal(arm.linkMode, true);
  assert.equal(arm.remoteEnabled, true);
  assert.equal(arm.j7Locked, true);
  assert.equal(arm.gripperAvailable, false);
  assert.equal(arm.targets[6], 44.5);
  assert.equal(arm.joints[1], 30);
});

