// Rear differential (components/rear_diff.json): hypoid, bevel differential, mechanical LSD.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine } = require("../engine.js");

const DOC = JSON.parse(fs.readFileSync(path.join(__dirname, "..", "components", "rear_diff.json"), "utf8"));
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const el = (id) => DOC.elements.find((e) => e.id === id);
function run(set, steps = 10000) {
  const e = new Engine(DOC).setSpeed(0);
  set(e);
  for (let i = 0; i < steps; i++) e.step();
  return e;
}

test("hypoid 39:10 with the crown gear on the left: the case turns -1/3.9 of the pinion", () => {
  const e = run((e) => {
    e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });
    for (const s of ["left", "right"]) e.setPort(s, { mode: "load", road_speed: -10, grip: 500, stiffness: 400 });
  });
  near(e.read("bodies.case.speed"), -10, 1e-6, "case");
  near(e.read("bodies.left.speed"), -10, 1e-6, "left");
  near(e.read("bodies.right.speed"), -10, 1e-6, "right");
  assert.equal(e.warnings.length, 0);
});

test("the side gears turn about the case's speed: one faster, the other slower by as much", () => {
  const e = run((e) => {
    e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });       // case -10
    e.setPort("left", { mode: "speed", speed: -12, follow: 0.01 });     // a turn: the outer wheel faster
    e.setPort("right", { mode: "load", grip: 5000, stiffness: 400 });
  });
  near(e.read("bodies.right.speed"), -8, 1e-6, "right = 2 case - left");
  near(e.read("bodies.cross.speed"), -10, 1e-3, "the cross with the case (its cam wound a little)");
});

test("the initial torque, as usually checked: case free, one side held, turning the other takes the spec's 40 N*m", () => {
  // Both packs slip at half the turned side's speed: the torque is one pack's spring capacity.
  const e = run((e) => {
    e.setPort("in", { mode: "torque", torque: 0 });
    e.setPort("right", { mode: "speed", speed: 0, follow: 0.01 });
    e.setPort("left", { mode: "speed", speed: 2, follow: 0.01 });
  });
  near(e.read("bodies.case.speed"), 1, 1e-6, "the case turns at half speed");
  near(e.read("ports.left.torque"), 40, 0.05, "torque to turn it");
  near(e.read("ports.right.torque"), -40, 0.05, "the held side is dragged along");
  near(e.read("elements.cam.force"), 0, 1, "no drive torque, so the cam does not clamp");
});

test("torque bias on drive: one wheel on ice, the other gets the clutches' torque on top", () => {
  // Low side limited to `grip`; the pinions' torque T_s splits evenly, each pack adds or takes C:
  // T_low = T_s/2 - C, T_high = T_s/2 + C, with C = mu faces r_eff (T_s / lead + preload).
  const lsd = el("lsd_left"), cam = el("cam");
  const k = lsd.mu * lsd.faces * lsd.r_eff, grip = 20;
  const Ts = (grip + k * lsd.normal_force.preload) / (0.5 - k / cam.lead), C = k * (Ts / cam.lead + lsd.normal_force.preload);
  for (const [low, high] of [["left", "right"], ["right", "left"]]) {
    const e = run((e) => {
      e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });
      e.setPort(low, { mode: "load", road_speed: 0, grip, stiffness: 400 });
      e.setPort(high, { mode: "load", road_speed: 0, grip: 2000, stiffness: 400 });
    });
    near(e.read(`ports.${low}.torque`), grip, 0.01, `${low} (on ice)`);
    near(e.read(`ports.${high}.torque`), grip + 2 * C, 0.05, `${high} gets the bias`);
    near(e.read(`elements.lsd_${low}.capacity`), C, 0.05, "pack capacity from the cam");
    assert.ok(Math.abs(e.read(`bodies.${low}.speed`)) > Math.abs(e.read(`bodies.${high}.speed`)), "the wheel on ice spins");
  }
});

test("energy over a run with slip: port power = clutch heat + kinetic + cam spring", () => {
  // A turn under drive, eased in over 0.2 s (a step of torque slams the light cross into the stiff
  // cam, and backward Euler damps that impact: SPEC.md section 5, energy check). The wheels' roads
  // differ, so the packs slip and heat.
  const e = new Engine(DOC).setSpeed(0), h = DOC.integration.step;
  let ins = 0, rest = 0, heat = 0;
  for (let i = 0; i < 4000; i++) {
    const k = Math.min(1, (i * h) / 0.2);
    e.setPort("in", { mode: "torque", torque: 120 * k });
    e.setPort("left", { mode: "load", road_speed: -20 * k, grip: 3000, stiffness: 400 });
    e.setPort("right", { mode: "load", road_speed: -24 * k, grip: 3000, stiffness: 400 });
    e.step();
    const q = e.read("energy.heat");
    ins += e.read("energy.ports"); heat += q;
    rest += q + e.read("energy.kinetic") + e.read("energy.spring");
  }
  near(rest, ins, 5e-3 * Math.abs(ins), "energy");
  assert.ok(heat > 0.05 * Math.abs(ins), "the packs slip and heat");
  assert.equal(e.warnings.length, 0);
});
