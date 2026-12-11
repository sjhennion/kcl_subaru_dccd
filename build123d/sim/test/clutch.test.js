// The clutch (components/clutch.json, SPEC.md section 9.5) in the 2004-2005 drivetrain.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine, mergeSystem } = require("../engine.js");
const { DCCD } = require("../dccd_sim.js");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
const sys = load("systems/drivetrain_2004_2005.json");
const merged = mergeSystem(sys, Object.fromEntries(sys.components.map((c) => [c.id, load(c.file)])));
const doc = load("components/clutch.json");

test("a pedal clamp: the set load at pedal up, nothing at pedal down, in proportion between", () => {
  const e = new Engine(doc);
  const el = doc.elements[0], full = el.normal_force.full;
  for (const [pedal, F] of [[0, full], [0.25, 0.75 * full], [1, 0], [2, 0], [-1, full]]) {
    e.setInput("pedal", pedal);
    assert.ok(Math.abs(e._capacities()[el.id].normal_force - F) < 1e-9, `pedal ${pedal}`);
  }
});

function run(pedal, seconds, input = { mode: "speed", speed: 400, follow: 0.05 }) {   // the engine held at 400 rad/s
  const s = new DCCD(merged);
  s.gear = "3";
  s.pedal = pedal;
  Object.assign(s.ports.input, input);
  Object.assign(s.ports.front, { mode: "load", roadSpeed: 100, grip: 3000, stiffness: 400 });
  Object.assign(s.ports.rear, { mode: "load", roadSpeed: 100, grip: 3000, stiffness: 400 });
  s.setSpeed(100);
  s.step(seconds);
  const r = (n) => s.engine.read(n);
  return { s, fly: r("bodies.clutch.flywheel.speed"), disc: r("bodies.clutch.disc.speed"), main: r("bodies.transmission.main.speed") };
}

test("the engine drives the flywheel: pedal down it spins free of the gearbox, pedal up the disc follows it", () => {
  const down = run(1, 0.5);
  assert.ok(Math.abs(down.fly - 400) < 2, `the engine's speed (${down.fly})`);
  assert.equal(down.disc, down.main);                                                 // the disc on the main shaft's spline
  assert.ok(Math.abs(down.main - 400) > 50, `the main shaft goes its own way (${down.main})`);
  const up = run(0, 1.0, { mode: "torque", torque: 150 });                              // cruising: well within its hold
  const eps = merged.integration.slip_smoothing;                                       // the friction's smoothing: a creep under it
  assert.ok(Math.abs(up.fly - up.disc) < eps, `engaged: no slip (${up.fly} vs ${up.disc})`);
  assert.equal(up.disc, up.main);
});

test("slipping, the clutch turns power into heat: its torque times the slip", () => {
  const half = run(0.7, 0.3);
  const e = half.s.engine, r = (q) => e.read("elements.clutch.facings." + q);
  assert.ok(Math.abs(half.fly - half.disc) > 1, "slipping");
  assert.ok(r("power") > 0 && Math.abs(r("power") - Math.abs(r("torque") * r("slip"))) < 1e-6 * r("power"), `heat ${r("power")} W`);
  assert.ok(Math.abs(r("torque")) <= r("capacity") + 1e-9, "no more than it can hold");
});

// The engine behind the input port (systems/drivetrain_2004_2005.json, SPEC.md 9.5).
function neutral(torque, seconds, lift = false) {
  const s = new DCCD(merged);
  s.gear = "n";
  s.lift = lift;
  Object.assign(s.ports.input, { mode: "torque", torque });
  for (const k of ["front", "rear"]) Object.assign(s.ports[k], { mode: "load", roadSpeed: 100, grip: 2000, stiffness: 400 });
  s.setSpeed(100);
  s.step(seconds);
  return { s, rpm: s.engine.read("bodies.clutch.flywheel.speed") * 30 / Math.PI };
}

test("in neutral with the throttle shut the engine idles at its documented 700 rpm, the car rolling or not", () => {
  const E = merged.ports.find((p) => p.id === "input").engine;
  assert.equal(E.idle_rpm, 700);
  assert.ok(Math.abs(neutral(0, 3).rpm - 700) < 10, `idling (${neutral(0, 3).rpm})`);           // the gearbox's drag on it
  assert.ok(Math.abs(neutral(85, 3, true).rpm - 700) < 10, "the throttle lifted while shifting: idling too");
});

test("in neutral with the throttle open the engine runs up to its rev limiter and no further", () => {
  const E = merged.ports.find((p) => p.id === "input").engine;
  for (const t of [3, 5]) {
    const r = neutral(85, t).rpm;
    assert.ok(r > E.rev_resume_rpm - 100 && r < E.rev_limit_rpm + 100, `at the limiter (${r} rpm after ${t} s)`);
  }
});

// On the dyno (SPEC.md 9.6): each wheel's roller resists by its own torque; the speed is free.
function dyno(gear, torque, R, seconds) {
  const s = new DCCD(merged);
  s.gear = gear;
  Object.assign(s.ports.input, { mode: "torque", torque });
  Object.assign(s.ports.front, { mode: "dyno", left: R[0], right: R[1] });
  Object.assign(s.ports.rear, { mode: "dyno", left: R[2], right: R[3] });
  s.setSpeed(0);
  s.step(seconds);
  const w = (id) => s.engine.read(`bodies.${id}.speed`) * 30 / Math.PI;
  return { s, engine: w("clutch.flywheel"), main: w("transmission.main"),
           wheels: ["front_wheel_left", "front_wheel_right", "rear_wheel_left", "rear_wheel_right"].map((c) => w(`${c}.hub`)) };
}

test("on the dyno the speed is free: the engine pulls the wheels up against light rollers, the clutch locked", () => {
  const a = dyno("3", 85, [50, 50, 50, 50], 1), b = dyno("3", 85, [50, 50, 50, 50], 3);
  assert.ok(Math.abs(a.engine - a.main) < 2 && Math.abs(b.engine - b.main) < 2, "the clutch does not slip");
  assert.ok(b.engine > a.engine + 1000 && b.wheels.every((v) => v < -20), `speeding up, every wheel rolling forward (${b.wheels})`);
});

test("on the dyno a roller resisting more than its wheel gets keeps that wheel still, and only that corner", () => {
  const r = dyno("3", 85, [600, 50, 50, 50], 2);
  assert.ok(Math.abs(r.wheels[0]) < 3, `the held wheel (${r.wheels[0]} rpm)`);
  assert.ok(r.wheels[2] < -100 && r.wheels[3] < -100, `the rear wheels turn (${r.wheels})`);
  const all = dyno("3", 85, [600, 600, 600, 600], 2);
  assert.ok(all.wheels.every((v) => Math.abs(v) < 3) && Math.abs(all.main) < 50, `every roller too stiff: nothing turns (${all.wheels})`);
});

test("the gearbox's own drag: with the pedal down in neutral the main shaft coasts down while the engine idles on", () => {
  const s = new DCCD(merged);
  s.gear = "n";
  Object.assign(s.ports.input, { mode: "torque", torque: 0 });
  for (const k of ["front", "rear"]) Object.assign(s.ports[k], { mode: "dyno", left: 0, right: 0 });
  s.setSpeed(0);
  s.step(2);                                                       // pedal up: the main shaft at idle with the engine
  const rpm = (id) => s.engine.read(`bodies.${id}.speed`) * 30 / Math.PI;
  assert.ok(Math.abs(rpm("transmission.main") - 700) < 10, `idling (${rpm("transmission.main")})`);
  s.pedal = 1;
  s.step(1);
  const after1 = rpm("transmission.main");
  s.step(9);
  assert.ok(after1 < 690 && rpm("transmission.main") < 5, `coasting down (${after1}, then ${rpm("transmission.main")})`);
  assert.ok(Math.abs(rpm("clutch.flywheel") - 700) < 10, "the engine idles on");
});
