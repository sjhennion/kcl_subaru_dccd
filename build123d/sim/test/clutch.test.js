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
  assert.ok(Math.abs(neutral(0, 3).rpm - 700) < 5, `idling (${neutral(0, 3).rpm})`);
  assert.ok(Math.abs(neutral(85, 3, true).rpm - 700) < 5, "the throttle lifted while shifting: idling too");
});

test("in neutral with the throttle open the engine runs up to its rev limiter and no further", () => {
  const E = merged.ports.find((p) => p.id === "input").engine;
  for (const t of [3, 5]) {
    const r = neutral(85, t).rpm;
    assert.ok(r > E.rev_resume_rpm - 100 && r < E.rev_limit_rpm + 100, `at the limiter (${r} rpm after ${t} s)`);
  }
});
