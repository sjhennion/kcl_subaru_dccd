// Gearbox (components/transmission.json): ratios, direction, neutral, and the car's direction in the system.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine, mergeSystem } = require("../engine.js");
const { DCCD } = require("../dccd_sim.js");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
const DOC = load("components/transmission.json"), sys = load("systems/drivetrain_2004_2005.json");
const merged = mergeSystem(sys, Object.fromEntries(sys.components.map((c) => [c.id, load(c.file)])));
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const RATIO = { 1: 3.636, 2: 2.375, 3: 1.761, 4: 1.346, 5: 0.971, 6: 0.756, r: -3.545 };   // service manual 6MT-2

test("each gear turns the driven shaft at its documented ratio: against the main shaft, in reverse with it", () => {
  for (const [g, i] of Object.entries(RATIO)) {
    const e = new Engine(DOC).setSpeed(0);
    e.setInput("gear_" + g, 1e7);
    e.setPort("in", { mode: "speed", speed: 100, follow: 0.001 });
    e.setPort("out", { mode: "torque", torque: 0 });
    for (let k = 0; k < 2000; k++) e.step();
    near(e.read("bodies.main.speed") / -e.read("bodies.driven.speed"), i, 1.2e-3, "gear " + g);
  }
});

test("in neutral the main shaft turns alone", () => {
  const e = new Engine(DOC).setSpeed(0);
  e.setPort("in", { mode: "speed", speed: 100, follow: 0.001 });
  e.setPort("out", { mode: "torque", torque: 0 });
  for (let k = 0; k < 1000; k++) e.step();
  near(e.read("bodies.driven.speed"), 0, 1e-9, "driven shaft");
});

test("the engine drives the car forward in every forward gear and back in reverse (wheels about -X, +X)", () => {
  for (const g of Object.keys(RATIO)) {
    const s = new DCCD(merged), dir = g === "r" ? -1 : 1;
    s.gear = g;
    Object.assign(s.ports.input, { mode: "torque", torque: 100 });          // the engine only ever turns one way
    for (const k of ["front", "rear"]) Object.assign(s.ports[k], { mode: "load", roadSpeed: dir * 50, grip: 3000, stiffness: 400 });
    const o = s.setSpeed(dir * 50).step(0.5);
    near(s.ratio(), RATIO[g], 1.2e-3, "ratio " + g);
    assert.ok(o.speed.input > 0, "the main shaft turns the engine's way");
    for (const w of ["front_left", "front_right", "rear_left", "rear_right"])
      assert.ok(-dir * s.engine.read(`ports.${w}.speed`) > 10, `gear ${g}: ${w} rolls ${dir > 0 ? "forward" : "back"}`);
    // less the gearbox's own drag (drag_main before the gears, drag_driven after them)
    const drag = (id) => { const e = merged.elements.find((x) => x.id === `transmission.drag_${id}`);
                           return e ? e.mu * e.faces * e.r_eff * e.normal_force.force : 0; };
    const expected = (100 - drag("main")) * RATIO[g] - Math.sign(RATIO[g]) * drag("driven");
    near((o.torque.front + o.torque.rear) / expected, 1, 0.02, `gear ${g}: the outputs carry the engine's torque times the ratio, less the drag`);
    assert.ok(o.power.front > 0 && o.power.rear > 0, "driving");
  }
});

test("shifting under way: 3rd to 4th pulls the main shaft down to the new ratio and the car rolls on", () => {
  const s = new DCCD(merged);
  s.gear = "3";
  Object.assign(s.ports.input, { mode: "torque", torque: 80 });
  for (const k of ["front", "rear"]) Object.assign(s.ports[k], { mode: "load", roadSpeed: 100, grip: 3000, stiffness: 400 });
  const a = s.setSpeed(100).step(0.5);
  s.gear = "4";
  const b = s.step(0.5);
  near(b.speed.input / a.speed.input, (35 / 26) / (37 / 21), 0.01, "main shaft speed");
  near(b.speed.rear, a.speed.rear, 2, "road speed held");
  assert.equal(b.warnings.length, 0);
});
