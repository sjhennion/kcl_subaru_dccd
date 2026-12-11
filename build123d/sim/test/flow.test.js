// Power flow (sim/flow.js) through the 2004-2005 drivetrain.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { mergeSystem } = require("../engine.js");
const { DCCD } = require("../dccd_sim.js");
const { flows } = require("../flow.js");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
const sys = load("systems/drivetrain_2004_2005.json");
const merged = mergeSystem(sys, Object.fromEntries(sys.components.map((c) => [c.id, load(c.file)])));
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);

function cruise(gear, grip = 3000, front = 100) {
  const dir = gear === "r" ? -1 : 1;
  const s = new DCCD(merged);
  s.gear = gear;
  Object.assign(s.ports.input, { mode: "torque", torque: 120 });
  Object.assign(s.ports.front, { mode: "load", roadSpeed: dir * front, grip, stiffness: 400 });
  Object.assign(s.ports.rear, { mode: "load", roadSpeed: dir * 100, grip: 3000, stiffness: 400 });
  s.setSpeed(dir * 100).step(1.0);
  return { s, f: flows(s.engine) };
}

test("steady in 3rd: the engine's power runs main shaft -> 3rd gear -> case -> both outputs; the other gears carry none", () => {
  const { s, f } = cruise("3");
  const P = f.input, b = f.bodies;
  assert.ok(P > 10000, `driving (${P} W)`);
  near(b["transmission.main"].power, P, 0.01 * P, "the main shaft carries it all");
  near(b["transmission.gear_3"].power, P, 0.02 * P, "through the selected gear");
  for (const g of ["1", "2", "4", "5", "6"]) assert.ok(b["transmission.gear_" + g].power < 0.01 * P, `gear ${g} idles`);
  near(b["transmission.driven"].power, P, 0.02 * P, "the driven shaft");
  near(b.ring.power, P, 0.03 * P, "the DCCD's case");
  near(b["front_diff.pinion"].power + b["propshaft.shaft"].power, P, 0.03 * P, "split between the two axles");
  const wheels = ["front_left", "front_right", "rear_left", "rear_right"].reduce((t, k) => t - s.engine.read(`ports.${k}.power`), 0);
  near(wheels + f.loss, P, 0.02 * P, "the wheels get what the clutches do not turn to heat");
  for (const id in b) assert.ok(b[id].power <= P * 1.02, `${id} carries no more than goes in (${b[id].power})`);
  for (const k of [1, 2, 3]) assert.ok(b["pinion_inner_" + k].power > 0.05 * P, "the planet pinions show their load");
  assert.ok(b["clutch.flywheel"].from["port:input"] > 0.98 * P && b["transmission.main"].to["transmission.gear_3"] > 0.98 * P);   // engine -> flywheel -> clutch -> main shaft
});

test("reverse: through the idler gears instead", () => {
  const { f } = cruise("r");
  const P = f.input;
  for (const id of ["transmission.idler_a", "transmission.idler_b"]) near(f.bodies[id].power, P, 0.02 * P, id);
  assert.ok(f.bodies["transmission.gear_1"].power < 0.01 * P);
});

test("a wheel on ice with the centre differential locked: the slipping clutch's heat shows as loss", () => {
  const { s, f } = cruise("3", 20, 104);
  // At the road: the front shafts also carry the power that spins the front wheels up on the ice (their
  // inertia, since the wheels were built), so compare what each axle's tyres deliver.
  const road = (k) => -s.engine.read(`ports.${k}.power`);
  assert.ok(f.loss >= 0 && road("front_left") + road("front_right") < road("rear_left") + road("rear_right"), "most power reaches the road at the rear");
});
