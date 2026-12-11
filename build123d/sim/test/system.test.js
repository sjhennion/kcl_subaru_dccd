// Systems (SPEC.md section 9): components joined into one, solved together.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine, mergeSystem } = require("../engine.js");
const { DCCD, RPM } = require("../dccd_sim.js");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
function docsOf(sys) { const d = {}; for (const c of sys.components) d[c.id] = load(c.file); return d; }
const sys = load("systems/drivetrain_2004_2005.json");
const merged = mergeSystem(sys, docsOf(sys));
const DCCD_DOC = load("components/dccd_2004_2005.json");
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);

test("the drivetrain system lists every stage out to the tyres; the DCCD is the root", () => {
  const ids = sys.components.map((c) => c.id);
  for (const s of ["transmission", "dccd", "front_diff", "front_axle_left", "front_axle_right", "front_wheel_left", "front_wheel_right",
                   "transfer_gears", "propshaft", "rear_diff", "rear_axle_left", "rear_axle_right",
                   "rear_wheel_left", "rear_wheel_right"])
    assert.ok(ids.includes(s), s);
  assert.equal(sys.components.find((c) => c.id === "dccd").prefix, "");
  assert.equal(sys.components.find((c) => c.id === "transfer_gears").status, "modelled");
  assert.deepEqual(merged.ports.map((p) => p.id).sort(), ["coil", "front_left", "front_right", "input", "rear_left", "rear_right"]);
  assert.equal(merged.ports.find((p) => p.id === "front_left").body, "front_wheel_left.hub");
  assert.equal(merged.ports.find((p) => p.id === "rear_left").body, "rear_wheel_left.hub");
  assert.equal(merged.ports.find((p) => p.id === "rear_right").body, "rear_wheel_right.hub");
  assert.ok(merged.bodies.some((b) => b.id === "carrier") && merged.bodies.some((b) => b.id === "transfer_gears.driven_gear"));
});

test("the transfer gears reverse the rear path at 1:1; the rear differential turns it down 3.9:1", () => {
  const e = new Engine(merged).setSpeed(0);
  e.setPort("front_left", { mode: "speed", speed: -120 / 3.9, follow: 0.001 });
  e.setPort("front_right", { mode: "speed", speed: -120 / 3.9, follow: 0.001 });
  e.setInput("transmission.gear_4", 1e7);                            // main +Z, a forward gear: the case turns -Z
  e.setPort("input", { mode: "speed", speed: 100 * 35 / 26, follow: 0.001 });
  for (let i = 0; i < 2000; i++) e.step();
  const c = e.read("bodies.carrier.speed");
  near(e.read("bodies.ring.speed"), -100, 1e-2, "the case, through 4th");
  assert.ok(c < 0 && e.read("ports.rear_left.speed") < 0, "wheels turn about -X: the car rolls forward");
  near(e.read("bodies.transfer_gears.drive_gear.speed"), c, 1e-9, "drive gear = carrier (spline)");
  near(e.read("bodies.transfer_gears.driven_gear.speed"), -c, 1e-9, "driven = -carrier");
  near(e.read("bodies.propshaft.shaft.speed"), -c, 1e-9, "propshaft follows the driven gear");
  near(e.read("bodies.rear_diff.pinion.speed"), -c, 1e-9, "the pinion is bolted to the shaft");
  near(e.read("bodies.rear_diff.case.speed"), c / 3.9, 1e-9, "hypoid 39:10, crown gear on the left");
  near(e.read("ports.rear_left.speed"), c / 3.9, 1e-6, "left wheel (free, held level by the LSD)");
  near(e.read("ports.rear_right.speed"), c / 3.9, 1e-6, "right wheel");
});

test("run through the system, the DCCD gives its own steady results (settings in the carrier's sense)", () => {
  const set = (s) => {
    if (s.hasGears) s.gear = "4";
    Object.assign(s.ports.input, { mode: "speed", speed: 105 * s.ratio(), follow: 0.02 });
    Object.assign(s.ports.front, { mode: "load", roadSpeed: 100, grip: 30, stiffness: 400 });
    Object.assign(s.ports.rear, { mode: "load", roadSpeed: 100, grip: 2000, stiffness: 400 });
    s.coil.duty = 0.539;
    return s.setSpeed(100);
  };
  // The speed-held input drives the case far past the engine's torque (the DCCD locked, the rear taking over 1000
  // N*m), more than the clutch holds: give the comparison a clutch that does not slip, so it sees the DCCD alone.
  const held = JSON.parse(JSON.stringify(merged));
  held.elements.find((x) => x.id === "clutch.facings").normal_force.full *= 100;
  const a = set(new DCCD(DCCD_DOC)).step(3), b = set(new DCCD(held)).step(3);
  const f = new DCCD(merged).factor;
  near(f.rear, -1 / 3.9, 1e-12, "a rear wheel turns 1/3.9 of the carrier; rolling forward it turns about -X");
  near(f.front, -1 / 3.9, 1e-12, "a front wheel likewise");
  assert.equal(f.input, 1);
  for (const k of ["front", "rear"]) {
    near(b.speed[k], a.speed[k], 0.05, `speed ${k}`);
    near(b.torque[k], a.torque[k], 2e-3 * Math.abs(a.torque[k]) + 0.5, `torque ${k}`);
  }
  near(b.case.speed, a.speed.input, 0.05, "the case's speed");
  near(b.case.torque, a.torque.input, 2e-3 * Math.abs(a.torque.input) + 0.5, "the engine's torque, through 4th");
  assert.ok(b.torque.rear > 1000, `locked: the rear takes the torque (${b.torque.rear} N*m)`);
  near(b.power.rear, b.torque.rear * b.speed.rear, 1e-6 * Math.abs(b.power.rear) + 1e-6, "rear power in the carrier's sense");
});

test("energy over a run through the transfer gears: ports = heat + kinetic + cam spring", () => {
  const s = new DCCD(merged);
  s.gear = "4";
  Object.assign(s.ports.input, { mode: "torque", torque: 186 });
  Object.assign(s.ports.front, { mode: "load", roadSpeed: 100, grip: 60, stiffness: 400 });
  Object.assign(s.ports.rear, { mode: "load", roadSpeed: 100, grip: 5000, stiffness: 400 });
  s.coil.duty = 0.22;
  s.setSpeed(100);
  let ins = 0, rest = 0;
  for (let i = 0; i < 2000; i++) {
    const p = s.step(2e-4).power;
    ins += p.input; rest += p.front + p.rear + p.clutches + p.kinetic + p.spring;
  }
  near(rest, ins, 5e-3 * Math.abs(ins), "energy");
});

test("merging refuses a connection to a body that does not exist, and two bodies of one name", () => {
  const bad = JSON.parse(JSON.stringify(sys));
  bad.connections.push({ type: "ratio", a: "propshaft.shaft", b: "nothing", ratio: 1 });
  assert.throws(() => mergeSystem(bad, docsOf(bad)), /unknown body nothing/);
  const dup = JSON.parse(JSON.stringify(sys));
  dup.components.find((c) => c.id === "front_axle_left").prefix = "";
  dup.components.find((c) => c.id === "front_axle_right").prefix = "";  // both drive shafts have "doj", "ground", ...
  assert.throws(() => mergeSystem(dup, docsOf(dup)), /two components define body \w+/);
});
