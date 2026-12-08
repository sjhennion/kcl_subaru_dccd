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
  for (const s of ["transmission", "dccd", "front_diff", "front_axles", "front_wheels",
                   "transfer_gears", "propshaft", "rear_diff", "rear_axles", "rear_wheels"])
    assert.ok(ids.includes(s), s);
  assert.equal(sys.components.find((c) => c.id === "dccd").prefix, "");
  assert.equal(sys.components.find((c) => c.id === "transfer_gears").status, "modelled");
  assert.deepEqual(merged.ports.map((p) => p.id).sort(), ["coil", "front", "input", "rear"]);
  assert.equal(merged.ports.find((p) => p.id === "rear").body, "rear_wheels.shaft");
  assert.ok(merged.bodies.some((b) => b.id === "carrier") && merged.bodies.some((b) => b.id === "transfer_gears.driven_gear"));
});

test("the transfer gears reverse the rear path at 1:1", () => {
  const e = new Engine(merged).setSpeed(0);
  e.setPort("front", { mode: "speed", speed: 120, follow: 0.001 });
  e.setPort("input", { mode: "speed", speed: 100, follow: 0.001 });
  for (let i = 0; i < 2000; i++) e.step();
  const c = e.read("bodies.carrier.speed");
  near(e.read("bodies.transfer_gears.drive_gear.speed"), c, 1e-9, "drive gear = carrier (spline)");
  near(e.read("bodies.transfer_gears.driven_gear.speed"), -c, 1e-9, "driven = -carrier");
  near(e.read("bodies.propshaft.shaft.speed"), -c, 1e-9, "propshaft follows the driven gear");
  near(e.read("ports.rear.speed"), -c, 1e-9, "the rear port");
});

test("run through the system, the DCCD gives its own steady results (settings in the carrier's sense)", () => {
  const set = (s) => {
    Object.assign(s.ports.input, { mode: "speed", speed: 105, follow: 0.02 });
    Object.assign(s.ports.front, { mode: "load", roadSpeed: 100, grip: 30, stiffness: 400 });
    Object.assign(s.ports.rear, { mode: "load", roadSpeed: 100, grip: 2000, stiffness: 400 });
    s.coil.duty = 0.539;
    return s.setSpeed(100);
  };
  const a = set(new DCCD(DCCD_DOC)).step(3), b = set(new DCCD(merged)).step(3);
  assert.equal(new DCCD(merged).factor.rear, -1);
  for (const [k, tol] of [["input", 0.05], ["front", 0.05], ["rear", 0.05]]) {
    near(b.speed[k], a.speed[k], tol, `speed ${k}`);
    near(b.torque[k], a.torque[k], 2e-3 * Math.abs(a.torque[k]) + 0.5, `torque ${k}`);
  }
  assert.ok(b.torque.rear > 1000, `locked: the rear takes the torque (${b.torque.rear} N*m)`);
  near(b.power.rear, b.torque.rear * b.speed.rear, 1e-6 * Math.abs(b.power.rear) + 1e-6, "rear power in the carrier's sense");
});

test("energy over a run through the transfer gears: ports = heat + kinetic + cam spring", () => {
  const s = new DCCD(merged);
  Object.assign(s.ports.input, { mode: "torque", torque: 250 });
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
  dup.components.find((c) => c.id === "propshaft").prefix = "";
  dup.components.find((c) => c.id === "front_diff").prefix = "";
  assert.throws(() => mergeSystem(dup, docsOf(dup)), /two components define body shaft/);
});
