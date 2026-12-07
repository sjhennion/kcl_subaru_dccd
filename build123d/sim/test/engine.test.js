// The engine on small mechanisms that are not the DCCD: it must work from data alone.
const test = require("node:test");
const assert = require("node:assert/strict");
const { Engine } = require("../engine.js");

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const base = (over) => Object.assign({
  format: "drivetrain-component/1", id: "t",
  integration: { step: 2e-4, slip_smoothing: 0.05, max_speed: 2000 },
}, over);

// Two gears on fixed axes (20 and 50 teeth), a brake from the big gear to ground whose
// clamping force is commanded from outside.
const gearbox = () => base({
  coordinates: ["pinion"],
  bodies: [{ id: "pinion", inertia: 0.001 }, { id: "gear", inertia: 0.02 }, { id: "ground", fixed: true }],
  relations: [{ type: "gear_mesh", a: "pinion", b: "gear", teeth_a: 20, teeth_b: 50 }],
  ports: [{ id: "in", type: "rotational", body: "pinion" }, { id: "out", type: "rotational", body: "gear" }],
  elements: [{ id: "brake", type: "friction_clutch", between: ["gear", "ground"], mu: 0.1, faces: 2, r_eff: 0.05,
               normal_force: { source: "input", input: "brake_force" } }],
});

test("external gears on fixed axes turn the other way at the tooth ratio", () => {
  const e = new Engine(gearbox()).setSpeed(100);
  e.setPort("in", { mode: "speed", speed: 100, follow: 0.001 });
  for (let i = 0; i < 500; i++) e.step();
  near(e.read("bodies.gear.speed"), -100 * 20 / 50, 1e-6, "gear speed");
});

test("a brake commanded from outside holds its capacity while slipping; torque scales by the ratio", () => {
  const e = new Engine(gearbox()).setSpeed(100);
  e.setPort("in", { mode: "speed", speed: 100, follow: 0.001 });
  e.setInput("brake_force", 1000);                       // capacity 0.1 * 2 * 0.05 * 1000 = 10 N*m
  for (let i = 0; i < 2000; i++) e.step();
  near(Math.abs(e.read("elements.brake.torque")), 10, 1e-6, "brake torque");
  near(e.read("elements.brake.capacity"), 10, 1e-12, "capacity");
  // Steady speed: the input supplies the brake torque reflected through 20:50.
  near(e.read("ports.in.torque"), 10 * 20 / 50, 1e-3, "input torque");
  near(e.read("energy.ports"), e.read("energy.heat"), 1e-3, "all input power is heat");
});

test("a single free shaft: torque in, load out, balance at steady state", () => {
  const e = new Engine(base({
    coordinates: ["shaft"], bodies: [{ id: "shaft", inertia: 0.01 }], relations: [],
    ports: [{ id: "a", type: "rotational", body: "shaft" }, { id: "b", type: "rotational", body: "shaft" }], elements: [],
  })).setSpeed(10);
  e.setPort("a", { mode: "torque", torque: 50 });
  e.setPort("b", { mode: "load", road_speed: 10, grip: 500, stiffness: 100 });
  for (let i = 0; i < 20000; i++) e.step();
  near(e.read("ports.a.torque") + e.read("ports.b.torque"), 0, 1e-6, "torques balance");
  // Load law T = grip * tanh(stiffness * slip / grip), so slip = (grip / stiffness) * atanh(T / grip).
  near(e.read("bodies.shaft.speed"), 10 + (500 / 100) * Math.atanh(50 / 500), 1e-6, "load slip");
  // Both ends held at a speed: one shaft cannot obey two, so the first port gives way.
  e.setPort("a", { mode: "speed", speed: 5 }); e.setPort("b", { mode: "speed", speed: 20 });
  e.step();
  assert.match(e.warnings.join(" "), /a follows/);
});

test("gears that cannot assemble are refused", () => {
  const doc = gearbox();
  doc.bodies.push({ id: "idler", inertia: 0.001 });
  doc.relations.push({ type: "gear_mesh", a: "pinion", b: "idler", teeth_a: 20, teeth_b: 30 },
                     { type: "gear_mesh", a: "idler", b: "gear", teeth_a: 30, teeth_b: 50 });   // contradicts pinion-gear
  assert.throws(() => new Engine(doc), /inconsistent/);
});

test("a body the relations do not reach is refused", () => {
  const doc = gearbox();
  doc.bodies.push({ id: "loose", inertia: 0.001 });
  assert.throws(() => new Engine(doc), /do not determine/);
});
