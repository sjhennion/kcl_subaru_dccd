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

// A bare solenoid on a duty port: the PWM integration must match the RL circuit exactly.
const coilOnly = (over) => base({
  coordinates: ["shaft"], bodies: [{ id: "shaft", inertia: 0.01 }], relations: [],
  ports: [{ id: "pwm", type: "duty", element: "coil" }],
  elements: [Object.assign({ id: "coil", type: "solenoid", resistance: 2, inductance: 0.02, supply_voltage: 12,
                             pwm_frequency: 300, force: { law: "saturating_square", force_sat: 1000, current_knee: 2 } }, over)],
});

test("switched PWM: ripple and mean current match the RL circuit", () => {
  const D = 0.4, f = 300, e = new Engine(coilOnly()).setOption("pwm_switching", true);
  e.setInput("pwm", D);
  for (let i = 0; i < 2 / e.h; i++) e.step();         // settle (tau = 10 ms)
  // Over whole PWM periods: mean current = D Vs / R exactly; peak-to-peak from the exact
  // steady-state solution of the switched RL circuit.
  let mn = 1e9, mx = -1e9, sum = 0, cnt = 0;
  for (let i = 0; i < 5000; i++) { e.step(); const c = e.read("elements.coil.current"); mn = Math.min(mn, c); mx = Math.max(mx, c); sum += e.read("elements.coil.current_mean"); cnt++; }
  const a = 2 / 0.02, T = 1 / f, ton = D * T, iInf = 12 / 2;
  const x = Math.exp(-a * ton), y = Math.exp(-a * (T - ton));
  const iMin = iInf * (1 - x) * y / (1 - x * y), iMax = iInf * (1 - x) / (1 - x * y);
  near(sum / cnt, D * 12 / 2, 2e-3 * iInf, "mean current");
  // Sampled every 0.2 ms, the extremes are approached within one step's change.
  assert.ok(mx <= iMax + 1e-6 && mx > iMax - 0.05, `max ${mx} vs ${iMax}`);
  assert.ok(mn >= iMin - 1e-6 && mn < iMin + 0.05, `min ${mn} vs ${iMin}`);
});

test("averaged and switched PWM give the same mean current; averaging is exact at any step", () => {
  const avg = new Engine(coilOnly()), sw = new Engine(coilOnly()).setOption("pwm_switching", true).setOption("pwm_frequency", 2000);
  for (const e of [avg, sw]) { e.setInput("pwm", 0.7); for (let i = 0; i < 1 / e.h; i++) e.step(); }
  near(avg.read("elements.coil.current"), 0.7 * 12 / 2, 1e-9, "averaged: V/R");
  let sum = 0; for (let i = 0; i < 100; i++) { sw.step(); sum += sw.read("elements.coil.current_mean"); }   // 20 ms = 40 periods
  near(sum / 100, 0.7 * 12 / 2, 1e-6, "switched: mean over whole periods");
});

// A ball cam rig: a drum driven at a speed drags a free hub through a pilot clutch; the hub winds a
// ball cam against the ground, whose axial force clamps a brake from the drum to the ground. Balls
// roll between the hub and the ground.
const LEAD = 0.004, CLEAR = 3e-4, K = 4e7;
const camRig = (stop) => base({
  coordinates: ["drum", "hub"],
  bodies: [{ id: "drum", inertia: 0.005 }, { id: "hub", inertia: 2e-4 }, { id: "balls", inertia: 1e-6 }, { id: "ground", fixed: true }],
  relations: [{ type: "rolling", a: "balls", races: ["hub", "ground"] }],
  ports: [{ id: "drive", type: "rotational", body: "drum" }],
  elements: [
    { id: "pilot", type: "friction_clutch", between: ["drum", "hub"], mu: 0.1, faces: 4, r_eff: 0.05,
      normal_force: { source: "input", input: "pilot_force" }, slip_smoothing: 0.002 },
    { id: "cam", type: "ball_cam", between: ["hub", "ground"], lead: LEAD, clearance: CLEAR, stiffness: K,
      ...(stop ? { stop: { depth: 1e-3, stiffness: 5e8 } } : {}) },
    { id: "brake", type: "friction_clutch", between: ["drum", "ground"], mu: 0.1, faces: 10, r_eff: 0.04,
      normal_force: { source: "cam", element: "cam" } },
  ],
});
const runCam = (speed, pilotForce, steps, stop) => {
  const e = new Engine(camRig(stop)).setSpeed(0);
  e.setPort("drive", { mode: "speed", speed, follow: 0.01 });
  e.setInput("pilot_force", pilotForce);
  for (let i = 0; i < steps; i++) e.step();
  return e;
};

test("ball cam: the pilot winds the hub until the cam's torque meets the pilot's capacity", () => {
  const e = runCam(20, 500, 10000);                       // pilot capacity 0.1 * 4 * 0.05 * 500 = 10 N*m
  const F = 10 / LEAD;                                    // steady: torque = lead * force
  near(e.read("elements.cam.force"), F, F * 1e-6, "cam force = pilot torque / lead");
  near(e.read("elements.cam.lift"), CLEAR + F / K, 1e-9, "lift = clearance + compression");
  near(e.read("elements.brake.normal_force"), F, F * 1e-3, "the brake is clamped by the cam");
  near(Math.abs(e.read("elements.cam.torque")), 10, 1e-5, "cam torque");
  near(e.read("bodies.hub.speed"), 0, 1e-6, "the hub stands wound");
  near(e.read("bodies.balls.angle"), e.read("bodies.hub.angle") / 2, 1e-12, "balls roll at half the hub's angle");
});

test("ball cam: inside the clearance there is no force; reversing the slip winds the other way", () => {
  // Inside the play nothing resists the hub, so even a weak pilot winds it to the pack, but no further
  // than its torque can compress: 0.02 N*m gives 5 N.
  const weak = runCam(20, 1, 5000);
  near(weak.read("elements.cam.force"), 0.02 / LEAD, 1e-6, "weak pilot: small force");
  const e0 = new Engine(camRig()); e0.step();
  near(e0.read("elements.cam.force"), 0, 0, "at rest: no force");
  const fwd = runCam(20, 500, 10000), rev = runCam(-20, 500, 10000);
  near(rev.read("elements.cam.angle"), -fwd.read("elements.cam.angle"), 1e-9, "mirror angle");
  near(rev.read("elements.cam.force"), fwd.read("elements.cam.force"), 1e-6, "same force either way");
});

test("ball cam: past the ramp depth the stop takes the load", () => {
  const e = runCam(20, 10000, 10000, true);               // 200 N*m: the pack alone would need 1.55 mm of lift
  const F = 200 / LEAD, x = e.read("elements.cam.lift");
  near(e.read("elements.cam.force"), F, F * 1e-6, "still torque / lead");
  assert.ok(x > 1e-3 && x < 1e-3 + F / 5e8 + 1e-6, `lift ${x} sits just past the depth`);
});

test("ball cam: input energy = heat + kinetic + the spring's stored energy", () => {
  // Summed over the run: within a step backward Euler damps the moment the balls reach the pack.
  const e = new Engine(camRig()).setSpeed(0);
  e.setPort("drive", { mode: "speed", speed: 30, follow: 0.02 });
  e.setInput("pilot_force", 800);
  let ports = 0, rest = 0;
  for (let i = 0; i < 3000; i++) {
    e.step();
    ports += e.read("energy.ports");
    rest += e.read("energy.heat") + e.read("energy.kinetic") + e.read("energy.spring");
  }
  near(rest, ports, 1e-3 * ports, "energy");
  assert.ok(e.read("elements.cam.force") > 0, "the cam is wound");
});
