// Physics checks for the DCCD simulation. Run: node --test sim/test
const test = require("node:test");
const assert = require("node:assert/strict");
const path = require("node:path");
const { DCCD, RPM } = require("../dccd_sim.js");
const P = require(path.join(__dirname, "..", "components", "dccd_2004_2005.json"));
// Values from the component file, by id.
const el = (id) => P.elements.find((e) => e.id === id);
const mesh = (a, b) => P.relations.find((r) => r.a === a && r.b === b);
const TEETH = { sun: mesh("sun", "pinion_inner_1").teeth_a, pinion: mesh("sun", "pinion_inner_1").teeth_b,
                ring: mesh("pinion_outer_1", "ring").teeth_b };
const COIL = el("coil"), PILOT = el("pilot"), LSD = el("lsd");
const OIL = LSD.thermal.ambient;
const VS = COIL.supply_voltage;                      // the PWM's full scale
const R_AT = (T) => COIL.resistance * (1 + COIL.temp_coeff * (T - COIL.resistance_temp));

const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const W = 100;                                       // rad/s, about 955 rpm

function road(sim, { frontGrip = 5000, rearGrip = 5000 } = {}) {
  Object.assign(sim.ports.front, { mode: "load", roadSpeed: W, grip: frontGrip, stiffness: 400 });
  Object.assign(sim.ports.rear, { mode: "load", roadSpeed: W, grip: rearGrip, stiffness: 400 });
  return sim.setSpeed(W);
}

test("ring speed follows the double-pinion relation", () => {
  const s = new DCCD(P);
  Object.assign(s.ports.input, { mode: "torque", torque: 0 });
  Object.assign(s.ports.front, { mode: "speed", speed: 120, follow: 0.001 });
  Object.assign(s.ports.rear, { mode: "speed", speed: 90, follow: 0.001 });
  const o = s.step(0.5);
  const k = TEETH.sun / TEETH.ring;
  near(o.speed.front, 120, 1e-3, "front");
  near(o.speed.rear, 90, 1e-3, "rear");
  near(o.speed.input, k * 120 + (1 - k) * 90, 1e-3, "ring");
  // Pinions (absolute angles): relative to the carrier, the inner spins against the sun and the
  // outer with it; the outer drives the ring.
  const e = TEETH.sun / TEETH.pinion, a = o.angles;
  near(a.pinion_inner_1 - a.carrier, -e * (a.sun - a.carrier), 1e-9, "inner pinion");
  near((a.pinion_outer_2 - a.carrier) * TEETH.pinion / TEETH.ring + a.carrier, a.ring, 1e-9, "outer pinion meshes the ring");
});

test("open (no current): torque splits by the tooth counts, 35:65", () => {
  const s = road(new DCCD(P));
  Object.assign(s.ports.input, { mode: "torque", torque: 300 });
  const o = s.step(3);
  near(o.frontShare, TEETH.sun / TEETH.ring, 0.005, "front share");
  near(o.torque.front + o.torque.rear, 300, 3, "outputs carry the input torque");
  near(o.lsd.torque, 0, 1e-9, "no clutch torque");
});

test("coil current rises with the coil's time constant (at the oil temperature)", () => {
  const s = new DCCD(P);
  s.coil.duty = 6 / VS;                              // 6 V average
  const R = R_AT(COIL.thermal.ambient), tau = COIL.inductance / R;
  const o = s.step(tau);
  // The winding warms a few thousandths of a kelvin over one time constant, hence the tolerance.
  near(o.coil.current, (6 / R) * (1 - Math.exp(-o.t / tau)), 1e-3, "current follows L/R");
});

test("slipping LSD carries its capacity, which follows the magnet, pilot and ball cam chain", () => {
  const s = new DCCD(P);
  Object.assign(s.ports.input, { mode: "torque", torque: 0 });
  Object.assign(s.ports.front, { mode: "speed", speed: 110, follow: 0.001 });
  Object.assign(s.ports.rear, { mode: "speed", speed: 90, follow: 0.001 });
  s.coil.duty = 0.4;
  const o = s.step(1);
  const i = o.coil.currentMean, x = i / COIL.force.current_knee;
  const F = COIL.force.force_sat * x * x / (1 + x * x);
  const pilot = PILOT.mu * PILOT.faces * PILOT.r_eff * F;
  const lsd = LSD.mu * LSD.faces * LSD.r_eff * pilot * LSD.normal_force.force_per_torque;
  near(Math.abs(o.lsd.torque), lsd, lsd * 1e-3, "LSD torque at capacity");
  near(Math.abs(o.pilot.torque), pilot, pilot * 2e-2, "pilot torque at capacity");
  assert.ok(o.lsd.torque < 0, "LSD drags the faster sun back");
  // Steady speeds: the external torques on the whole unit balance.
  near(o.torque.input - o.torque.front - o.torque.rear, 0, 0.5, "torque balance");
});

test("front wheels on ice: current moves torque to the rear and stops the front spinning", () => {
  const run = (duty) => {
    const s = road(new DCCD(P), { frontGrip: 30 });
    Object.assign(s.ports.input, { mode: "speed", speed: W + 5, follow: 0.02 });
    s.coil.duty = duty;
    return s.step(3);
  };
  const open = run(0), locked = run(0.539);
  // Open: the front can only take 30 N*m, so the rear gets 30 * (1-k)/k.
  const k = TEETH.sun / TEETH.ring;
  near(open.torque.rear, 30 * (1 - k) / k, 2, "open rear torque");
  assert.ok(open.speed.front - open.speed.rear > 5, "open: front spins up");
  assert.ok(locked.torque.rear > 4 * open.torque.rear, `locked rear torque ${locked.torque.rear}`);
  assert.ok(Math.abs(locked.lsd.slip) < Math.abs(open.lsd.slip) / 10, "locked: little slip");
});

test("power balance: input = outputs + clutch heat + kinetic energy change", () => {
  const s = road(new DCCD(P), { frontGrip: 60 });
  Object.assign(s.ports.input, { mode: "torque", torque: 250 });
  s.coil.duty = 3 / VS;
  for (let i = 0; i < 40; i++) {
    const o = s.step(0.01);
    const p = o.power, err = p.input - p.front - p.rear - p.clutches - p.kinetic;
    near(err, 0, 0.01 * Math.abs(p.input) + 2, `power at t=${o.t.toFixed(2)}`);
  }
});

test("clutch heat warms the LSD pack while it slips", () => {
  const s = new DCCD(P);
  Object.assign(s.ports.front, { mode: "speed", speed: 120, follow: 0.001 });
  Object.assign(s.ports.rear, { mode: "speed", speed: 80, follow: 0.001 });
  s.coil.duty = 0.539;
  const o = s.step(2);
  assert.ok(o.lsd.temp > OIL + 5, `LSD at ${o.lsd.temp} C`);
});

test("over-constrained ports are reported, not silently fought", () => {
  const s = new DCCD(P);
  for (const n of ["input", "front", "rear"]) Object.assign(s.ports[n], { mode: "speed", speed: 50 });
  const o = s.step(0.05);
  assert.ok(o.warnings.length > 0);
});

test("a warm coil draws less current at the same duty (copper resistance)", () => {
  const s = new DCCD(P);
  s.coil.duty = 0.539;
  const early = s.step(1);
  let late = early;
  for (let i = 0; i < 60; i++) late = s.step(1);    // a minute: the winding warms towards its balance
  assert.ok(late.coil.temp > early.coil.temp + 1, `coil ${early.coil.temp} -> ${late.coil.temp} C`);
  near(late.coil.resistance, R_AT(late.coil.temp), 1e-9, "resistance follows temperature");
  near(late.coil.currentMean, 0.539 * VS / late.coil.resistance, 2e-3, "current = average voltage / R");
  assert.ok(late.coil.currentMean < early.coil.currentMean, "less current when warm");
});
