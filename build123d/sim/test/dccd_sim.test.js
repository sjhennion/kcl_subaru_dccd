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
const COIL = el("coil"), PILOT = el("pilot"), LSD = el("lsd"), CAM = el("cam");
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
  const lsd = LSD.mu * LSD.faces * LSD.r_eff * pilot / CAM.lead;       // the cam wound to the pilot's torque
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

test("power balance: input = outputs + clutch heat + kinetic energy change + cam spring", () => {
  const s = road(new DCCD(P), { frontGrip: 60 });
  Object.assign(s.ports.input, { mode: "torque", torque: 250 });
  s.coil.duty = 3 / VS;
  // Step by step within 5 %: backward Euler damps the hub's impact when the balls reach the pack
  // (about 10 ms in). Summed over the run, within 0.5 %.
  let input = 0, err = 0;
  for (let i = 0; i < 2000; i++) {
    const o = s.step(2e-4), p = o.power, e = p.input - p.front - p.rear - p.clutches - p.kinetic - p.spring;
    near(e, 0, 0.05 * Math.abs(p.input) + 2, `power at t=${o.t.toFixed(4)}`);
    input += p.input; err += e;
  }
  near(err, 0, 0.005 * input, "energy over the run");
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

// The ball cam (SPEC.md 3.5): the pilot hub winds against the carrier, and the LSD's clamping force is
// the pack's compression, so it builds and releases with a lag.
test("ball cam: the hub winds and the LSD force builds over the cam's travel", () => {
  const s = new DCCD(P);
  Object.assign(s.ports.input, { mode: "torque", torque: 0 });
  Object.assign(s.ports.front, { mode: "speed", speed: 110, follow: 0.001 });
  Object.assign(s.ports.rear, { mode: "speed", speed: 90, follow: 0.001 });
  s.coil.duty = 0.539;
  const o = s.step(1.5);
  // Steady: wound to F = pilot torque / lead, past the play, short of the stop.
  near(o.cam.force, Math.abs(o.pilot.torque) / CAM.lead, 1e-3 * o.cam.force, "cam force = pilot torque / lead");
  near(o.camForce, o.cam.force, 1e-3 * o.cam.force, "the LSD sees the cam force");
  near(o.cam.lift, CAM.clearance + o.cam.force / CAM.stiffness, 1e-9, "lift = play + compression");
  assert.ok(o.cam.lift < CAM.stop.depth, `lift ${o.cam.lift} m is short of the ramp depth`);
  const deg = Math.abs(o.cam.angle) * 180 / Math.PI;
  assert.ok(deg > 3 && deg < 25, `hub wound ${deg} degrees`);
  // The balls roll at half the hub's angle against the carrier.
  near(o.angles.cam_balls - o.angles.carrier, (o.angles.pilot_hub - o.angles.carrier) / 2, 1e-9, "balls at half");
  // Ring faster than the carrier: the pilot drags the hub ahead of the carrier.
  assert.ok(o.speed.input > o.speed.rear && o.cam.angle > 0, "wound in the direction of the case's slip");
});

test("ball cam: a lock holds for seconds once the slip stops (the pilot keeps the cam wound)", () => {
  const s = road(new DCCD(P), { frontGrip: 30 });
  Object.assign(s.ports.input, { mode: "speed", speed: W + 5, follow: 0.02 });
  s.coil.duty = 0.539;
  const a = s.step(2), b = s.step(5);
  // Held: below 95 % of capacity, creeping only by the LSD's slip smoothing (0.05 rad/s scale).
  assert.ok(b.lsd.locked && Math.abs(b.lsd.slip) < 0.1, `LSD slip ${b.lsd.slip} rad/s`);
  assert.ok(b.cam.force > 0.97 * a.cam.force, `cam force ${a.cam.force} -> ${b.cam.force} N`);
  assert.ok(b.torque.rear > 4 * 30 * (TEETH.ring / TEETH.sun - 1), "still sending torque to the rear");
});

test("ball cam: the clamping force lags the coil, and falls away after it", () => {
  const s = new DCCD(P);
  Object.assign(s.ports.input, { mode: "torque", torque: 0 });
  Object.assign(s.ports.front, { mode: "speed", speed: 110, follow: 0.001 });
  Object.assign(s.ports.rear, { mode: "speed", speed: 90, follow: 0.001 });
  s.coil.duty = 0.539;
  const early = s.step(0.004);                       // the hub is still crossing the play
  assert.ok(early.cam.lift < CAM.clearance && early.lsd.capacity === 0, "no clamping in the first milliseconds");
  const on = s.step(1);
  s.coil.duty = 0;
  const off = s.step(1);
  assert.ok(on.lsd.capacity > 100, `LSD capacity ${on.lsd.capacity} N*m with the coil on`);
  assert.ok(off.lsd.capacity < 0.02 * on.lsd.capacity, `released: ${off.lsd.capacity} N*m`);
});
