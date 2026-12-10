// The DCCD control module (SPEC.md section 12): manual mode, the parking brake, the auto placeholder,
// and the module driving the DCCD through the drivetrain system.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { ECU, evaluate } = require("../dccd_ecu.js");
const { mergeSystem } = require("../engine.js");
const { DCCD } = require("../dccd_sim.js");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
const sys = load("systems/drivetrain_2004_2005.json");
const entry = sys.controllers.find((c) => c.id === "dccd_ecu");
const doc = load(entry.file);
const LOCKS = [0, 15, 35, 65, 85, 100];          // documented: the indicator's lock ratios

test("the system names the module and the port it drives; the port exists", () => {
  assert.equal(entry.drives, "coil");
  assert.equal(doc.drives.port, "coil");
  assert.ok(sys.ports.some((p) => p.id === "coil"));
});

test("manual mode: each dial position gives its level, lowest free, highest the full-lock duty", () => {
  assert.deepEqual(doc.manual.levels.map((l) => l.lock_pct), LOCKS);
  let prev = -1;
  doc.manual.levels.forEach((l, i) => {
    const o = evaluate(doc, { mode: "manual", dial: i });
    assert.equal(o.duty, l.duty); assert.equal(o.lock_pct, l.lock_pct); assert.equal(o.selected_lock_pct, l.lock_pct);
    assert.equal(o.auto_light, false); assert.equal(o.freed_by, null); assert.equal(o.placeholder, false);
    assert.ok(o.duty > prev, "duty rises with the dial"); prev = o.duty;
  });
  assert.equal(evaluate(doc, { dial: 0 }).duty, 0);
  assert.equal(evaluate(doc, { dial: LOCKS.length - 1 }).duty, 0.539);   // 2008MY full lock (estimate)
});

test("the parking brake frees the differential at every dial position, in both modes", () => {
  for (const mode of ["manual", "auto"])
    doc.manual.levels.forEach((l, i) => {
      const o = evaluate(doc, { mode, dial: i, parking_brake: true });
      assert.equal(o.duty, 0); assert.equal(o.lock_pct, 0); assert.equal(o.freed_by, "parking_brake");
      assert.equal(o.selected_lock_pct, mode === "manual" ? l.lock_pct : null);   // the dial still reads
    });
});

test("auto mode is a placeholder: free, AUTO lit, flagged", () => {
  const o = evaluate(doc, { mode: "auto", dial: 5 });
  assert.equal(o.duty, 0); assert.equal(o.lock_pct, 0); assert.equal(o.auto_light, true);
  assert.equal(o.freed_by, "auto_placeholder"); assert.equal(o.placeholder, true); assert.equal(o.selected_lock_pct, null);
});

test("inputs default, round and stay in range; an unknown mode is refused", () => {
  assert.deepEqual(evaluate(doc).inputs, { mode: "manual", dial: 0, parking_brake: false });
  assert.equal(evaluate(doc, { dial: 2.6 }).inputs.dial, 3);
  assert.equal(evaluate(doc, { dial: 99 }).lock_pct, 100);
  assert.equal(evaluate(doc, { dial: -4 }).lock_pct, 0);
  assert.throws(() => evaluate(doc, { mode: "sport" }), /mode must be one of/);
  assert.throws(() => evaluate({ format: "x" }), /drivetrain-controller/);
  const ecu = new ECU(doc); ecu.inputs.dial = 4;
  assert.equal(ecu.output().lock_pct, 85);
});

// The module driving the DCCD through the system: front wheels on ice, rear gripping.
function iceRun(inputs) {
  const docs = {}; for (const c of sys.components) docs[c.id] = load(c.file);
  const s = new DCCD(mergeSystem(sys, docs));
  s.gear = "4";
  Object.assign(s.ports.input, { mode: "speed", speed: 105 * s.ratio(), follow: 0.02 });
  Object.assign(s.ports.front, { mode: "load", roadSpeed: 100, grip: 30, stiffness: 400 });
  Object.assign(s.ports.rear, { mode: "load", roadSpeed: 100, grip: 2000, stiffness: 400 });
  s.coil.duty = evaluate(doc, inputs).duty;      // what an engine does each step (the module holds no state)
  s.setSpeed(100);
  return s.step(2);
}

test("on the car: more dial, more torque to the gripping rear; the parking brake opens it again", () => {
  const free = iceRun({ dial: 0 }), mid = iceRun({ dial: 3 }), full = iceRun({ dial: 5 });
  const braked = iceRun({ dial: 5, parking_brake: true });
  assert.ok(free.lsd.capacity < 1, `free: no LSD capacity (${free.lsd.capacity})`);
  assert.ok(mid.torque.rear > free.torque.rear + 50, `dial 3 sends more to the rear (${mid.torque.rear} vs ${free.torque.rear})`);
  assert.ok(full.torque.rear > mid.torque.rear, `dial 5 more again (${full.torque.rear} vs ${mid.torque.rear})`);
  assert.ok(full.coil.voltage > 6.0 && full.coil.voltage < 7.5, `full lock near the documented 6-7 V (${full.coil.voltage} V)`);
  assert.ok(braked.lsd.capacity < 1 && Math.abs(braked.torque.rear - free.torque.rear) < 1, "parking brake = free");
});
