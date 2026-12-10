// Front differential (components/front_diff.json): hypoid +3.9, the APTRAC (cam followers between face cams).
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine } = require("../engine.js");

const DOC = JSON.parse(fs.readFileSync(path.join(__dirname, "..", "components", "front_diff.json"), "utf8"));
const near = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg}: ${a} vs ${b} (tol ${tol})`);
const el = (id) => DOC.elements.find((e) => e.id === id);
function run(set, steps = 10000) {
  const e = new Engine(DOC).setSpeed(0);
  set(e);
  for (let i = 0; i < steps; i++) e.step();
  return e;
}

test("hypoid 39:10, the pinion behind the axle: the case turns +1/3.9 of the pinion, the cams with it", () => {
  const e = run((e) => {
    e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });
    for (const s of ["left", "right"]) e.setPort(s, { mode: "load", road_speed: 10, grip: 500, stiffness: 400 });
  });
  near(e.read("bodies.case.speed"), 10, 1e-6, "case");
  near(e.read("bodies.left.speed"), 10, 1e-6, "left");
  near(e.read("bodies.right.speed"), 10, 1e-6, "right");
  assert.equal(e.warnings.length, 0);
});

test("the cams turn about the cage's speed: one faster, the other slower by as much", () => {
  const e = run((e) => {
    e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });        // case 10
    e.setPort("left", { mode: "speed", speed: 12, follow: 0.01 });
    e.setPort("right", { mode: "load", grip: 5000, stiffness: 400 });
  });
  near(e.read("bodies.right.speed"), 8, 1e-6, "right = 2 case - left");
  near(e.read("bodies.followers.speed"), 10, 1e-3, "the followers with the cage");
});

test("the initial torque: case free, one side held, turning the other takes the spring's torque", () => {
  const T0 = el("aptrac_left").mu * el("aptrac_left").r_eff * el("aptrac_left").normal_force.preload;
  const e = run((e) => {
    e.setPort("in", { mode: "torque", torque: 0 });
    e.setPort("right", { mode: "speed", speed: 0, follow: 0.01 });
    e.setPort("left", { mode: "speed", speed: 2, follow: 0.01 });
  });
  near(e.read("bodies.case.speed"), 1, 1e-6, "the case turns at half speed");
  near(e.read("ports.left.torque"), T0, 0.05, "torque to turn it");
  near(T0, 20, 1e-9, "the spec's initial torque");
});

test("torque bias: one wheel on ice, the other gets the cams' friction on top (bias as the provenance says)", () => {
  const c = el("aptrac_left"), cam = el("cam");
  const k = c.mu * c.faces * c.r_eff, grip = 20;
  const Ts = (grip + k * c.normal_force.preload) / (0.5 - k / cam.lead), C = k * (Ts / cam.lead + c.normal_force.preload);
  for (const [low, high] of [["left", "right"], ["right", "left"]]) {
    const e = run((e) => {
      e.setPort("in", { mode: "speed", speed: 39, follow: 0.01 });
      e.setPort(low, { mode: "load", road_speed: 0, grip, stiffness: 400 });
      e.setPort(high, { mode: "load", road_speed: 0, grip: 2000, stiffness: 400 });
    });
    near(e.read(`ports.${low}.torque`), -grip, 0.01, `${low} (on ice)`);
    near(e.read(`ports.${high}.torque`), -(grip + 2 * C), 0.05, `${high} gets the bias`);
    assert.ok(Math.abs(e.read(`bodies.${low}.speed`)) > Math.abs(e.read(`bodies.${high}.speed`)), "the wheel on ice spins");
  }
  const b = 2 * c.mu * c.r_eff / cam.lead;                              // = 2 mu / sin(2 beta)
  near((1 + b) / (1 - b), DOC.provenance.torque_bias_ratio, 0.01, "bias ratio");
  assert.ok(DOC.provenance.torque_bias_ratio > 1.5 && DOC.provenance.torque_bias_ratio < 3);
});
