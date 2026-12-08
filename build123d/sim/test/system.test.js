// Systems (SPEC.md section 9): components joined into one, solved together.
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path");
const { Engine, mergeSystem } = require("../engine.js");
const { runScenario, within } = require("../conformance/runner.js");
const SC = require("../conformance/scenarios.json");
const EXP = require("../conformance/dccd_2004_2005.expected.json");

const root = path.join(__dirname, "..");
const load = (f) => JSON.parse(fs.readFileSync(path.join(root, f), "utf8"));
function loadSystem(file) {
  const sys = load(file), docs = {};
  for (const c of sys.components) docs[c.id] = load(c.file);
  return { sys, merged: mergeSystem(sys, docs) };
}
const { sys, merged } = loadSystem("systems/drivetrain_2004_2005.json");

// The system's name for a DCCD value: bodies and elements carry the "dccd." prefix; ports keep
// the system's names (input, front, rear, coil).
const inSystem = (name) => name.replace(/^(bodies|elements)\./, "$1.dccd.");

test("the drivetrain system lists every stage out to the tyres, stubs included", () => {
  const ids = sys.components.map((c) => c.id);
  for (const s of ["transmission", "dccd", "front_diff", "front_axles", "front_wheels",
                   "transfer_driven_gear", "propshaft", "rear_diff", "rear_axles", "rear_wheels"])
    assert.ok(ids.includes(s), s);
  assert.deepEqual(merged.ports.map((p) => p.id).sort(), ["coil", "front", "input", "rear"]);
  assert.equal(merged.ports.find((p) => p.id === "front").body, "front_wheels.shaft");
});

test("with every stage outside the DCCD a stub, the system gives exactly the DCCD's results", () => {
  for (const sc of SC.scenarios) {
    const e = new Engine(merged);
    const adapter = { setSpeed: (w) => e.setSpeed(w), setPort: (id, s) => e.setPort(id, s), setInput: (id, v) => e.setInput(id, v),
                      setOption: (k, v) => e.setOption(k, v), step: () => e.step(), read: (n) => e.read(inSystem(n)) };
    const got = runScenario(sc, adapter, merged.integration.step, EXP.values), want = EXP.scenarios[sc.id];
    got.forEach((g, i) => {
      for (const name of EXP.values)
        assert.ok(within(name, g.values[name], want[i].values[name], EXP.tolerance),
                  `${sc.id} t=${g.t} ${name}: ${g.values[name]} vs ${want[i].values[name]}`);
    });
  }
});

test("merging refuses a connection to a body that does not exist", () => {
  const bad = JSON.parse(JSON.stringify(sys));
  bad.connections.push({ type: "ratio", a: "propshaft.shaft", b: "dccd.nothing", ratio: 1 });
  const docs = {}; for (const c of bad.components) docs[c.id] = load(c.file);
  assert.throws(() => mergeSystem(bad, docs), /unknown body dccd.nothing/);
});
