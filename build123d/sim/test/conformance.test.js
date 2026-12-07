// The reference engine against the conformance vectors. Every engine (JS, Godot, ...) must pass
// the same vectors: sim/SPEC.md, "Conformance".
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("fs"), path = require("path"), crypto = require("crypto");
const { runScenario, within } = require("../conformance/runner.js");
const { engineAdapter } = require("../conformance/adapter.js");
const SC = require("../conformance/scenarios.json");

const root = path.join(__dirname, "..");
const compFile = path.join(root, "components", SC.component + ".json");
const component = JSON.parse(fs.readFileSync(compFile, "utf8"));
const EXP = require(`../conformance/${SC.component}.expected.json`);

test("the expected values were made from this component file", () => {
  const sha = crypto.createHash("sha256").update(fs.readFileSync(compFile)).digest("hex");
  assert.equal(EXP.component_sha256, sha,
    "the component changed since the vectors were made: review, then run node sim/tools/make_conformance.js");
});

for (const sc of SC.scenarios) {
  test(`scenario ${sc.id}`, () => {
    const got = runScenario(sc, engineAdapter(component), component.integration.step, EXP.values);
    const want = EXP.scenarios[sc.id];
    assert.equal(got.length, want.length);
    got.forEach((g, i) => {
      assert.equal(g.t, want[i].t);
      for (const name of EXP.values) {
        const a = g.values[name], b = want[i].values[name];
        assert.ok(within(name, a, b, EXP.tolerance), `${sc.id} t=${g.t} ${name}: ${a} vs ${b}`);
      }
    });
  });
}
