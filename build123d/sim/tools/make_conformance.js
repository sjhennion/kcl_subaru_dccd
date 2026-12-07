// Regenerate a component's expected values from the reference engine:
//   node sim/tools/make_conformance.js dccd_2004_2005
// Do this only when a change to the component or the engine is intended, and review the diff:
// the expected file is what every other engine (e.g. a Godot port) is held to.
"use strict";
const fs = require("fs"), path = require("path"), crypto = require("crypto");
const root = path.join(__dirname, "..");
const id = process.argv[2] || "dccd_2004_2005";
const compFile = path.join(root, "components", id + ".json");
const component = JSON.parse(fs.readFileSync(compFile, "utf8"));
const { runScenario } = require("../conformance/runner.js");
const { engineAdapter } = require("../conformance/adapter.js");
const SC = require("../conformance/scenarios.json");
const outFile = path.join(root, "conformance", id + ".expected.json");
const old = fs.existsSync(outFile) ? JSON.parse(fs.readFileSync(outFile, "utf8")) : null;
const names = old ? old.values : null;
if (!names) throw new Error("no value list: start from an existing expected file");
const out = Object.assign({}, old, {
  component: id,
  component_sha256: crypto.createHash("sha256").update(fs.readFileSync(compFile)).digest("hex"),
  generated_by: "reference engine (sim/engine.js)", step: component.integration.step, scenarios: {},
});
for (const sc of SC.scenarios) out.scenarios[sc.id] = runScenario(sc, engineAdapter(component), component.integration.step, names);
fs.writeFileSync(outFile, JSON.stringify(out, null, 1) + "\n");
console.log("wrote", path.relative(process.cwd(), outFile));
