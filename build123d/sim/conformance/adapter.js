// The generic adapter (see runner.js) over the reference engine.
"use strict";
const { Engine } = require("../engine.js");

function engineAdapter(component) {
  const e = new Engine(component);
  return {
    engine: e,
    setSpeed: (w) => e.setSpeed(w),
    setPort: (id, s) => e.setPort(id, s),
    setInput: (id, v) => e.setInput(id, v),
    setOption: (k, v) => e.setOption(k, v),
    step: () => e.step(),
    read: (name) => e.read(name),
  };
}
module.exports = { engineAdapter };
