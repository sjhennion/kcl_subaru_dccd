// Runs drivetrain scenarios against any implementation that offers the generic adapter:
//   adapter.setSpeed(w)                          all bodies at one speed (rad/s), before t = 0
//   adapter.setPort(id, settings)                settings as in scenarios.json
//   adapter.setInput(id, value)                  e.g. coil duty (0-1)
//   adapter.setOption(name, value)               engine options, e.g. pwm_switching
//   adapter.step(h)                              advance exactly one integration step
//   adapter.read(name)                           a value by its generic name (see SPEC.md)
// A port to another language (GDScript, C#) reimplements this ~40-line runner.
"use strict";

function runScenario(sc, adapter, h, names) {
  const steps = (t) => Math.round(t / h);
  const ev = sc.events.slice().sort((a, b) => a.t - b.t);
  const cps = sc.checkpoints.map(steps);
  const last = Math.max(...cps);
  adapter.setSpeed(sc.initial.speed);
  const out = [];
  let e = 0;
  for (let n = 0; n <= last; n++) {
    while (e < ev.length && steps(ev[e].t) === n) {   // options, then ports, then inputs
      for (const [k, v] of Object.entries(ev[e].options || {})) adapter.setOption(k, v);
      for (const [id, s] of Object.entries(ev[e].ports || {})) adapter.setPort(id, s);
      for (const [id, v] of Object.entries(ev[e].inputs || {})) adapter.setInput(id, v);
      e++;
    }
    if (n > 0) adapter.step(h);
    if (cps.includes(n)) {
      const values = {};
      for (const name of names) values[name] = adapter.read(name);
      out.push({ t: +(n * h).toFixed(10), values });
    }
  }
  return out;
}

/** Compare one value against the expected one with the file's tolerances. */
function within(name, got, want, tol) {
  const q = name.split(".").pop();
  const abs = (tol.abs && (tol.abs[q] ?? tol.abs.default)) || 0;
  return Math.abs(got - want) <= abs + tol.rel * Math.abs(want);
}

module.exports = { runScenario, within };
