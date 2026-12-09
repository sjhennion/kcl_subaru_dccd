/*
 * DCCD control module (reference implementation of sim/SPEC.md section 12).
 *
 * The module is data: sim/controllers/dccd_ecu_2004_2005.json (drivetrain-controller/1). This
 * file turns its inputs (mode, dial, parking brake) into its outputs (the coil port's PWM duty,
 * the indicator's lock ratio, the AUTO light). It holds no state: the same inputs always give the
 * same outputs, so an engine can call it once per step, or only when an input changes.
 *
 * Browser: exposes window.DCCDECU. Node: require("./dccd_ecu.js").
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCCDECU = factory();
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  function inputDoc(doc, id) {
    for (var i = 0; i < doc.inputs.length; i++) if (doc.inputs[i].id === id) return doc.inputs[i];
    throw new Error("controller " + doc.id + " has no input " + id);
  }

  /** The inputs with every missing one at its default, the dial rounded and held to its range. */
  function normalise(doc, inputs) {
    inputs = inputs || {};
    var out = {};
    doc.inputs.forEach(function (d) { out[d.id] = inputs[d.id] == null ? d.default : inputs[d.id]; });
    var m = inputDoc(doc, "mode");
    if (m.values.indexOf(out.mode) < 0) throw new Error("mode must be one of " + m.values.join(", "));
    var dial = inputDoc(doc, "dial");
    out.dial = Math.max(dial.min, Math.min(dial.max, Math.round(+out.dial || 0)));
    out.parking_brake = !!out.parking_brake;
    return out;
  }

  /** Outputs for these inputs (SPEC.md 12): {duty, lock_pct, selected_lock_pct, auto_light,
   *  freed_by, placeholder}. */
  function evaluate(doc, inputs) {
    if (!doc || doc.format !== "drivetrain-controller/1") throw new Error("not a drivetrain-controller/1 document");
    var x = normalise(doc, inputs);
    var level = null;
    if (x.mode === "manual") {
      for (var i = 0; i < doc.manual.levels.length; i++) if (doc.manual.levels[i].dial === x.dial) level = doc.manual.levels[i];
      if (!level) throw new Error("controller " + doc.id + " has no level for dial " + x.dial);
    }
    var freedBy = x.parking_brake ? "parking_brake" : x.mode === "auto" ? "auto_placeholder" : null;
    return {
      duty: freedBy ? 0 : level.duty,
      lock_pct: freedBy ? 0 : level.lock_pct,
      selected_lock_pct: level ? level.lock_pct : null,
      auto_light: x.mode === "auto",
      freed_by: freedBy,
      placeholder: x.mode === "auto",
      inputs: x,
    };
  }

  /** A controller bound to its document, with its inputs as fields:
   *    var ecu = new ECU(doc); ecu.inputs.dial = 5; ecu.output().duty  // 0.539 */
  function ECU(doc) {
    this.doc = doc;
    this.inputs = normalise(doc, {});
  }
  ECU.prototype.output = function () { return evaluate(this.doc, this.inputs); };
  ECU.prototype.levels = function () { return this.doc.manual.levels.slice(); };

  return { ECU: ECU, evaluate: evaluate };
});
