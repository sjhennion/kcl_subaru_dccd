/*
 * Drivetrain engine: the reference implementation of sim/SPEC.md.
 *
 * Runs any drivetrain-component/1 document (sim/schema/drivetrain-component.schema.json):
 * rigid bodies tied by gear meshes and ratios, driven at ports, with friction clutches,
 * solenoids and clutch heat. Nothing here is specific to the DCCD; the DCCD is data
 * (sim/components/dccd_2004_2005.json). An engine in another language (GDScript, C#)
 * implements the same SPEC.md and must reproduce sim/conformance/*.expected.json.
 *
 * Works as a plain browser script (window.DrivetrainSim) and as a CommonJS module (node).
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DrivetrainSim = factory();
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  // ---- small dense linear algebra --------------------------------------------------------

  function zeros(n, m) { var a = []; for (var i = 0; i < n; i++) a.push(new Array(m).fill(0)); return a; }
  function dot(a, b) { var s = 0; for (var i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }

  /** Solve A x = b (A n x n) by Gaussian elimination with partial pivoting. */
  function solve(A, b) {
    var n = b.length, M = A.map(function (r, i) { return r.slice().concat([b[i]]); });
    for (var c = 0; c < n; c++) {
      var p = c;
      for (var r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      var t = M[c]; M[c] = M[p]; M[p] = t;
      if (Math.abs(M[c][c]) < 1e-14) throw new Error("singular system");
      for (r = c + 1; r < n; r++) {
        var f = M[r][c] / M[c][c];
        for (var k = c; k <= n; k++) M[r][k] -= f * M[c][k];
      }
    }
    var x = new Array(n);
    for (var i = n - 1; i >= 0; i--) {
      var s = M[i][n];
      for (var j = i + 1; j < n; j++) s -= M[i][j] * x[j];
      x[i] = s / M[i][i];
    }
    return x;
  }

  /** Orthonormal basis of the null space of the rows R (k x n), as n-vectors. */
  function nullBasis(R, n) {
    var basis = [], rows = [];
    // Orthonormalise the rows, then the unit vectors against them; what survives spans the null space.
    function orth(v, set) {
      v = v.slice();
      for (var i = 0; i < set.length; i++) { var d = dot(v, set[i]); for (var j = 0; j < n; j++) v[j] -= d * set[i][j]; }
      var l = Math.sqrt(dot(v, v));
      return l > 1e-10 ? v.map(function (x) { return x / l; }) : null;
    }
    R.forEach(function (r) { var o = orth(r, rows); if (o) rows.push(o); });
    for (var i = 0; i < n && rows.length + basis.length < n; i++) {
      var e = new Array(n).fill(0); e[i] = 1;
      var o = orth(e, rows.concat(basis));
      if (o) basis.push(o);
    }
    return basis;
  }

  function logcosh(x) { var a = Math.abs(x); return a + Math.log1p(Math.exp(-2 * a)) - Math.LN2; }

  // ---- the engine ------------------------------------------------------------------------

  var MODES = { torque: 1, speed: 1, load: 1 };

  function Engine(doc) {
    if (!doc || doc.format !== "drivetrain-component/1") throw new Error("not a drivetrain-component/1 document");
    this.doc = doc;
    var ig = doc.integration;
    this.h = ig.step; this.eps = ig.slip_smoothing; this.maxSpeed = ig.max_speed;
    var bodies = doc.bodies, n = bodies.length, bi = {};
    bodies.forEach(function (b, i) { bi[b.id] = i; });
    this.bi = bi;
    var coords = doc.coordinates.map(function (id) {
      if (!(id in bi)) throw new Error("coordinate " + id + " is not a body");
      if (bodies[bi[id]].fixed) throw new Error("coordinate " + id + " is a fixed body");
      return bi[id];
    });
    var dof = coords.length;
    this.dof = dof;

    // Relations as rows over all body speeds: row . w = 0.
    var rows = [];
    function idx(id, rel) { if (!(id in bi)) throw new Error("relation names unknown body " + id); return bi[id]; }
    doc.relations.forEach(function (r) {
      var row = new Array(n).fill(0);
      if (r.type === "gear_mesh") {
        var a = idx(r.a), b = idx(r.b), za = r.teeth_a, zb = r.teeth_b, s = r.internal ? -1 : 1;
        // external: za (wa - wc) + zb (wb - wc) = 0;  internal: za (wa - wc) - zb (wb - wc) = 0
        row[a] += za; row[b] += s * zb;
        if (r.carrier) row[idx(r.carrier)] -= za + s * zb;
      } else if (r.type === "ratio") {
        row[idx(r.a)] += 1; row[idx(r.b)] -= r.ratio;
      } else if (r.type === "rolling") {
        // a rolling element (ball, roller) between two races at the same radius moves at their mean
        row[idx(r.a)] += 2; row[idx(r.races[0])] -= 1; row[idx(r.races[1])] -= 1;
      } else throw new Error("unknown relation type " + r.type);
      rows.push(row);
    });

    // Speeds of all bodies from the coordinates: w = N q. Fixed bodies are 0, coordinates are
    // themselves, every other body follows from the relations (least squares, then checked).
    var free = [];
    for (var i = 0; i < n; i++) if (!bodies[i].fixed && coords.indexOf(i) < 0) free.push(i);
    var N = zeros(n, dof);
    coords.forEach(function (ci, j) { N[ci][j] = 1; });
    if (free.length) {
      var CtC = zeros(free.length, free.length);
      for (var p = 0; p < free.length; p++) for (var q = 0; q < free.length; q++)
        CtC[p][q] = rows.reduce(function (s, r) { return s + r[free[p]] * r[free[q]]; }, 0);
      for (var j = 0; j < dof; j++) {
        var rhs = free.map(function (fp) { return -rows.reduce(function (s, r) { return s + r[fp] * r[coords[j]]; }, 0); });
        var x;
        try { x = solve(CtC, rhs); } catch (e) {
          throw new Error("the relations do not determine the speed of every body from the coordinates");
        }
        free.forEach(function (fp, k) { N[fp][j] = x[k]; });
      }
    }
    rows.forEach(function (r) {
      for (var j = 0; j < dof; j++) {
        var s = 0, scale = 0;
        for (var i = 0; i < n; i++) { s += r[i] * N[i][j]; scale += Math.abs(r[i] * N[i][j]); }
        if (Math.abs(s) > 1e-9 * Math.max(1, scale))
          throw new Error("the relations are inconsistent with " + dof + " degrees of freedom (do the gears assemble?)");
      }
    });
    this.N = N;
    this.rows = rows;                                  // the relations, for sim/flow.js

    // Constant mass matrix in the coordinates: M = sum I_b N_b^T N_b.
    var M = zeros(dof, dof);
    bodies.forEach(function (b, i) {
      var I = b.inertia || 0;
      for (var p = 0; p < dof; p++) for (var q = 0; q < dof; q++) M[p][q] += I * N[i][p] * N[i][q];
    });
    this.M0 = M;

    var self = this;
    this.ports = doc.ports.map(function (p) {
      return p.type === "rotational" ? { id: p.id, type: p.type, G: N[idx(p.body)].slice(), body: p.body }
                                     : { id: p.id, type: p.type, element: p.element };
    });
    this.portIndex = {};
    this.ports.forEach(function (p, k) { self.portIndex[p.id] = k; });
    this.elements = {};
    doc.elements.forEach(function (e) {
      var el = { doc: e, type: e.type };
      if (e.type === "friction_clutch") {
        var a = N[idx(e.between[0])], b = N[idx(e.between[1])];
        el.b = a.map(function (x, k) { return x - b[k]; });
        el.k = e.mu * e.faces * e.r_eff;                       // capacity per newton of normal force
        el.eps = e.slip_smoothing || ig.slip_smoothing;
      } else if (e.type === "ball_cam") {
        var ca = N[idx(e.between[0])], cb = N[idx(e.between[1])];
        el.b = ca.map(function (x, k) { return x - cb[k]; });
      } else if (e.type !== "solenoid") throw new Error("unknown element type " + e.type);
      self.elements[e.id] = el;
    });
    this.reset();
  }

  Engine.prototype.reset = function () {
    this.t = 0; this.steps = 0; this.acc = 0;
    this.q = new Array(this.dof).fill(0);
    this.theta = new Array(this.dof).fill(0);
    this.settings = {};
    this.inputs = {};
    var self = this;
    this.ports.forEach(function (p) { self.settings[p.id] = p.type === "rotational" ? { mode: "torque", torque: 0 } : { value: 0 }; });
    for (var id in this.elements) {
      var el = this.elements[id];
      if (el.type === "solenoid") { el.current = 0; el.currentMean = 0; }
      if (el.doc.thermal) el.temperature = el.doc.thermal.ambient;
    }
    if (!this.options) this.options = { pwm_switching: false, pwm_frequency: null };   // kept across resets
    this.warnings = [];
    this.last = null;
    return this;
  };

  /** Run options (SPEC.md section 7): pwm_switching (false: solenoids see the average voltage;
   *  true: the supply is switched on and off at the PWM frequency) and pwm_frequency (Hz; null =
   *  each solenoid's nominal pwm_frequency). */
  Engine.prototype.setOption = function (name, value) {
    if (!(name in this.options)) throw new Error("no option " + name);
    this.options[name] = value;
    return this;
  };

  /** Every coordinate at speed w (rad/s); other bodies follow. */
  Engine.prototype.setSpeed = function (w) { this.q = this.q.map(function () { return w; }); this.last = null; return this; };

  /** Drive a rotational port; replaces its setting: {mode: torque|speed|load, torque, speed, follow,
   *  road_speed, grip, stiffness, load_inertia}. Missing fields take the defaults in SPEC.md. */
  Engine.prototype.setPort = function (id, s) {
    if (!(id in this.portIndex)) throw new Error("no port " + id);
    var p = this.ports[this.portIndex[id]];
    if (p.type !== "rotational") throw new Error("port " + id + " is not rotational");
    if (s.mode && !MODES[s.mode]) throw new Error("unknown port mode " + s.mode);
    var cur = {};                                       // replaces the port's setting (SPEC.md, Ports)
    for (var k in s) cur[k] = s[k];
    this.settings[id] = cur;
    return this;
  };

  /** Set an electrical port (voltage: volts; duty: 0 to 1), or a named input used by a normal-force source. */
  Engine.prototype.setInput = function (id, v) {
    var p = id in this.portIndex ? this.ports[this.portIndex[id]] : null;
    if (p && (p.type === "voltage" || p.type === "duty")) {
      this.settings[id].value = p.type === "duty" ? Math.max(0, Math.min(1, v)) : v;
    } else this.inputs[id] = v;
    return this;
  };

  /** How a solenoid is driven: {duty, supply, average} (duty null when its port gives a voltage). */
  Engine.prototype._drive = function (elementId) {
    for (var k = 0; k < this.ports.length; k++) {
      var p = this.ports[k];
      if (p.element !== elementId) continue;
      var v = this.settings[p.id].value || 0;
      if (p.type === "duty") {
        var sup = this.elements[elementId].doc.supply_voltage;
        return { duty: v, supply: sup, average: v * sup };
      }
      if (p.type === "voltage") return { duty: null, supply: null, average: v };
    }
    return { duty: null, supply: null, average: 0 };
  };
  Engine.prototype._voltage = function (elementId) { return this._drive(elementId).average; };

  /** Winding resistance at its temperature (copper: rises about 0.39 % per kelvin). */
  Engine.prototype._resistance = function (el) {
    var d = el.doc;
    if (!d.temp_coeff || el.temperature == null) return d.resistance;
    return d.resistance * (1 + d.temp_coeff * (el.temperature - (d.resistance_temp == null ? 20 : d.resistance_temp)));
  };

  /** Magnet pull from the step's mean current (SPEC.md 3.5). */
  Engine.prototype._solenoidForce = function (el) {
    var f = el.doc.force, x = Math.abs(el.currentMean == null ? el.current : el.currentMean) / f.current_knee;
    return f.force_sat * x * x / (1 + x * x);
  };

  /** Ball cam at relative angle phi (rad): lift = lead |phi|; the pack takes up its clearance, then
   *  compresses (stiffness), and past the ramp depth the balls bottom out (stop stiffness).
   *  Returns lift, compression, axial force F, energy U, dU/dphi and d2U/dphi2 (SPEC.md 3.6). */
  function camState(d, phi) {
    var lam = d.lead, x = lam * Math.abs(phi), sg = phi < 0 ? -1 : 1;
    var e1 = Math.max(0, x - d.clearance), e2 = d.stop ? Math.max(0, x - d.stop.depth) : 0;
    var k1 = d.stiffness, k2 = d.stop ? d.stop.stiffness : 0;
    var F = k1 * e1 + k2 * e2;
    return { lift: x, compression: e1, force: F, energy: 0.5 * k1 * e1 * e1 + 0.5 * k2 * e2 * e2,
             dU: sg * lam * F, d2U: lam * lam * ((e1 > 0 ? k1 : 0) + (e2 > 0 ? k2 : 0)) };
  }
  Engine.prototype._camAngle = function (el) { return dot(el.b, this.theta); };
  Engine.prototype._cam = function (id) {
    var el = this.elements[id];
    if (!el || el.type !== "ball_cam") throw new Error("no ball cam " + id);
    return camState(el.doc, this._camAngle(el));
  };

  /** Advance one solenoid by h: L di/dt = V(t) - R i, exact for piecewise-constant V. Returns the
   *  step's mean current and mean of i^2 (for the heat). With PWM switching, V(t) is the supply while
   *  the PWM phase is below the duty and 0 otherwise; every edge inside the step is resolved. */
  Engine.prototype._advanceSolenoid = function (el, h, t0) {
    var R = this._resistance(el), L = el.doc.inductance, dr = this._drive(el.doc.id);
    var segs = [];
    if (this.options.pwm_switching && dr.duty != null) {
      var f = this.options.pwm_frequency || el.doc.pwm_frequency, t = t0, t1 = t0 + h;
      if (!(f > 0)) throw new Error("PWM switching needs a frequency");
      while (t < t1 - 1e-15) {
        var ph = t * f - Math.floor(t * f), on = ph < dr.duty;
        var end = t + ((on ? dr.duty : 1) - ph) / f;
        if (end <= t + 1e-15) end = t + 1e-12;
        end = Math.min(end, t1);
        segs.push([end - t, on ? dr.supply : 0]);
        t = end;
      }
    } else segs.push([h, dr.average]);
    var i = el.current, sumI = 0, sumI2 = 0, a = R / L;
    segs.forEach(function (sg) {
      var dt = sg[0], iInf = sg[1] / R, d0 = i - iInf, e = Math.exp(-a * dt), g = (1 - e) / a;
      // integrals over the segment: i(t) = iInf + d0 e^{-a t}
      sumI += iInf * dt + d0 * g;
      sumI2 += iInf * iInf * dt + 2 * iInf * d0 * g + d0 * d0 * (1 - e * e) / (2 * a);
      i = iInf + d0 * e;
    });
    el.current = i;
    el.currentMean = sumI / h;
    el.resistanceNow = R;
    return { mean: sumI / h, meanSq: sumI2 / h, R: R };
  };

  /** Normal force and capacity of each clutch (sources may chain: a ball cam reads another clutch). */
  Engine.prototype._capacities = function () {
    var self = this, out = {}, busy = {};
    function cap(id) {
      if (id in out) return out[id].capacity;
      if (busy[id]) throw new Error("normal-force sources form a loop at " + id);
      busy[id] = true;
      var el = self.elements[id], src = el.doc.normal_force, F;
      if (src.source === "solenoid") F = self._solenoidForce(self.elements[src.element]);
      else if (src.source === "ball_cam") F = cap(src.clutch) * src.force_per_torque;
      else if (src.source === "cam") F = self._cam(src.element).force + (src.preload || 0);
      else if (src.source === "constant") F = src.force;
      else if (src.source === "input") {
        var v = self.inputs[src.input] || 0;
        if (src.full == null) F = Math.max(0, v);
        else {                                            // a fraction of `full`; `release`: of the force taken off
          var x = Math.min(1, Math.max(0, v));
          F = src.full * (src.release ? 1 - x : x);
        }
      }
      else throw new Error("unknown normal-force source " + src.source);
      out[id] = { normal_force: F, capacity: el.k * F };
      return out[id].capacity;
    }
    for (var id in this.elements) if (this.elements[id].type === "friction_clutch") cap(id);
    return out;
  };

  /** Advance by dt seconds of simulated time in whole steps; the remainder carries over. */
  Engine.prototype.advance = function (dt) {
    this.acc += dt;
    var n = Math.floor(this.acc / this.h + 1e-9);
    this.acc -= n * this.h;
    for (var i = 0; i < n; i++) this.step();
    return this;
  };

  /** One integration step of exactly h seconds (SPEC.md, "The step"). */
  Engine.prototype.step = function () {
    var h = this.h, w = this.q, dof = this.dof, self = this, eps = this.eps;
    this.warnings = [];

    // 1. Solenoids: current over the step (exact; with PWM switching, edge by edge), then the
    //    winding's self-heating at the step's resistance.
    var t0 = this.steps * h;
    for (var id in this.elements) {
      var el = this.elements[id];
      if (el.type !== "solenoid") continue;
      var r = this._advanceSolenoid(el, h, t0), th0 = el.doc.thermal;
      el.heat = r.R * r.meanSq;
      if (th0) el.temperature += h * (el.heat - th0.h * (el.temperature - th0.ambient)) / (th0.mass * th0.specific_heat);
    }
    // 2. Clutch capacities.
    var caps = this._capacities();

    // 3. Mass matrix (plus load inertias), speed constraints, and the force terms.
    var M = this.M0.map(function (r) { return r.slice(); });
    var cons = [], terms = [];
    this.ports.forEach(function (p) {
      if (p.type !== "rotational") return;
      var s = self.settings[p.id];
      if (s.mode === "speed") { cons.push(p); return; }
      if (s.mode === "torque") terms.push({ b: p.G, kind: "const", T: s.torque || 0, port: p.id });
      else {
        terms.push({ b: p.G, kind: "load", g: Math.max(s.grip == null ? 1 : s.grip, 1e-6), c: s.stiffness == null ? 400 : s.stiffness,
                     ref: s.road_speed || 0, port: p.id });
        if (s.load_inertia)
          for (var i = 0; i < dof; i++) for (var j = 0; j < dof; j++) M[i][j] += s.load_inertia * p.G[i] * p.G[j];
      }
    });
    // More independent speed ports than degrees of freedom: drop from the start of the port list.
    while (cons.length && nullBasis(cons.map(function (p) { return p.G; }), dof).length !== dof - cons.length) {
      var dropped = cons.shift();
      this.warnings.push("Too many ports are held at a speed: " + dropped.id + " follows the others.");
    }
    var springOld = 0;
    for (id in this.elements) {
      el = this.elements[id];
      if (el.type === "friction_clutch") terms.push({ b: el.b, kind: "fric", cap: caps[id].capacity, eps: el.eps, clutch: id });
      else if (el.type === "ball_cam") {
        var phi0 = this._camAngle(el);
        springOld += camState(el.doc, phi0).energy;
        terms.push({ b: el.b, kind: "cam", d: el.doc, phi0: phi0, cam: id });
      }
    }

    function term(t, v) {                               // [torque, slope, potential] at relative speed v
      if (t.kind === "const") return [t.T, 0, t.T * v];
      if (t.kind === "load") {
        var y = t.c * (v - t.ref) / t.g, th = Math.tanh(y);
        return [-t.g * th, -t.c * (1 - th * th), -t.g * t.g / t.c * logcosh(y)];
      }
      if (t.kind === "cam") {                         // spring at the angle the step ends on
        var cs = camState(t.d, t.phi0 + h * v);
        return [-cs.dU, -cs.d2U * h, -cs.energy / h];
      }
      if (t.cap <= 0) return [0, 0, 0];
      var e = t.eps || eps, z = v / e, tz = Math.tanh(z);
      return [-t.cap * tz, -t.cap * (1 - tz * tz) / e, -t.cap * e * logcosh(z)];
    }
    function evaluate(v) {
      var Q = new Array(dof).fill(0), J = zeros(dof, dof), psi = 0;
      terms.forEach(function (t) {
        var r = term(t, dot(t.b, v));
        psi += r[2];
        for (var i = 0; i < dof; i++) { Q[i] += t.b[i] * r[0]; for (var j = 0; j < dof; j++) J[i][j] += r[1] * t.b[i] * t.b[j]; }
      });
      return { Q: Q, J: J, psi: psi };
    }
    function Mdot(d) { return M.map(function (r) { return dot(r, d); }); }
    function phi(v, e) { var d = v.map(function (x, i) { return x - w[i]; }); return dot(d, Mdot(d)) / (2 * h) - e.psi; }

    // 4. Allowed speeds v = v0 + Z z: v0 meets the speed ports' targets, Z spans the rest.
    var Gc = cons.map(function (p) { return p.G; });
    var tgt = cons.map(function (p) {
      var s = self.settings[p.id], v = dot(p.G, w);
      return v + h * ((s.speed || 0) - v) / Math.max(s.follow == null ? 0.05 : s.follow, h);
    });
    var v0 = w.slice();
    if (Gc.length) {
      var GG = Gc.map(function (a) { return Gc.map(function (b) { return dot(a, b); }); });
      var lam0 = solve(GG, tgt.map(function (t, k) { return t - dot(Gc[k], w); }));
      Gc.forEach(function (g, k) { for (var i = 0; i < dof; i++) v0[i] += g[i] * lam0[k]; });
    }
    var Z = nullBasis(Gc, dof), nz = Z.length, zv = new Array(nz).fill(0);
    function at(z) { var v = v0.slice(); for (var a = 0; a < nz; a++) for (var i = 0; i < dof; i++) v[i] += Z[a][i] * z[a]; return v; }

    // 5. Minimise Phi(v) = (v - w)^T M (v - w) / 2h - Psi(v): Newton with a backtracking line search.
    var v1 = at(zv), e1 = evaluate(v1);
    for (var it = 0; it < 40 && nz > 0; it++) {
      var r = Mdot(v1.map(function (x, i) { return x - w[i]; })).map(function (x, i) { return x / h - e1.Q[i]; });
      var H = M.map(function (row, i) { return row.map(function (x, j) { return x / h - e1.J[i][j]; }); });
      var gz = Z.map(function (za) { return dot(za, r); });
      var Hz = Z.map(function (za) { return Z.map(function (zb) { return dot(za, H.map(function (row) { return dot(row, zb); })); }); });
      if (Math.sqrt(dot(gz, gz)) < 1e-9) break;
      var dz = solve(Hz, gz.map(function (x) { return -x; }));
      var slope = dot(gz, dz), f0 = phi(v1, e1), stp = 1, zt, vt, et;
      for (var ls = 0; ls < 30; ls++) {
        zt = zv.map(function (x, a) { return x + stp * dz[a]; });
        vt = at(zt); et = evaluate(vt);
        if (phi(vt, et) <= f0 + 1e-4 * stp * slope) break;
        stp *= 0.5;
      }
      var moved = 0; for (var i = 0; i < dof; i++) moved += Math.abs(vt[i] - v1[i]);
      zv = zt; v1 = vt; e1 = et;
      if (moved < 1e-12) break;
    }

    // 6. Guard against runaway (not physics).
    var capped = false;
    for (i = 0; i < dof; i++) if (Math.abs(v1[i]) > this.maxSpeed) { v1[i] = Math.sign(v1[i]) * this.maxSpeed; capped = true; }
    if (capped) this.warnings.push("A shaft reached the speed limit; nothing is holding it back.");

    // 7. Torques at the new speeds (exactly those the step used) and the speed ports' reactions.
    var portT = {}, clutch = {};
    this.ports.forEach(function (p) { if (p.type === "rotational") portT[p.id] = 0; });
    terms.forEach(function (t) {
      var T = term(t, dot(t.b, v1))[0];
      if (t.port) portT[t.port] = T; else if (t.clutch) clutch[t.clutch] = T;
    });
    if (Gc.length) {
      var e2 = evaluate(v1);
      var res = Mdot(v1.map(function (x, i) { return x - w[i]; })).map(function (x, i) { return x / h - e2.Q[i]; });
      var GG2 = Gc.map(function (a) { return Gc.map(function (b) { return dot(a, b); }); });
      var lam = solve(GG2, Gc.map(function (g) { return dot(g, res); }));
      cons.forEach(function (p, k) { portT[p.id] = lam[k]; });
    }

    var keOld = 0.5 * dot(w, Mdot(w)), keNew = 0.5 * dot(v1, Mdot(v1));
    this.qPrev = w;                                   // the step's starting speeds (sim/flow.js: accelerations)
    this.q = v1;
    for (i = 0; i < dof; i++) this.theta[i] += h * v1[i];
    this.steps += 1;
    this.t = this.steps * h;

    // 8. Clutch heat.
    var clutches = {}, heat = 0;
    for (id in this.elements) {
      el = this.elements[id];
      if (el.type !== "friction_clutch") continue;
      var slip = dot(el.b, v1), T = clutch[id] || 0, P = Math.abs(T * slip);
      heat += P;
      var th = el.doc.thermal;
      if (th) el.temperature += h * (P - th.h * (el.temperature - th.ambient)) / (th.mass * th.specific_heat);
      clutches[id] = { torque: T, slip: slip, power: P, capacity: caps[id].capacity, normal_force: caps[id].normal_force };
    }
    // 9. Ball cams at the new angles; the spring's stored energy.
    var cams = {}, springNew = 0;
    for (id in this.elements) {
      el = this.elements[id];
      if (el.type !== "ball_cam") continue;
      var phiN = this._camAngle(el), cs = camState(el.doc, phiN);
      springNew += cs.energy;
      cams[id] = { angle: phiN, lift: cs.lift, compression: cs.compression, force: cs.force, torque: -cs.dU, energy: cs.energy };
    }
    this.last = { portT: portT, clutches: clutches, cams: cams, heat: heat, kinetic: (keNew - keOld) / h, spring: (springNew - springOld) / h };
    return this;
  };

  /** Speed of a body (rad/s) and its angle (rad). */
  Engine.prototype.bodySpeed = function (id) { return dot(this.N[this.bi[id]], this.q); };
  Engine.prototype.bodyAngle = function (id) { return dot(this.N[this.bi[id]], this.theta); };

  /** A value by its generic name (SPEC.md, "Outputs"). */
  Engine.prototype.read = function (name) {
    if (!this.last) { var keep = this.steps; this._peek(); }
    // kind.<id>.quantity; ids from a system carry their component's prefix ("dccd.lsd").
    var p = name.split("."), id = p.slice(1, -1).join("."), q = p[p.length - 1];
    if (name === "t") return this.t;
    if (p[0] === "energy") id = p[1];
    if (p[0] === "bodies") {
      if (!(id in this.bi)) throw new Error("no body " + id);
      if (q === "speed") return this.bodySpeed(id);
      if (q === "angle") return this.bodyAngle(id);
    } else if (p[0] === "ports") {
      var port = this.ports[this.portIndex[id]];
      if (!port) throw new Error("no port " + id);
      if (port.type === "voltage") { if (q === "voltage") return this.settings[id].value || 0; }
      else {
        var w = dot(port.G, this.q), T = this.last.portT[id];
        if (q === "torque") return T;
        if (q === "speed") return w;
        if (q === "power") return T * w;
      }
    } else if (p[0] === "elements") {
      var el = this.elements[id];
      if (!el) throw new Error("no element " + id);
      if (el.type === "solenoid") {
        if (q === "current") return el.current;
        if (q === "current_mean") return el.currentMean == null ? el.current : el.currentMean;
        if (q === "force") return this._solenoidForce(el);
        if (q === "voltage") return this._voltage(id);
        if (q === "duty") { var dd = this._drive(id).duty; return dd == null ? null : dd; }
        if (q === "resistance") return this._resistance(el);
        if (q === "temperature") return el.temperature;
        if (q === "power") return el.heat != null ? el.heat : el.current * el.current * this._resistance(el);
      } else if (el.type === "ball_cam") {
        var cm = this.last.cams[id];
        if (q in cm) return cm[q];
      } else {
        var c = this.last.clutches[id];
        if (q === "temperature") return el.temperature;
        if (q in c) return c[q];
      }
    } else if (p[0] === "energy") {
      if (id === "heat") return this.last.heat;
      if (id === "kinetic") return this.last.kinetic;
      if (id === "spring") return this.last.spring;
      if (id === "ports") { var s = 0, self = this; this.ports.forEach(function (pp) { if (pp.type === "rotational") s += self.last.portT[pp.id] * dot(pp.G, self.q); }); return s; }
    }
    throw new Error("no value " + name);
  };

  /** Fill `last` without advancing time, so values can be read before the first step. */
  Engine.prototype._peek = function () {
    var save = { q: this.q.slice(), theta: this.theta.slice(), t: this.t, steps: this.steps, el: {} };
    for (var id in this.elements) save.el[id] = { current: this.elements[id].current, currentMean: this.elements[id].currentMean, temperature: this.elements[id].temperature };
    var h = this.h; this.h = 1e-9; this.step(); this.h = h;
    var last = this.last;
    this.q = save.q; this.theta = save.theta; this.t = save.t; this.steps = save.steps;
    for (id in save.el) { this.elements[id].current = save.el[id].current; this.elements[id].currentMean = save.el[id].currentMean; this.elements[id].temperature = save.el[id].temperature; }
    this.last = last;
  };

  // ---- systems: several components joined into one (SPEC.md section 9) --------------------

  /** Merge a drivetrain-system/1 document and its components (by component id in the system:
   *  {id: componentDoc}) into one drivetrain-component/1 document that the Engine runs. */
  function mergeSystem(sys, docs) {
    if (!sys || sys.format !== "drivetrain-system/1") throw new Error("not a drivetrain-system/1 document");
    var out = { format: "drivetrain-component/1", id: sys.id, name: sys.name, integration: sys.integration,
                coordinates: sys.coordinates.slice(), bodies: [], relations: [], ports: [], elements: [] };
    var known = {}, portOf = {};
    sys.components.forEach(function (c) {
      var d = docs[c.id];
      if (!d || d.format !== "drivetrain-component/1") throw new Error("component " + c.id + " is missing");
      // Ids are prefixed "<component>." unless the entry gives its own prefix ("" for the root).
      var pre = c.prefix == null ? c.id + "." : c.prefix;
      var P = function (id) { return pre + id; };
      d.bodies.forEach(function (b) {
        var nb = JSON.parse(JSON.stringify(b));
        nb.id = P(b.id);
        if (known[nb.id]) throw new Error("two components define body " + nb.id);
        if (nb.orbits) nb.orbits.carrier = P(nb.orbits.carrier);
        known[nb.id] = true;
        out.bodies.push(nb);
      });
      d.relations.forEach(function (r) {
        var nr = JSON.parse(JSON.stringify(r));
        ["a", "b", "carrier"].forEach(function (k) { if (nr[k]) nr[k] = P(nr[k]); });
        if (nr.races) nr.races = nr.races.map(P);
        out.relations.push(nr);
      });
      d.elements.forEach(function (e) {
        var ne = JSON.parse(JSON.stringify(e));
        ne.id = P(e.id);
        if (ne.between) ne.between = ne.between.map(P);
        var nf = ne.normal_force;
        if (nf) {
          if (nf.element) nf.element = P(nf.element);
          if (nf.clutch) nf.clutch = P(nf.clutch);
          if (nf.input) nf.input = P(nf.input);
        }
        out.elements.push(ne);
      });
      d.ports.forEach(function (pt) {
        var np = JSON.parse(JSON.stringify(pt));
        if (np.body) np.body = P(np.body);
        if (np.element) np.element = P(np.element);
        portOf[c.id + "." + pt.id] = np;                    // system ports name "<component>.<port>"
        np.component = c.id;
      });
    });
    (sys.connections || []).forEach(function (cn) {
      var r = JSON.parse(JSON.stringify(cn));
      delete r.note;
      ["a", "b", "carrier"].forEach(function (k) {
        if (r[k] && !known[r[k]]) throw new Error("connection names unknown body " + r[k]);
      });
      out.relations.push(r);
    });
    // Only the ports the system lists are driven from outside, under the system's names.
    sys.ports.forEach(function (sp) {
      var src = portOf[sp.from];
      if (!src) throw new Error("system port " + sp.id + " comes from unknown port " + sp.from);
      var np = JSON.parse(JSON.stringify(src));
      np.id = sp.id;
      delete np.component;
      if (sp.role) np.role = sp.role;
      if (sp.engine) np.engine = JSON.parse(JSON.stringify(sp.engine));     // the engine behind it (SPEC.md 9.5)
      out.ports.push(np);
    });
    sys.coordinates.forEach(function (id) { if (!known[id]) throw new Error("coordinate " + id + " is not a body"); });
    return out;
  }

  return { Engine: Engine, mergeSystem: mergeSystem, solve: solve, nullBasis: nullBasis };
});
