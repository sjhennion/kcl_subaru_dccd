/*
 * Power flow through a running drivetrain (SPEC.md section 13): for every body, the power passing through it,
 * the torque that carries it, and which bodies it comes from and goes to. Read-only: it looks at an Engine after
 * a step and changes nothing.
 *
 * Every relation (gear mesh, spline, rolling) is held by a constraint torque: on body i it is row_i * lambda.
 * Each body that turns balances them against the torques from outside (ports), from the elements (clutches,
 * cams) and its own inertia: sum_r row_ri lambda_r = I_i alpha_i - tau_i. That fixes the lambdas (least squares:
 * a ring of relations, as round a planetary set, can be held more than one way). A constraint does no work in
 * all (row . w = 0), so what it takes from one body it gives to the others: the power entering body i through
 * relation r is row_ri lambda_r w_i. Shared out between the bodies that give and take it in each relation, and
 * netted between each pair (a planetary set's pin forces trade power back and forth between a pinion and its
 * carrier), that is the flow from body to body. A body's power is the sum of what enters it, its torque that power
 * over its speed. A pinion turning with its carrier is shown by the load on its teeth: its largest mesh torque at
 * its speed.
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DrivetrainFlow = factory();
})(this, function () {
  "use strict";

  function solveSym(A, b) {                       // Gaussian elimination with partial pivoting (A is copied)
    var n = b.length, M = A.map(function (r, i) { return r.concat([b[i]]); });
    for (var c = 0; c < n; c++) {
      var p = c;
      for (var r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      var t = M[c]; M[c] = M[p]; M[p] = t;
      if (Math.abs(M[c][c]) < 1e-300) continue;
      for (r = c + 1; r < n; r++) {
        var f = M[r][c] / M[c][c];
        if (f) for (var k = c; k <= n; k++) M[r][k] -= f * M[c][k];
      }
    }
    var x = new Array(n).fill(0);
    for (c = n - 1; c >= 0; c--) {
      if (Math.abs(M[c][c]) < 1e-300) continue;
      var s = M[c][n];
      for (k = c + 1; k < n; k++) s -= M[c][k] * x[k];
      x[c] = s / M[c][c];
    }
    return x;
  }

  /** {bodies: {id: {speed, torque, power, from: {id: W}, to: {id: W}}}, input: W at the `input` port, loss: W
   *  turned to heat in the clutches}. `from` and `to` name the bodies (or "port:<id>", "heat:<element>") that
   *  power comes from and goes to. */
  function flows(e) {
    if (!e.last) e.read("t");                     // a step's results (the engine peeks if none yet)
    var doc = e.doc, B = doc.bodies, n = B.length, rows = e.rows, R = rows.length, h = e.h;
    var w = B.map(function (b, i) { return e.N[i].reduce(function (s, x, j) { return s + x * e.q[j]; }, 0); });
    var w0 = e.qPrev ? B.map(function (b, i) { return e.N[i].reduce(function (s, x, j) { return s + x * e.qPrev[j]; }, 0); }) : w;
    var tau = new Array(n).fill(0), terms = [];   // terms: [body, torque, from/to label]
    e.ports.forEach(function (p) {
      if (p.type !== "rotational") return;
      var T = e.last.portT[p.id] || 0, i = e.bi[p.body];
      tau[i] += T; terms.push([i, T, "port:" + p.id]);
    });
    doc.elements.forEach(function (x) {
      if (!x.between) return;
      var T = x.type === "ball_cam" ? (e.last.cams[x.id] || {}).torque || 0 : (e.last.clutches[x.id] || {}).torque || 0;
      var a = e.bi[x.between[0]], b = e.bi[x.between[1]];
      tau[a] += T; tau[b] -= T;
      terms.push([a, T, x.between[1], x.id], [b, -T, x.between[0], x.id]);
    });
    // the constraint torques: least squares over the bodies that turn
    var live = [];
    for (var i = 0; i < n; i++) if (!B[i].fixed) live.push(i);
    var rhs = live.map(function (i) { return (B[i].inertia || 0) * (w[i] - w0[i]) / h - tau[i]; });
    var AtA = [], Atb = [];
    for (var r = 0; r < R; r++) {
      AtA.push(new Array(R).fill(0));
      Atb.push(live.reduce(function (s, i, k) { return s + rows[r][i] * rhs[k]; }, 0));
      for (var c = 0; c < R; c++) AtA[r][c] = live.reduce(function (s, i) { return s + rows[r][i] * rows[c][i]; }, 0);
      AtA[r][r] *= 1 + 1e-9;
    }
    var lam = solveSym(AtA, Atb);
    var out = {};
    B.forEach(function (b, i) { out[b.id] = { speed: w[i], power: 0, torque: 0, from: {}, to: {}, fixed: !!b.fixed }; });
    function add(o, k, v) { o[k] = (o[k] || 0) + v; }
    // relations: power from the bodies that give it to those that take it, shared out in proportion
    var pair = {}, load = new Array(n).fill(0);
    for (r = 0; r < R; r++) {
      var give = [], take = [], sum = 0;
      for (i = 0; i < n; i++) {
        if (!rows[r][i] || B[i].fixed) continue;
        load[i] = Math.max(load[i], Math.abs(rows[r][i] * lam[r]));
        var P = rows[r][i] * lam[r] * w[i];
        if (P > 0) { take.push([i, P]); sum += P; } else if (P < 0) give.push([i, -P]);
      }
      if (sum <= 0) continue;
      take.forEach(function (t) { give.forEach(function (g) { add(pair, g[0] + ">" + t[0], t[1] * g[1] / sum); }); });
    }
    for (var key in pair) {
      var ij = key.split(">").map(Number), back = pair[ij[1] + ">" + ij[0]] || 0, net = pair[key] - back;
      if (net <= 0) continue;
      var from = B[ij[0]].id, to = B[ij[1]].id;
      out[to].power += net; add(out[to].from, from, net); add(out[from].to, to, net);
    }
    // ports and elements
    var loss = 0;
    terms.forEach(function (t) {
      var o = out[B[t[0]].id], P = t[1] * w[t[0]];
      if (P > 0) { o.power += P; add(o.from, t[2], P); }
      else if (P < 0) add(o.to, t[2], -P);
    });
    doc.elements.forEach(function (x) { if (x.type === "friction_clutch") loss += (e.last.clutches[x.id] || {}).power || 0; });
    B.forEach(function (b, i) {
      var o = out[b.id], ws = Math.abs(w[i]);
      if (b.orbits && !B[e.bi[b.orbits.carrier]].fixed) o.power = Math.max(o.power, load[i] * ws);
      o.torque = ws > 0.5 ? o.power / ws : 0;
    });
    var inp = e.portIndex.input != null ? (e.last.portT.input || 0) * w[e.bi[e.ports[e.portIndex.input].body]] : null;
    return { bodies: out, input: inp, loss: loss };
  }

  return { flows: flows };
});
