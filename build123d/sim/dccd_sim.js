/*
 * DCCD mechanism simulation (2004-2005 STi, electromagnetic only).
 *
 * One component with four inputs, written so a larger drivetrain model can drive it later:
 *   ports.input  - the differential case (ring gear), driven by the transmission
 *   ports.front  - the sun gear, out to the front drive pinion shaft
 *   ports.rear   - the planetary carrier, out to the transfer drive gear
 *   coil.voltage - average voltage across the electromagnet coil
 *
 * Each mechanical port is driven in one of three modes:
 *   "torque" - a fixed torque applied to the shaft by the outside (N*m)
 *   "speed"  - the outside holds the shaft at a speed (rad/s); the torque it takes is reported
 *   "load"   - a tyre-like load: torque = -grip * tanh(stiffness * (w - roadSpeed) / grip),
 *              plus an optional load inertia. A low grip stands for a wheel on ice.
 * Torques are always the torque the outside applies to the DCCD member (so an output that
 * delivers drive shows a negative port torque; `delivered` reports it with the sign flipped).
 *
 * Mechanics (see sim/README.md):
 *   Double-pinion planetary, ring input: w_ring = k*w_sun + (1-k)*w_carrier, k = Zs/Zr.
 *   Generalised speeds q = [w_sun, w_carrier]. Every body b has a velocity vector a_b with
 *   w_b = a_b . q, so the mass matrix is M = sum I_b a_b a_b^T (pinions included with their
 *   own spin). Ports add G_p (their member's a vector) and clutches act on relative speeds.
 *   Pilot clutch: case <-> pilot hub (turns with the carrier). Capacity from the magnet pull.
 *   Ball cam (V ramps): pilot torque -> axial force -> LSD clutch capacity (sun <-> carrier).
 *   The cam is taken as wound up, so LSD capacity = gain * pilot capacity.
 *   Friction is Coulomb, smoothed over a small slip; it is integrated implicitly (the friction
 *   and load slopes go into the matrix), so the step size can stay at a fraction of a ms.
 *   Speed ports are constraints, solved with their reaction torques (a small KKT system).
 *
 * Works as a plain browser script (window.DCCDSim) and as a CommonJS module (node).
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DCCDSim = factory();
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  var RPM = Math.PI / 30;                       // rad/s per rpm

  function dot(a, b) { return a[0] * b[0] + a[1] * b[1]; }

  /** Solve A x = b by Gaussian elimination with partial pivoting (A is n x n, small). */
  function solve(A, b) {
    var n = b.length, M = A.map(function (r, i) { return r.slice().concat([b[i]]); });
    for (var c = 0; c < n; c++) {
      var p = c;
      for (var r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      var t = M[c]; M[c] = M[p]; M[p] = t;
      var d = M[c][c];
      if (Math.abs(d) < 1e-14) throw new Error("singular system");
      for (r = c + 1; r < n; r++) {
        var f = M[r][c] / d;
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

  function defaultPort(mode) {
    return { mode: mode, torque: 0, speed: 0, roadSpeed: 0, stiffness: 400, grip: 1500,
             loadInertia: 0, follow: 0.05 };
  }

  /**
   * @param {object} p  parameters, as build_viewer.py writes them into model.json `sim`
   */
  function DCCD(p) {
    this.p = p;
    var zs = p.teeth.sun, zp = p.teeth.pinion, zr = p.teeth.ring;
    this.k = zs / zr;
    var k = this.k, e = zs / zp;
    // Velocity vectors of each member in q = [w_sun, w_carrier].
    this.a = {
      sun: [1, 0], carrier: [0, 1], ring: [k, 1 - k],
      pinion_inner: [-e, 1 + e],                 // absolute spin of an inner pinion
      pinion_outer: [e, 1 - e],                  // absolute spin of an outer pinion
    };
    this.G = { input: this.a.ring, front: this.a.sun, rear: this.a.carrier };
    // Constant part of the mass matrix.
    var M = [[0, 0], [0, 0]], self = this;
    function add(I, a) { for (var i = 0; i < 2; i++) for (var j = 0; j < 2; j++) M[i][j] += I * a[i] * a[j]; }
    ["ring", "sun", "carrier"].forEach(function (m) { add(p.inertia[m].inertia, self.a[m]); });
    p.pinions.forEach(function (b) { add(b.spin_inertia, self.a[b.kind]); });
    this.M0 = M;
    var c = p.clutch;
    // N*m of LSD capacity per N*m of pilot capacity (wound-up ball cam).
    this.camGain = c.lsd.mu * c.lsd.faces * c.lsd.r_eff * p.ball_cam.force_per_torque;
    this.maxStep = 2e-4;
    this.reset();
  }

  DCCD.prototype.reset = function () {
    this.ports = { input: defaultPort("torque"), front: defaultPort("load"), rear: defaultPort("load") };
    this.coil = { voltage: 0 };
    this.t = 0;
    this.w = [0, 0];                     // [w_sun, w_carrier], rad/s
    this.theta = [0, 0];                 // angles, rad
    this.current = 0;
    var oil = this.p.thermal.oil_temp_c;
    this.temp = { lsd: oil, pilot: oil };
    this.out = null;
    this.warnings = [];
    return this;
  };

  /** Set every shaft to the same speed (rad/s), e.g. to start at a road speed. */
  DCCD.prototype.setSpeed = function (w) { this.w = [w, w]; return this; };

  DCCD.prototype.magnetForce = function (i) {
    var m = this.p.magnet, x = Math.abs(i) / m.current_knee_a;
    return m.force_sat_n * x * x / (1 + x * x);
  };

  /** Pilot and LSD torque capacities (N*m) for a coil current. */
  DCCD.prototype.capacities = function (i) {
    var c = this.p.clutch, F = this.magnetForce(i);
    var pilot = c.pilot.mu * c.pilot.faces * c.pilot.r_eff * F;
    return { magnetForce: F, pilot: pilot, camForce: pilot * this.p.ball_cam.force_per_torque,
             lsd: this.camGain * pilot };
  };

  /** Torque the outside applies through a port, and its slope d(torque)/d(port speed). */
  DCCD.prototype.portTorque = function (port, w) {
    if (port.mode === "torque") return [port.torque, 0];
    if (port.mode === "load") {
      var g = Math.max(port.grip, 1e-6), x = port.stiffness * (w - port.roadSpeed) / g;
      var th = Math.tanh(x);
      return [-g * th, -port.stiffness * (1 - th * th)];
    }
    return [0, 0];
  };

  function friction(cap, slip, eps) {
    var th = Math.tanh(slip / eps);
    return [-cap * th, -cap * (1 - th * th) / eps];      // torque on the faster side, and its slope
  }

  /** Advance the simulation by dt seconds (split into steps of at most maxStep). */
  DCCD.prototype.step = function (dt) {
    var n = Math.max(1, Math.ceil(dt / this.maxStep)), h = dt / n;
    for (var s = 0; s < n; s++) this._step(h);
    return this.outputs();
  };

  DCCD.prototype._step = function (h) {
    var p = this.p, k = this.k, w = this.w, self = this;
    // Coil: L di/dt = V - R i (exact for a constant voltage over the step).
    var R = p.coil.resistance_ohm, L = p.coil.inductance_h, iInf = this.coil.voltage / R;
    this.current = iInf + (this.current - iInf) * Math.exp(-h * R / L);
    var cap = this.capacities(this.current);

    var M = [[this.M0[0][0], this.M0[0][1]], [this.M0[1][0], this.M0[1][1]]];
    var cons = [], names = ["input", "front", "rear"];
    names.forEach(function (name) {
      var port = self.ports[name], G = self.G[name];
      if (port.mode === "speed") cons.push(name);
      else if (port.mode === "load" && port.loadInertia)
        for (var i = 0; i < 2; i++) for (var j = 0; j < 2; j++) M[i][j] += port.loadInertia * G[i] * G[j];
    });
    this.warnings = [];
    if (cons.length === 3) {                          // three speeds over-constrain a 2-DOF set
      cons = ["front", "rear"];
      this.warnings.push("All three ports set to speed: the input speed follows the outputs.");
    }
    var eps = p.clutch.slip_smoothing;
    var bL = [1, -1], bP = [k, -k];                   // sun - carrier, ring - carrier

    // Every force here is a constant torque or dissipative (friction, tyre loads), so it is the
    // gradient of a concave potential Psi. The backward Euler step
    //     M (w1 - w)/h = Q(w1) + G_c^T lambda,   G_c w1 = speed-port targets
    // is then the minimum of the convex function
    //     Phi(w1) = (w1 - w)^T M (w1 - w) / (2h) - Psi(w1)
    // over the speeds the speed ports allow. Newton with a backtracking line search finds it
    // reliably even where friction is steep (near lock) and flat (fully slipping).
    var terms = [];                                   // {b, kind, ...}: forces on relative speed b.v
    names.forEach(function (name) {
      if (cons.indexOf(name) >= 0) return;
      var port = self.ports[name], G = self.G[name];
      if (port.mode === "torque") terms.push({ b: G, kind: "const", T: port.torque, port: name });
      else if (port.mode === "load") terms.push({ b: G, kind: "load", g: Math.max(port.grip, 1e-6), c: port.stiffness, ref: port.roadSpeed, port: name });
    });
    terms.push({ b: bL, kind: "fric", cap: cap.lsd, clutch: "lsd" });
    terms.push({ b: bP, kind: "fric", cap: cap.pilot, clutch: "pilot" });

    function logcosh(x) { var a = Math.abs(x); return a + Math.log1p(Math.exp(-2 * a)) - Math.LN2; }
    function term(t, v) {                              // [torque, slope, potential] at relative speed v
      if (t.kind === "const") return [t.T, 0, t.T * v];
      if (t.kind === "load") {
        var y = t.c * (v - t.ref) / t.g, th = Math.tanh(y);
        return [-t.g * th, -t.c * (1 - th * th), -t.g * t.g / t.c * logcosh(y)];
      }
      if (t.cap <= 0) return [0, 0, 0];
      var z = v / eps, tz = Math.tanh(z);
      return [-t.cap * tz, -t.cap * (1 - tz * tz) / eps, -t.cap * eps * logcosh(z)];
    }
    function evaluate(v) {                            // Q, J and Psi at speeds v
      var Q = [0, 0], J = [[0, 0], [0, 0]], psi = 0;
      terms.forEach(function (t) {
        var r = term(t, dot(t.b, v));
        psi += r[2];
        for (var i = 0; i < 2; i++) { Q[i] += t.b[i] * r[0]; for (var j = 0; j < 2; j++) J[i][j] += r[1] * t.b[i] * t.b[j]; }
      });
      return { Q: Q, J: J, psi: psi };
    }
    function phi(v, e) {
      var d = [v[0] - w[0], v[1] - w[1]];
      return (d[0] * (M[0][0] * d[0] + M[0][1] * d[1]) + d[1] * (M[1][0] * d[0] + M[1][1] * d[1])) / (2 * h) - e.psi;
    }

    // Allowed speeds: v = v0 + N z (z has 2 - number-of-speed-ports entries).
    var Gc = cons.map(function (name) { return self.G[name]; });
    var tgt = cons.map(function (name) {
      var G = self.G[name], port = self.ports[name], v = dot(G, w);
      return v + h * (port.speed - v) / Math.max(port.follow, h);
    });
    var v0, N;
    if (Gc.length === 0) { v0 = w.slice(); N = [[1, 0], [0, 1]]; }
    else if (Gc.length === 1) {
      var g = Gc[0], gg = dot(g, g), lam0 = (tgt[0] - dot(g, w)) / gg;
      v0 = [w[0] + lam0 * g[0], w[1] + lam0 * g[1]];
      N = [[-g[1]], [g[0]]];
    } else { v0 = solve([Gc[0].slice(), Gc[1].slice()], tgt); N = [[], []]; }
    var nz = N[0].length, zv = new Array(nz).fill(0);
    function at(z) { var v = v0.slice(); for (var a = 0; a < nz; a++) { v[0] += N[0][a] * z[a]; v[1] += N[1][a] * z[a]; } return v; }

    var v1 = at(zv), e1 = evaluate(v1);
    for (var it = 0; it < 40 && nz > 0; it++) {
      // Gradient and Hessian of Phi in z.
      var r = [0, 0], H = [[0, 0], [0, 0]];
      for (var i = 0; i < 2; i++) {
        r[i] = (M[i][0] * (v1[0] - w[0]) + M[i][1] * (v1[1] - w[1])) / h - e1.Q[i];
        for (var j = 0; j < 2; j++) H[i][j] = M[i][j] / h - e1.J[i][j];
      }
      var gz = [], Hz = [];
      for (var a = 0; a < nz; a++) {
        gz.push(N[0][a] * r[0] + N[1][a] * r[1]);
        Hz.push([]);
        for (var c2 = 0; c2 < nz; c2++) {
          var hv = [H[0][0] * N[0][c2] + H[0][1] * N[1][c2], H[1][0] * N[0][c2] + H[1][1] * N[1][c2]];
          Hz[a].push(N[0][a] * hv[0] + N[1][a] * hv[1]);
        }
      }
      var gnorm = Math.sqrt(gz.reduce(function (s2, x2) { return s2 + x2 * x2; }, 0));
      if (gnorm < 1e-9) break;
      var dz = solve(Hz, gz.map(function (x2) { return -x2; }));
      var slope = 0; for (a = 0; a < nz; a++) slope += gz[a] * dz[a];
      var f0 = phi(v1, e1), step = 1, zt, vt, et;
      for (var ls = 0; ls < 30; ls++) {
        zt = zv.map(function (x2, a2) { return x2 + step * dz[a2]; });
        vt = at(zt); et = evaluate(vt);
        if (phi(vt, et) <= f0 + 1e-4 * step * slope) break;
        step *= 0.5;
      }
      var moved = Math.abs(vt[0] - v1[0]) + Math.abs(vt[1] - v1[1]);
      zv = zt; v1 = vt; e1 = et;
      if (moved < 1e-12) break;
    }
    var wNew = v1;
    var lim = p.limits.max_speed_rad_s, capped = false;
    for (i = 0; i < 2; i++) if (Math.abs(wNew[i]) > lim) { wNew[i] = Math.sign(wNew[i]) * lim; capped = true; }
    if (capped) this.warnings.push("A shaft reached the speed limit; nothing is holding it back.");

    // Torques at the new speeds: exactly the ones the step used.
    var portT = { input: 0 }, TL = 0, TP = 0;
    terms.forEach(function (t) {
      var T = term(t, dot(t.b, wNew))[0];
      if (t.port) portT[t.port] = T;
      else if (t.clutch === "lsd") TL = T; else TP = T;
    });
    if (Gc.length) {                                   // reaction torques of the speed ports
      var e2 = evaluate(wNew), res = [0, 0];
      for (i = 0; i < 2; i++) res[i] = (M[i][0] * (wNew[0] - w[0]) + M[i][1] * (wNew[1] - w[1])) / h - e2.Q[i];
      // G_c^T lambda = res  ->  (G_c G_c^T) lambda = G_c res
      var GG = Gc.map(function (ga) { return Gc.map(function (gb) { return dot(ga, gb); }); });
      var lam = solve(GG, Gc.map(function (ga) { return dot(ga, res); }));
      cons.forEach(function (name, c3) { portT[name] = lam[c3]; });
    }
    var sL = dot(bL, wNew), sP = dot(bP, wNew);

    var keOld = this._ke(w), keNew = this._ke(wNew);
    this.w = wNew;
    this.theta[0] += h * wNew[0];
    this.theta[1] += h * wNew[1];
    this.t += h;

    // Clutch heat.
    var th = p.thermal, oil = th.oil_temp_c, PL = Math.abs(TL * sL), PP = Math.abs(TP * sP);
    this.temp.lsd += h * (PL - th.lsd.h * (this.temp.lsd - oil)) / (th.lsd.mass * th.specific_heat);
    this.temp.pilot += h * (PP - th.pilot.h * (this.temp.pilot - oil)) / (th.pilot.mass * th.specific_heat);

    this._last = { cap: cap, portT: portT, TL: TL, TP: TP, sL: sL, sP: sP, PL: PL, PP: PP,
                   dKE: (keNew - keOld) / h };
  };

  DCCD.prototype._ke = function (w) {
    var M = this.M0;
    var e = 0.5 * (M[0][0] * w[0] * w[0] + 2 * M[0][1] * w[0] * w[1] + M[1][1] * w[1] * w[1]);
    var self = this;
    ["input", "front", "rear"].forEach(function (n) {
      var port = self.ports[n];
      if (port.mode === "load" && port.loadInertia) { var v = dot(self.G[n], w); e += 0.5 * port.loadInertia * v * v; }
    });
    return e;
  };

  /** Everything measurable, in SI units plus rpm. */
  DCCD.prototype.outputs = function () {
    var w = this.w, k = this.k, l = this._last;
    if (!l) { this._step(1e-9); l = this._last; }
    var wr = dot(this.a.ring, w), e = this.p.teeth.sun / this.p.teeth.pinion;
    var Tin = l.portT.input, Tf = -l.portT.front, Tr = -l.portT.rear;
    var sumOut = Tf + Tr;
    return {
      t: this.t,
      speed: { input: wr, front: w[0], rear: w[1] },
      rpm: { input: wr / RPM, front: w[0] / RPM, rear: w[1] / RPM },
      angle: { ring: k * this.theta[0] + (1 - k) * this.theta[1], sun: this.theta[0], carrier: this.theta[1],
               pinion_inner: -e * (this.theta[0] - this.theta[1]), pinion_outer: e * (this.theta[0] - this.theta[1]) },
      torque: { input: Tin, front: Tf, rear: Tr },            // input applied; outputs delivered
      frontShare: Math.abs(sumOut) > 1e-6 ? Tf / sumOut : null,
      // Locked = holding: the clutch carries less than its capacity (in the smoothed friction law,
      // that is the creep band of a few hundredths of a rad/s that stands for sticking).
      lsd: { torque: l.TL, capacity: l.cap.lsd, slip: l.sL, slipRpm: l.sL / RPM, power: l.PL, temp: this.temp.lsd,
             locked: l.cap.lsd > 0 && Math.abs(l.TL) < 0.95 * l.cap.lsd },
      pilot: { torque: l.TP, capacity: l.cap.pilot, slip: l.sP, power: l.PP, temp: this.temp.pilot },
      camForce: l.cap.camForce,
      coil: { voltage: this.coil.voltage, current: this.current, power: this.current * this.current * this.p.coil.resistance_ohm,
              magnetForce: l.cap.magnetForce, overCurrent: this.current > this.p.coil.max_current_a },
      power: { input: Tin * wr, front: Tf * w[0], rear: Tr * w[1], clutches: l.PL + l.PP, kinetic: l.dKE },
      warnings: this.warnings.slice(),
    };
  };

  return { DCCD: DCCD, RPM: RPM, solve: solve };
});
