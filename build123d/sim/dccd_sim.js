/*
 * DCCD convenience layer over the generic drivetrain engine (sim/engine.js).
 *
 * The mechanism itself is data: sim/components/dccd_2004_2005.json. This file only names the
 * DCCD's ports and values the way the viewer shows them (front/rear delivered torque, front
 * share, LSD and pilot clutch, coil). A Godot port needs the engine and the component file;
 * this layer is optional there.
 *
 * Browser: load engine.js first; exposes window.DCCDSim. Node: require("./dccd_sim.js").
 */
(function (root, factory) {
  if (typeof module === "object" && module.exports) module.exports = factory(require("./engine.js"));
  else root.DCCDSim = factory(root.DrivetrainSim);
})(typeof self !== "undefined" ? self : this, function (DS) {
  "use strict";
  var RPM = Math.PI / 30;

  /** Port settings in the viewer's style (camelCase) to the engine's (SPEC.md names). f is the port's
   *  speed per unit speed of the DCCD member it stands for (1 on the DCCD alone; -1 for the rear port
   *  of a system, past the transfer gears): settings are given in the member's sense. */
  function toEngine(p, f) {
    var s = { mode: p.mode };
    if (p.mode === "torque") s.torque = p.torque / f;
    else if (p.mode === "speed") { s.speed = p.speed * f; s.follow = p.follow; }
    else { s.road_speed = p.roadSpeed * f; s.grip = p.grip / Math.abs(f); s.stiffness = p.stiffness / (f * f);
           s.load_inertia = (p.loadInertia || 0) / (f * f); }
    return s;
  }
  var MEMBER = { input: "ring", front: "sun", rear: "carrier" };
  function defaultPort(mode) {
    return { mode: mode, torque: 0, speed: 0, roadSpeed: 0, stiffness: 400, grip: 1500, loadInertia: 0, follow: 0.05 };
  }

  /** component: the DCCD's component document, or a system merged around it (DS.mergeSystem) in
   *  which the DCCD is the root (its ids unprefixed) and its ports may sit further out. */
  function DCCD(component) {
    this.engine = new DS.Engine(component);
    this.component = component;
    var e = this.engine, self = this;
    this.factor = {};
    Object.keys(MEMBER).forEach(function (id) {     // port speed / member speed (both rows of N are parallel)
      var g = e.ports[e.portIndex[id]].G, n = e.N[e.bi[MEMBER[id]]], gn = 0, nn = 0;
      for (var i = 0; i < g.length; i++) { gn += g[i] * n[i]; nn += n[i] * n[i]; }
      var f = gn / nn;
      self.factor[id] = Math.abs(f - Math.round(f)) < 1e-9 ? Math.round(f) : f;   // exact 1:1 stays exact
    });
    this.coilDoc = component.elements.filter(function (x) { return x.id === "coil"; })[0];
    this.camDoc = component.elements.filter(function (x) { return x.id === "cam"; })[0];
    this.reset();
  }

  DCCD.prototype.reset = function () {
    this.engine.reset();
    this.ports = { input: defaultPort("torque"), front: defaultPort("load"), rear: defaultPort("load") };
    // The ECU's signal: PWM duty (0-1) of the supply voltage; switched = simulate the on/off pulses.
    this.coil = { duty: 0, switched: false, frequency: null };
    return this;
  };

  DCCD.prototype.setSpeed = function (w) { this.engine.setSpeed(w); return this; };

  DCCD.prototype._push = function () {
    for (var id in this.ports) this.engine.setPort(id, toEngine(this.ports[id], this.factor[id]));
    this.engine.setInput("coil", this.coil.duty);
    this.engine.setOption("pwm_switching", !!this.coil.switched);
    this.engine.setOption("pwm_frequency", this.coil.frequency || null);
  };

  /** Advance dt seconds of simulated time (whole engine steps; the remainder carries over). */
  DCCD.prototype.step = function (dt) {
    this._push();
    this.engine.advance(dt);
    return this.outputs();
  };

  /** Everything the viewer shows, in SI units plus rpm. */
  DCCD.prototype.outputs = function () {
    this._push();
    var e = this.engine, r = function (n) { return e.read(n); };
    var w = { input: r("bodies.ring.speed"), front: r("bodies.sun.speed"), rear: r("bodies.carrier.speed") };
    // Port torque is what the outside applies; at the outputs the DCCD delivers the opposite.
    // (in the DCCD members' sense: a port past a gear pair reads its torque times the speed factor)
    var F = this.factor;
    var Tin = r("ports.input.torque") * F.input, Tf = -r("ports.front.torque") * F.front, Tr = -r("ports.rear.torque") * F.rear;
    var sum = Tf + Tr, cap = r("elements.lsd.capacity"), TL = r("elements.lsd.torque");
    var angles = {};
    this.component.bodies.forEach(function (b) { angles[b.id] = b.fixed ? 0 : e.bodyAngle(b.id); });
    var coilMax = this.component.elements.filter(function (x) { return x.id === "coil"; })[0].max_current;
    return {
      t: e.t,
      speed: w,
      rpm: { input: w.input / RPM, front: w.front / RPM, rear: w.rear / RPM },
      angles: angles,                                          // every body, absolute (rad)
      torque: { input: Tin, front: Tf, rear: Tr },             // input applied; outputs delivered
      frontShare: Math.abs(sum) > 1e-6 ? Tf / sum : null,
      lsd: { torque: TL, capacity: cap, slip: r("elements.lsd.slip"), slipRpm: r("elements.lsd.slip") / RPM,
             power: r("elements.lsd.power"), temp: r("elements.lsd.temperature"),
             locked: cap > 0 && Math.abs(TL) < 0.95 * cap },
      pilot: { torque: r("elements.pilot.torque"), capacity: r("elements.pilot.capacity"), slip: r("elements.pilot.slip"),
               power: r("elements.pilot.power"), temp: r("elements.pilot.temperature") },
      camForce: r("elements.lsd.normal_force"),
      // Ball cam: hub wound against the carrier (rad, signed), ball lift and pack compression (m), axial force (N).
      cam: { angle: r("elements.cam.angle"), lift: r("elements.cam.lift"), compression: r("elements.cam.compression"),
             force: r("elements.cam.force"), torque: r("elements.cam.torque"), clearance: this.camDoc.clearance,
             depth: this.camDoc.stop ? this.camDoc.stop.depth : null },
      coil: { duty: r("elements.coil.duty"), voltage: r("elements.coil.voltage"), current: r("elements.coil.current"),
              currentMean: r("elements.coil.current_mean"), resistance: r("elements.coil.resistance"),
              temp: r("elements.coil.temperature"), power: r("elements.coil.power"),
              magnetForce: r("elements.coil.force"), overCurrent: r("elements.coil.current_mean") > coilMax,
              switched: !!this.coil.switched, frequency: this.coil.frequency || this.coilDoc.pwm_frequency },
      power: { input: Tin * w.input, front: Tf * w.front, rear: Tr * w.rear,
               clutches: r("energy.heat"), kinetic: r("energy.kinetic"), spring: r("energy.spring") },
      warnings: e.warnings.slice(),
    };
  };

  return { DCCD: DCCD, RPM: RPM, Engine: DS.Engine };
});
