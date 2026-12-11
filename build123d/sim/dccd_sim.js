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
   *  of a system, past the transfer gears): settings are given in the member's sense. share: the part
   *  of the setting this port takes (1/2 each when the member drives a pair of wheels through a
   *  differential). */
  function toEngine(p, f, share) {
    var s = { mode: p.mode }, k = share == null ? 1 : share;
    if (p.mode === "torque") s.torque = k * p.torque / f;
    else if (p.mode === "speed") { s.speed = p.speed * f; s.follow = p.follow; }
    else { s.road_speed = p.roadSpeed * f; s.grip = k * p.grip / Math.abs(f); s.stiffness = k * p.stiffness / (f * f);
           s.load_inertia = k * (p.loadInertia || 0) / (f * f); }
    return s;
  }
  var MEMBER = { input: "ring", front: "sun", rear: "carrier" };
  // With the gearbox in the system the input is its main shaft, and a gear is selected by closing one of
  // its synchronisers (`transmission.dog_<gear>`, a clutch on the input `transmission.gear_<gear>`).
  var MAIN = "transmission.main", DOG = /^transmission\.dog_(\w+)$/, DRAG = /(^|\.)drag_\w+$/, HOLD = 20000;   // N*m: a locked gear does not slip
  function defaultPort(mode) {
    return { mode: mode, torque: 0, speed: 0, roadSpeed: 0, stiffness: 400, grip: 1500, loadInertia: 0, follow: 0.05, left: 0, right: 0 };
  }
  // Dyno mode (SPEC.md 9.6): each wheel on its own roller, which resists its turning with a torque (N*m at the wheel)
  // that does not depend on the speed; nothing holds the speed. As a road load on a road standing still, smoothed
  // through zero over DYNO_SLIP (rad/s at the wheel) so that a wheel the drive cannot turn stands still.
  var DYNO_SLIP = 0.2;
  function dynoPort(R) { var g = Math.max(R, 0); return { mode: "load", road_speed: 0, grip: Math.max(g, 1e-6), stiffness: Math.max(g, 1) / DYNO_SLIP }; }

  /** Body speeds per unit speed of `member` with every clutch and cam held: the drivetrain turning as
   *  one (each differential locked, `gear` selected; in neutral the main shaft stands). Least squares over the rows N_a - N_b of every element between two
   *  bodies, and N_member = 1. */
  function lockedState(e, component, member, gear) {
    var rows = [], rhs = [], dof = e.N[e.bi[member]].length;
    component.elements.forEach(function (x) {
      if (!x.between || DRAG.test(x.id)) return;              // a drag to the case is not held: it only slows
      var dog = DOG.exec(x.id);
      if (dog && dog[1] !== gear) return;                    // a gear that is not selected turns free
      var a = e.N[e.bi[x.between[0]]], b = e.N[e.bi[x.between[1]]];
      rows.push(a.map(function (v, i) { return v - b[i]; })); rhs.push(0);
    });
    if (gear === "n") { rows.push(e.N[e.bi[MAIN]].slice()); rhs.push(0); }
    rows.push(e.N[e.bi[member]].slice()); rhs.push(1);
    var M = [], v = [];
    for (var i = 0; i < dof; i++) {
      M.push([]); v.push(0);
      for (var j = 0; j < dof; j++) { var m = 0; for (var k = 0; k < rows.length; k++) m += rows[k][i] * rows[k][j]; M[i].push(m); }
      for (var k2 = 0; k2 < rows.length; k2++) v[i] += rows[k2][i] * rhs[k2];
    }
    return DS.solve(M, v);
  }

  /** component: the DCCD's component document, or a system merged around it (DS.mergeSystem) in
   *  which the DCCD is the root (its ids unprefixed) and its ports may sit further out. A member's
   *  output may end in one port (`rear`) or a pair of wheels (`rear_left`, `rear_right`) past a
   *  differential: the viewer's setting is then shared between them. */
  function DCCD(component) {
    this.engine = new DS.Engine(component);
    this.component = component;
    var e = this.engine, self = this;
    this.dogs = component.elements.filter(function (x) { return DOG.test(x.id); });
    this.hasGears = this.dogs.length > 0;
    // With the clutch in the system (a friction clutch the pedal releases) the engine drives its flywheel.
    this.clutchEl = component.elements.filter(function (x) {
      return x.type === "friction_clutch" && x.normal_force && x.normal_force.release; })[0] || null;
    this.gear = this.hasGears ? "1" : null;                  // "1" ... "6", "r" or "n"
    // The engine turns +Z and a forward gear turns the DCCD -Z. Past the gearbox the viewer's numbers are
    // positive when the car rolls forward; the DCCD on its own keeps its own sense.
    this.sense = { input: 1, front: this.hasGears ? -1 : 1, rear: this.hasGears ? -1 : 1 };
    this.member = { input: this.hasGears ? (this.clutchEl ? this.clutchEl.between[0] : MAIN) : MEMBER.input,
                    front: MEMBER.front, rear: MEMBER.rear };
    this.factor = {};          // viewer port -> port speed per member speed (each port of a pair alike)
    this.portsOf = {};         // viewer port -> the engine's ports
    this.portFactor = {};      // engine port -> its factor
    Object.keys(MEMBER).forEach(function (id) {
      var list = id in e.portIndex ? [id] : [id + "_left", id + "_right"];
      list.forEach(function (pid) { if (!(pid in e.portIndex)) throw new Error("no port " + pid + " for the " + id + " output"); });
      var q = lockedState(e, component, self.member[id], self.gear);
      self.portsOf[id] = list;
      list.forEach(function (pid) {
        var g = e.ports[e.portIndex[pid]].G, f = 0;
        for (var i = 0; i < g.length; i++) f += g[i] * q[i];
        f *= self.sense[id];
        self.portFactor[pid] = Math.abs(f - Math.round(f)) < 1e-9 ? Math.round(f) : f;   // exact 1:1 stays exact
      });
      self.factor[id] = self.portFactor[list[0]];
    });
    // The engine behind the input port (SPEC.md 9.5), when the system gives one: idle control, rev limiter, friction.
    var inPort = (component.ports || []).filter(function (p) { return p.id === "input"; })[0];
    this.engineDoc = this.clutchEl && inPort && inPort.engine ? inPort.engine : null;
    this.coilDoc = component.elements.filter(function (x) { return x.id === "coil"; })[0];
    this.camDoc = component.elements.filter(function (x) { return x.id === "cam"; })[0];
    this.reset();
  }

  DCCD.prototype.reset = function () {
    this.engine.reset();
    this.ports = { input: defaultPort("torque"), front: defaultPort("load"), rear: defaultPort("load") };
    // The ECU's signal: PWM duty (0-1) of the supply voltage; switched = simulate the on/off pulses.
    this.coil = { duty: 0, switched: false, frequency: null };
    this.pedal = 0;                                          // the clutch pedal: 0 up (engaged) to 1 down (free)
    this.lift = false;                                       // the driver's foot off the throttle (during a shift)
    this.fuelCut = false;                                    // the rev limiter has cut the fuel
    this.engineTorque = null;                                // what the engine delivers this step (N*m), with an engine model
    return this;
  };

  /** Main shaft speed per DCCD case speed, rolling forward positive, in the selected gear: the gear ratio
   *  (negative in reverse), or null in neutral. 1 without a gearbox. */
  DCCD.prototype.ratio = function () {
    if (!this.hasGears) return 1;
    if (this.gear === "n") return null;
    var e = this.engine, q = lockedState(e, this.component, "ring", this.gear), r = 0;
    for (var i = 0; i < q.length; i++) r += q[i] * e.N[e.bi[MAIN]][i];
    return -r;
  };

  /** Start the drivetrain turning as one, the carrier at w (rad/s): every body at its locked speed
   *  (on the DCCD alone, every coordinate at w; past the rear differential, the wheels at w / 3.9). */
  DCCD.prototype.setSpeed = function (w) {
    var e = this.engine;
    e.setSpeed(0);
    var s = this.sense.rear;
    e.q = lockedState(e, this.component, MEMBER.rear, this.gear).map(function (v) {   // coordinates per carrier speed
      return (Math.abs(v - Math.round(v)) < 1e-9 ? Math.round(v) : v) * s * w;
    });
    return this;
  };

  /** The engine's torque at the flywheel (SPEC.md 9.5): the Engine torque setting while it runs below the rev
   *  limiter (the throttle lifted during a shift counts as shut); with the throttle shut, its friction slows it down
   *  to idle and the idle control holds it there; above the limiter the fuel is cut and only friction acts. */
  DCCD.prototype._engineTorque = function () {
    var E = this.engineDoc, rpm = this.engine.read("bodies." + this.member.input + ".speed") / RPM;
    if (rpm > E.rev_limit_rpm) this.fuelCut = true;
    else if (rpm < E.rev_resume_rpm) this.fuelCut = false;
    var friction = (E.friction_nm[0] + E.friction_nm[1] * Math.abs(rpm) / 1000) * Math.max(-1, Math.min(1, rpm / 50));
    var demand = this.lift ? 0 : this.ports.input.torque;
    if (this.fuelCut) return -friction;
    if (demand !== 0) return demand;
    return Math.max(-friction, Math.min(E.idle_max_nm, E.idle_gain_nm_per_rpm * (E.idle_rpm - rpm)));
  };

  DCCD.prototype._push = function () {
    for (var id in this.ports) {
      var list = this.portsOf[id];
      var P = this.ports[id];
      if (id === "input" && P.mode === "torque" && this.engineTorque != null) P = Object.assign({}, P, { torque: this.engineTorque });
      if (P.mode === "dyno") {                               // each wheel's own roller; a single port takes both
        for (var j = 0; j < list.length; j++)
          this.engine.setPort(list[j], dynoPort(list.length > 1 ? (/_left$/.test(list[j]) ? P.left : P.right) : (P.left + P.right) / Math.abs(this.portFactor[list[j]])));
        continue;
      }
      for (var i = 0; i < list.length; i++)
        this.engine.setPort(list[i], toEngine(P, this.portFactor[list[i]], 1 / list.length));
    }
    var self = this;
    this.dogs.forEach(function (x) {
      self.engine.setInput(x.normal_force.input, DOG.exec(x.id)[1] === self.gear ? HOLD / (x.mu * x.faces * x.r_eff) : 0);
    });
    if (this.clutchEl) this.engine.setInput(this.clutchEl.normal_force.input, this.pedal);
    this.engine.setInput("coil", this.coil.duty);
    this.engine.setOption("pwm_switching", !!this.coil.switched);
    this.engine.setOption("pwm_frequency", this.coil.frequency || null);
  };

  /** Advance dt seconds of simulated time (whole engine steps; the remainder carries over). */
  DCCD.prototype.step = function (dt) {
    if (this.engineDoc && this.ports.input.mode === "torque") {   // the engine's torque follows its speed, every 2 ms
      for (var left = dt; left > 1e-12; left -= 0.002) {
        this.engineTorque = this._engineTorque();
        this._push();
        this.engine.advance(Math.min(0.002, left));
      }
      return this.outputs();
    }
    this.engineTorque = null;
    this._push();
    this.engine.advance(dt);
    return this.outputs();
  };

  /** Everything the viewer shows, in SI units plus rpm. */
  DCCD.prototype.outputs = function () {
    this._push();
    var e = this.engine, r = function (n) { return e.read(n); };
    var fw = this.sense.rear, i = this.ratio();
    var w = { input: r("bodies." + this.member.input + ".speed"), front: fw * r("bodies.sun.speed"), rear: fw * r("bodies.carrier.speed") };
    // Port torque is what the outside applies; at the outputs the DCCD delivers the opposite.
    // (in the DCCD members' sense: a port past a gear pair reads its torque times the speed factor)
    var PF = this.portFactor, of = this.portsOf;
    var member = function (id) {              // torque the outside applies, in the member's sense (summed over a pair)
      var t = 0;
      for (var i = 0; i < of[id].length; i++) t += r("ports." + of[id][i] + ".torque") * PF[of[id][i]];
      return t;
    };
    var Tin = member("input"), Tf = -member("front"), Tr = -member("rear");
    var sum = Tf + Tr, cap = r("elements.lsd.capacity"), TL = fw * r("elements.lsd.torque");
    var angles = {};
    this.component.bodies.forEach(function (b) { angles[b.id] = b.fixed ? 0 : e.bodyAngle(b.id); });
    var coilMax = this.component.elements.filter(function (x) { return x.id === "coil"; })[0].max_current;
    return {
      t: e.t,
      speed: w,
      rpm: { input: w.input / RPM, front: w.front / RPM, rear: w.rear / RPM },
      gear: this.gear, ratio: i,
      // The DCCD's case: its speed, and the input's torque brought to it (the gearbox's own inertia neglected).
      case: { speed: fw * r("bodies.ring.speed"), torque: i == null ? 0 : Tin * i },
      angles: angles,                                          // every body, absolute (rad)
      torque: { input: Tin, front: Tf, rear: Tr },             // input applied; outputs delivered
      frontShare: Math.abs(sum) > 1e-6 ? Tf / sum : null,
      lsd: { torque: TL, capacity: cap, slip: fw * r("elements.lsd.slip"), slipRpm: fw * r("elements.lsd.slip") / RPM,
             power: r("elements.lsd.power"), temp: r("elements.lsd.temperature"),
             locked: cap > 0 && Math.abs(TL) < 0.95 * cap },
      pilot: { torque: fw * r("elements.pilot.torque"), capacity: r("elements.pilot.capacity"), slip: fw * r("elements.pilot.slip"),
               power: r("elements.pilot.power"), temp: r("elements.pilot.temperature") },
      camForce: r("elements.lsd.normal_force"),
      // Ball cam: hub wound against the carrier (rad, signed), ball lift and pack compression (m), axial force (N).
      cam: { angle: r("elements.cam.angle"), lift: r("elements.cam.lift"), compression: r("elements.cam.compression"),
             force: r("elements.cam.force"), torque: fw * r("elements.cam.torque"), clearance: this.camDoc.clearance,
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
