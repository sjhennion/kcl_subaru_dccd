/*
 * Power-flow chart of the DCCD: splines, gears and clutches, with live speeds and torques from
 * the simulation. Shared by both viewer pages (via sim_panel.js). Tooth counts come from the
 * component (sim/components/*.json: relations and ports.via); the layout is drawn for the DCCD.
 *
 * Solid links carry torque (thicker = more torque); dashed links carry force (the magnet's pull,
 * the ball cam's push). Each rotating box has a marker that turns with that part, so the chart
 * shows what spins, and how fast, as well as where the torque goes.
 */
(function () {
  "use strict";
  var NS = "http://www.w3.org/2000/svg";
  function el(tag, attrs, parent) {
    var e = document.createElementNS(NS, tag);
    for (var k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  var RPM = 30 / Math.PI;

  // Layout (viewBox 0 0 520 700): three columns, rows 90 apart. The torque path runs down the
  // middle column (input, case, pinions, carrier); the sun branches left; the clutch control sits
  // on the right.
  var X = { L: 80, M: 165, C: 250, R: 440 }, W = 140, H = 50;
  var Y = { A: 34, B: 124, C: 214, D: 304, E: 394, F: 484, G: 574 };

  /** component: the document the engine runs (the DCCD, or a system merged around it); own: the
   *  DCCD's own component, for the splines at its ports (defaults to component). */
  function create(container, component, own) {
    var teeth = {}, tg = null;
    component.relations.forEach(function (r) {
      if (r.type !== "gear_mesh" || /^transmission\./.test(r.a)) return;      // the gearbox has its own pairs
      if (/(^|\.)drive_gear$/.test(r.a) && /(^|\.)driven_gear$/.test(r.b)) { tg = { a: r.teeth_a, b: r.teeth_b, body: r.b }; return; }   // transfer gears
      var a = r.a.replace(/_\d+$/, ""), b = r.b.replace(/_\d+$/, "");
      teeth[a] = r.teeth_a; teeth[b] = r.teeth_b;
    });
    var via = {};
    (own || component).ports.forEach(function (p) { if (p.via) via[p.id] = p.via; });
    var k = teeth.sun / teeth.ring;

    container.innerHTML = "";
    var svg = el("svg", { viewBox: "0 0 520 700", role: "img", width: "100%",
      "aria-label": "Power flow through the DCCD: the transmission drives the case and ring gear; the ring turns the outer pinions, which turn the inner pinions; the inner pinions turn the sun gear (front output) and, through their pins, the carrier (rear output). The LSD clutch couples sun and carrier; the coil, armature, pilot clutch and ball cam set its clamping force." }, container);
    svg.style.display = "block"; svg.style.maxWidth = "100%"; svg.style.height = "auto";
    var defs = el("defs", {}, svg);
    // Fixed-size arrowheads (userSpaceOnUse), so thick torque lines do not grow huge heads.
    var mk = el("marker", { id: "flowArrow", viewBox: "0 0 10 10", refX: "9", refY: "5", markerWidth: "9", markerHeight: "9", markerUnits: "userSpaceOnUse", orient: "auto-start-reverse" }, defs);
    el("path", { d: "M0,0 L10,5 L0,10 z", fill: "currentColor" }, mk);

    var gEdges = el("g", { fill: "none", stroke: "currentColor" }, svg);
    var gLabels = el("g", { "font-size": "10.5", fill: "currentColor", opacity: "0.75" }, svg);
    var gNodes = el("g", {}, svg);

    var edges = {}, nodes = {};
    function edge(id, pts, label, lx, ly, kind) {
      var d = "M" + pts.map(function (p) { return p[0] + "," + p[1]; }).join(" L");
      var path = el("path", { d: d, "stroke-width": "1.5", "marker-end": kind === "plain" ? "" : "url(#flowArrow)" }, gEdges);
      if (kind === "force") { path.setAttribute("stroke-dasharray", "5 4"); path.setAttribute("opacity", "0.7"); }
      var t = null;
      if (label) {
        t = el("text", { x: lx, y: ly, "text-anchor": kind === "left" ? "end" : "start" }, gLabels);
        label.split("\n").forEach(function (line, i) { var s = el("tspan", { x: lx, dy: i ? "12" : "0" }, t); s.textContent = line; });
        if (kind !== "force" && kind !== "plain") { var live = el("tspan", { x: lx, dy: "12", "font-weight": "600" }, t); edges[id + "_t"] = live; }
      }
      edges[id] = path;
      return path;
    }
    function node(id, col, row, title, spins) {
      var x = X[col], y = Y[row], x0 = x - W / 2, y0 = y - H / 2;
      var g = el("g", {}, gNodes);
      var box = el("rect", { x: x0, y: y0, width: W, height: H, rx: 8, fill: "var(--panel)", stroke: "currentColor", "stroke-width": "1.2" }, g);
      var tx = spins ? x0 + 30 : x0 + 10;
      var t = el("text", { x: tx, y: y - 5, "font-size": "11.5", "font-weight": "600", fill: "currentColor" }, g);
      t.textContent = title;
      var v = el("text", { x: tx, y: y + 12, "font-size": "11", fill: "currentColor", opacity: "0.8" }, g);
      var spoke = null;
      if (spins) {
        el("circle", { cx: x0 + 16, cy: y, r: 9, fill: "none", stroke: "currentColor", "stroke-width": "1.2", opacity: "0.6" }, g);
        spoke = el("line", { x1: x0 + 16, y1: y, x2: x0 + 16, y2: y - 9, stroke: "currentColor", "stroke-width": "2.2", "stroke-linecap": "round" }, g);
      }
      nodes[id] = { box: box, value: v, spoke: spoke, cx: x0 + 16, cy: y };
    }
    var top = function (c, r) { return [X[c], Y[r] - H / 2]; }, bot = function (c, r) { return [X[c], Y[r] + H / 2]; };
    var lft = function (c, r, dy) { return [X[c] - W / 2, Y[r] + (dy || 0)]; }, rgt = function (c, r, dy) { return [X[c] + W / 2, Y[r] + (dy || 0)]; };

    // Torque path: transmission -> case/ring -> outer -> inner -> pins -> carrier (rear), and inner -> sun (front).
    edge("in", [bot("C", "A"), top("C", "B")], "spline, " + (via.input ? via.input.teeth : "?") + " teeth", 242, 72, "left");
    edge("ring", [bot("C", "B"), top("C", "C")], "ring " + teeth.ring + " : " + teeth.pinion_outer + " (internal)", 242, 162, "left");
    edge("pp", [bot("C", "C"), top("C", "D")], "mesh " + teeth.pinion_outer + " : " + teeth.pinion_inner, 242, 252, "left");
    edge("pins", [bot("C", "D"), top("C", "F")], "pinion pins → carrier", 242, 345, "left");
    edge("sun", [lft("C", "D"), [X.L, Y.D], top("L", "F")], "mesh " + teeth.pinion_inner + " : " + teeth.sun, 74, 340, "left");
    edge("front", [bot("L", "F"), top("L", "G")], "spline, " + (via.front ? via.front.teeth : "?") + " teeth", 88, 522);
    edge("rear", [bot("C", "F"), top("C", "G")], "spline, " + (via.rear ? via.rear.teeth : "?") + " teeth", 258, 522);
    // The LSD clutch couples sun and carrier.
    edge("lsd_s", [[120, Y.E + H / 2], [120, Y.F - H / 2]], null, 0, 0, "plain");
    edge("lsd_c", [[215, Y.E + H / 2], [215, Y.F - H / 2]], null, 0, 0, "plain");
    // Control: coil pulls the armature, which presses the pilot plates (case <-> pilot hub); the hub
    // turns the ball cam against the carrier, which pushes the carrier into the LSD.
    edge("pilot_in", [rgt("C", "B", 8), [350, Y.B + 8], [350, Y.D], lft("R", "D")], "case splines", 356, 170);
    edge("cam", [bot("R", "D"), top("R", "E")], "pilot hub", 448, 352);
    edge("cam_c", [bot("R", "E"), [X.R, Y.F], rgt("C", "F")], "cam reacts\non the carrier", 448, 436);
    edge("pull", [bot("R", "B"), top("R", "C")], "pull", 448, 172, "force");
    edge("press", [bot("R", "C"), top("R", "D")], "presses", 448, 262, "force");
    edge("push", [lft("R", "E"), [X.M + W / 2, Y.E]], "push", 300, 388, "force");

    var geared = component.bodies.some(function (b) { return b.id === "transmission.main"; });
    node("input", "C", "A", geared ? "Main shaft" : "Trans. output", true);
    node("ring", "C", "B", "Case + ring gear", true);
    node("outer", "C", "C", "Outer pinions ×3", true);
    node("inner", "C", "D", "Inner pinions ×3", true);
    node("lsd", "M", "E", "LSD clutch", false);
    node("sun", "L", "F", "Sun gear", true);
    node("carrier", "C", "F", "Carrier", true);
    node("front", "L", "G", "Front drive shaft", true);
    node("rear", "C", "G", tg ? "Transfer gears" : "Transfer gear", true);
    node("coil", "R", "B", "Coil", false);
    node("armature", "R", "C", "Armature", true);
    node("pilot", "R", "D", "Pilot clutch", false);
    node("cam", "R", "E", "Ball cam (3 balls)", false);
    var ends = {};
    [["front", "L", "Front axle"], ["rear", "C", "Rear axle"]].forEach(function (e) {
      el("line", { x1: X[e[1]], y1: Y.G + H / 2, x2: X[e[1]], y2: Y.G + H / 2 + 26, stroke: "currentColor", "stroke-width": "1.5", "marker-end": "url(#flowArrow)" }, gEdges);
      var t = el("text", { x: X[e[1]], y: Y.G + H / 2 + 44, "text-anchor": "middle", "font-size": "11.5", "font-weight": "600", fill: "currentColor" }, gNodes);
      t.textContent = e[2];
      ends[e[0]] = el("text", { x: X[e[1]], y: Y.G + H / 2 + 58, "text-anchor": "middle", "font-size": "11", fill: "currentColor", opacity: "0.8" }, gNodes);
    });

    function fmt(v, d) {
      if (v == null || !isFinite(v)) return "–";
      var s = (+v).toFixed(d || 0);
      return /^-0(\.0+)?$/.test(s) ? s.slice(1) : s;      // no "-0"
    }
    function clutchState(T, cap, slip) {
      if (!(cap > 0.5)) return ["open", null];
      if (Math.abs(T) < 0.95 * cap) return ["locked", "#008a17"];
      // At capacity but barely moving (e.g. the pilot holding the wound cam while the LSD is locked).
      return Math.abs(slip) * RPM < 0.5 ? ["at its limit", "#d97706"] : ["slipping " + fmt(Math.abs(slip) * RPM) + " rpm", "#d97706"];
    }
    return {
      /** Turn the markers: angles by body id (rad), already in the viewing frame. */
      spin: function (a) {
        if (!a) a = {};
        var pairs = { input: geared ? "transmission.main" : "ring", ring: "ring", outer: "pinion_outer_1", inner: "pinion_inner_1", sun: "sun", carrier: "carrier",
                      front: "sun", rear: tg ? tg.body : "carrier", armature: "ring" };
        for (var id in pairs) {
          var n = nodes[id]; if (!n || !n.spoke) continue;
          var ang = a[pairs[id]] || 0;
          // Pinions: show their spin on their own pins (relative to the carrier).
          if (id === "outer" || id === "inner") ang -= (a.carrier || 0);
          n.spoke.setAttribute("transform", "rotate(" + (-ang * 180 / Math.PI).toFixed(2) + " " + n.cx + " " + n.cy + ")");
        }
      },
      /** Update the values from the simulation's outputs (dccd_sim.js DCCD.outputs()). */
      update: function (o) {
        if (!o) return;
        var w = o.speed, a = o.angles || {}, c = w.rear;
        // Speeds of the pinions on their pins, from the gear ratios (relative to the carrier).
        var e = teeth.sun / teeth.pinion_inner, rel = w.front - c;
        var cs = o.case || { speed: w.input, torque: o.torque.input };
        nodes.input.value.textContent = (geared ? (o.gear === "n" ? "N" : o.gear.toUpperCase()) + " · " : "") + fmt(w.input * RPM) + " rpm";
        nodes.ring.value.textContent = fmt(cs.speed * RPM) + " rpm";
        nodes.outer.value.textContent = "on pins " + fmt(e * rel * RPM) + " rpm";
        nodes.inner.value.textContent = "on pins " + fmt(-e * rel * RPM) + " rpm";
        nodes.sun.value.textContent = fmt(w.front * RPM) + " rpm";
        nodes.carrier.value.textContent = fmt(c * RPM) + " rpm";
        nodes.front.value.textContent = fmt(w.front * RPM) + " rpm";
        nodes.rear.value.textContent = tg ? tg.a + ":" + tg.b + " · " + fmt(-c * tg.a / tg.b * RPM) + " rpm" : fmt(c * RPM) + " rpm";
        nodes.armature.value.textContent = "with the case";
        nodes.coil.value.textContent = fmt(o.coil.duty * 100, 1) + " % · " + fmt(o.coil.currentMean, 2) + " A · " + fmt(o.coil.temp) + " °C";
        var ls = clutchState(o.lsd.torque, o.lsd.capacity, o.lsd.slip), ps = clutchState(o.pilot.torque, o.pilot.capacity, o.pilot.slip);
        nodes.lsd.value.textContent = ls[0];
        nodes.lsd.box.setAttribute("stroke", ls[1] || "currentColor"); nodes.lsd.box.setAttribute("stroke-width", ls[1] ? "2.4" : "1.2");
        nodes.pilot.value.textContent = ps[0];
        nodes.pilot.box.setAttribute("stroke", ps[1] || "currentColor"); nodes.pilot.box.setAttribute("stroke-width", ps[1] ? "2.4" : "1.2");
        nodes.cam.value.textContent = o.cam ? "wound " + fmt(Math.abs(o.cam.angle) * 180 / Math.PI, 1) + "° · " + fmt(o.cam.force / 1000, 1) + " kN"
                                            : fmt(o.camForce / 1000, 1) + " kN on the LSD";
        // Torques (N*m). The ring's mesh passes the input torque plus the pilot clutch's torque on the
        // case; the double-pinion set sends k of it to the sun and 1 - k through the pins to the carrier
        // (inertia neglected for these labels). The LSD moves torque between sun and carrier.
        var Tm = cs.torque + o.pilot.torque;
        var T = { in: cs.torque, ring: Tm, pp: Tm, sun: k * Tm, pins: (1 - k) * Tm, front: o.torque.front, rear: o.torque.rear,
                  lsd_s: o.lsd.torque, lsd_c: o.lsd.torque, pilot_in: o.pilot.torque, cam: o.pilot.torque, cam_c: o.cam ? o.cam.torque : o.pilot.torque };
        var mx = 1;
        for (var id in T) mx = Math.max(mx, Math.abs(T[id]));
        for (id in T) {
          var p = edges[id]; if (!p) continue;
          p.setAttribute("stroke-width", (1 + 5 * Math.abs(T[id]) / mx).toFixed(2));
          var lab = edges[id + "_t"]; if (lab) lab.textContent = fmt(Math.abs(T[id])) + " N·m";
        }
        edges.lsd_s.setAttribute("opacity", ls[1] ? "1" : "0.35"); edges.lsd_c.setAttribute("opacity", ls[1] ? "1" : "0.35");
        ends.front.textContent = fmt(o.torque.front) + " N·m · " + fmt(o.power.front / 1000, 1) + " kW";
        ends.rear.textContent = fmt(o.torque.rear) + " N·m · " + fmt(o.power.rear / 1000, 1) + " kW";
        // Output arrows point back into the unit when an axle drives it (e.g. a locked diff in a turn).
        edges.front.setAttribute("marker-end", o.power.front < -1 ? "" : "url(#flowArrow)");
        edges.front.setAttribute("marker-start", o.power.front < -1 ? "url(#flowArrow)" : "");
        edges.rear.setAttribute("marker-end", o.power.rear < -1 ? "" : "url(#flowArrow)");
        edges.rear.setAttribute("marker-start", o.power.rear < -1 ? "url(#flowArrow)" : "");
      },
    };
  }
  window.FlowChart = { create: create };
})();
