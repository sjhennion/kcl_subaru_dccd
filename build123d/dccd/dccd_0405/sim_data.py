"""The DCCD as a drivetrain component (sim/SPEC.md), from the spec and the built parts.

The component file is engine-neutral data: bodies with their inertias, the gear meshes that
tie their speeds together, the ports where the outside connects, and the force elements
(solenoid, friction clutches with their normal-force sources, heat). The reference engine
(sim/engine.js) and any other engine (e.g. in Godot) run the same file.

Geometry comes from the CAD parts, so the component follows any change to the model
(including the scale, module 1.5 vs 2.0). Physical constants come from the spec's
`simulation:` block, where each carries its evidence status.

Units: SI throughout (m, kg, kg*m^2, s, rad, rad/s, N, N*m, V, A, ohm, H, W/K, J/(kg*K), degC).
"""
from math import pi, radians, tan

from dccd.dccd_0405.layout import Px, planetary

SCHEMA = "drivetrain-component/1"


def body_of(label: str, spec) -> str | None:
    """Body a part moves with: its own body for a pinion, else the spec's body list (or None)."""
    if label.startswith(("pinion_inner", "pinion_outer")):
        return label
    for body, prefixes in spec["simulation"]["bodies"].items():
        if any(label.startswith(p) for p in prefixes):
            return body
    return None


def _effective_radius(r1: float, r2: float) -> float:
    """Friction radius of an annular face under uniform pressure."""
    return 2 / 3 * (r2**3 - r1**3) / (r2**2 - r1**2)


def clutch_geometry(spec) -> dict:
    """Friction radii (m) where the two kinds of plate overlap, per pack."""
    px, pl = Px(spec), planetary(spec)
    c = spec["clutches"]
    out = {}
    # LSD: outer plates r [r0, r1]; inner plates from the sun gear's pitch circle to their OD.
    lo = c["lsd"]["outer_plate_r_px"]
    r1, r2 = max(lo[0], pl.sun_pitch_r), min(lo[1], c["lsd"]["inner_plate_r_px"][1])
    out["lsd"] = {"r_in": px.r(r1) / 1000, "r_out": px.r(r2) / 1000, "r_eff": _effective_radius(px.r(r1), px.r(r2)) / 1000}
    po, pi_ = c["pilot"]["outer_plate_r_px"], c["pilot"]["inner_plate_r_px"]
    r1, r2 = max(po[0], pi_[0]), min(po[1], pi_[1])
    out["pilot"] = {"r_in": px.r(r1) / 1000, "r_out": px.r(r2) / 1000, "r_eff": _effective_radius(px.r(r1), px.r(r2)) / 1000}
    return out


def ball_cam(spec) -> dict:
    px, b = Px(spec), spec["carrier"]["ball_cam"]
    r = px.r(b["ball_center"][1]) / 1000
    a = radians(b["ramp_angle_deg"])
    return {"balls": b["balls"], "radius": r, "ramp_angle": a, "force_per_torque": 1 / (r * tan(a))}


def coil_copper_mass(spec, parts) -> float:
    """Copper in the winding: the coil part's volume x fill factor x copper density (kg)."""
    t = spec["simulation"]["coil"]["thermal"]
    vol = next(p.volume for p in parts if p.label == "coil")              # mm^3
    return vol * 1e-9 * t["copper_fill"] * t["density_kg_m3"]


def body_inertias(parts, spec) -> dict:
    """Mass and inertia per body about its own axis, and plate masses for the heat model.

    Pinions keep their spin inertia; their mass times the orbit radius squared goes to the carrier.
    """
    sm = spec["simulation"]
    rho = sm["density_kg_m3"] * 1e-9                         # kg/mm^3
    skip = tuple(sm.get("inertia_exclude", []))
    bodies: dict[str, dict] = {b: {"mass": 0.0, "inertia": 0.0} for b in sm["bodies"] if b != "ground"}
    pivots, plates = {}, {"lsd": 0.0, "pilot": 0.0}
    for p in parts:
        b = body_of(p.label, spec)
        if b in (None, "ground") or p.label.startswith(skip):
            continue
        mass = p.volume * rho
        c = p.center()
        izz_cm = p.matrix_of_inertia[2][2] * rho * 1e-6          # kg*m^2 about the part's own centre
        r2 = (c.X**2 + c.Y**2) * 1e-6                             # m^2 from the main axis
        if b.startswith("pinion"):
            bodies[b] = {"mass": mass, "inertia": izz_cm}
            pivots[b] = [c.X / 1000, c.Y / 1000]
            bodies["carrier"]["mass"] += mass
            bodies["carrier"]["inertia"] += mass * r2
        else:
            bodies[b]["mass"] += mass
            bodies[b]["inertia"] += izz_cm + mass * r2
        if p.label.startswith("lsd_clutch_"):
            plates["lsd"] += mass
        elif p.label.startswith("pilot_clutch_") and not p.label.startswith("pilot_clutch_hub"):
            plates["pilot"] += mass
    return {"bodies": bodies, "pivots": pivots, "plate_mass": plates}


def component(spec, parts, provenance: dict | None = None) -> dict:
    """The DCCD as a drivetrain-component/1 document."""
    pl, sm = planetary(spec), spec["simulation"]
    f, th, coil, mag, ig = sm["friction"], sm["thermal"], sm["coil"], sm["magnet"], sm["integration"]
    inert = body_inertias(parts, spec)
    zs, zp, zr = pl.sun_teeth, pl.pinion_teeth, pl.ring_teeth
    pinions = sorted(b for b in inert["bodies"] if b.startswith("pinion"))

    bodies = []
    for b in ["ring", "sun", "carrier", "pilot_hub", "cam_balls"]:
        bodies.append({"id": b, **inert["bodies"][b], "parts": list(sm["bodies"][b])})
    for b in pinions:
        bodies.append({"id": b, **inert["bodies"][b], "orbits": {"carrier": "carrier", "pivot": inert["pivots"][b]},
                       "parts": [b]})
    bodies.append({"id": "ground", "fixed": True, "parts": list(sm["bodies"]["ground"])})

    relations = []
    for k in sorted({b.rsplit("_", 1)[1] for b in pinions}):
        inner, outer = f"pinion_inner_{k}", f"pinion_outer_{k}"
        relations += [
            {"type": "gear_mesh", "a": "sun", "b": inner, "teeth_a": zs, "teeth_b": zp, "carrier": "carrier"},
            {"type": "gear_mesh", "a": inner, "b": outer, "teeth_a": zp, "teeth_b": zp, "carrier": "carrier"},
            {"type": "gear_mesh", "a": outer, "b": "ring", "teeth_a": zp, "teeth_b": zr, "internal": True, "carrier": "carrier"},
        ]
    relations.append({"type": "rolling", "a": "cam_balls", "races": ["pilot_hub", "carrier"]})

    def spline_teeth(path: str) -> int:          # "carrier.output_spline" or "<rings entry>[.key]"
        head, *rest = path.split(".")
        node = spec["carrier"] if head == "carrier" else spec["rings"][head]
        for k in rest:
            node = node[k]
        return node["teeth"]

    ports = []
    for pid, p in sm["ports"].items():
        if "body" in p:
            port = {"id": pid, "type": "rotational", "body": p["body"], "role": p["role"]}
            if "via" in p:
                v = p["via"]
                port["via"] = {"kind": v["kind"], "teeth": spline_teeth(v["spline"]), "part": v["part"], "outside": v["outside"]}
            ports.append(port)
        else:
            ports.append({"id": pid, "type": p.get("type", "voltage"), "element": p["element"], "role": p["role"]})

    geo, cam, bc = clutch_geometry(spec), ball_cam(spec), sm["ball_cam"]
    thermal = lambda mass, h: {"mass": mass, "specific_heat": th["specific_heat_j_kg_k"], "h": h, "ambient": th["oil_temp_c"]}
    elements = [
        {"id": "coil", "type": "solenoid", "resistance": coil["resistance_ohm"], "resistance_temp": coil["resistance_temp_c"],
         "temp_coeff": coil["temp_coeff_per_k"], "inductance": coil["inductance_h"],
         "supply_voltage": coil["supply_voltage"], "pwm_frequency": coil["pwm_hz"],
         "max_current": coil["max_current_a"],
         "thermal": {"mass": coil_copper_mass(spec, parts), "specific_heat": coil["thermal"]["specific_heat_j_kg_k"],
                     "h": coil["thermal"]["h_w_k"], "ambient": th["oil_temp_c"]},
         "force": {"law": "saturating_square", "force_sat": mag["force_sat_n"], "current_knee": mag["current_knee_a"]}},
        {"id": "pilot", "type": "friction_clutch", "between": ["ring", "pilot_hub"], "mu": f["pilot_mu"],
         "faces": f["pilot_interfaces"], **geo["pilot"], "normal_force": {"source": "solenoid", "element": "coil"},
         "slip_smoothing": bc["pilot_slip_smoothing_rad_s"],
         "thermal": thermal(inert["plate_mass"]["pilot"], th["pilot_h_w_k"])},
        {"id": "lsd", "type": "friction_clutch", "between": ["sun", "carrier"], "mu": f["lsd_mu"],
         "faces": f["lsd_interfaces"], **geo["lsd"],
         "normal_force": {"source": "cam", "element": "cam"},
         "thermal": thermal(inert["plate_mass"]["lsd"], th["lsd_h_w_k"])},
        {"id": "cam", "type": "ball_cam", "between": ["pilot_hub", "carrier"],
         **{k: cam[k] for k in ("balls", "radius", "ramp_angle")}, "lead": cam["radius"] * tan(cam["ramp_angle"]),
         "clearance": bc["pack_clearance_mm"] / 1000, "stiffness": bc["pack_stiffness_n_per_mm"] * 1000,
         "stop": {"depth": spec["carrier"]["ball_cam"]["ramp_depth_mm"] / 1000, "stiffness": bc["stop_stiffness_n_per_mm"] * 1000}},
    ]
    return {
        "format": SCHEMA,
        "id": sm["component"],
        "name": spec.get("applies_to", sm["component"]),
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the case axis is +Z in the CAD frame, which is the frame of every part node's parent in the glTF file (part nodes carry no transform); the glTF root node turns that frame so +Z becomes +Y, glTF's up. Bodies turn about the axis through the origin."},
        "integration": {"step": ig["step_s"], "slip_smoothing": ig["slip_smoothing_rad_s"],
                        "max_speed": ig["max_speed_rpm"] * pi / 30},
        "coordinates": list(sm["coordinates"]),
        "bodies": bodies,
        "relations": relations,
        "ports": ports,
        "elements": elements,
        "provenance": {
            "spec": "specs/dccd_2004_2005.yaml",
            "documented": "tooth split 35:65 (TRB); coil 1-2 ohm, 4 A max, PWM 300-2000 Hz (TRB p81, p94)",
            "derived": "tooth counts, clutch radii and plate counts, ball cam geometry, inertias: from the CAD parts",
            "estimate": "friction coefficients, magnet force curve, coil inductance and supply voltage, heat transfer, pack clearance and stiffness",
            **(provenance or {}),
        },
    }
