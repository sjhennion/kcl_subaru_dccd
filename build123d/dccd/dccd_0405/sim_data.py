"""Parameters for the mechanism simulation, derived from the spec and the built parts.

The simulation (sim/dccd_sim.js) needs only numbers: tooth counts, clutch friction radii,
ball cam geometry and the inertia of each rotating member. This module computes them
from the same spec and solids that make the CAD model, so the simulation follows any
change to the geometry (including the scale, module 1.5 vs 2.0).

Units in the output: SI (m, kg, kg*m^2, N, ohm, H, s, W/K, J/kg/K, rad).
"""
from math import radians, tan

from dccd.dccd_0405.layout import Px, planetary


def member_of(label: str, spec) -> str | None:
    """Rotating member of a part: ring, sun, carrier, pinion_inner, pinion_outer, static."""
    if label.startswith(("pinion_inner", "pinion_outer")):
        return "pinion_inner" if label.startswith("pinion_inner") else "pinion_outer"
    for member, prefixes in spec["simulation"]["members"].items():
        if member == "note":
            continue
        if any(label.startswith(p) for p in prefixes):
            return member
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
    li_out = c["lsd"]["inner_plate_r_px"][1]
    r1, r2 = max(lo[0], pl.sun_pitch_r), min(lo[1], li_out)
    out["lsd"] = {"r_in": px.r(r1) / 1000, "r_out": px.r(r2) / 1000, "r_eff": _effective_radius(px.r(r1), px.r(r2)) / 1000}
    po, pi_ = c["pilot"]["outer_plate_r_px"], c["pilot"]["inner_plate_r_px"]
    r1, r2 = max(po[0], pi_[0]), min(po[1], pi_[1])
    out["pilot"] = {"r_in": px.r(r1) / 1000, "r_out": px.r(r2) / 1000, "r_eff": _effective_radius(px.r(r1), px.r(r2)) / 1000}
    return out


def ball_cam(spec) -> dict:
    px, b = Px(spec), spec["carrier"]["ball_cam"]
    r = px.r(b["ball_center"][1]) / 1000
    a = radians(b["ramp_angle_deg"])
    return {"balls": b["balls"], "radius": r, "ramp_angle": a,
            "force_per_torque": 1 / (r * tan(a))}       # N of axial force per N*m of pilot torque


def body_inertias(parts, spec) -> dict:
    """Mass and inertia of each member about the case axis; pinions also about their own axes.

    Pinions: spin inertia about their own centre (used with their spin speed), plus their mass
    times the orbit radius squared added to the carrier.
    """
    rho = spec["simulation"]["density_kg_m3"] * 1e-9         # kg/mm^3
    skip = tuple(spec["simulation"].get("inertia_exclude", []))
    members = {m: {"mass": 0.0, "inertia": 0.0} for m in ("ring", "sun", "carrier")}
    pinions = []
    thermal = {"lsd": 0.0, "pilot": 0.0}
    for p in parts:
        m = member_of(p.label, spec)
        if m in (None, "static") or p.label.startswith(skip):
            continue
        vol = p.volume
        mass = vol * rho
        c = p.center()
        izz_cm = p.matrix_of_inertia[2][2] * rho * 1e-6          # kg*m^2 about the part's own centre
        r2 = (c.X**2 + c.Y**2) * 1e-6                             # m^2
        if m.startswith("pinion"):
            pinions.append({"id": p.label, "kind": m, "mass": mass, "spin_inertia": izz_cm,
                            "orbit_radius": r2**0.5})
            members["carrier"]["mass"] += mass
            members["carrier"]["inertia"] += mass * r2
        else:
            members[m]["mass"] += mass
            members[m]["inertia"] += izz_cm + mass * r2
        if p.label.startswith("lsd_clutch_"):
            thermal["lsd"] += mass
        elif p.label.startswith("pilot_clutch_") and not p.label.startswith("pilot_clutch_hub"):
            thermal["pilot"] += mass
    return {"members": members, "pinions": pinions, "plate_mass": thermal}


def sim_parameters(spec, parts) -> dict:
    """Everything the simulation needs, as plain numbers."""
    pl, sm = planetary(spec), spec["simulation"]
    f = sm["friction"]
    inertia = body_inertias(parts, spec)
    th = sm["thermal"]
    return {
        "teeth": {"sun": pl.sun_teeth, "pinion": pl.pinion_teeth, "ring": pl.ring_teeth},
        "inertia": inertia["members"],
        "pinions": inertia["pinions"],
        "clutch": {
            "lsd": {**clutch_geometry(spec)["lsd"], "mu": f["lsd_mu"], "faces": f["lsd_interfaces"]},
            "pilot": {**clutch_geometry(spec)["pilot"], "mu": f["pilot_mu"], "faces": f["pilot_interfaces"]},
            "slip_smoothing": f["slip_smoothing_rad_s"],
        },
        "ball_cam": ball_cam(spec),
        "coil": {k: sm["coil"][k] for k in ("resistance_ohm", "max_current_a", "inductance_h")},
        "magnet": {k: sm["magnet"][k] for k in ("force_sat_n", "current_knee_a")},
        "thermal": {"oil_temp_c": th["oil_temp_c"], "specific_heat": th["specific_heat_j_kg_k"],
                    "lsd": {"mass": inertia["plate_mass"]["lsd"], "h": th["lsd_h_w_k"]},
                    "pilot": {"mass": inertia["plate_mass"]["pilot"], "h": th["pilot_h_w_k"]}},
        "limits": {"max_speed_rad_s": sm["limits"]["max_speed_rpm"] * 2 * 3.141592653589793 / 60},
        "status": {
            "documented": "tooth split 35:65 (TRB), coil 1-2 ohm and 4 A max (TRB)",
            "derived": "tooth counts, clutch radii, ball cam geometry and inertias from the CAD parts",
            "estimate": "friction coefficients, magnet force curve, coil inductance, heat transfer",
        },
    }
