"""2004-2005 DCCD parts. Most are revolved rings read off the cross-section;
the carrier, pinions, balls and clutch plates have their own builders."""
from math import cos, radians, sin

from build123d import (
    Align, Box, Color, Cylinder, Location, Pos, RigidJoint, Rot, Solid, Sphere,
)

from dccd.dccd_0405.layout import Px, mm_per_px, planetary
from dccd.gears import GEAR, SPLINE, ToothForm, external, internal_space, mesh_phase_external, mesh_phase_internal

A = (Align.CENTER, Align.CENTER, Align.MIN)


def annulus(z0, z1, r0, r1) -> Solid:
    solid = Pos(0, 0, z0) * Cylinder(r1, z1 - z0, align=A)
    if r0 > 0:
        solid -= Pos(0, 0, z0) * Cylinder(r0, z1 - z0, align=A)
    return solid


def _one(shape, label):
    shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
    shape.label = label
    return shape


def ring_part(spec, name, overrides=None) -> Solid:
    px = Px(spec)
    rings = [list(r) for r in spec["rings"][name]["rings"]]
    for i, r in (overrides or {}).items():
        rings[i] = r
    shape = None
    for x0, x1, r0, r1 in rings:
        a = annulus(*px.ring(x0, x1, r0, r1))
        shape = a if shape is None else shape + a
    return _one(shape, name)


# --- gear geometry shared by the planetary parts -------------------------------------------

def gear_data(spec) -> dict:
    """Module, tooth counts, pin centres (mm) and the phase of every gear so all meshes engage."""
    from math import atan2, degrees
    pl, s = planetary(spec), mm_per_px(spec)
    p = spec["planetary"]
    form = ToothForm(p["pressure_angle_deg"], GEAR.addendum, GEAR.dedendum)
    m = pl.module_px * s
    bl = p["backlash_modules"] * m
    pins = []
    ring_phase = None
    for k in range(pl.pairs):
        ai = k * 360 / pl.pairs
        ao = ai + pl.pair_angle_deg
        ci = (pl.inner_center_r * s * cos(radians(ai)), pl.inner_center_r * s * sin(radians(ai)))
        co = (pl.outer_center_r * s * cos(radians(ao)), pl.outer_center_r * s * sin(radians(ao)))
        phi = mesh_phase_external(pl.sun_teeth, 0.0, pl.pinion_teeth, ai)
        d = degrees(atan2(co[1] - ci[1], co[0] - ci[0]))
        pho = mesh_phase_external(pl.pinion_teeth, phi, pl.pinion_teeth, d)
        rph = mesh_phase_internal(pl.ring_teeth, pl.pinion_teeth, pho, ao)
        if ring_phase is None:
            ring_phase = rph
        pins += [(ci, phi, "inner", k + 1), (co, pho, "outer", k + 1)]
    return {"m": m, "form": form, "backlash": bl, "pins": pins, "ring_phase": ring_phase, "pl": pl, "s": s}


def _slot_angles(n):
    return [i * 360 / n + 360 / n / 2 for i in range(n)]


def differential_case(spec) -> Solid:
    px, pl = Px(spec), planetary(spec)
    c = spec["rings"]["differential_case"]
    case = ring_part(spec, "differential_case")
    g = gear_data(spec)
    x0, x1 = c["ring_gear_x_px"]
    # Ring gear: internal involute teeth, tips at pitch - 1 m, roots at pitch + 1.25 m.
    z0r, z1r = px.z(x0), px.z(x1)
    band = annulus(z0r, z1r, g["m"] * pl.ring_teeth / 2 - g["m"], px.r(280) + 0.01)
    band -= internal_space(pl.ring_teeth, g["m"], z0r - 0.5, z1r + 0.5, g["form"], g["backlash"], g["ring_phase"])
    from dccd.dccd_0405.carrier import internal_tip_chamfer_cut
    band -= internal_tip_chamfer_cut(g["m"] * pl.ring_teeth / 2 - g["m"], z0r, z1r,
                                     spec["carrier"]["chamfer_modules"] * g["m"])
    case = case + band
    # Lower internal splines for the pilot clutch outer plates (estimate, see spec).
    pc = spec["clutches"]["pilot"]
    sp = pc["outer_spline"]
    ms = 2 * px.r(sp["pitch_r_px"]) / sp["teeth"]
    groove = ToothForm(SPLINE.pressure_deg, SPLINE.addendum + 0.1, SPLINE.dedendum)
    # The grooves run out of the back of the case so the plates can be fitted from there.
    zp0, zp1 = px.z(pc["x_px"][0]) - 1, px.z(c["rings"][0][1]) + 1
    case -= external(sp["teeth"], ms, zp0, zp1, groove, -pc["spline_backlash_modules"] * ms)
    # 8-slot rim at the open front end; the LSD outer plates' tabs sit in it.
    z0, z1 = px.z(c["rim_slot_x_px"][0]), px.z(c["rim_slot_x_px"][1])
    R = px.r(320)
    slot = Pos(0, R / 2, z0 - 1) * Box(px.r(c["rim_slot_width_px"]), R, z1 - z0 + 1, align=A)
    for a in _slot_angles(c["rim_slots"]):
        case -= Rot(0, 0, a) * slot
    from dccd.dccd_0405.details import case_details
    case = case_details(spec, case)
    case = _one(case, "differential_case")
    RigidJoint("axis", case, Location((0, 0, 0)))
    return case


def sun_gear(spec) -> Solid:
    """One straight involute gear along its whole length (blingstrom photo 24); bore at r 40 px."""
    px, g = Px(spec), gear_data(spec)
    x0, x1 = spec["rings"]["sun_gear"]["rings"][0][:2]
    z0, z1 = px.z(x0), px.z(x1)
    from dccd.dccd_0405.carrier import tip_chamfer_tool
    zs = g["pl"].sun_teeth
    sun = external(zs, g["m"], z0, z1, g["form"], g["backlash"], 0.0)
    sun &= tip_chamfer_tool(g["m"] * zs / 2 + g["m"], z0, z1, spec["carrier"]["chamfer_modules"] * g["m"])
    # Bore: internal spline onto the front drive pinion shaft (estimate).
    b = spec["rings"]["sun_bore_spline"]
    mb = 2 * b["pitch_r_mm"] / b["teeth"]
    sun -= annulus(z0 - 1, z1 + 1, 0, mb * b["teeth"] / 2 - SPLINE.addendum * mb)
    sun -= internal_space(b["teeth"], mb, z0 - 1, z1 + 1, SPLINE, 0.15 * mb, 0.0)
    return _one(sun, "sun_gear")


def front_drive_pinion_shaft(spec) -> Solid:
    """Context part: plain shaft, splined where it passes through the sun gear (estimate)."""
    px = Px(spec)
    shaft = ring_part(spec, "front_drive_pinion_shaft")
    b = spec["rings"]["sun_bore_spline"]
    mb = 2 * b["pitch_r_mm"] / b["teeth"]
    x0, x1 = spec["rings"]["sun_gear"]["rings"][0][:2]
    shaft += external(b["teeth"], mb, px.z(x0), px.z(x1), SPLINE, 0.15 * mb, 0.0)
    return _one(shaft, "front_drive_pinion_shaft")


def _pin_positions(spec):
    """(angle_deg, radius_px, kind) for all 6 pins: 3 pairs, inner + outer."""
    pl = planetary(spec)
    out = []
    for k in range(pl.pairs):
        a = k * 360 / pl.pairs
        out.append((a, pl.inner_center_r, "inner"))
        out.append((a + pl.pair_angle_deg, pl.outer_center_r, "outer"))
    return out


def carrier(spec) -> tuple[Solid, Solid]:
    """(carrier_front, carrier_rear): see dccd.dccd_0405.carrier.carrier_parts."""
    from dccd.dccd_0405.carrier import carrier_parts
    return carrier_parts(spec)


def pinion_form(spec, g=None) -> ToothForm:
    """Pinion tooth form: the gear form with the tips shortened (spec pinion_addendum_modules)."""
    g = g or gear_data(spec)
    f = g["form"]
    return ToothForm(f.pressure_deg, spec["planetary"].get("pinion_addendum_modules", f.addendum), f.dedendum)


def pinions(spec) -> list[Solid]:
    px, g, c = Px(spec), gear_data(spec), spec["carrier"]
    x0, x1 = spec["planetary"]["pinion_x_px"]
    z0, z1 = px.z(x0), px.z(x1)
    out = []
    from dccd.dccd_0405.carrier import tip_chamfer_tool
    zp = g["pl"].pinion_teeth
    form = pinion_form(spec, g)
    chamfer = tip_chamfer_tool(g["m"] * (zp / 2 + form.addendum), z0, z1, c["chamfer_modules"] * g["m"])
    for (cx, cy), phase, kind, k in g["pins"]:
        gear = external(zp, g["m"], z0, z1, form, g["backlash"], phase) & chamfer
        gear -= annulus(z0 - 1, z1 + 1, 0, px.r(c["pins"]["d_px"]) / 2 + c["pinion_bore_clearance_mm"])
        out.append(_one(Pos(cx, cy, 0) * gear, f"pinion_{kind}_{k}"))
    return out


def _balls(spec, as_tools=False) -> list[Solid]:
    px, b = Px(spec), spec["carrier"]["ball_cam"]
    x, r = b["ball_center"]
    d = px.r(b["ball_d_px"]) * (1.0 if as_tools else 0.98)
    out = []
    for i in range(b["balls"]):
        a = radians(i * 360 / b["balls"] + 60)
        s = Pos(px.r(r) * cos(a), px.r(r) * sin(a), px.z(x)) * Sphere(d / 2)
        out.append(s if as_tools else _one(s, f"cam_ball_{i + 1}"))
    return out


def cam_balls(spec):
    return _balls(spec)


def pilot_clutch_hub(spec) -> Solid:
    """Hub with an external spline for the pilot inner plates (estimate), ball ramps on its face."""
    px, pc = Px(spec), spec["clutches"]["pilot"]
    sp = pc["inner_spline"]
    ms = 2 * px.r(sp["pitch_r_px"]) / sp["teeth"]
    rings = spec["rings"]["pilot_clutch_hub"]["rings"]
    x0, x1, r_in, _ = rings[0]
    hub = external(sp["teeth"], ms, px.z(x0), px.z(x1), SPLINE, pc["spline_backlash_modules"] * ms)
    hub -= annulus(px.z(x0) - 1, px.z(x1) + 1, 0, px.r(r_in))
    for x0b, x1b, r0b, r1b in rings[1:]:
        hub += annulus(*px.ring(x0b, x1b, r0b, r1b))
    # Cam 1: V ball ramps in the hub's front face (mirror of cam 2 on the carrier).
    from dccd.dccd_0405.carrier import ball_positions, v_ramp
    b = spec["carrier"]["ball_cam"]
    z_face = px.z(rings[1][0])
    for x, y in ball_positions(spec):
        hub -= v_ramp((x, y, z_face), px.r(b["ball_d_px"]) / 2, b["ramp_depth_mm"], b["ramp_angle_deg"], +1)
    return _one(hub, "pilot_clutch_hub")


def _plate(px, z, t, r0, r1, tabs=0, tab_r=None, tab_w_px=30):
    p = annulus(z, z + t, px.r(r0), px.r(r1))
    if tabs:
        tab = Pos(0, (px.r(r1) + px.r(tab_r)) / 2, z) * Box(
            px.r(tab_w_px), px.r(tab_r) - px.r(r1) + 0.2, t, align=A)
        for a in _slot_angles(tabs):
            p += Rot(0, 0, a) * tab
    return p


def _lsd_inner_plate(spec, z, t, r_out_px):
    """Bow-tie bore: internal teeth on the sun gear's teeth, plus two rectangular wings."""
    px, g, c = Px(spec), gear_data(spec), spec["clutches"]["lsd"]
    b = c["inner_plate_bore"]
    zs, m = g["pl"].sun_teeth, g["m"]
    tip = m * zs / 2 + m
    p = annulus(z, z + t, 0, px.r(r_out_px))
    p -= internal_space(zs, m, z - 0.5, z + t + 0.5, g["form"], b["spline_backlash_modules"] * m, 0.0)
    p -= Pos(0, 0, z - 0.5) * Box(b["window_width_over_sun_tip"] * tip, b["window_height_over_sun_tip"] * tip,
                                  t + 1, align=A)
    return p


def _pilot_plate(spec, z, t, outer: bool):
    px, pc = Px(spec), spec["clutches"]["pilot"]
    blm = pc["spline_backlash_modules"]
    if outer:
        sp, (r0, _) = pc["outer_spline"], pc["outer_plate_r_px"]
        ms = 2 * px.r(sp["pitch_r_px"]) / sp["teeth"]
    from dccd.dccd_0405.details import pilot_inner_slots, waffle_bars
    if outer:
        sp, (r0, _) = pc["outer_spline"], pc["outer_plate_r_px"]
        ms = 2 * px.r(sp["pitch_r_px"]) / sp["teeth"]
        p = external(sp["teeth"], ms, z, z + t, SPLINE, blm * ms)
        p -= annulus(z - 0.5, z + t + 0.5, 0, px.r(r0))
        r_face = ms * sp["teeth"] / 2 - SPLINE.dedendum * ms      # waffle stops at the tooth roots
    else:
        sp, (_, r1) = pc["inner_spline"], pc["inner_plate_r_px"]
        ms = 2 * px.r(sp["pitch_r_px"]) / sp["teeth"]
        r_bore = ms * sp["teeth"] / 2 - SPLINE.addendum * ms
        p = annulus(z, z + t, r_bore, px.r(r1))
        p -= internal_space(sp["teeth"], ms, z - 0.5, z + t + 0.5, SPLINE, blm * ms, 0.0)
        p -= pilot_inner_slots(spec, z, t)
        r_face = px.r(r1)
    p = p.solids()[0] if hasattr(p, "solids") and len(p.solids()) == 1 else p
    if not pc.get("plate_waffle"):        # a light build (the phone viewer) leaves the facing out
        return p
    return p.cut(*[Pos(0, 0, z) * b for b in waffle_bars(spec, r_face)])


def clutch_pack(spec, name) -> list[Solid]:
    """Alternating outer/inner plates; the plate next to the carrier (LSD) or the
    cam end (pilot, i = 0) is an outer plate."""
    px, c = Px(spec), spec["clutches"][name]
    t = px.r(c["plate_thickness_px"])
    n_out, n_in = c["outer_plates"], c["inner_plates"]
    total = n_out + n_in
    z0, z1 = px.z(c["x_px"][0]), px.z(c["x_px"][1])
    gap = ((z1 - z0) - total * t) / max(total - 1, 1)
    plates = []
    made = {}                                  # build each kind once at z=0, then place copies
    for i in range(total):
        z = z0 + i * (t + gap)
        if name == "pilot":
            outer = i % 2 == 0
            kind = "outer" if outer else "inner"
            if kind not in made:
                made[kind] = _pilot_plate(spec, 0.0, t, outer)
            p = Pos(0, 0, z) * made[kind]
            if not outer and (i // 2) % 2:      # stagger the inner plates' oil slots (narration bohp6JDQqv0 04:22)
                pitch = 360 / c["inner_spline"]["teeth"]       # whole spline teeth, so the plate still fits the hub
                p = Rot(0, 0, round(c.get("slot_stagger_deg", 0) / pitch) * pitch) * p
            plates.append(_one(p, f"{name}_clutch_{kind}_{i + 1}"))
            continue
        # LSD: the plate on the carrier (last, highest z) is an outer plate (spec first_plate_on_carrier).
        outer = (total - 1 - i) % 2 == 0 if c.get("first_plate_on_carrier") == "outer" else i % 2 == 0
        kind = "outer" if outer else "inner"
        if name == "pilot":
            p = _pilot_plate(spec, z, t, outer)
        elif outer:
            p = _plate(px, z, t, *c["outer_plate_r_px"], tabs=spec["rings"]["differential_case"]["rim_slots"],
                       tab_r=c.get("outer_plate_tab_r_px"))
        else:
            p = _lsd_inner_plate(spec, z, t, c["inner_plate_r_px"][1])
        plates.append(_one(p, f"{name}_clutch_{kind}_{i + 1}"))
    return plates
