"""2004-2005 DCCD parts. Most are revolved rings read off the cross-section;
the carrier, pinions, balls and clutch plates have their own builders."""
from math import cos, radians, sin

from build123d import (
    Align, Box, Color, Cylinder, Location, Pos, RigidJoint, Rot, Solid, Sphere,
)

from dccd.dccd_0405.layout import Px, planetary
from dccd.features import lug_profile
from build123d import extrude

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


def _slot_angles(n):
    return [i * 360 / n + 360 / n / 2 for i in range(n)]


def differential_case(spec) -> Solid:
    px, pl = Px(spec), planetary(spec)
    c = spec["rings"]["differential_case"]
    case = ring_part(spec, "differential_case")
    x0, x1 = c["ring_gear_x_px"]
    # Ring gear (internal teeth), shown as a band down to the pitch radius.
    case = case + annulus(*px.ring(x0, x1, pl.ring_pitch_r, 280))
    # 8-slot rim at the open front end; the LSD outer plates' tabs sit in it.
    z0, z1 = px.z(c["rim_slot_x_px"][0]), px.z(c["rim_slot_x_px"][1])
    R = px.r(320)
    slot = Pos(0, R / 2, z0 - 1) * Box(px.r(c["rim_slot_width_px"]), R, z1 - z0 + 1, align=A)
    for a in _slot_angles(c["rim_slots"]):
        case -= Rot(0, 0, a) * slot
    case = _one(case, "differential_case")
    RigidJoint("axis", case, Location((0, 0, 0)))
    return case


def sun_gear(spec) -> Solid:
    pl = planetary(spec)
    return ring_part(spec, "sun_gear", overrides={0: [468, 725, 40, pl.sun_pitch_r]})


def _pin_positions(spec):
    """(angle_deg, radius_px, kind) for all 6 pins: 3 pairs, inner + outer."""
    pl = planetary(spec)
    out = []
    for k in range(pl.pairs):
        a = k * 360 / pl.pairs
        out.append((a, pl.inner_center_r, "inner"))
        out.append((a + pl.pair_angle_deg, pl.outer_center_r, "outer"))
    return out


def carrier(spec) -> Solid:
    px, c = Px(spec), spec["carrier"]
    body = annulus(*px.ring(*c["front_plate"])) + annulus(*px.ring(*c["rear_plate"]))
    body += annulus(*px.ring(*c["hub"])) + annulus(*px.ring(*c["cam_boss"]))
    z0, z1 = px.z(c["front_plate"][0]), px.z(c["rear_plate"][1])
    for a, r, _ in _pin_positions(spec):
        pin = Pos(px.r(r) * cos(radians(a)), px.r(r) * sin(radians(a)), z0) * Cylinder(
            px.r(c["pin_d_px"]) / 2, z1 - z0, align=A)
        body += pin
    # Cam 2: three ball recesses in the rear face of the cam boss.
    for ball in _balls(spec, as_tools=True):
        body -= ball
    body = _one(body, "planetary_carrier")
    return body


def pinions(spec) -> list[Solid]:
    px, pl, c = Px(spec), planetary(spec), spec["carrier"]
    x0, x1 = spec["planetary"]["pinion_x_px"]
    out = []
    for i, (a, r, kind) in enumerate(_pin_positions(spec)):
        g = annulus(*px.ring(x0, x1, c["pin_d_px"] / 2, pl.pinion_pitch_r))
        g = Pos(px.r(r) * cos(radians(a)), px.r(r) * sin(radians(a)), 0) * g
        out.append(_one(g, f"pinion_{kind}_{i // 2 + 1}"))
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
    hub = ring_part(spec, "pilot_clutch_hub")
    for ball in _balls(spec, as_tools=True):   # cam 1
        hub -= ball
    return _one(hub, "pilot_clutch_hub")


def _plate(px, z, t, r0, r1, tabs=0, tab_r=None, tab_w_px=30):
    p = annulus(z, z + t, px.r(r0), px.r(r1))
    if tabs:
        tab = Pos(0, (px.r(r1) + px.r(tab_r)) / 2, z) * Box(
            px.r(tab_w_px), px.r(tab_r) - px.r(r1) + 0.2, t, align=A)
        for a in _slot_angles(tabs):
            p += Rot(0, 0, a) * tab
    return p


def _splined_plate(px, z, t, r0, r1, spl, outer: bool):
    """Plate with lugs on its outer edge (outer=True) or grooves in its bore."""
    h = px.r(spl["lug_height_px"])
    if outer:
        land = px.r(r1) - h
        p = annulus(z, z + t, px.r(r0), land + 0.05)
        lugs = Pos(0, 0, z) * extrude(lug_profile(spl["lug_count"], land, h,
                                                  spl["arc_top_deg"], spl["arc_bottom_deg"]), t)
        p = p + (lugs - annulus(z, z + t, 0, px.r(r0)))
    else:
        p = annulus(z, z + t, px.r(r0), px.r(r1))
        p -= Pos(0, 0, z) * extrude(lug_profile(spl["lug_count"], px.r(r0), h,
                                                spl["arc_top_deg"], spl["arc_bottom_deg"]), t)
    return p


def clutch_pack(spec, name) -> list[Solid]:
    """Alternating outer/inner plates, starting and ending with an outer plate."""
    px, c = Px(spec), spec["clutches"][name]
    t = px.r(c["plate_thickness_px"])
    n_out, n_in = c["outer_plates"], c["inner_plates"]
    total = n_out + n_in
    z0, z1 = px.z(c["x_px"][0]), px.z(c["x_px"][1])
    gap = ((z1 - z0) - total * t) / max(total - 1, 1)
    plates = []
    for i in range(total):
        z = z0 + i * (t + gap)
        if "outer_spline" in c:
            outer = i % 2 == 0
            r0, r1 = c["outer_plate_r_px"] if outer else c["inner_plate_r_px"]
            spl = c["outer_spline"] if outer else c["inner_spline"]
            p = _splined_plate(px, z, t, r0, r1, spl, outer)
            plates.append(_one(p, f"{name}_clutch_{'outer' if outer else 'inner'}_{i + 1}"))
            continue
        if i % 2 == 0:
            tabs = spec["rings"]["differential_case"]["rim_slots"] if name == "lsd" else 0
            p = _plate(px, z, t, *c["outer_plate_r_px"], tabs=tabs,
                       tab_r=c.get("outer_plate_tab_r_px"))
            kind = "outer"
        else:
            r0, r1 = c["inner_plate_r_px"]
            if r0 is None:                      # splined straight onto the sun gear
                r0 = planetary(spec).sun_pitch_r
            p = _plate(px, z, t, r0, r1)
            kind = "inner"
        plates.append(_one(p, f"{name}_clutch_{kind}_{i + 1}"))
    return plates
