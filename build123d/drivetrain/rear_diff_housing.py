"""Rear differential carrier housing (2004-2005 STi): the cast carrier, rear cover, side bearing
retainers, seals and fittings round the internals (drivetrain/rear_diff.py).

specs/rear_diff_2004_2005.yaml, `housing`, holds it: the parts and their counts from the exploded view
(service manual DI-7), the shape and proportions from photos of a unit (refs/rear_diff/photos/, not
committed), wall thicknesses and bores estimated round the internals. Every part is fixed (no
simulation body). Positions: u along the car (+ rearward) and v up from the axle axis, x the car's
right; the neck's from the pinion axis.
"""
from math import cos, radians, sin, sqrt

from build123d import (Axis, Box, Circle, Cylinder, Pos, RectangleRounded, RegularPolygon, Rot, Solid,
                       extrude, fillet, loft)

from dccd.dccd_0405.details import annulus
from drivetrain import rear_diff

GREY_IRON = (0.20, 0.20, 0.21)
ZINC = (0.74, 0.66, 0.36)                    # the yellow-zinc bolts in the photos
COLOURS = {                                  # sRGB; the longest key a label starts with
    "rear_diff_carrier": GREY_IRON,
    "rear_diff_rear_cover": (0.66, 0.67, 0.69),
    "rear_diff_cover_gasket": (0.55, 0.45, 0.30),
    "rear_diff_side_retainer_": (0.30, 0.31, 0.33),
    "rear_diff_side_oil_seal_": (0.10, 0.10, 0.11),
    "rear_diff_front_oil_seal": (0.10, 0.10, 0.11),
    "rear_diff_air_breather": (0.70, 0.56, 0.30),
    "rear_diff_oil_temperature_switch": (0.72, 0.66, 0.46),
    "rear_diff_drain_plug": ZINC,
    "rear_diff_rear_mount_stud_": (0.60, 0.61, 0.63),
    "rear_diff_cover_bolt_": ZINC,
    "rear_diff_retainer_bolt_": ZINC,
}
_PHOTOS = "shape and proportions from photos of a unit; sizes scaled from its bolts (about 15% error)"
EVIDENCE = {                                 # the longest key a label starts with
    "rear_diff_carrier": ("photo", "Differential carrier (service manual 2004 DI-7): cast iron, a bowl round the crown gear narrowing to a long "
                                   "nose round the pinion, four mounting bosses on the nose; " + _PHOTOS + "; walls and bores estimated "
                                   "round the internals"),
    "rear_diff_rear_cover": ("photo", "Rear cover (DI-7): a raised panel the rear mount studs pass through, pockets for its eight bolts; " + _PHOTOS),
    "rear_diff_cover_gasket": ("documented", "Rear cover gasket (the exploded view (3)); 1 mm drawn"),
    "rear_diff_side_retainer_": ("documented", "Side bearing retainer (DI-7): holds the side bearing's cup, five bolts (the exploded view's T1 x5); "
                                               "the shims under it (backlash and preload) and its O-ring are not drawn; flange size from photos, the rest estimated"),
    "rear_diff_side_oil_seal_": ("documented", "Side oil seal, in the retainer (DI-7); the rear drive shaft's stub runs in it; sizes estimated"),
    "rear_diff_front_oil_seal": ("documented", "Front oil seal round the companion flange's hub (DI-7); sizes estimated"),
    "rear_diff_air_breather": ("photo", "Air breather (the exploded view (21)): the brass cap on top of the cover in the photos; sizes estimated"),
    "rear_diff_oil_temperature_switch": ("photo", "Oil temperature switch (parts catalog 22630, in the filler plug's place): the single-terminal "
                                                  "fitting low on the cover in the photos; sizes estimated"),
    "rear_diff_drain_plug": ("photo", "Drain plug, square drive, at the bottom of the cover (photos); sizes estimated"),
    "rear_diff_rear_mount_stud_": ("photo", "Rear mount stud (the exploded view (22)) with its nut: two point rearward through the cover's panel "
                                            "(photos); M12 estimated"),
    "rear_diff_cover_bolt_": ("documented", "Rear cover bolt: eight (the exploded view's T2 x8), placed as in the photos; drawn as heads"),
    "rear_diff_retainer_bolt_": ("documented", "Side retainer bolt: five a side (the exploded view's T1 x5); drawn as heads"),
}


def _rrect(hw, hh, r, x=0.0, y=0.0, z=0.0):
    """A rounded rectangle (half sizes) in the XY plane at (x, y, z)."""
    return Pos(x, y, z) * RectangleRounded(2 * hw, 2 * hh, r)


def _prism(hw, hh, r, x, y, z0, z1):
    return extrude(_rrect(hw, hh, r, x, y, z0), z1 - z0)


def _head(spec, at, toward):
    """A flange bolt's head (washer face and hex) seated at `at`, its axis pointing `toward` (unit vector)."""
    b = spec["housing"]["bolt_head"]
    head = Pos(0, 0, b["washer_mm"] / 2) * Cylinder(b["washer_d_mm"] / 2, b["washer_mm"])
    head += extrude(Pos(0, 0, b["washer_mm"] - 0.01) * RegularPolygon(b["across_flats_mm"] / sqrt(3), 6), b["height_mm"])
    return Pos(*at) * _turn(toward) * head


def _turn(d):
    """Rotation taking +Z to the axis d (one of +-X, +-Y, +-Z)."""
    return {(1, 0, 0): Rot(0, 90, 0), (-1, 0, 0): Rot(0, -90, 0), (0, 1, 0): Rot(-90, 0, 0),
            (0, -1, 0): Rot(90, 0, 0), (0, 0, 1): Rot(0, 0, 0), (0, 0, -1): Rot(180, 0, 0)}[tuple(d)]


def layout(spec: dict) -> dict:
    """The internals' layout plus the housing's own stations (DCCD frame, mm)."""
    L = rear_diff.layout(spec)
    hs, p = spec["housing"], spec["pinion"]
    z = L["z"]
    nose = z["flange"] + p["flange"]["thickness_mm"] + hs["neck"]["nose"]["gap_to_flange_mm"]
    return {**L, "nose": nose}


def _carrier(spec, L):
    hs, p = spec["housing"], spec["pinion"]
    B, N, M = hs["box"], hs["neck"], hs["mounting_bosses"]
    xp, yp = L["pinion_axis"]
    ya, za = L["axle"]
    z = L["z"]
    hw, hh, cr, w = B["half_width_mm"], B["half_height_mm"], B["corner_r_mm"], B["wall_mm"]
    u0, u1 = B["u_mm"]
    rn = N["od_mm"] / 2
    zt = za + N["taper_to_u_mm"]
    nose = L["nose"]
    seal = hs["front_seal"]
    # Outside: the box, the cover's bolting lip, the taper into the neck, the neck, the nose, the bosses.
    lip = B["rear_lip"]
    cx = L["case_x"]                                          # the box and cover centre on the differential case
    body = _prism(hw, hh, cr, cx, ya, za + u0, za + u1)
    body += _prism(lip["half_width_mm"], lip["half_height_mm"], cr + 4, cx, ya, za + u1 - lip["depth_mm"], za + u1)
    body += loft([_rrect(hw, hh, cr, cx, ya, za + u0), Pos(xp, yp, zt) * Circle(rn)])
    R = B["bowl_r_mm"]                                        # the rounded front round the crown gear (DI-00330)
    axle_c = Pos(cx, ya, za) * Rot(0, 90, 0)
    body += (axle_c * annulus(-hw, hw, 0, R)) & (Pos(cx, ya, za - R / 2) * Box(2 * hw + 2, 2 * R + 2, R))
    body += Pos(xp, yp, 0) * annulus(z["pilot"], zt + 0.5, 0, rn)
    body += Pos(xp, yp, 0) * annulus(nose, z["pilot"] + 0.5, 0, N["nose"]["od_mm"] / 2)
    v0, v1 = M["v_from_pinion_mm"]
    bosses, bores = [], []
    for u in M["u_mm"]:
        for s in (-1, 1):
            at = Pos(xp + s * M["x_from_pinion_mm"], yp + (v0 + v1) / 2, za + u) * Rot(90, 0, 0)
            bosses.append(at * Cylinder(M["od_mm"] / 2, v1 - v0))
            bores.append(at * Cylinder(M["bore_mm"] / 2, v1 - v0 + 2))
    for b in bosses:
        body += b
    # Inside: the opening behind (the case goes in from the rear), the crown gear's and the case's
    # rooms, the retainers' bores, the pinion's pocket and its bearings' bores along the nose.
    axle = Pos(0, ya, za) * Rot(0, 90, 0)                     # local +Z -> +X; x from the pinion's axis
    sr = hs["side_retainer"]["spigot_od_mm"] / 2 + 0.05
    cut = _prism(hw - w, hh - w, cr - w, cx, ya, za - 40, za + u1 + 1)
    c, cb = spec["case"], spec["case"]["bolts"]                # the crown gear, the case's flanges and the bolt heads
    x_heads = (spec["hypoid"]["gear"]["back_z_mm"] - 0.1 - c["flange"]["thickness_mm"] - c["cover"]["thickness_mm"]
               - cb["washer_mm"] - cb["head_h_mm"])
    cut += axle * annulus(x_heads - 3, -22, 0, B["crown_room_r_mm"])
    cut += axle * annulus(-22.01, cx + 60, 0, 62)              # the case's drum
    cut += axle_c * annulus(58, hw + 1, 0, sr) + axle_c * annulus(-hw - 1, -58, 0, sr)   # the retainers' spigots
    pin = lambda a, b, r: Pos(xp, yp, 0) * annulus(a, b, 0, r)
    rb, fb, pb = p["rear_bearing"]["od_mm"] / 2, p["front_bearing"]["od_mm"] / 2, p["pilot_bearing"]["od_mm"] / 2
    cut += pin(z["shim"], za - 39, 40)                         # the head and its shim
    cut += loft([_rrect(hw - w, hh - w, cr - w, cx, ya, za - 40), Pos(xp, yp, z["shim"]) * Circle(40)])   # the taper, hollow
    cut += pin(z["rear"], z["shim"] + 0.01, rb + 0.05)
    cut += pin(z["spacer"], z["rear"] + 0.01, 30)
    cut += pin(z["front"], z["spacer"] + 0.01, fb + 0.05)
    cut += pin(z["collar"], z["front"] + 0.01, rn - 12)               # the nose: 12 mm walls round the collar
    cut += pin(z["pilot"], z["collar"] + 0.01, pb + 0.05)
    cut += pin(nose - 1, z["pilot"] + 0.01, seal["od_mm"] / 2)
    for b in bores:
        cut += b
    return body - cut


def _retainers(spec, L):
    """Each side: the retainer (spigot into the box's side, flange, seal boss), its oil seal, five bolts."""
    hs = spec["housing"]
    R, B = hs["side_retainer"], hs["box"]
    ya, za = L["axle"]
    axle = Pos(0, ya, za) * Rot(0, 90, 0)                     # built about the case's centre (moved at the end)
    F, ft = B["half_width_mm"], R["flange"]["thickness_mm"]
    end = F + ft + R["seal_boss"]["length_mm"]
    r_in = R["seal"]["od_mm"] / 2
    out = []
    for (x0, x1), side, sgn in zip(spec["side_bearings"]["x_mm"], ("left", "right"), (-1, 1)):
        inner, outer = sorted((abs(x0), abs(x1)))
        r = annulus(inner, F + 0.01, r_in, R["spigot_od_mm"] / 2)
        r += annulus(F, F + ft, r_in, R["flange"]["od_mm"] / 2)
        r += annulus(F + ft - 0.01, end, r_in, R["seal_boss"]["od_mm"] / 2)
        r -= annulus(inner - 1, outer + 1, 0, spec["side_bearings"]["od_mm"] / 2 + 0.05)
        s = R["seal"]
        seal = annulus(end - s["width_mm"], end, s["id_mm"] / 2, s["od_mm"] / 2 - 0.05)
        flip = Rot(0, 0, 0) if sgn > 0 else Rot(180, 0, 0)    # about local X: local +Z -> the left
        out += [(axle * flip * r, f"rear_diff_side_retainer_{side}"), (axle * flip * seal, f"rear_diff_side_oil_seal_{side}")]
        rc = R["bolt_circle_d_mm"] / 2
        for i in range(R["bolts"]):
            a = radians(90 + 360 * i / R["bolts"])
            # in the world: on the flange's outer face (x = sgn (F + ft)), round the axle in the y-z plane
            at = (sgn * (F + ft), ya + rc * sin(a), za + rc * cos(a))
            out.append((_head(spec, at, (sgn, 0, 0)), f"rear_diff_retainer_bolt_{side}_{i + 1}"))
    return [(Pos(L["case_x"], 0, 0) * s, lab) for s, lab in out]


def _cover(spec, L):
    """Rear cover (lip, bulge with bolt pockets, raised panel), gasket, studs, fittings, bolts."""
    hs = spec["housing"]
    B, C = hs["box"], hs["rear_cover"]
    ya, za = L["axle"]
    lip, bulge, panel = B["rear_lip"], C["bulge"], C["panel"]
    cr = B["corner_r_mm"]
    z0 = za + B["u_mm"][1]                                    # the carrier's rear face
    zg = z0 + C["gasket_mm"]                                  # the cover's front face
    zl = zg + C["lip_mm"]                                     # the bolts' seat
    zb = zl + bulge["depth_mm"]                               # the bulge's rear face
    lw, lh = lip["half_width_mm"], lip["half_height_mm"]
    ow, oh = B["half_width_mm"] - B["wall_mm"], B["half_height_mm"] - B["wall_mm"]    # the carrier's opening
    gasket = extrude(_rrect(lw, lh, cr + 4, 0, ya, z0) - _rrect(ow, oh, cr - B["wall_mm"], 0, ya, z0), C["gasket_mm"])
    bw, bh, t = bulge["half_width_mm"], bulge["half_height_mm"], bulge["wall_mm"]
    cover = _prism(lw, lh, cr + 4, 0, ya, zg, zl + 0.01)
    shell = _prism(bw, bh, cr, 0, ya, zl, zb)
    shell = fillet(shell.edges().group_by(Axis.Z)[-1], bulge["fillet_mm"])
    cover += shell
    cover += _prism(panel["half_width_mm"], (panel["v_mm"][1] - panel["v_mm"][0]) / 2, 10,
                    0, ya + sum(panel["v_mm"]) / 2, zb - 0.01, zb + panel["height_mm"])
    cover -= _prism(bw - t, bh - t, cr - t, 0, ya, zg - 1, zb - t)
    bh_ = hs["bolt_head"]
    out = [(gasket, "rear_diff_cover_gasket")]
    bolts = []
    for i, (x, v) in enumerate(C["bolts"], start=1):
        cover -= Pos(x, ya + v, zl) * Cylinder(bh_["washer_d_mm"] / 2 + 1.5, 2 * (zb - zl) + 20)    # its pocket in the bulge
        bolts.append((_head(spec, (x, ya + v, zl), (0, 0, 1)), f"rear_diff_cover_bolt_{i}"))
    out.append((cover, "rear_diff_rear_cover"))
    out += bolts
    zp = zb + panel["height_mm"]
    st = C["mount_studs"]
    for side, s in (("left", -1), ("right", 1)):
        stud = Pos(s * st["x_mm"], ya + st["v_mm"], 0) * annulus(zp, zp + st["length_mm"], 0, st["d_mm"] / 2)
        stud += extrude(Pos(s * st["x_mm"], ya + st["v_mm"], zp) * RegularPolygon(19 / sqrt(3), 6), 10)   # its nut
        out.append((stud, f"rear_diff_rear_mount_stud_{side}"))
    b = C["breather"]
    yb = ya + bulge["half_height_mm"]
    br = Pos(b["x_mm"], yb, zl + b["u_from_lip_mm"]) * Rot(-90, 0, 0) * (
        annulus(0, b["height_mm"], 0, b["d_mm"] / 2) - annulus(b["height_mm"] - 6, b["height_mm"] + 1, 0, 2.5))
    out.append((br, "rear_diff_air_breather"))
    ts = C["temperature_switch"]
    sw = annulus(zb, zb + 10, 0, ts["d_mm"] / 2) + annulus(zb + 9.99, zb + ts["length_mm"] - 8, 0, 8) \
        + annulus(zb + ts["length_mm"] - 8.01, zb + ts["length_mm"], 0, 4)
    out.append((Pos(ts["x_mm"], ya + ts["v_mm"], 0) * sw, "rear_diff_oil_temperature_switch"))
    dp = C["drain_plug"]
    plug = annulus(zb, zb + dp["length_mm"], 0, dp["d_mm"] / 2) - Pos(0, 0, zb + dp["length_mm"]) * Box(10, 10, 8)
    out.append((Pos(dp["x_mm"], ya + dp["v_mm"], 0) * plug, "rear_diff_drain_plug"))
    return [(Pos(L["case_x"], 0, 0) * s, lab) for s, lab in out]


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or rear_diff.load()
    L = layout(spec)
    xp, yp = L["pinion_axis"]
    p, s = spec["pinion"], spec["housing"]["front_seal"]
    nose = L["nose"]
    placed = [(_carrier(spec, L), "rear_diff_carrier")]
    placed.append((Pos(xp, yp, 0) * annulus(nose, nose + s["width_mm"], p["flange"]["hub_od_mm"] / 2 + 0.05, s["od_mm"] / 2 - 0.05),
                   "rear_diff_front_oil_seal"))
    placed += _retainers(spec, L) + _cover(spec, L)
    out = []
    for shape, label in placed:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        out.append(shape)
    return out


if __name__ == "__main__":
    for p in parts():
        bb = p.bounding_box()
        print(p.label, len(p.solids()), p.is_valid, round(p.volume),
              [round(v, 1) for v in (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)])
