"""Detailed planetary carrier for the 2004-2005 DCCD.

Features, each from a teardown or factory photo (see specs/dccd_2004_2005.yaml -> carrier):
- front and rear plates, tied by three webs between the pinion pairs
- castellated 8-slot drum on the front plate that the LSD outer plates key into
- six pinion pins pressed flush through both plates (ring groove on the front
  end, stake mark on the rear end)
- three countersunk cross-recess screws, front plate into the webs, with
  countersinks and tapped holes
- cam 2: three V ball ramps on the rear boss
- splined output stub for the transfer drive gear
"""
from math import atan2, cos, degrees, radians, sin, tan

from bd_warehouse.fastener import CounterSunkScrew
from build123d import Align, Axis, Box, Cone, Cylinder, Polyline, Pos, Rot, Solid, extrude, make_face, revolve

from dccd.dccd_0405.layout import Px, planetary
from dccd.gears import SPLINE, external, internal_space

A = (Align.CENTER, Align.CENTER, Align.MIN)


def annulus(z0, z1, r0, r1) -> Solid:
    s = Pos(0, 0, z0) * Cylinder(r1, z1 - z0, align=A)
    return s - Pos(0, 0, z0) * Cylinder(r0, z1 - z0, align=A) if r0 > 0 else s


def _one(shape, label):
    shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
    shape.label = label
    return shape


def tip_chamfer_tool(r_tip, z0, z1, c):
    """Solid of revolution that, intersected with an external gear, chamfers its tooth tips at both ends."""
    prof = make_face(Polyline((0, 0, z0), (r_tip - c, 0, z0), (r_tip + 0.01, 0, z0 + c + 0.01),
                              (r_tip + 0.01, 0, z1 - c - 0.01), (r_tip - c, 0, z1), (0, 0, z1), close=True))
    return revolve(prof, Axis.Z)


def internal_tip_chamfer_cut(r_tip, z0, z1, c):
    """Material to remove from an internal gear to chamfer its tooth tips at both ends."""
    a = make_face(Polyline((r_tip - 0.01, 0, z0 - 0.01), (r_tip + c, 0, z0 - 0.01), (r_tip - 0.01, 0, z0 + c + 0.01), close=True))
    b = make_face(Polyline((r_tip - 0.01, 0, z1 + 0.01), (r_tip + c, 0, z1 + 0.01), (r_tip - 0.01, 0, z1 - c - 0.01), close=True))
    return revolve(a, Axis.Z) + revolve(b, Axis.Z)


def v_ramp(center, r_ball, depth, angle_deg, material_side):
    """V-shaped ball ramp cut into a face at center = (x, y, z_face).

    The bottom of the V is `depth` into the material at the centre; each flank rises out of
    the face at `angle_deg` along the circle through the centre (both directions).
    material_side: +1 if the part's material lies at z > z_face, -1 if at z < z_face.
    Made of two cylinders of the ball's radius along the flanks, plus a sphere at the bottom.
    """
    from build123d import Plane, Sphere, Vector
    x, y, zf = center
    t = Vector(-y, x, 0).normalized()                       # tangent of the circle at the centre
    zh = Vector(0, 0, 1)
    p0 = Vector(x, y, zf) + zh * (material_side * (depth - r_ball))
    a = radians(angle_deg)
    tool = Pos(p0.X, p0.Y, p0.Z) * Sphere(r_ball)
    for sgn in (1, -1):
        d = t * (sgn * cos(a)) - zh * (material_side * sin(a))
        tool += Solid.make_cylinder(r_ball, 6 * r_ball, Plane(origin=p0, z_dir=d))
    return tool


def pin_centres(spec):
    """[(x_mm, y_mm, kind, pair)] for the six pins."""
    from dccd.dccd_0405.parts import gear_data
    g = gear_data(spec)
    return [(c[0], c[1], kind, k) for c, _, kind, k in g["pins"]]


def screw_positions(spec):
    """(x, y) of the three screws: centred radially in each web, angularly in the gap between pairs."""
    from dccd.dccd_0405.parts import gear_data
    g, px = gear_data(spec), Px(spec)
    pl = g["pl"]
    out = []
    for k in range(pl.pairs):
        a_outer = k * 360 / pl.pairs + pl.pair_angle_deg
        a_next = (k + 1) * 360 / pl.pairs
        a = (a_outer + a_next) / 2
        r = (g["m"] * pl.sun_teeth / 2 + g["m"] * pl.ring_teeth / 2) / 2
        out.append((r * cos(radians(a)), r * sin(radians(a)), a))
    return out


def webs(spec, z0, z1):
    """Three bridges between the pinion pairs, clear of every pinion, the sun and the ring."""
    from dccd.dccd_0405.parts import gear_data
    g = gear_data(spec)
    pl, m, cl = g["pl"], g["m"], spec["carrier"]["webs"]["clearance_mm"]
    r_in = m * pl.sun_teeth / 2 + m + cl                 # sun tips + clearance
    r_out = m * pl.ring_teeth / 2 - m - cl               # ring tips - clearance
    body = annulus(z0, z1, r_in, r_out)
    add = spec["planetary"].get("pinion_addendum_modules", 1.0)
    r_clear = m * (pl.pinion_teeth / 2 + add) + cl       # pinion tips + clearance
    for x, y, _, _ in pin_centres(spec):
        body -= Pos(x, y, z0 - 1) * Cylinder(r_clear, z1 - z0 + 2, align=A)
    # The remaining material between a pair's two pinions is a sliver; keep only the three big webs.
    solids = sorted(body.solids(), key=lambda s: -s.volume)[:pl.pairs]
    out = solids[0]
    for s in solids[1:]:
        out += s
    return out


def carrier_parts(spec) -> tuple[Solid, Solid]:
    """The carrier's two pieces.

    carrier_front: front plate with the castellated drum and the countersunk screw holes.
    carrier_rear: rear plate, the three webs, hub, cam boss (ball ramps), output spline and
    the tapped holes the screws thread into. The screws join the two.
    """
    px, c = Px(spec), spec["carrier"]
    zf0, zf1 = px.z(c["front_plate"][0]), px.z(c["front_plate"][1])
    zr0, zr1 = px.z(c["rear_plate"][0]), px.z(c["rear_plate"][1])
    front = annulus(*px.ring(*c["front_plate"]))
    rear = annulus(*px.ring(*c["rear_plate"]))
    rear += webs(spec, zf1, zr0 + 0.01)                      # webs butt against the front plate
    rear += annulus(*px.ring(*c["hub"])) + annulus(*px.ring(*c["cam_boss"])) + annulus(*px.ring(*c["output_stub"]))

    # Castellated drum with round-bottomed slots, on the front plate.
    d = c["drum"]
    zd0, zd1 = px.z(d["x_px"][0]), px.z(d["x_px"][1])
    rd0, rd1 = px.r(d["r_px"][0]), px.r(d["r_px"][1])
    drum = annulus(zd0, zd1 + 0.01, rd0, rd1)
    w, zb = px.r(d["slot_width_px"]), px.z(d["slot_bottom_x_px"])
    # Straight to zb so the plate on the carrier keys over its full thickness; round relief beyond.
    slot = Pos(0, (rd0 + rd1) / 2, zd0 - 1) * Box(w, rd1 - rd0 + 2, zb - zd0 + 1, align=A)
    slot += Pos(0, (rd0 + rd1) / 2, zb) * Rot(90, 0, 0) * Cylinder(w / 2, rd1 - rd0 + 2)
    for i in range(d["slots"]):
        drum -= Rot(0, 0, i * 360 / d["slots"] + 360 / d["slots"] / 2) * slot
    front += drum

    # Splines on the outside of the rear end (PLmh4UDFyMY 05:48; what mates with them is not known).
    o = c["outer_spline"]
    r_hub = px.r(c["output_stub"][3])
    mo = 2 * r_hub / (o["teeth"] + 2 * SPLINE.addendum)           # tips at the stub radius
    zo0, zo1 = px.z(o["x_px"][0]), px.z(o["x_px"][1])
    rear -= annulus(zo0, zo1 + 1, mo * (o["teeth"] / 2 - SPLINE.dedendum) - 0.01, r_hub + 1)
    rear += external(o["teeth"], mo, zo0, zo1, SPLINE) - annulus(zo0 - 1, zo1 + 1, 0, px.r(c["output_stub"][2]))
    # The output: an internal spline in the bore of the rear end; the transfer drive gear's stub enters it.
    i = c["output_spline"]
    mi = 2 * i["pitch_r_mm"] / i["teeth"]
    zi0, zi1 = px.z(i["x_px"][0]), px.z(i["x_px"][1])
    rear -= annulus(zi0, zi1 + 1, 0, i["pitch_r_mm"] - SPLINE.addendum * mi)
    rear -= internal_space(i["teeth"], mi, zi0, zi1 + 1, SPLINE, 0.15 * mi)

    # Pin holes through both plates (pins are separate parts).
    rpin = px.r(c["pins"]["d_px"]) / 2
    for x, y, _, _ in pin_centres(spec):
        hole = Pos(x, y, zf0 - 1) * Cylinder(rpin, zr1 - zf0 + 2, align=A)
        front -= hole
        rear -= hole

    # Countersunk clearance holes in the front plate, tapped holes in the webs.
    sc = c["screws"]
    ref = CounterSunkScrew(size=sc["size"], length=sc["length_mm"], fastener_type=sc["type"], simple=True)
    # Size the 90 degree countersink from the head's own cone: measure its radius 1 mm below
    # the top and project back up (the library head has a rounded rim above the cone).
    r1 = (ref & (Pos(0, 0, -1.005) * Box(40, 40, 0.01))).bounding_box().size.X / 2
    dk = 2 * (r1 + 1.0) + 0.2
    clear_d = float(ref.clearance_drill_sizes["Normal"])
    tap_d = float(ref.tap_drill_sizes["Soft"])
    for x, y, _ in screw_positions(spec):
        front -= Pos(x, y, zf0 - 0.01) * Cone(dk / 2, 0.01, dk / 2, align=A)      # 90 degree countersink
        front -= Pos(x, y, zf0 - 1) * Cylinder(clear_d / 2, zf1 - zf0 + 2, align=A)
        rear -= Pos(x, y, zf1 - 0.01) * Cylinder(tap_d / 2, sc["length_mm"] - (zf1 - zf0) + 2, align=A)

    # Cam 2: V ball ramps in the rear face of the cam boss.
    b = c["ball_cam"]
    x_ball, r_ball_px = b["ball_center"]
    rb = px.r(b["ball_d_px"]) / 2
    z_face = px.z(c["cam_boss"][1])
    for i in range(b["balls"]):
        a = radians(i * 360 / b["balls"] + 60)
        cx, cy = px.r(r_ball_px) * cos(a), px.r(r_ball_px) * sin(a)
        rear -= v_ramp((cx, cy, z_face), rb, b["ramp_depth_mm"], b["ramp_angle_deg"], -1)
    return _one(front, "carrier_front"), _one(rear, "carrier_rear")


def ball_positions(spec):
    """(x, y) of the three balls; they sit at the bottom of the ramps (see cam_balls)."""
    px, b = Px(spec), spec["carrier"]["ball_cam"]
    out = []
    for i in range(b["balls"]):
        a = radians(i * 360 / b["balls"] + 60)
        out.append((px.r(b["ball_center"][1]) * cos(a), px.r(b["ball_center"][1]) * sin(a)))
    return out


def pinion_pins(spec) -> list[Solid]:
    px, c = Px(spec), spec["carrier"]
    p = c["pins"]
    r = px.r(p["d_px"]) / 2
    z0, z1 = px.z(c["front_plate"][0]), px.z(c["rear_plate"][1])
    out = []
    for i, (x, y, kind, k) in enumerate(pin_centres(spec)):
        pin = Cylinder(r, z1 - z0, align=A)
        g0, g1 = p["groove"]
        pin -= annulus(-0.01, 0.3, g0 * r, g1 * r)                            # ring groove, front end
        dm = p["stake_mark_d_mm"]
        pin -= Pos(0, 0, z1 - z0 + 0.01) * Rot(180, 0, 0) * Cone(dm / 2, 0.01, dm / 2, align=A)  # stake mark
        out.append(_one(Pos(x, y, z0) * pin, f"pinion_pin_{kind}_{k}"))
    return out


def carrier_screws(spec) -> list[Solid]:
    px, c = Px(spec), spec["carrier"]
    sc = c["screws"]
    zf0 = px.z(c["front_plate"][0])
    out = []
    for i, (x, y, a) in enumerate(screw_positions(spec)):
        s = CounterSunkScrew(size=sc["size"], length=sc["length_mm"], fastener_type=sc["type"], simple=False)
        # The library builds the head at z=0 with the shank toward -Z; flip it to point into the plate.
        s = Pos(x, y, zf0) * Rot(0, 0, a) * Rot(180, 0, 0) * s
        # The library tags screws with a zinc-plated steel material; the glTF exporter then
        # assigns materials by position and other parts lose their colours. Colour by part instead.
        for piece in [s, *s.children, *s.solids()]:
            if hasattr(piece, "material"):
                piece.material = None
        out.append(_one(s, f"carrier_screw_{i + 1}"))
    return out
