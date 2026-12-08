"""Detailed builders for the case, top cap, snap ring, electromagnet stopper and lead,
armature and pilot clutch plates (2004-2005 DCCD). Sources in specs/dccd_2004_2005.yaml."""
from math import cos, pi, radians, sin, tan

from build123d import (
    Align, Axis, Box, Cylinder, Edge, Plane, Polyline, Pos, Rot, Solid, Spline, Vector,
    Wire, extrude, loft, make_face, revolve, sweep, Circle, Sketch, Location, FilletPolyline,
)

from dccd.dccd_0405.layout import Px
from dccd.gears import GEAR, SPLINE, ToothForm, external, internal_space, outline

A = (Align.CENTER, Align.CENTER, Align.MIN)
AMIN_X = (Align.MIN, Align.CENTER, Align.MIN)      # starts at x = 0, centred on the x axis


def annulus(z0, z1, r0, r1) -> Solid:
    s = Pos(0, 0, z0) * Cylinder(r1, z1 - z0, align=A)
    return s - Pos(0, 0, z0) * Cylinder(r0, z1 - z0, align=A) if r0 > 0 else s


def _one(shape, label):
    shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
    shape.label = label
    return shape


def _slot_angles(n, offset=None):
    off = 360 / n / 2 if offset is None else offset
    return [i * 360 / n + off for i in range(n)]


def helical_gear(z, m, z0, z1, helix_deg, form=GEAR, backlash=0.0, hand=1, sections=6):
    """Helical gear as a ruled loft through rotated involute sections (transverse module m)."""
    rp = m * z / 2
    h = (pi * m / 2 - backlash) / 2 / rp
    pts = outline(z, m, form, h, form.addendum * m, form.dedendum * m, n_flank=5, n_arc=2)
    twist = hand * (z1 - z0) * tan(radians(helix_deg)) / rp          # radians over the face width
    faces = []
    for i in range(sections):
        t = i / (sections - 1)
        a = twist * t
        rot = [(x * cos(a) - y * sin(a), x * sin(a) + y * cos(a), z0 + (z1 - z0) * t) for x, y in pts]
        faces.append(make_face(Polyline(*rot, close=True)))
    return loft(faces, ruled=True)


# --- case ------------------------------------------------------------------------------------

def case_details(spec, case: Solid) -> Solid:
    """Snap-ring groove, oil holes, outer groove and front chamfer on the case shell."""
    px, c = Px(spec), spec["rings"]["differential_case"]
    shell = c["rings"][0]
    r_in, r_out = px.r(shell[2]), px.r(shell[3])
    gx = c["snap_ring_groove_x_px"]
    case -= annulus(px.z(gx[0]), px.z(gx[1]), r_in - 0.01, r_in + px.r(c["snap_ring_groove_depth_px"]))
    for h in c["oil_holes"]:
        for a in h["angles_deg"]:
            case -= Rot(0, 0, a) * Pos(0, (r_in + r_out) / 2, px.z(h["x_px"])) * Rot(90, 0, 0) * Cylinder(
                px.r(h["d_px"]) / 2, (r_out - r_in) + 4)
    g = c["outer_groove"]
    zg = px.z(g["x_px"])
    case -= annulus(zg - g["width_mm"] / 2, zg + g["width_mm"] / 2, r_out - g["depth_mm"], r_out + 1)
    ch, z0 = c["front_chamfer_mm"], px.z(shell[0])
    tri = make_face(Polyline((r_out - ch, 0, z0 - 0.01), (r_out + 0.01, 0, z0 - 0.01), (r_out + 0.01, 0, z0 + ch), close=True))
    case -= revolve(tri, Axis.Z)
    return case


# --- top cap and snap ring -------------------------------------------------------------------

def top_cap(spec) -> Solid:
    px, t = Px(spec), spec["rings"]["top_cap"]
    x0, x1, r0, r1 = t["rings"][0]
    z0, z1 = px.z(x0), px.z(x1)
    cap = annulus(z0, z1, px.r(r0), px.r(r1))
    tb = t["tabs"]
    tab = Pos(0, (px.r(r1) + px.r(tb["r_px"])) / 2, z0) * Box(px.r(tb["width_px"]), px.r(tb["r_px"]) - px.r(r1) + 0.3, z1 - z0, align=A)
    for a in _slot_angles(tb["count"]):
        cap += Rot(0, 0, a) * tab
    ho = t["holes"]
    hole_angles = _slot_angles(tb["count"])[::tb["count"] // ho["count"]]   # on the same radial line as a tab
    for a in map(radians, hole_angles):
        cap -= Pos(px.r(ho["r_px"]) * cos(a), px.r(ho["r_px"]) * sin(a), z0 - 1) * Cylinder(px.r(ho["d_px"]) / 2, z1 - z0 + 2, align=A)
    # Raised centre ring with 4 rectangular windows (the gear's dogs sit in them).
    cr = t["centre_ring"]
    zc0 = px.z(cr["x_px"][0])
    ring = annulus(zc0, z0 + 0.01, px.r(cr["r_px"][0]), px.r(cr["r_px"][1]))
    w = px.r(cr["window_width_px"])
    for k in range(cr["windows"]):
        ring -= Rot(0, 0, k * 360 / cr["windows"]) * Pos(0, 0, zc0 - 1) * Box(px.r(cr["r_px"][1]) + 1, w, z0 - zc0 + 1, align=AMIN_X)
    return _one(cap + ring, "top_cap")


def oil_pump_drive_gear(spec) -> Solid:
    """Helical gear with an internally splined hub; a separate part that sits on the top cap."""
    px, t = Px(spec), spec["rings"]["oil_pump_drive_gear"]
    hb, sp, g, dg = t["hub"], t["internal_spline"], t["gear"], t["dogs"]
    zh0, zh1 = px.z(hb["x_px"][0]), px.z(hb["x_px"][1])
    ms = 2 * px.r(sp["tip_r_px"]) / (sp["teeth"] - 2 * SPLINE.addendum)
    rp_s = ms * sp["teeth"] / 2
    body = annulus(zh0, zh1, 0, px.r(hb["r_px"]))
    mg = 2 * px.r(g["tip_r_px"]) / (g["teeth"] + 2)
    body += helical_gear(g["teeth"], mg, px.z(g["x_px"][0]), px.z(g["x_px"][1]), g["helix_deg"],
                         hand=1 if g["hand"] == "right" else -1)
    # Dogs into the cap's centre-ring windows.
    zd0, zd1 = px.z(dg["x_px"][0]), px.z(dg["x_px"][1])
    w, r0, r1 = px.r(dg["width_px"]), px.r(dg["r_px"][0]), px.r(dg["r_px"][1])
    for k in range(dg["count"]):
        body += Rot(0, 0, k * 360 / dg["count"]) * Pos(r0, 0, zd0 - 0.01) * Box(r1 - r0, w, zd1 - zd0 + 0.01, align=AMIN_X)
    body -= annulus(zh0 - 1, zd1 + 1, 0, rp_s - SPLINE.addendum * ms)
    body -= internal_space(sp["teeth"], ms, zh0 - 1, zd1 + 1, SPLINE, 0.1 * ms)
    return _one(body, "oil_pump_drive_gear")


def transfer_drive_gear(spec) -> Solid:
    """The rear output: helical gear splined onto the carrier's output stub (sizes estimated)."""
    from dccd.gears import internal_space
    px, t, c = Px(spec), spec["rings"]["transfer_drive_gear"], spec["carrier"]
    z0, z1 = px.z(t["x_px"][0]), px.z(t["x_px"][1])
    mg = t["normal_module_mm"] / cos(radians(t["helix_deg"]))         # transverse module
    gear = helical_gear(t["teeth"], mg, z0, z1, t["helix_deg"], hand=1 if t["hand"] == "right" else -1)
    gear += annulus(z0, z1, 0, mg * (t["teeth"] / 2 - GEAR.dedendum) + 0.05)
    h = t.get("hub")                       # rear hub for the flanged ball bearing (extension case spec)
    z2 = z1 + (h["length_mm"] if h else 0)
    if h:
        gear += annulus(z1 - 0.01, z2, 0, h["od_mm"] / 2)
    # Forward stub, externally splined into the carrier hub's internal spline (XobyzwOsyno 08:40).
    o = c["output_spline"]
    mo = 2 * o["pitch_r_mm"] / o["teeth"]
    zs = z0 - t["stub"]["length_mm"]
    gear += external(o["teeth"], mo, zs, z0 + 0.01, SPLINE, 0.15 * mo)
    gear += annulus(zs, z0 + 0.01, 0, o["pitch_r_mm"] - SPLINE.dedendum * mo + 0.05)
    # Bore through it all: the upper needle bearing runs inside, on the front drive pinion shaft.
    gear -= annulus(zs - 1, z2 + 1, 0, t["bore_mm"] / 2)
    return _one(gear, "transfer_drive_gear")


def transfer_drive_gear_thrust_washer(spec) -> Solid:
    """Thrust washer between the transfer drive gear and the centre differential (sizes documented, mm)."""
    px, w = Px(spec), spec["rings"]["transfer_drive_gear_thrust_washer"]
    z1 = px.z(w["x_px"])
    return _one(annulus(z1 - w["thickness_mm"], z1, w["id_mm"] / 2, w["od_mm"] / 2), "transfer_drive_gear_thrust_washer")


def snap_ring(spec) -> Solid:
    px, s = Px(spec), spec["rings"]["snap_ring"]
    z0, z1 = px.z(s["x_px"][0]), px.z(s["x_px"][1])
    ring = annulus(z0, z1, px.r(s["r_px"][0]), px.r(s["r_px"][1]))
    gap = s["gap_deg"]
    wedge = make_face(Polyline((0, 0, 0), (200 * cos(radians(-gap / 2)), 200 * sin(radians(-gap / 2)), 0),
                               (200 * cos(radians(gap / 2)), 200 * sin(radians(gap / 2)), 0), close=True))
    ring -= Pos(0, 0, z0 - 1) * extrude(wedge, z1 - z0 + 2)
    return _one(ring, "snap_ring")


# --- electromagnet stopper and coil lead -------------------------------------------------------

def stopper(spec) -> Solid:
    """Bent loop on the yoke that sits between the extension case guides."""
    px, y = Px(spec), spec["rings"]["electromagnet_yoke"]
    s = y["stopper"]
    r0 = px.r(313) + 0.01                    # loop ends sit on the yoke's outside surface
    w, L, d = s["width_mm"], s["reach_mm"], s["rod_d_mm"]
    z = px.z(s["x_px"])
    # U-shaped path in the XY plane, pointing along +X, then rotated to its angle.
    path = Wire([Edge.make_line((r0, -w / 2, z), (r0 + L - w / 2, -w / 2, z)),
                 Edge.make_three_point_arc((r0 + L - w / 2, -w / 2, z), (r0 + L, 0, z), (r0 + L - w / 2, w / 2, z)),
                 Edge.make_line((r0 + L - w / 2, w / 2, z), (r0, w / 2, z))])
    prof = Plane(origin=(r0, -w / 2, z), z_dir=(1, 0, 0)) * Circle(d / 2)
    rod = sweep(prof, path)
    return _one(Rot(0, 0, s["angle_deg"]) * rod, "yoke_stopper")


def coil_lead(spec) -> Solid:
    """Coil lead: leaves the back of the yoke, turns over its rim and runs forward along it to the
    connector, which sits on the oil guide in the transmission case (service manual 2004 6MT-60:
    "connect the center differential connector, and secure it to oil guide")."""
    px, y = Px(spec), spec["rings"]["electromagnet_yoke"]
    c = y["coil_lead"]
    zb = px.z(1030)                          # rear face of the yoke
    r, ry = px.r(250), px.r(313)             # where it leaves; the yoke's outside
    d = c["cable_d_mm"]
    ro = ry + c.get("standoff_mm", 4)        # runs forward just off the yoke
    z0 = zb + 0.05                           # starts on the yoke's rear face, leaving along +Z
    zc = c.get("connector_z_mm", 50)
    zt = z0 + 7                              # the loop over the yoke's rim
    pts = [(r, 0, z0), (r, 0, zt), (ro, 0, zt), (ro, 0, zc + 14)]
    path = FilletPolyline(*pts, radius=3)    # leaves the face square to it, ends running forward
    prof = Plane(origin=pts[0], z_dir=(0, 0, 1)) * Circle(d / 2)
    cable = sweep(prof, path)
    bw, bh, bl = c["connector_mm"]
    conn = Pos(ro, 0, zc + 14 - bl / 2 + 1) * Box(bw, bh, bl)
    return _one(Rot(0, 0, c["angle_deg"]) * (cable + conn), "coil_lead")


# --- armature ------------------------------------------------------------------------------

def armature(spec) -> Solid:
    px, a = Px(spec), spec["rings"]["armature"]
    x0, x1, r0, r1 = a["rings"][0]
    z0, z1 = px.z(x0), px.z(x1)
    # Plain thick ring: the tabbed plate once taken for the armature is the top cap (spec note).
    arm = annulus(z0, z1, px.r(r0), px.r(r1))
    return _one(arm, "armature")


# --- pilot plate surface details -------------------------------------------------------------

def pilot_inner_slots(spec, z, t):
    """Four curved oil slots near the smooth OD of an inner pilot plate."""
    px, s = Px(spec), spec["clutches"]["pilot"]["inner_plate_oil_slots"]
    r, w = px.r(s["r_px"]), px.r(s["width_px"])
    tool = None
    for i in range(s["count"]):
        a0 = i * 360 / s["count"] - s["span_deg"] / 2
        arc = Edge.make_circle(r, Plane.XY.offset(z - 0.5), a0, a0 + s["span_deg"])
        from build123d import SlotCurve
        slot = extrude(SlotCurve(arc, w), t + 1)
        tool = slot if tool is None else tool + slot
    return tool


def waffle_bars(spec, r_out):
    """Groove bars for a cross-hatched friction face, at z = 0 (cut into the face).

    Returned as a list so the caller can cut them all in one boolean operation,
    which is far faster than fusing them first.
    """
    w = spec["clutches"]["pilot"]["plate_waffle"]
    p, g, d = w["pitch_mm"], w["groove_mm"], w["depth_mm"]
    n = int(r_out / p) + 1
    bars = []
    for ang in (w["angle_deg"], w["angle_deg"] + 90):
        for k in range(-n, n + 1):
            half = (max(r_out ** 2 - (k * p) ** 2, 0)) ** 0.5 + 0.5    # only as long as the chord
            if half <= 0.5:
                continue
            bars.append(Rot(0, 0, ang) * Pos(k * p, 0, -0.01) * Box(g, 2 * half, d + 0.01, align=A))
    return bars
