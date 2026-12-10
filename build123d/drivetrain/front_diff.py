"""Front differential (2004-2005 STi 6MT): the drive pinion shaft, the front hypoid pair (step 2 of the
transmission skeleton) and the APTRAC differential (step 3); the CAD parts and the simulation component.

specs/front_diff_2004_2005.yaml holds it, read off the 6MT's cross section MT-00981 (service manual
6MT-3). The drive pinion shaft continues the DCCD spec's front_drive_pinion_shaft (splined into the
sun gear) forward inside the gearbox's hollow driven shaft (transmission_case.py), widens to its seat
for a pair of taper bearings in the adapter plate, and ends in the hypoid pinion, pointing forward. The
crown gear is on the car's left of it, its axle 420 mm ahead of the DCCD and 26 mm below its axis.

The pair is built by hypoid.py exactly as the rear's, in that module's frame (the pinion ahead of the
axle), then mirrored front to back about the axle: the mirror keeps it a true meshing pair (of the
other hand) and makes the crown gear turn the way the rear one does for the same output (both axles
drive the wheels forward).

The APTRAC differential (6MT-36 to 6MT-41) is traced off its section MT-00928 (scaled so that its cage
is the 108 mm circle MT-00981 draws round the axle; tools/section_overlay.py lays the model's section
over the drawing to check it): the cage with the crown gear's flange and the followers' slots, the hubs
screwed into its ends, the two face cams and the 16 cam followers between them (drivetrain/aptrac.py
works out their shapes from how they move), the needle thrust bearings and washers behind the cams,
the Belleville spring and shim, the centre spacer and the cams' needle bearings the drawing also
shows, and the side bearings on the hubs.
"""
import json
from math import atan, cos, pi, radians, sin, sqrt, tan
from pathlib import Path

import yaml
from build123d import Align, Axis, Box, Cone, Cylinder, Plane, Polyline, Pos, RegularPolygon, Rot, Solid, extrude, make_face, revolve

from dccd.dccd_0405.details import annulus
from drivetrain import aptrac, bearings, hypoid

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "front_diff_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "front_diff.json"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)

COLOURS = {                                  # sRGB; a key ending in "_" stands for numbered parts
    "front_diff_drive_pinion": (0.85, 0.60, 0.25),
    "front_diff_pinion_lock_nut": (0.35, 0.36, 0.38),
    "front_diff_pinion_bearing_": (0.16, 0.16, 0.17),
    "front_diff_pinion_bearing_front_rollers": (0.55, 0.56, 0.58),
    "front_diff_pinion_bearing_rear_rollers": (0.55, 0.56, 0.58),
    "front_diff_crown_gear": (0.85, 0.60, 0.25),
    "front_diff_crown_gear_bolt_": (0.30, 0.31, 0.33),
    "front_diff_hub_left": (0.55, 0.56, 0.58),          # cast iron / steel case parts
    "front_diff_cage": (0.50, 0.51, 0.53),
    "front_diff_hub_right": (0.55, 0.56, 0.58),
    "front_diff_face_cam_": (0.75, 0.62, 0.40),
    "front_diff_cam_follower_": (0.88, 0.80, 0.55),
    "front_diff_thrust_bearing_": (0.55, 0.56, 0.58),
    "front_diff_thrust_washer_": (0.70, 0.71, 0.73),
    "front_diff_belleville_spring": (0.35, 0.36, 0.38),
    "front_diff_shim": (0.70, 0.71, 0.73),
    "front_diff_centre_spacer": (0.62, 0.64, 0.68),
    "front_diff_cam_bearing_": (0.35, 0.36, 0.38),
    "front_diff_cam_bearing_left_needles": (0.55, 0.56, 0.58),
    "front_diff_cam_bearing_right_needles": (0.55, 0.56, 0.58),
    "front_diff_side_bearing_": (0.16, 0.16, 0.17),
    "front_diff_side_bearing_left_rollers": (0.55, 0.56, 0.58),
    "front_diff_side_bearing_right_rollers": (0.55, 0.56, 0.58),
}
_FIG = "read off the 6MT cross section (service manual 6MT-3, MT-00981) at 1.893 mm/pt"
_APT = "service manual 6MT-37 MT-00928"
_SCALE = "read off MT-00928 at 0.91 mm/pt (its cage the 108 mm circle of MT-00981)"
EVIDENCE = {                                 # the longest key a label starts with
    "front_diff_drive_pinion": ("figure", "Drive pinion shaft, the front output (service manual 6MT-3, MT-00981): from the centre "
                                     "differential's sun gear forward inside the hollow driven shaft, a blind centre bore, the "
                                     "seat for its two taper bearings, and the hypoid pinion (10 teeth, generated against the "
                                     "crown gear); " + _FIG + "; the tooth form estimated"),
    "front_diff_pinion_lock_nut": ("estimate", "Lock nut holding the pinion's bearings against its head (MT-00981 draws a ring "
                                                "behind them); a slotted ring nut, sizes estimated"),
    "front_diff_pinion_bearing_": ("figure", "Drive pinion shaft bearing, taper roller, one of a back-to-back pair in the adapter "
                                              "plate (MT-00981): cup, cone, rollers in their cage; " + _FIG + "; contact angle estimated"),
    "front_diff_crown_gear": ("documented", "Front differential's crown gear: hypoid 3.900 (the spec table), 39/10 estimated, "
                                            "about 178 mm across with 8 bolts (MT-00981), on the car's left of the pinion (the "
                                            "drawing shows its bolt heads from the left), over the APTRAC's cage; tooth form estimated, as the rear's"),
    "front_diff_crown_gear_bolt_": ("figure", "Crown gear bolt, from the left through the cage's flange into the crown gear (MT-00981 "
                                              "draws eight heads on 130 mm); M10, washer and head estimated"),
    "front_diff_hub_left": ("figure", f"APTRAC hub (12) ({_APT}): screwed into the cage's left end (the drawing's double lines; the "
                                      "thread drawn plain), the left side bearing's journal; inside it the left thrust stack; "
                                      "its holes' number estimated; " + _SCALE),
    "front_diff_cage": ("figure", f"APTRAC cage (5) ({_APT}): the crown gear's flange and pilot, a thread at each end for the hubs, and "
                                  "16 slots inside for the cam followers' outer ends, so they slide along it and turn with it "
                                  "(6MT-36, MT-00929 A-A); " + _SCALE),
    "front_diff_hub_right": ("figure", f"APTRAC hub (1) ({_APT}): screwed into the cage's right end (thread drawn plain), the right side "
                                       "bearing's journal; its holes' number estimated; " + _SCALE),
    "front_diff_face_cam_": ("figure", f"APTRAC face cam (4 right, 7 left) ({_APT}), in a side gear's place: its face a zigzag of "
                                       "8 lobes on a cone, the two cams' peaks facing (drivetrain/aptrac.py); the drive shaft's stub "
                                       "splines into its bore (splines not drawn); lift estimated; " + _SCALE),
    "front_diff_cam_follower_": ("figure", f"APTRAC cam follower (6), one of 16 (MT-00929 A-A) ({_APT}): a wedge with a V at each "
                                           "end (the hexagon of MT-00930) between the cams, its key sliding in the cage's slot; "
                                           "drawn at rest (in motion they slide +-2 mm); " + _SCALE),
    "front_diff_thrust_bearing_": ("figure", f"Needle thrust bearing (3 right, 8 left) behind a face cam ({_APT}; 6MT-36: \"a needle "
                                             "bearing and thrust washer pair between the face cam on each side and cage\"); needles estimated"),
    "front_diff_thrust_washer_": ("figure", f"Thrust washer (2 right, 9 left) ({_APT}); " + _SCALE),
    "front_diff_belleville_spring": ("figure", f"Belleville spring (10), preloading the left stack for the cams' initial friction "
                                               f"(6MT-36; {_APT}); drawn at its installed height"),
    "front_diff_shim": ("figure", f"Shim (11), setting the left stack ({_APT}); thickness estimated"),
    "front_diff_centre_spacer": ("figure", f"Spacer between the two face cams at the middle ({_APT} draws it, unnumbered); " + _SCALE),
    "front_diff_cam_bearing_": ("figure", f"Needle bearing round a face cam's hub, in the hub ({_APT} draws a drawn cup, unnumbered); "
                                          "needles estimated; " + _SCALE),
    "front_diff_side_bearing_": ("estimate", "Front differential side bearing, taper roller, on the APTRAC hub's journal (journals "
                                             f"{_APT}); the bearing's size and type estimated (the side retainers come with the case)"),
}
SIDES = {"left": -1, "right": 1}


def body_parts(spec: dict) -> dict:
    """Simulation bodies (exact labels): the drive pinion shaft turns with the sun gear; the case (the
    crown gear and the APTRAC's hubs and cage) about the axle, the followers with it (through their
    slots: the cam element), and each face cam with its drive shaft."""
    n_f, n_b = spec["differential"]["cams"]["followers"], spec["hypoid"]["gear"]["bolts"]["count"]
    return {
        "pinion": ["front_diff_drive_pinion", "front_diff_pinion_lock_nut",
                   "front_diff_pinion_bearing_front_cone", "front_diff_pinion_bearing_rear_cone"],
        "case": ["front_diff_crown_gear", "front_diff_hub_left", "front_diff_cage", "front_diff_hub_right",
                 "front_diff_belleville_spring", "front_diff_shim", "front_diff_centre_spacer",
                 "front_diff_side_bearing_left_cone", "front_diff_side_bearing_right_cone"]
                + [f"front_diff_thrust_{k}_{side}" for k in ("bearing", "washer") for side in SIDES]
                + [f"front_diff_cam_bearing_{side}_{k}" for side in SIDES for k in ("cup", "needles")]
                + [f"front_diff_crown_gear_bolt_{i}" for i in range(1, n_b + 1)],
        "followers": [f"front_diff_cam_follower_{i}" for i in range(1, n_f + 1)],
        "left": ["front_diff_face_cam_left"],
        "right": ["front_diff_face_cam_right"],
    }


STATIC = [f"front_diff_pinion_bearing_{b}_{part}" for b in ("front", "rear") for part in ("cup", "rollers")] + \
         [f"front_diff_side_bearing_{side}_{part}" for side in SIDES for part in ("cup", "rollers")]


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _to_front(shape: Solid, axle_z: float) -> Solid:
    """hypoid.py's frame (the axle along X at z = 0, the pinion ahead of it) -> the DCCD's: mirrored
    front to back about the axle, so the pinion is behind it and points forward."""
    return Pos(0, 0, axle_z) * shape.mirror(Plane.XY)


def _join_z() -> float:
    """Where the DCCD spec's piece of the shaft (front_drive_pinion_shaft) begins, at its front."""
    from dccd.dccd_0405.layout import Px
    from dccd.dccd_0405.layout import load as load_dccd
    dccd = load_dccd()
    return Px(dccd).z(min(r[0] for r in dccd["rings"]["front_drive_pinion_shaft"]["rings"]))


def _rz(points):
    """A solid of revolution about Z from (r, z) points."""
    return revolve(make_face(Polyline(*[(r, 0, z) for r, z in points], close=True)), Axis.Z, 360)


def cam_geometry(spec: dict) -> dict:
    return aptrac.geometry(spec["differential"]["cams"])


def _differential(spec):
    """The APTRAC differential in its own frame: the axle along +Z, z along it from the pinion's axis
    (+ to the car's right). MT-00928's parts (1) to (12), traced off it (differential.*.outline_pt),
    the centre spacer and the cams' needle bearings it also draws, the side bearings and the crown
    gear's bolts."""
    D, gb = spec["differential"], spec["hypoid"]["gear"]["bolts"]
    a, hd = D["cams"], D["follower_head"]
    G = aptrac.geometry(a)
    zg = a["groove_x_mm"]
    S, dr = D["scale_mm_per_pt"], D["drawing"]
    back = spec["hypoid"]["gear"]["back_z_mm"]
    X = lambda x_pt: back + (x_pt - dr["flange_x_pt"]) * S              # the drawing's x -> z here
    traced = lambda pts: [(r * S, X(x)) for x, r in pts]                  # [x, r] pt -> (r, z) mm
    out = []

    # (12), (1) the hubs, screwed into the cage's ends, with the holes through their faces
    for side in SIDES:
        h = D[f"hub_{side}"]
        hub, o = _rz(traced(h["outline_pt"])), h["holes"]
        for k in range(o["count"]):
            hub -= Rot(0, 0, aptrac.follower_angle(G, 0) * 180 / pi + 360 * k / o["count"]) * Pos(o["r_pt"] * S, 0, X(o["x_pt"][0])) \
                * Cylinder(o["d_pt"] * S / 2, (o["x_pt"][1] - o["x_pt"][0]) * S, align=MIN)
        out.append((hub, f"front_diff_hub_{side}"))

    # (5) the cage: the crown gear's flange with its bolt holes, and lugs between the followers' slots
    c = D["cage"]
    cage = _rz(traced(c["outline_pt"]))
    r_floor = min(r for r, z in traced(c["outline_pt"]))                 # the slots' floor
    lz0, lz1 = (X(x) for x in c["lugs"]["x_pt"])
    lugs = annulus(lz0, lz1, c["lugs"]["r_pt"] * S, r_floor + 0.2)
    for i in range(G["n"]):
        lugs -= aptrac.slot_cutter(G, i, hd, lz0 - 1, lz1 + 1, r_floor + 1)
    cage += lugs
    rb_ = gb["circle_d_mm"] / 2
    # the crown gear's bolt circle as hypoid.py drills it, carried through the mirror and onto the axle:
    # gear-local (r cos a, r sin a) lands at this frame's (-r cos a, r sin a)
    holes = [(-rb_ * cos(radians(360 / gb["count"] * (i + 0.5))), rb_ * sin(radians(360 / gb["count"] * (i + 0.5))))
             for i in range(gb["count"])]
    f0, f1 = min(z for r, z in traced(c["outline_pt"]) if r > rb_), back    # the flange's faces
    for x, y in holes:
        cage -= Pos(x, y, f0 - 1) * Cylinder(gb["d_mm"] / 2 + 0.25, f1 - f0 + 2, align=MIN)
    out.append((cage, "front_diff_cage"))
    bb = D["crown_gear_bolts"]
    for i, (x, y) in enumerate(holes, 1):
        bolt = Pos(x, y, f0 - 0.03) * Cylinder(gb["d_mm"] / 2 - 0.1, f1 - f0 + 0.03 + bb["into_gear_mm"], align=MIN)
        bolt += Pos(x, y, f0 - 0.02 - bb["washer_mm"]) * Cylinder(bb["washer_d_mm"] / 2, bb["washer_mm"], align=MIN)
        bolt += Pos(x, y, f0 - 0.02 - bb["washer_mm"] - bb["head_h_mm"]) * extrude(RegularPolygon(bb["head_af_mm"] / sqrt(3), 6), bb["head_h_mm"] + 0.01)
        out.append((bolt, f"front_diff_crown_gear_bolt_{i}"))

    # (7), (4) the face cams: the traced body (hub, back) closed by the teeth's floor and the traced inner
    # face below them; the toothed band lofted on
    for side, sgn in SIDES.items():
        cs = a[side]
        z_face = zg + aptrac.valley_z(G, sgn, G["r_out"]) + sgn * 0.5     # the teeth's floor, just inside the body
        # the floor under the teeth runs just below their valleys (a cone, as they are) to the groove's
        # floor at r_in, where the teeth end (MT-00928's U); below it the drawn face runs on inward
        r_fl = G["r_in"] - 0.5
        pts = traced(cs["outline_pt"]) + [(G["r_out"], z_face), (r_fl, zg + aptrac.valley_z(G, sgn, r_fl) + sgn * 0.3)] \
            + traced(cs["inner_pt"])
        body = _rz(pts)
        teeth = aptrac.cam_teeth(G, sgn, aptrac.valley_z(G, sgn, G["r_out"]) + sgn * 1.0, G["r_in"], G["r_out"])
        cam = body.fuse(*[Pos(0, 0, zg) * t for t in teeth]).clean()
        out.append((cam, f"front_diff_face_cam_{side}"))

    # (6) the followers, at rest
    for i in range(G["n"]):
        out.append((Pos(0, 0, zg) * aptrac.follower(G, i, hd), f"front_diff_cam_follower_{i + 1}"))

    # the centre spacer between the cams, and a needle bearing round each cam's hub
    sp = D["centre_spacer"]
    out.append((annulus(X(sp["x_pt"][0]), X(sp["x_pt"][1]), 0, sp["r_pt"] * S), "front_diff_centre_spacer"))
    for side in SIDES:
        cb = D["cam_bearings"][side]
        (x0, x1), (r0, r1) = cb["x_pt"], cb["r_pt"]
        got = bearings.drawn_cup(2 * r0 * S, 2 * r1 * S, (x1 - x0) * S)
        out += [(Pos(0, 0, X(x0)) * part, f"front_diff_cam_bearing_{side}_{k}") for k, part in got.items()]

    # Behind each cam: needle thrust bearing and thrust washer; on the left the Belleville spring and the
    # shim against the left hub's floor; on the right, the right hub's floor
    t = D["thrust"]
    ri, ro = t["id_mm"] / 2, t["od_mm"] / 2
    tl, tr = t["left"], t["right"]
    zl = traced(a["left"]["outline_pt"])[-3][1]                            # the left cam's back (its outer part)
    zn = zl - 0.05 - tl["bearing_mm"]
    out.append((Pos(0, 0, zn) * bearings.needle_thrust(t["id_mm"], t["od_mm"], tl["bearing_mm"])["needles"], "front_diff_thrust_bearing_left"))
    zw = zn - 0.05
    out.append((annulus(zw - tl["washer_mm"], zw, ri, ro), "front_diff_thrust_washer_left"))
    zs = X(tl["floor_x_pt"]) + 0.05
    out.append((annulus(zs, zs + tl["shim_mm"], ri, ro), "front_diff_shim"))
    b0, b1, tb = zs + tl["shim_mm"] + 0.05, zw - tl["washer_mm"] - 0.05, t["belleville"]["thickness_mm"]
    out.append((_rz([(ri, b1 - tb), (ri, b1), (ro, b0 + tb), (ro, b0)]), "front_diff_belleville_spring"))
    zr = traced(a["right"]["outline_pt"])[-2][1] + 0.05                   # the right cam's back
    out.append((Pos(0, 0, zr) * bearings.needle_thrust(t["id_mm"], t["od_mm"], tr["bearing_mm"])["needles"], "front_diff_thrust_bearing_right"))
    zw = zr + tr["bearing_mm"] + 0.05
    out.append((annulus(zw, zw + tr["washer_mm"], ri, ro), "front_diff_thrust_washer_right"))

    # The side bearings, cones' backs against the hubs' shoulders (inward).
    for side, sgn in SIDES.items():
        b = D["side_bearings"][side]
        got = bearings.taper(b["bore_mm"] + 0.1, b["od_mm"], b["width_mm"], b["contact_deg"])
        if sgn < 0:
            got = bearings.flipped(got, b["width_mm"])
        z0 = b["x_mm"] - 0.02 if sgn < 0 else b["x_mm"] + 0.02
        out += [(Pos(0, 0, z0) * part, f"front_diff_side_bearing_{side}_{k}") for k, part in got.items()]
    return out


def _bore_chamfer(spec):
    """A ring that cuts the crown gear's bore edge at its back, 0.1 mm clear of the cage's fillet."""
    D = spec["differential"]
    S, dr, back = D["scale_mm_per_pt"], D["drawing"], spec["hypoid"]["gear"]["back_z_mm"]
    pts = D["cage"]["outline_pt"]
    i = next(k for k, (x, r) in enumerate(pts) if x == dr["flange_x_pt"] and k + 1 < len(pts) and pts[k + 1][0] > x)
    (x1, r1), (x2, r2) = pts[i], pts[i + 1]                             # the fillet: flange face to pilot
    z1, z2 = back + (x1 - dr["flange_x_pt"]) * S, back + (x2 - dr["flange_x_pt"]) * S
    r1, r2 = r1 * S, r2 * S
    slope = (z2 - z1) / (r1 - r2)                                       # mm along per mm in
    return _rz([(r2 - 0.3, z1 - 1), (r1 + 0.3, z1 - 1), (r1 + 0.3, z1 + 0.1),
                (r2 - 0.3, z1 + 0.1 + (r1 - r2 + 0.6) * slope)])


def place_differential(spec: dict, shape):
    """The differential's frame -> the DCCD's: its +Z along the car's right (+X), on the front axle."""
    P = spec["placement"]
    return Pos(0, P["axle_y_mm"], P["axle_z_mm"]) * Rot(0, 90, 0) * shape


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    P, h, d = spec["placement"], spec["hypoid"], spec["drive_pinion_shaft"]
    az = P["axle_z_mm"]
    if abs(h["pinion_offset_mm"] - P["axle_y_mm"]) > 1e-6:
        raise ValueError("front diff spec: hypoid.pinion_offset_mm must be placement.axle_y_mm (the axle below the pinion)")
    # The pair in hypoid.py's frame, then mirrored into place.
    head = hypoid.pinion_head(h, -h["head_from_center_mm"], -h["pinion_blank"]["small_end_from_center_mm"])
    crown = Pos(0, h["pinion_offset_mm"], 0) * Rot(0, 90, 0) * hypoid.crown_gear(h)
    head, crown = _to_front(head, az), _to_front(crown, az)
    z_big = az + h["head_from_center_mm"]                      # the head's big end (its back face)
    # The shaft, front to back: seat (bearings and nut), stem inside the driven shaft, the step down to
    # the DCCD spec's piece; its blind centre bore from the back, ending in a drill point.
    b = d["bearings"]
    z_nut = b["z_mm"][1] + b["width_mm"]
    nut = d["lock_nut"]
    z_stem = z_nut + nut["length_mm"]
    r_seat = d["seat_d_mm"] / 2
    shaft = annulus(z_big - 0.05, z_stem, 0, r_seat)
    shaft += annulus(z_stem - 0.01, d["step_z_mm"], 0, d["stem_d_mm"] / 2)
    z_join = _join_z()
    shaft += annulus(d["step_z_mm"] - 0.01, z_join, 0, d["rear_d_mm"] / 2)
    rb = d["bore"]["d_mm"] / 2
    tip = rb * tan(radians(31))                                 # a 118 degree drill point
    shaft -= annulus(d["bore"]["to_z_mm"], z_join + 1, 0, rb)
    shaft -= Pos(0, 0, d["bore"]["to_z_mm"] - tip) * Cone(0, rb, tip + 0.01, align=MIN)
    pinion = head + shaft
    out = [(pinion, "front_diff_drive_pinion")]
    # Its bearings, back to back: the front one's cone back against the head, the rear one's toward the nut.
    for z0, name, flip in ((b["z_mm"][0], "front", False), (b["z_mm"][1], "rear", True)):
        got = bearings.taper(d["seat_d_mm"] + 0.1, b["od_mm"], b["width_mm"], b["contact_deg"])
        if flip:
            got = bearings.flipped(got, b["width_mm"])
        out += [(Pos(0, 0, z0) * part, f"front_diff_pinion_bearing_{name}_{k}") for k, part in got.items()]
    ring = annulus(z_nut + 0.02, z_stem, r_seat + 0.05, nut["od_mm"] / 2)
    for k in range(nut["slots"]):
        ring -= Rot(0, 0, 360 * k / nut["slots"]) * Pos(nut["od_mm"] / 2, 0, (z_nut + z_stem) / 2) * Box(6, 6, nut["length_mm"] + 2)
    out += [(ring, "front_diff_pinion_lock_nut"), (crown, "front_diff_crown_gear")]
    diff = _differential(spec)
    out += [(place_differential(spec, shape), label) for shape, label in diff]
    # the crown gear's bore is chamfered at its back to clear the fillet where the cage's flange meets
    # its pilot (MT-00928 draws the fillet; the gear, built by hypoid.py, has a plain bore)
    out = [(shape - place_differential(spec, _bore_chamfer(spec)), label) if label == "front_diff_crown_gear" else (shape, label)
           for shape, label in out]
    built = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        built.append(shape)
    return built


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The front differential as a drivetrain-component/1 document (SI units): the drive pinion shaft
    on the DCCD's axis; on the front axle's (X) the case (crown gear, hubs, cage), the followers and
    the two face cams. The hypoid is a ratio; the followers roll between the cams (the cage is their
    mean); their friction on the cams' slopes biases torque to the slower side."""
    sim = spec["simulation"]
    rho = sim["density_kg_m3"] * 1e-9
    P, h = spec["placement"], spec["hypoid"]
    by = {p.label: p for p in built}
    bodies = []
    for bid, labels in body_parts(spec).items():
        ps = [by[lab] for lab in labels]
        k = 2 if bid == "pinion" else 0
        body = {"id": bid, "inertia": sum(p.matrix_of_inertia[k][k] for p in ps) * rho * 1e-6,
                "mass": sum(p.volume for p in ps) * rho}
        if bid != "pinion":
            body["axis"] = [1, 0, 0]
            body["origin"] = [0, P["axle_y_mm"] / 1000, P["axle_z_mm"] / 1000]
        body["parts"] = labels
        bodies.append(body)
    bodies.append({"id": "ground", "fixed": True, "parts": list(STATIC)})
    # hypoid.py's pair: the crown gear turning +phi about +X turns the pinion -ratio*phi about +Z; the
    # mirror front to back flips the sign (a turn about X is reversed by it, one about Z is not).
    ratio = h["crown_teeth"] / h["pinion_teeth"]
    if h["ring_side"] != "left":
        raise ValueError("front diff spec: the model builds the crown gear on the pinion's left (ring_side: left)")
    # The cams' friction. A follower pressed by the cage onto a slope at lift angle beta (tan beta = the
    # rise over the run at radius r) passes torque T_side = N r sin(beta) and, sliding along it as the
    # cams turn apart by psi, loses mu N r psi / cos(beta): over both sides, the torques differ by
    # 2 mu T / sin(2 beta), T the case's torque. As a clutch per side clamped by a cam (the rear
    # differential's form, capacity mu r_eff F with F = T / lead, the two differing by twice that):
    # lead = r_eff sin(2 beta). The Belleville spring's preload is the initial torque.
    G = cam_geometry(spec)
    r_in, r_out = G["r_in"] / 1000, G["r_out"] / 1000
    r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2)
    beta = atan(G["s"] / (r_eff * 1000))                           # rise H over one pitch, at r_eff
    lead = r_eff * sin(2 * beta)
    mu = sim["mu"]
    preload = sim["initial_torque_nm"] / (mu * r_eff)
    th = sim["thermal"]
    mass = {side: (by[f"front_diff_face_cam_{side}"].volume + sum(by[lab].volume for lab in body_parts(spec)["followers"]) / 2) * rho
            for side in SIDES}
    clutch = lambda side: {
        "id": f"aptrac_{side}", "type": "friction_clutch", "between": [side, "case"], "mu": mu, "faces": 1,
        "r_in": r_in, "r_out": r_out, "r_eff": r_eff,
        "normal_force": {"source": "cam", "element": "cam", "preload": preload},
        "thermal": {"mass": mass[side], "specific_heat": th["specific_heat"], "h": th["h"], "ambient": th["ambient"]}}
    bias = 2 * mu / sin(2 * beta)
    return {
        "format": "drivetrain-component/1",
        "id": sim["component"],
        "name": "Front differential: drive pinion shaft, hypoid 3.900, APTRAC (2004-2005 STi 6MT)",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the pinion turns about its axis; the case, followers and face cams about "
                          "the front axle (their `axis` through `origin`)"},
        "integration": dccd_component["integration"],
        "coordinates": ["pinion", "followers", "left"],
        "bodies": bodies,
        "relations": [
            {"type": "ratio", "a": "pinion", "b": "case", "ratio": ratio},
            {"type": "rolling", "a": "followers", "races": ["left", "right"]},
        ],
        "ports": [
            {"id": "in", "type": "rotational", "body": "pinion", "role": "the drive pinion shaft, splined into the sun gear",
             "via": {"kind": "spline", "part": "front_diff_drive_pinion", "outside": "DCCD sun gear"}},
            {"id": "left", "type": "rotational", "body": "left", "role": "left face cam, to the left front drive shaft",
             "via": {"kind": "spline", "part": "front_diff_face_cam_left", "outside": "left front drive shaft"}},
            {"id": "right", "type": "rotational", "body": "right", "role": "right face cam, to the right front drive shaft",
             "via": {"kind": "spline", "part": "front_diff_face_cam_right", "outside": "right front drive shaft"}},
        ],
        "elements": [
            {"id": "cam", "type": "ball_cam", "between": ["followers", "case"], "radius": r_eff, "ramp_angle": beta,
             "lead": lead, "clearance": 0, "stiffness": sim["cam_stiffness_n_per_mm"] * 1000},
            clutch("left"), clutch("right"),
        ],
        "provenance": {"spec": "specs/front_diff_2004_2005.yaml",
                       "documented": "hypoid 3.900 (the spec table); the drive pinion shaft and the front differential's layout "
                                     "(service manual 6MT-3, MT-00981); APTRAC: cam followers between two face cams, sliding in "
                                     "the cage's slots and turning with it; a needle bearing and thrust washer behind each cam; a "
                                     "Belleville spring for the initial friction (6MT-36 to 6MT-41)",
                       "estimate": f"39/10, the tooth form; the cams' lift {G['H']} mm, mu {mu}, initial torque "
                                   f"{sim['initial_torque_nm']} N.m; inertia from the CAD parts (steel)",
                       "relations": f"hypoid {h['crown_teeth']}/{h['pinion_teeth']}, positive: the pair mirrored from the "
                                    "rear's form, crown gear on the pinion's left, the pinion behind the axle; the followers "
                                    "roll between the face cams (each sits mid-slope on both, so turning the cams apart keeps "
                                    "its length: the cage turns at their mean)",
                       "cam": "the followers' slots as a stiff cam between the case and the followers; lead = r_eff sin(2 beta) "
                              "makes each side's clutch the friction on the cams' slopes (beta the lift angle at r_eff)",
                       "lift_angle_deg": round(beta * 180 / pi, 2),
                       "torque_bias_ratio": round((1 + bias) / (1 - bias), 2) if bias < 1 else None,
                       "axle_mm": [0, P["axle_y_mm"], round(P["axle_z_mm"], 2)]},
    }


def write_component(built: list[Solid] | None = None) -> Path:
    spec = load()
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    doc = component(spec, dccd_component, built or parts(spec))
    COMPONENT.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
    return COMPONENT


if __name__ == "__main__":
    for p in parts():
        bb = p.bounding_box()
        print(p.label, len(p.solids()), p.is_valid, round(p.volume), [round(v, 1) for v in (bb.min.Z, bb.max.Z)])
