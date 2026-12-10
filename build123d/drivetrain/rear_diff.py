"""Rear differential (2004-2005 STi): the internals' CAD parts and the simulation component.

specs/rear_diff_2004_2005.yaml holds it. A T-type differential with a hypoid 3.900 (39/10) and a
mechanical LSD (service manual 2004 DI-2 to DI-14). The drive pinion runs on the propeller shaft's
axis, its companion flange against the shaft's flange yoke (drivetrain/propshaft.py); the crown gear,
the differential case with its LSD and the side gears turn on the axle axis (X), above and 405.5 mm
behind (the section view DI-00330), the case centred 20 mm to the car's left of the pinion. The carrier housing round them: drivetrain/rear_diff_housing.py.

The axle-axis parts are built along local +Z (the axle) round the origin, then turned onto X and
placed (AXLE); the pinion's parts are built along Z at their real positions and moved onto its axis.
"""
import json
from math import asin, cos, radians, sin, tan
from pathlib import Path

import yaml
from build123d import (Axis, Box, Cone, Cylinder, Polyline, Pos, RectangleRounded, RegularPolygon, Rot, Solid,
                       extrude, make_face, revolve)
from build123d import Align

MIN = (Align.CENTER, Align.CENTER, Align.MIN)

from dccd.dccd_0405.details import annulus
from drivetrain import bearings, bevel, hypoid, propshaft

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "rear_diff_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "rear_diff.json"

COLOURS = {                                  # sRGB; the longest key a label starts with
    "rear_diff_companion_flange": (0.70, 0.72, 0.75),
    "rear_diff_pinion_nut": (0.55, 0.56, 0.58),
    "rear_diff_drive_pinion": (0.85, 0.60, 0.25),
    "rear_diff_collar": (0.62, 0.64, 0.68),
    "rear_diff_preload_": (0.62, 0.64, 0.68),
    "rear_diff_pinion_height_shim": (0.80, 0.78, 0.45),
    "rear_diff_pilot_bearing": (0.16, 0.16, 0.17),
    "rear_diff_front_bearing": (0.16, 0.16, 0.17),
    "rear_diff_rear_bearing": (0.16, 0.16, 0.17),
    "rear_diff_side_bearing_": (0.16, 0.16, 0.17),
    "rear_diff_crown_gear": (0.85, 0.60, 0.25),
    "rear_diff_case": (0.45, 0.47, 0.50),
    "rear_diff_case_screw_": (0.30, 0.31, 0.33),
    "rear_diff_flange_bolt_": (0.30, 0.31, 0.33),
    "rear_diff_pilot_bearing_rollers": (0.55, 0.56, 0.58),
    "rear_diff_front_bearing_rollers": (0.55, 0.56, 0.58),
    "rear_diff_rear_bearing_rollers": (0.55, 0.56, 0.58),
    "rear_diff_side_bearing_left_rollers": (0.55, 0.56, 0.58),
    "rear_diff_side_bearing_right_rollers": (0.55, 0.56, 0.58),
    "rear_diff_crown_gear_bolt_": (0.30, 0.31, 0.33),
    "rear_diff_pressure_ring_": (0.70, 0.72, 0.75),
    "rear_diff_pinion_shaft": (0.62, 0.64, 0.68),
    "rear_diff_pinion_mate_": (0.90, 0.75, 0.35),
    "rear_diff_side_gear_": (0.90, 0.75, 0.35),
    "rear_diff_thrust_washer_": (0.80, 0.78, 0.45),
    "rear_diff_friction_plate_": (0.75, 0.55, 0.40),
    "rear_diff_spring_plate_": (0.55, 0.62, 0.75),
    "rear_diff_friction_disk_": (0.40, 0.42, 0.45),
    "rear_diff_spring_disk_": (0.35, 0.45, 0.60),
}
_SIZES = "sizes estimated (the manual gives the parts and their order, not their dimensions)"
EVIDENCE = {                                 # the longest key a label starts with
    "rear_diff_companion_flange": ("documented", "Companion flange (service manual 2004 DI-7); the STi's is larger than other models' for rigidity (DI-3); " + _SIZES),
    "rear_diff_pinion_nut": ("documented", "Self-locking nut, 181 N.m (service manual 2004 DI-7 T5, DI-30); hex, M22 and 32 mm across flats estimated"),
    "rear_diff_flange_bolt_": ("documented", "Bolt and nut joining the companion flange to the propeller shaft's flange yoke, 38 N.m (service manual 2004 DS-5 T1, DS-15); four (photo 05: holes about 90 degrees apart), M8 and the bolt circle estimated"),
    "rear_diff_drive_pinion": ("documented", "Drive pinion: hypoid, 10 teeth (3.900 = 39/10, service manual 2004 DI-2), on three bearings (DI-3); head shape, hypoid offset 30.5 mm below the crown's centre (DI-00330); head shape and tooth form are estimates"),
    "rear_diff_collar": ("documented", "Collar between the pilot and front bearings (service manual 2004 DI-7 (8), DI-29); about 128 mm long, from the front roller bearing to the small taper bearing (DI-00330 draws about 133); " + _SIZES),
    "rear_diff_preload_spacer": ("documented", "Bearing preload adjusting spacer: STi 52.2-53.2 mm, the middle one drawn (service manual 2004 DI-4)"),
    "rear_diff_preload_washer": ("documented", "Bearing preload adjusting washer: 2.31-2.59 mm, the middle one drawn (service manual 2004 DI-5)"),
    "rear_diff_pinion_height_shim": ("documented", "Pinion height adjusting shim: 3.09-3.66 mm, 3.42 drawn (the manual's worked example, DI-31)"),
    "rear_diff_pilot_bearing": ("documented", "Pilot bearing, the pinion's front-most (service manual 2004 DI-7, DI-29): a cylindrical roller bearing (DI-00330 draws rollers; a video caption: not taper), outer ring, inner ring, rollers in their cage; " + _SIZES),
    "rear_diff_front_bearing": ("documented", "Front bearing, taper roller (service manual 2004 DI-7, DI-29; DI-00330), its cone's back toward the flange: cup, cone, rollers in their cage on one apex; contact angle and " + _SIZES),
    "rear_diff_rear_bearing": ("documented", "Rear bearing, taper roller, behind the pinion head (service manual 2004 DI-7, DI-29; DI-00330), its cone's back toward the head: cup, cone, rollers in their cage on one apex; contact angle and " + _SIZES),
    "rear_diff_side_bearing_": ("documented", "Side bearing, taper roller (DI-00330 plan view), standard width 20.00 mm (service manual 2004 DI-3, DI-5), its cone's back against the case: cup, cone, rollers in their cage; bore, OD and contact angle estimated"),
    "rear_diff_crown_gear": ("documented", "Crown (drive) gear: hypoid, 39 teeth, nominal diameter 180 mm (service manual 2004 DI-2, DI-3), on the pinion's left (estimate: standard rotation); face width, bore and tooth form are estimates"),
    "rear_diff_case_rh": ("figure", "Differential case RH (service manual 2004 DI-11 (2)): barrel with the bolting flange (the crown gear slides over the barrel onto it), a rounded window each side (DI-11 draws one; two estimated), four grooves inside for the lugs of the pressure rings and plates (DI-10), their outsides as ribs, the right end wall and hub; not to be taken apart (DI-14); " + _SIZES),
    "rear_diff_case_lh": ("figure", "Differential case LH (service manual 2004 DI-11 (19)): a flat flange cover with a spigot (the left end wall) and its hub; " + _SIZES),
    "rear_diff_crown_gear_bolt_": ("documented", "Crown gear bolt, 105 N.m (service manual 2004 DI-7 T4), from the left through both case halves into the crown gear (DI-00330: the heads left of the case); 8 on 138 mm (DI-00330); M10 estimated"),
    "rear_diff_case_screw_": ("figure", "Screw holding the case halves (service manual 2004 DI-11 draws one, a flat Phillips head from the barrel's side, under the crown gear); two and the size estimated"),
    "rear_diff_pressure_ring_": ("documented", "Pressure ring: four lugs in the case's grooves (service manual 2004 DI-10; the video t4BR9rpuVKA 11:41), a V-notch in its inner face for each arm of the cross: the two rings' notches make the diamond pocket of the cam (DI-12), faces at the simulation's cam angle; " + _SIZES),
    "rear_diff_pinion_shaft": ("documented", "Pinion shaft: a one-piece cross with four arms (DI-11); its chamfered ends are the cams in the pressure rings' V-grooves, P = F cot(theta) (service manual 2004 DI-10, DI-12); " + _SIZES),
    "rear_diff_pinion_mate_": ("figure", "Differential pinion (service manual 2004 DI-11 (9)): four, on the arms of the cross (DI-11 draws it); straight bevel teeth of exact form meshing with both side gears; 10 teeth and sizes are estimates; turns with the cross in the simulation (its own spin is not modelled)"),
    "rear_diff_side_gear_": ("documented", "Side gear: straight bevel teeth meshing with the four pinions, a rim with six grooves carrying the friction and spring disks (DI-10: 4 or 6 lugs), the rear drive shaft plugs into it (service manual 2004 DI-10, DI-22); 14 teeth and sizes estimated"),
    "rear_diff_thrust_washer_": ("documented", "Thrust washer between the side gear and the case (service manual 2004 DI-10); " + _SIZES),
    "rear_diff_friction_plate_": ("documented", "Friction plate, four lugs in the case's grooves (service manual 2004 DI-10); two a side (DI-11 draws two); OD about 1.06 x the disks' (video t4BR9rpuVKA 12:01); sizes estimated"),
    "rear_diff_spring_plate_": ("documented", "Spring plate, a Belleville spring for the initial torque, four lugs in the case's grooves (service manual 2004 DI-10); last in the pack (DI-11); dish and sizes estimated"),
    "rear_diff_friction_disk_": ("documented", "Friction disk, tabs inward into the side gear's rim (service manual 2004 DI-10: 4 or 6; six drawn); two a side (DI-11); bore and tab tips 0.64 and 0.53 x the OD (video t4BR9rpuVKA 12:01); the OD estimated"),
    "rear_diff_spring_disk_": ("documented", "Spring disk, a Belleville spring for the initial torque, tabs into the side gear's rim (service manual 2004 DI-10); before the spring plate (DI-11); dish and sizes estimated"),
}
# Simulation bodies (exact part labels; sides "left" and "right" are the car's).
BODIES = {
    "pinion": ["rear_diff_companion_flange", "rear_diff_pinion_nut", "rear_diff_drive_pinion", "rear_diff_collar",
               "rear_diff_preload_spacer", "rear_diff_preload_washer", "rear_diff_pinion_height_shim",
               "rear_diff_pilot_bearing_inner", "rear_diff_front_bearing_cone", "rear_diff_rear_bearing_cone"],
    "case": ["rear_diff_crown_gear", "rear_diff_case_rh", "rear_diff_case_lh", "rear_diff_pressure_ring_left", "rear_diff_pressure_ring_right",
             "rear_diff_thrust_washer_left", "rear_diff_thrust_washer_right",
             "rear_diff_side_bearing_left_cone", "rear_diff_side_bearing_right_cone"],
    "cross": ["rear_diff_pinion_shaft"] + [f"rear_diff_pinion_mate_{i}" for i in range(1, 5)],
    "left": ["rear_diff_side_gear_left"],
    "right": ["rear_diff_side_gear_right"],
}
# Held by the carrier: the bearings' outer rings, and their rollers (which orbit at about 0.4 of the
# shaft's speed: drawn here, not modelled as their own bodies).
STATIC = ["rear_diff_pilot_bearing_outer", "rear_diff_pilot_bearing_rollers"] + [
    f"rear_diff_{b}_{part}" for b in ("front_bearing", "rear_bearing", "side_bearing_left", "side_bearing_right")
    for part in ("cup", "rollers")]
SIDES = {"left": -1, "right": 1}             # the axle's local +Z is the car's right (+X)


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def pack_labels(spec: dict, side: str) -> list[tuple[str, str]]:
    """(label, kind) of each plate and disk on one side, from the pressure ring outward."""
    count, out = {}, []
    for kind in spec["lsd"]["pack"]:
        count[kind] = count.get(kind, 0) + 1
        out.append((f"rear_diff_{kind}_{side}_{count[kind]}", kind))
    return out


def layout(spec: dict, pspec: dict | None = None) -> dict:
    """Where it sits (mm, DCCD frame): the flange face, the pinion axis, the axle axis."""
    L = propshaft.layout(pspec or propshaft.load())
    ps = pspec or propshaft.load()
    zf = L["joints"][2] + ps["rear_flange_yoke"]["behind_rear_joint_mm"]       # the yoke's rear face
    p, h = spec["pinion"], spec["hypoid"]
    z = {"flange": zf}
    z["pilot"] = zf + p["flange"]["thickness_mm"] + p["flange"]["hub_length_mm"]
    z["collar"] = z["pilot"] + p["pilot_bearing"]["width_mm"]
    # Behind the collar, back from the axle (its place read off the photos): the collar fills the rest.
    z["center"] = zf + spec["placement"]["axle_from_flange_mm"]               # the axle axis
    z["head"] = z["center"] - h["head_from_center_mm"]
    z["shim"] = z["head"] - p["height_shim_mm"]
    z["rear"] = z["shim"] - p["rear_bearing"]["width_mm"]
    z["washer"] = z["rear"] - p["preload_washer_mm"]
    z["spacer"] = z["washer"] - p["preload_spacer_mm"]
    z["front"] = z["spacer"] - p["front_bearing"]["width_mm"]
    if z["front"] - z["collar"] < 5:
        raise ValueError(f"rear diff spec: no room for the collar ({z['front'] - z['collar']:.1f} mm)")
    z = dict(sorted(z.items(), key=lambda kv: kv[1]))                         # front to rear
    x, y = L["axis"]
    return {"z": z, "pinion_axis": (x, y), "axle": (y + h["pinion_offset_mm"], z["center"]),
            "case_x": x + spec["placement"].get("case_offset_x_mm", 0.0)}      # the case's centre along the axle


def _slots(n, r_mid, radial, width, z, depth, phase=0.0):
    """n radial slots (a toothed face or rim): boxes centred at radius r_mid, depth along Z round z."""
    cut = None
    for i in range(n):
        b = Rot(0, 0, phase + 360 * i / n) * Pos(r_mid, 0, z) * Box(radial, width, depth)
        cut = b if cut is None else cut + b
    return cut


def _pinion_parts(spec, L, pspec):
    p, h, z = spec["pinion"], spec["hypoid"], L["z"]
    f, nut = p["flange"], p["nut"]
    zf = z["flange"]
    r_spl, r_front, r_rear = p["spline_d_mm"] / 2, p["front_bearing"]["bore_mm"] / 2, p["rear_bearing"]["bore_mm"] / 2
    flange = annulus(zf, zf + f["thickness_mm"], r_spl + 0.05, f["od_mm"] / 2)
    flange += annulus(zf + f["thickness_mm"] - 0.01, z["pilot"], r_spl + 0.05, f["hub_od_mm"] / 2)
    flange -= annulus(zf - 1, zf + f["recess_depth_mm"], 0, f["recess_d_mm"] / 2)
    # The flange's bolts to the propeller shaft's flange yoke: heads behind the flange, nuts on the
    # yoke's front face (the yoke's holes: propshaft.py).
    fb, fy = pspec["flange_bolt"], pspec["rear_flange_yoke"]
    r_b, zb = fy["bolt_circle_d_mm"] / 2, zf + f["thickness_mm"]
    bolts = []
    for k in range(fy["bolts"]):
        a = radians(45 + 360 * k / fy["bolts"])
        at = (r_b * cos(a), r_b * sin(a))
        flange -= Pos(*at, zf - 1) * Cylinder(fb["d_mm"] / 2 + 0.25, f["thickness_mm"] + 2, align=MIN)
        z_nut = zf - fy["thickness_mm"] - 0.02
        bolt = Pos(*at, z_nut - fb["nut_h_mm"] - 1.5) * Cylinder(fb["d_mm"] / 2 - 0.1, zb + 1 - z_nut + fb["nut_h_mm"] + 1.5, align=MIN)
        bolt += Pos(*at, zb + 0.02) * extrude(RegularPolygon(fb["head_af_mm"] / 3 ** 0.5, 6), fb["head_h_mm"])
        bolt += Pos(*at, z_nut - fb["nut_h_mm"]) * extrude(RegularPolygon(fb["nut_af_mm"] / 3 ** 0.5, 6), fb["nut_h_mm"])
        bolts.append(bolt)
    nut_ = Pos(0, 0, zf + 1) * extrude(RegularPolygon(nut["af_mm"] / 3 ** 0.5, 6), nut["length_mm"])
    nut_ -= annulus(zf, zf + 2 + nut["length_mm"], 0, nut["thread_d_mm"] / 2 + 0.05)
    # The pinion: thread, spline (flange and pilot bearing), front bearing seat, rear seat, head.
    zh0 = z["head"]
    pin = annulus(zf + 1.5, zf + f["recess_depth_mm"] + 0.01, 0, nut["thread_d_mm"] / 2)
    pin += annulus(zf + f["recess_depth_mm"], z["front"] + 0.01, 0, r_spl)
    pin += annulus(z["front"], z["rear"] + 0.01, 0, r_front)
    pin += annulus(z["rear"], zh0 + 0.01, 0, r_rear)
    pin += Pos(0, 0, z["center"]) * hypoid.pinion_head(h, zh0 - z["center"], -h["pinion_blank"]["small_end_from_center_mm"])
    collar = annulus(z["collar"], z["front"], r_spl + 0.05, p["collar"]["od_mm"] / 2)
    spacer = annulus(z["spacer"], z["washer"], r_front + 0.05, p["spacer_od_mm"] / 2)
    washer = annulus(z["washer"], z["rear"], r_front + 0.05, p["spacer_od_mm"] / 2)
    shim = annulus(z["shim"], z["head"], r_rear + 0.05, p["height_shim_od_mm"] / 2)
    out = [(flange, "rear_diff_companion_flange"), (nut_, "rear_diff_pinion_nut"), (pin, "rear_diff_drive_pinion"),
           (collar, "rear_diff_collar"), (spacer, "rear_diff_preload_spacer"), (washer, "rear_diff_preload_washer"),
           (shim, "rear_diff_pinion_height_shim")]
    out += [(bt, f"rear_diff_flange_bolt_{i}") for i, bt in enumerate(bolts, start=1)]
    # Bearings (bearings.py): the pilot a cylindrical roller bearing; the front and rear taper bearings
    # back to back, their cones' backs (the rollers' large ends) outward: toward the flange and the head.
    out += _bearing_parts(p["pilot_bearing"], z["pilot"], False, "rear_diff_pilot_bearing")
    out += _bearing_parts(p["front_bearing"], z["front"], False, "rear_diff_front_bearing")
    out += _bearing_parts(p["rear_bearing"], z["rear"], True, "rear_diff_rear_bearing")
    return out


def _bearing_parts(b, z0, flip, label):
    """A bearing's parts (bearings.py) placed along local Z from z0; `flip` turns it over (a taper
    bearing's back face, the rollers' large ends, then toward +Z)."""
    w = b["width_mm"]
    if b["type"] == "taper":
        got = bearings.taper(b["bore_mm"] + 0.1, b["od_mm"], w, b["contact_deg"])
    else:
        got = bearings.cylindrical(b["bore_mm"] + 0.1, b["od_mm"], w)
    if flip:
        got = bearings.flipped(got, w)
    return [(Pos(0, 0, z0) * part, f"{label}_{name}") for name, part in got.items()]


# The cross's arms, outward, as rotations of a bevel pinion's local +Z, in the axle's frame (+Z along the
# axle to the car's right, +Y up, +X the car's front): up, down, front, rear.
ARMS = [Rot(-90, 0, 0), Rot(90, 0, 0), Rot(0, 90, 0), Rot(0, -90, 0)]


def _rev(points):
    """A solid of revolution about local Z from (r, z) points."""
    return revolve(make_face(Polyline(*[(r, 0, z) for r, z in points], close=True)), Axis.Z, 360)


def _diamond(lsd, cam_deg, r0, r1, grow=0.0):
    """The cam's diamond along the up arm (local +Y) from r0 to r1: its faces at cam_deg to the
    direction of rotation (local X there), its diagonals along X and the axle (Z); grown outward by
    `grow` (the pressure rings' notches)."""
    h, t = lsd["cam"]["half_diagonal_mm"], tan(radians(cam_deg))
    a, b = (h / t, h) if t >= 1 else (h, h * t)                # across, along the axle
    d = a * b / (a * a + b * b) ** 0.5                         # the faces' distance from the arm's axis
    a, b = a * (d + grow) / d, b * (d + grow) / d
    face = make_face(Polyline((a, r0, 0), (0, r0, b), (-a, r0, 0), (0, r0, -b), close=True))
    return extrude(face, r1 - r0, dir=(0, 1, 0))


def _four(shape):
    """The shape on each arm of the cross (the up arm's turned about the axle)."""
    return [Rot(0, 0, 90 * k) * shape for k in range(4)]


def _cross(lsd, cam_deg):
    """The pinion shaft: a one-piece cross (DI-11), four arms in the plane across the axle and a hub;
    each arm's end chamfered to the cam's diamond (DI-12), its corners rounded by the arm."""
    r, length, hub = lsd["pinion_shaft_d_mm"] / 2, lsd["pinion_shaft_length_mm"], lsd["cross_hub"]
    r_end = lsd["cam"]["arm_end_from_center_mm"]
    cross = Rot(90, 0, 0) * Cylinder(r, 2 * r_end) + Rot(0, 90, 0) * Cylinder(r, 2 * r_end)
    cross += Cylinder(hub["d_mm"] / 2, hub["width_mm"])
    # the end overlaps the arm by 1 mm; its corners rounded just inside the arm (not on its surface)
    end = _diamond(lsd, cam_deg, r_end - 1, length / 2) & (Pos(0, (r_end + length / 2) / 2, 0) * Rot(90, 0, 0) * Cylinder(r - 0.05, length / 2 - r_end + 2))
    for e in _four(end):
        cross += e
    return cross


def _lugs(lsd, r_in, z0, z1):
    """The four lugs (DI-10) of a pressure ring or plate, from r_in out to the tips, between the
    cross's arms."""
    lg = lsd["lugs"]
    out = None
    for k in range(lg["count"]):
        lug = Rot(0, 0, 45 + 360 * k / lg["count"]) * Pos((r_in + lg["tip_r_mm"]) / 2, 0, (z0 + z1) / 2) * Box(lg["tip_r_mm"] - r_in, lg["width_mm"], z1 - z0)
        out = lug if out is None else out + lug
    return out


def _piece_extent(lsd, kind):
    """(thickness, axial extent) of a pack piece: the spring plates and disks are dished."""
    if kind.startswith("spring"):
        sp = lsd["spring"]
        return sp["thickness_mm"], sp["thickness_mm"] + sp["dish_mm"]
    t = (lsd["plate"] if kind.endswith("plate") else lsd["disk"])["thickness_mm"]
    return t, t


def _pack_piece(lsd, kind, x):
    """One plate or disk of a pack, from x outward along local +Z: plates (on the case) with the four
    outer lugs, disks (on the side gear) with tabs inward into the side gear's rim; spring plates and
    disks dished as Belleville springs, the outer edge further out."""
    plate = kind.endswith("plate")
    d = lsd["plate"] if plate else lsd["disk"]
    t, ext = _piece_extent(lsd, kind)
    dish = ext - t
    ri, ro = d["id_mm"] / 2, d["od_mm"] / 2
    piece = _rev([(ri, x), (ro, x + dish), (ro, x + dish + t), (ri, x + t)])
    if plate:
        piece += _lugs(lsd, ro - 0.5, x + dish, x + dish + t)
    else:
        tb = d["tabs"]
        r_tip = tb["tip_d_mm"] / 2
        for k in range(tb["count"]):
            piece += Rot(0, 0, 360 * k / tb["count"]) * Pos((r_tip + ri + 0.5) / 2, 0, x + t / 2) * Box(ri + 0.5 - r_tip, tb["width_mm"], t)
    return piece


def pack_end(lsd) -> float:
    """Where the pack's last piece ends, from the case's centre."""
    pr = lsd["pressure_ring"]
    x = pr["from_center_mm"] + pr["thickness_mm"] + lsd["gap_mm"]
    for kind in lsd["pack"]:
        x += _piece_extent(lsd, kind)[1] + lsd["gap_mm"]
    return x - lsd["gap_mm"]


def slipping_faces(lsd) -> int:
    """Faces that slip in one pack: between a piece on the case (the pressure ring, plates, the case
    wall) and one on the side gear (disks)."""
    on = ["case"] + ["case" if k.endswith("plate") else "side" for k in lsd["pack"]] + ["case"]
    return sum(a != b for a, b in zip(on, on[1:]))


def _case_parts(spec, x_back):
    """The differential case's halves and fixings (DI-11), x_back the crown gear's back face (the RH
    flange's right face). RH: flange, barrel with windows, lug grooves (ribs outside), right end wall,
    hub; LH: flange cover, spigot (the left end wall), hub; the crown gear's bolts from the left
    through both flanges into the gear; flat screws from the barrel's side into the cover."""
    c, lsd, gb = spec["case"], spec["lsd"], spec["hypoid"]["gear"]["bolts"]
    ri, ro, w = c["drum_id_mm"] / 2, c["drum_od_mm"] / 2, c["inner_half_width_mm"]
    tw, sg = lsd["thrust_washer"], lsd["side_gear"]
    x_wash = sg["back_mm"] + 0.1 + tw["thickness_mm"] + 0.1                    # inner wall face at the washer
    r_step, r_bore, jr = sg["od_mm"] / 2 + 0.1, c["bore_d_mm"] / 2, c["journal_od_mm"] / 2
    x_left, x_right = x_back - 0.05 - c["flange"]["thickness_mm"], c["wall_to_mm"]
    x_cover = x_left - 0.02 - c["cover"]["thickness_mm"]
    r_fl = c["flange"]["od_mm"] / 2
    g, lg = c["lug_grooves"], lsd["lugs"]
    rh = annulus(x_left, x_back - 0.05, ri - 0.01, r_fl) + annulus(x_left, x_right, ri - 0.01, ro)
    rh += annulus(w, x_right + 0.01, r_step - 0.01, ri) + annulus(x_wash, x_right + 0.01, r_bore, r_step)
    rh += annulus(x_right - 0.01, c["journal_x_mm"][1], r_bore, jr)
    for k in range(lg["count"]):
        a = 45 + 360 * k / lg["count"]
        rib_r0, rib_r1 = ro - 0.5, ro + g["rib_height_mm"]
        rh += Rot(0, 0, a) * Pos((rib_r0 + rib_r1) / 2, 0, (x_back + x_right) / 2) * Box(rib_r1 - rib_r0, g["rib_width_mm"], x_right - x_back)
        rh -= Rot(0, 0, a) * Pos(ri - 1.5 + (g["depth_mm"] + 1.5) / 2, 0, (x_left - 1 + w) / 2) * Box(g["depth_mm"] + 1.5, g["width_mm"], w - x_left + 1)
    wn = c["windows"]
    for k in range(wn["count"]):
        cut = extrude(RectangleRounded(wn["axial_mm"], wn["across_mm"], wn["corner_r_mm"]), ro + 5 - (ri - 3))
        rh -= Rot(0, 0, 180 * k) * Pos(ri - 3, 0, 0) * Rot(0, 90, 0) * cut
    lh = annulus(x_cover, x_left - 0.02, r_bore, r_fl)
    lh += annulus(x_left - 0.03, -w, r_step - 0.01, ri - 0.1) + annulus(x_left - 0.03, -x_wash, r_bore, r_step)
    lh += annulus(c["journal_x_mm"][0], x_cover + 0.01, r_bore, jr)
    b, sc = c["bolts"], c["screws"]
    r_b = gb["circle_d_mm"] / 2
    bolts = []
    for k in range(gb["count"]):
        a = radians(360 / gb["count"] * (k + 0.5))
        at = (r_b * cos(a), r_b * sin(a))
        hole = Pos(*at, x_cover - 1) * Cylinder(gb["d_mm"] / 2 + 0.25, x_back - x_cover + 2, align=MIN)
        rh, lh = rh - hole, lh - hole
        bolt = Pos(*at, x_cover - 0.03) * Cylinder(gb["d_mm"] / 2 - 0.1, x_back - x_cover + b["into_gear_mm"], align=MIN)
        x_seat = x_cover - 0.02                                                     # the head's washer face, on the cover
        bolt += Pos(*at, x_seat - b["washer_mm"]) * Cylinder(b["washer_d_mm"] / 2, b["washer_mm"], align=MIN)
        bolt += Pos(*at, x_seat - b["washer_mm"] - b["head_h_mm"]) * extrude(RegularPolygon(b["head_af_mm"] / 3 ** 0.5, 6), b["head_h_mm"] + 0.01)
        bolts.append(bolt)
    screws = []
    for k in range(sc["count"]):
        a = radians(360 * k / sc["count"])
        at = (sc["r_mm"] * cos(a), sc["r_mm"] * sin(a))
        sink = (sc["head_d_mm"] - sc["d_mm"]) / 2                                    # a 90 degree flat head
        head = Pos(*at, x_back - 0.05 - sink) * Cone(sc["d_mm"] / 2, sc["head_d_mm"] / 2, sink, align=MIN)
        shank = Pos(*at, x_left - 0.02 - sc["into_cover_mm"]) * Cylinder(sc["d_mm"] / 2, x_back - x_left - sink + sc["into_cover_mm"] + 0.05, align=MIN)
        rh -= Pos(*at, x_back - 0.05 - sink - 0.01) * Cone(sc["d_mm"] / 2 + 0.2, sc["head_d_mm"] / 2 + 0.2, sink + 0.02, align=MIN)
        rh -= Pos(*at, x_left - 1) * Cylinder(sc["d_mm"] / 2 + 0.2, x_back - x_left + 1, align=MIN)
        lh -= Pos(*at, x_left - 0.02 - sc["into_cover_mm"] - 1) * Cylinder(sc["d_mm"] / 2 + 0.05, sc["into_cover_mm"] + 1.1, align=MIN)
        screws.append(head + shank)
    out = [(rh, "rear_diff_case_rh"), (lh, "rear_diff_case_lh")]
    out += [(bt, f"rear_diff_crown_gear_bolt_{i}") for i, bt in enumerate(bolts, start=1)]
    out += [(sw, f"rear_diff_case_screw_{i}") for i, sw in enumerate(screws, start=1)]
    return out


def bevel_geometry(lsd):
    """The differential's bevel pair (drivetrain/bevel.py): pinion and side gear cone geometry."""
    bv, n_p, n_s = lsd["bevel"], lsd["pinion_mate"]["teeth"], lsd["side_gear"]["teeth"]
    m, a, b, c = bv["module_mm"], bv["pressure_deg"], bv["face_width_mm"], bv["clearance_mm"]
    P = bevel.geometry(n_p, n_s, m, a, bv["pinion_addendum_mm"], bv["side_addendum_mm"] + c, b)
    S = bevel.geometry(n_s, n_p, m, a, bv["side_addendum_mm"], bv["pinion_addendum_mm"] + c, b)
    return P, S


def _bevel_gears(lsd, c):
    """A differential pinion (local +Z outward along its arm) and the right side gear (local +Z the
    axle toward the right), apex at the case's centre, phased to mesh: the side gear shows a tooth
    space to the up and down arms and a tooth to the level ones; every pinion has a tooth toward
    each side gear on the up and down arms and a space on the level ones, which the same pinion
    gives on all four (teeth at 18 degrees + k 36 from its local +X)."""
    P, S = bevel_geometry(lsd)
    bv, pm, sg = lsd["bevel"], lsd["pinion_mate"], lsd["side_gear"]
    bl, land = bv["backlash_mm"], bv["top_land_mm"]
    # Pinion: the bore, the toe face, the teeth, out along the root cone to its spherical back.
    rb, rs = pm["bore_mm"] / 2, pm["back_sphere_r_mm"]
    toe_z = lambda g, r: ((g["R"] - g["b"]) - r * sin(g["dp"])) / cos(g["dp"])
    a0, a1 = P["df"] - bevel.BEHIND, asin(rb / rs)                     # the back: an arc about the apex
    back_arc = [bevel.cone_point(P, rs, a0 + (a1 - a0) * i / 16) for i in range(17)]
    pin = bevel.gear(P, 180 / pm["teeth"], bl, land, [(rb, toe_z(P, rb))] + bevel.band(P) + back_arc)
    # Side gear: the bore, the toe face, the teeth, out along the root cone clear of the pinions'
    # backs, the hub's shoulder and the hub; the rim (past the tips' cone) fused on behind the heel.
    r_rim, z_rim, back = sg["od_mm"] / 2, sg["rim_from_center_mm"], sg["back_mm"]
    rbs, rh, hub_end = sg["bore_mm"] / 2, sg["hub_od_mm"] / 2, abs(c["journal_x_mm"][1]) - 3
    d = bevel.behind_heel(S, rs + 1)
    outline = [(rbs, toe_z(S, rbs))] + bevel.band(S) + [d, (d[0], back), (rh, back), (rh, hub_end), (rbs, hub_end)]
    rim = [d, (r_rim, z_rim), (r_rim, back), (d[0] - 3, back), (d[0] - 3, d[1] + 2)]
    gear = bevel.gear(S, 90 + 180 / sg["teeth"], bl, land, outline, [rim])
    rs_ = sg["rim_slots"]
    for k in range(rs_["count"]):
        gear -= Rot(0, 0, 360 * k / rs_["count"]) * Pos(r_rim, 0, (z_rim + back) / 2) * Box(2 * rs_["depth_mm"], rs_["width_mm"], back - z_rim + 2)
    gear = gear.solids()[0] if len(gear.solids()) == 1 else gear
    return pin, gear


def _axle_parts(spec, case_x=0.0):
    """The axle's parts in its own frame: local +Z along the axle (+Z = the car's right), the
    origin on the axle axis at the differential case's centre (`case_x` from the pinion's axis), the
    pinion shaft along local Y (up). The crown gear keeps its place against the pinion's head."""
    h, c, sb, lsd = spec["hypoid"], spec["case"], spec["side_bearings"], spec["lsd"]
    out = []
    # Crown gear on the left, its teeth toward the pinion (hypoid.py; its frame is along the axle
    # from the pinion's axis, so it moves by -case_x into the case's).
    out.append((Pos(0, 0, -case_x) * hypoid.crown_gear(h), "rear_diff_crown_gear"))
    x_back = h["gear"]["back_z_mm"] - case_x                                     # the gear's back, on the case's flange

    out += _case_parts(spec, x_back)
    # Side bearings: taper, their cones' backs inboard against the case (back to back).
    for (x0, x1), side in zip(sb["x_mm"], ("left", "right")):
        out += _bearing_parts(sb, x0, side == "left", f"rear_diff_side_bearing_{side}")

    # The cross and its four pinions; the pressure rings, lugged to the case, notched for the arms' ends.
    cam = spec["simulation"]["cam_angle_deg"]
    tw, sg = lsd["thrust_washer"], lsd["side_gear"]
    cross, (pin, side_gear) = _cross(lsd, cam), _bevel_gears(lsd, c)
    out.append((cross, "rear_diff_pinion_shaft"))
    for i, arm in enumerate(ARMS, start=1):
        out.append((arm * pin, f"rear_diff_pinion_mate_{i}"))
    pr = lsd["pressure_ring"]
    notch = _diamond(lsd, cam, pr["id_mm"] / 2 - 3, pr["od_mm"] / 2 + 3, lsd["cam"]["clearance_mm"])
    a, b = pr["from_center_mm"], pr["from_center_mm"] + pr["thickness_mm"]
    ring = annulus(a, b, pr["id_mm"] / 2, pr["od_mm"] / 2) + _lugs(lsd, pr["od_mm"] / 2 - 0.5, a, b)
    for n in _four(notch):
        ring -= n
    # Side gears: bevel teeth facing the centre, the rim the disks ride on, the hub through the case;
    # each side's thrust washer and pack (built along +Z for the right, turned over for the left).
    f1 = sg["back_mm"]
    for side, sgn in SIDES.items():
        flip = (lambda x: x) if sgn > 0 else (lambda x: Rot(180, 0, 0) * x)
        out.append((flip(ring), f"rear_diff_pressure_ring_{side}"))
        out.append((flip(side_gear), f"rear_diff_side_gear_{side}"))
        out.append((flip(annulus(f1 + 0.1, f1 + 0.1 + tw["thickness_mm"], tw["id_mm"] / 2, tw["od_mm"] / 2)), f"rear_diff_thrust_washer_{side}"))
        x = b + lsd["gap_mm"]
        for label, kind in pack_labels(spec, side):
            out.append((flip(_pack_piece(lsd, kind, x)), label))
            x += _piece_extent(lsd, kind)[1] + lsd["gap_mm"]
    return out


def body_parts(spec: dict) -> dict:
    """Simulation body -> its part labels (the case's fixings with it; the packs:
    plates with the case, disks with the side gears)."""
    b = {k: list(v) for k, v in BODIES.items()}
    b["case"] += [f"rear_diff_crown_gear_bolt_{i}" for i in range(1, spec["hypoid"]["gear"]["bolts"]["count"] + 1)]
    b["case"] += [f"rear_diff_case_screw_{i}" for i in range(1, spec["case"]["screws"]["count"] + 1)]
    b["pinion"] += [f"rear_diff_flange_bolt_{i}" for i in range(1, propshaft.load()["rear_flange_yoke"]["bolts"] + 1)]
    for side in SIDES:
        for label, kind in pack_labels(spec, side):
            b["case" if kind.endswith("plate") else side].append(label)
    return b


def parts(spec: dict | None = None, pspec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    L = layout(spec, pspec)
    x, y = L["pinion_axis"]
    ya, za = L["axle"]
    lsd, c = spec["lsd"], spec["case"]
    used = pack_end(lsd)
    if used > c["inner_half_width_mm"] - 0.1:                         # the last piece clear of the wall
        raise ValueError(f"rear diff spec: the pressure ring and pack reach {used:.1f} mm, past the case wall ({c['inner_half_width_mm']})")
    axle = Pos(L["case_x"], ya, za) * Rot(0, 90, 0)   # local +Z -> +X (the car's right), local Y stays up
    placed = [(Pos(x, y, 0) * s, label) for s, label in _pinion_parts(spec, L, pspec or propshaft.load())]
    placed += [(axle * s, label) for s, label in _axle_parts(spec, L["case_x"] - x)]
    out = []
    for shape, label in placed:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        out.append(shape)
    return out


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The rear differential as a drivetrain-component/1 document (SI units). The pinion turns about
    the propeller shaft's axis; the case, the pinion shaft (cross) and the side gears about the axle
    axis (X). The hypoid is a ratio; the bevel differential a rolling relation (the cross moves at the
    side gears' mean); the pressure rings' cam (case to cross) spreads the packs."""
    L, sim, lsd = layout(spec), spec["simulation"], spec["lsd"]
    rho = sim["density_kg_m3"] * 1e-9
    by = {p.label: p for p in built}
    groups = body_parts(spec)
    axis_of = {"pinion": 2}                                       # index into the inertia matrix
    bodies = []
    ya, za = L["axle"]
    for bid, labels in groups.items():
        ps = [by[lab] for lab in labels]
        k = axis_of.get(bid, 0)
        body = {"id": bid, "inertia": sum(p.matrix_of_inertia[k][k] for p in ps) * rho * 1e-6,
                "mass": sum(p.volume for p in ps) * rho}
        if bid == "pinion":
            body["orbits"] = {"carrier": "ground", "pivot": [L["pinion_axis"][0] / 1000, L["pinion_axis"][1] / 1000]}
        else:
            body["axis"] = [1, 0, 0]
            body["origin"] = [0, ya / 1000, za / 1000]
        body["parts"] = labels
        bodies.append(body)
    bodies.append({"id": "ground", "fixed": True, "parts": list(STATIC)})

    h = spec["hypoid"]
    sign = -1 if h["ring_side"] == "left" else 1                  # see the spec: crown on the left
    ratio = sign * h["crown_teeth"] / h["pinion_teeth"]
    mu = sim["mu"]
    r_in, r_out = lsd["plate"]["id_mm"] / 2000, lsd["disk"]["od_mm"] / 2000      # where plates and disks overlap
    r_eff = 2 / 3 * (r_out ** 3 - r_in ** 3) / (r_out ** 2 - r_in ** 2)
    faces = slipping_faces(lsd)                                   # plate against disk (see the spec)
    preload = sim["initial_torque_nm"] / (mu * faces * r_eff)     # one pack's capacity (see the spec)
    r_cam, angle = sim["cam_radius_mm"] / 1000, radians(sim["cam_angle_deg"])
    lead = 2 * r_cam * tan(angle)                                 # the gap between the two rings opens by this per rad
    stiffness = sim["pack_stiffness_n_per_mm"] * 1000 / 2         # the two packs in series across that gap
    th = sim["thermal"]
    pack_mass = {side: sum(by[lab].volume for lab, _ in pack_labels(spec, side)) * rho for side in SIDES}
    clutch = lambda side: {
        "id": f"lsd_{side}", "type": "friction_clutch", "between": [side, "case"], "mu": mu, "faces": faces,
        "r_in": r_in, "r_out": r_out, "r_eff": r_eff,
        "normal_force": {"source": "cam", "element": "cam", "preload": preload},
        "thermal": {"mass": pack_mass[side], "specific_heat": th["specific_heat"], "h": th["h"], "ambient": th["ambient"]}}
    bias = mu * faces * r_eff / (r_cam * tan(angle))              # locking torque / case torque (both packs)
    return {
        "format": "drivetrain-component/1",
        "id": sim["component"],
        "name": "Rear differential: hypoid 3.900, mechanical LSD (2004-2005 STi)",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the pinion turns about the propeller shaft's axis (its `orbits.pivot`); "
                          "the case, cross and side gears about the axle axis (their `axis` through `origin`)"},
        "integration": dccd_component["integration"],
        "coordinates": ["pinion", "cross", "left"],
        "bodies": bodies,
        "relations": [
            {"type": "ratio", "a": "pinion", "b": "case", "ratio": ratio},
            {"type": "rolling", "a": "cross", "races": ["left", "right"]},
        ],
        "ports": [
            {"id": "in", "type": "rotational", "body": "pinion", "role": "companion flange, from the propeller shaft's flange yoke",
             "via": {"kind": "flange", "part": "rear_diff_companion_flange", "outside": "propeller shaft flange yoke"}},
            {"id": "left", "type": "rotational", "body": "left", "role": "left side gear, to the left rear drive shaft",
             "via": {"kind": "spline", "part": "rear_diff_side_gear_left", "outside": "left rear drive shaft (DOJ)"}},
            {"id": "right", "type": "rotational", "body": "right", "role": "right side gear, to the right rear drive shaft",
             "via": {"kind": "spline", "part": "rear_diff_side_gear_right", "outside": "right rear drive shaft (DOJ)"}},
        ],
        "elements": [
            {"id": "cam", "type": "ball_cam", "between": ["cross", "case"], "radius": r_cam, "ramp_angle": angle,
             "lead": lead, "clearance": 0, "stiffness": stiffness},
            clutch("left"), clutch("right"),
        ],
        "provenance": {"spec": "specs/rear_diff_2004_2005.yaml",
                       "documented": "hypoid 3.900 (39/10), crown gear 180 mm, mechanical LSD: pressure rings driven by the case, "
                                     "the pinion shaft's ends as cams (P = F cot theta), friction plates on the case and disks on the "
                                     "side gears, spring plates and disks for an initial torque (service manual 2004 DI-2 to DI-14)",
                       "estimate": f"cam angle {sim['cam_angle_deg']} deg (2-way: the model's cam is symmetric), mu {mu}, "
                                   f"{faces} faces a side, pack stiffness, initial torque {sim['initial_torque_nm']} N.m; "
                                   f"inertia from the CAD parts (steel)",
                       "relations": f"hypoid {h['crown_teeth']}/{h['pinion_teeth']}, negative: the crown gear on the pinion's left; "
                                    "bevel differential as rolling: the pinions on the cross roll between the side gears, which turn "
                                    "at the cross's speed on average",
                       "cam": "lead = 2 r tan(angle): the cam spreads two rings, each clamping its own pack with the cam's force",
                       "torque_bias_ratio": round((1 + bias) / (1 - bias), 2) if bias < 1 else None,
                       "axle_mm": [0, round(ya, 2), round(za, 2)]},
    }


def write_component(built: list[Solid] | None = None) -> Path:
    spec = load()
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    doc = component(spec, dccd_component, built or parts(spec))
    COMPONENT.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
    return COMPONENT


if __name__ == "__main__":
    print(layout(load()))
    for p in parts():
        bb = p.bounding_box()
        print(p.label, len(p.solids()), round(p.volume), [round(v, 1) for v in (bb.min.X, bb.max.X, bb.min.Z, bb.max.Z)])
