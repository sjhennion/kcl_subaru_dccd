"""Clutch housing, adapter plate, front differential side retainers and oil pan (2004-2005 STi 6MT): CAD parts.

specs/clutch_housing_2004_2005.yaml: heights and lengths off MT-00981, widths estimated. The castings are lofted
shells (casting.py) that meet the transmission case's front flange. Everything here is static.

How it goes together: the front differential, its bearings' cones on, goes into the housing from behind, lifted to
pass the joint and lowered into its drum; the side retainers with the cups slide in from the sides; the adapter plate
closes the housing with the drive pinion in it.
"""
from math import cos, radians, sin, sqrt
from pathlib import Path

import yaml
from build123d import Align, Box, Cylinder, Pos, RegularPolygon, Rot, Solid, extrude

from dccd.dccd_0405.details import annulus
from drivetrain import casting, extension_case, front_diff, gearbox, transmission_case
from drivetrain.extension_case import _face, _inset_points

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "clutch_housing_2004_2005.yaml"
A = (Align.CENTER, Align.CENTER, Align.MIN)
SIDES = {"left": -1, "right": 1}

COLOURS = {
    "clutch_housing": (0.80, 0.81, 0.83),
    "adapter_plate": (0.70, 0.71, 0.74),
    "front_side_retainer_": (0.74, 0.75, 0.78),
    "front_side_seal_": (0.16, 0.16, 0.17),
    "oil_pan": (0.45, 0.46, 0.49),
    "oil_pan_bolt_": (0.35, 0.36, 0.38),
    "oil_strainer": (0.62, 0.60, 0.50),
    "front_joint_bolt_": (0.35, 0.36, 0.38),
}
_FIG = "heights and lengths read off MT-00981 (service manual 6MT-3) at 1.893 mm/pt, widths estimated"
EVIDENCE = {
    "clutch_housing": ("figure", f"Clutch housing: the bell round the clutch and, behind its wall, the front differential's chamber (24); {_FIG} from photos; "
                                 "release fork, starter opening and ribs not drawn"),
    "adapter_plate": ("figure", f"Adapter plate (22), between the clutch housing and the transmission case: the drive pinion's and main shaft's bearings and the reverse idler shaft sit in it, the fork rods and the striking rod's front end run in it, and the shift detents' plugs screw into its rim; {_FIG}"),
    "front_side_retainer_": ("photo", "Front differential side retainer (photo 04: a finned ring): holds the side bearing's cup and the drive shaft's oil seal; sizes estimated"),
    "front_side_seal_": ("estimate", "Drive shaft oil seal in the side retainer; size estimated"),
    "oil_pan": ("figure", f"Oil pan (19) under the transmission case; {_FIG}; round, from the photos"),
    "oil_pan_bolt_": ("estimate", "Oil pan bolt; number and size estimated"),
    "oil_strainer": ("figure", f"Oil strainer (20) in the pan; {_FIG}; its pipe to the oil pump not drawn"),
    "front_joint_bolt_": ("estimate", "Bolt through the transmission case's front flange and the adapter plate into the clutch housing; number and size estimated from photos"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def stations(spec: dict) -> dict:
    """The housing's outlines along z: the chamber (rear) and the bell."""
    h, ext = spec["clutch_housing"], extension_case.load()
    rear = extension_case.stretched(ext, h["rear_mm"])
    mouth = [tuple(p) for p in h["bell_mm"]]
    ref = [tuple(p) for p in ext["case"]["joint_outline_mm"]]
    if extension_case.outline_points(ext) != ref:                  # outline_points may turn the order round
        mouth = mouth[::-1]
    zf, zs, zw = h["bell_z_mm"]
    return {"rear": rear, "bell": [(zw, rear[-1][1]), (zs, mouth), (zf, mouth)]}


def _hex(af, h, x, y, z):
    return Pos(x, y, z) * extrude(RegularPolygon(af / sqrt(3), 6), amount=h)


def _along_x(x0, x1, r, y, z):
    """A cylinder along X."""
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=A)


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    ext, tc = extension_case.load(), transmission_case.load()
    fd, gb = front_diff.load(), gearbox.load()
    G, P = gearbox.geometry(gb), fd["placement"]
    (mx, my), (ix, iy) = G["main"], G["idler"]
    ya, za = P["axle_y_mm"], P["axle_z_mm"]
    bolts = transmission_case.front_bolts(tc, ext)
    joint = casting.inset(extension_case.stretched(ext, tc["case"]["shell_mm"])[0][1], -tc["case"]["front_flange"]["width_mm"])
    jb, out = spec["joint_bolt"], []

    # --- the adapter plate: a rim, a web, and a boss round each bore ----------------------------------
    ad = spec["adapter_plate"]
    z0, z1 = ad["z_mm"]
    b = fd["drive_pinion_shaft"]["bearings"]
    fb, ms, sh = gb["main_shaft"]["front_bearing"], gb["main_shaft"], gb["reverse"]["shaft"]
    prism = lambda pts, d, a, c: Pos(0, 0, a) * extrude(_face(pts, d), amount=c - a)
    plate = prism(joint, 0.0, z0, z1) - prism(joint, ad["rim_mm"], z0 - 1, z1 + 1) + prism(joint, ad["rim_mm"] - 1, *ad["web_z_mm"])
    bores = [(0.0, 0.0, b["od_mm"] / 2), (mx, my, fb["od"] / 2), (ix, iy, sh["d"] / 2)]
    for x, y, r in bores:
        plate += Pos(x, y, z0) * Cylinder(r + ad["bosses_mm"], z1 - z0, align=A)
    plate -= Pos(0, 0, z0 - 1) * Cylinder(b["od_mm"] / 2 + 0.05, z1 - z0 + 2, align=A)
    plate -= Pos(mx, my, z0 - 1) * Cylinder(gearbox.shaft_d_at(ms, z0, z0 + 1) / 2 + 4, z1 - z0 + 2, align=A)   # at its front face
    plate -= Pos(mx, my, fb["z"][0] - 0.05) * Cylinder(fb["od"] / 2 + 0.05, z1 - fb["z"][0] + 1, align=A)
    plate -= Pos(ix, iy, sh["z"][0] - 0.1) * Cylinder(sh["d"] / 2 + 0.05, z1 - sh["z"][0] + 1, align=A)
    for x, y in bolts:
        plate -= Pos(x, y, z0 - 1) * Cylinder(jb["d_mm"] / 2 + 0.25, z1 - z0 + 2, align=A)
    from drivetrain import shifter_bores                            # the fork rods, the striking rod, the detent plungers
    for cut in shifter_bores.plate_cuts():
        plate -= cut
    out.append((plate, "adapter_plate"))

    # --- the clutch housing -----------------------------------------------------------------------------
    h, S = spec["clutch_housing"], stations(spec)
    w, (zf, _, _), (w0, w1), D = h["wall_mm"], h["bell_z_mm"], h["wall_z_mm"], h["differential"]
    drum = _along_x(*D["x_mm"], D["r_mm"] + w, ya, za)
    rb = h["retainer_bosses"]
    for s in SIDES.values():
        drum += _along_x(min(s * 70, s * rb["to_x_mm"]), max(s * 70, s * rb["to_x_mm"]), rb["r_mm"], ya, za)
    lug = h["lug"]
    foot = Pos(0, lug["to_y_mm"], lug["z_mm"]) * Rot(-90, 0, 0) * Box(*lug["size_mm"], ya - lug["to_y_mm"] - D["r_mm"] + 15, align=A)
    chamber = casting.solid(S["rear"])
    flange = prism(joint, 0.0, z0 - h["flange_mm"], z0)
    bf = h["bell_flange"]
    mouth = S["bell"][-1][1]
    bell = casting.solid(S["bell"], r=30) + Pos(0, 0, zf) * extrude(_face(casting.inset(mouth, -bf["width_mm"])), amount=bf["thickness_mm"])
    room = casting.solid(S["bell"], w, r=30, ends=(0, -1))                         # the clutch's, less the drum bulging into it
    room -= drum
    gear_room = casting.solid(S["rear"][:-1] + [(w1, casting.at(S["rear"], w1))], w, ends=(1, 0))
    gear_room += _along_x(D["x_mm"][0] + w, D["x_mm"][1] - w, D["r_mm"], ya, za)
    house = chamber + flange + bell + drum + foot
    house -= Pos(0, 0, z0) * Box(600, 600, 100, align=A)                            # the drum ends at the joint
    house -= room
    house -= gear_room
    house -= Pos(mx, my, w0 - 1) * Cylinder(h["shaft_bore_d_mm"] / 2, w1 - w0 + 3, align=A)
    for s in SIDES.values():
        house -= _along_x(min(s * 60, s * 130), max(s * 60, s * 130), rb["bore_d_mm"] / 2, ya, za)
        house -= _along_x(min(s * rb["to_x_mm"], s * 140), max(s * rb["to_x_mm"], s * 140), rb["r_mm"] + 1, ya, za)   # the flange's seat
    for x, y in bolts:
        house -= Pos(x, y, z0 - h["flange_mm"] - 8) * Cylinder(jb["d_mm"] / 2 + 0.05, h["flange_mm"] + 9, align=A)
    for x, y in _inset_points(casting.inset(mouth, -bf["width_mm"]), 8.0, bf["holes"]):
        house -= Pos(x, y, zf - 1) * Cylinder(bf["hole_d_mm"] / 2, bf["thickness_mm"] + 2, align=A)
    out.append((house, "clutch_housing"))

    # --- the side retainers, about their own axis (+Z outward), then onto the axle ------------------------
    r = spec["side_retainers"]
    f, seal, sb = r["flange"], r["seal"], fd["differential"]["side_bearings"]
    for side, s in SIDES.items():
        bs = sb[side]
        near, far = (abs(bs["x_mm"]) - bs["width_mm"], abs(bs["x_mm"])) if s < 0 else (bs["x_mm"], bs["x_mm"] + bs["width_mm"])
        x_f = rb["to_x_mm"]
        ring = annulus(near + 2, x_f + 0.02, 0, r["body_d_mm"] / 2) + annulus(x_f + 0.02, x_f + f["thickness_mm"], 0, f["d_mm"] / 2)
        across, along, high = f["fin_mm"]
        for k in range(f["fins"]):
            ring += Rot(0, 0, 360 * k / f["fins"]) * Pos(f["d_mm"] / 2 - along / 2 - 1, 0, x_f + f["thickness_mm"] - 0.5) * Box(along, across, high + 0.5, align=A)
        ring -= annulus(near, far + 0.08, 0, bs["od_mm"] / 2 + 0.05)
        ring -= annulus(far, x_f + 20, 0, r["through_d_mm"] / 2)
        zs = x_f + f["thickness_mm"] - seal["width_mm"]
        ring -= annulus(zs, x_f + 20, 0, seal["od_mm"] / 2 + 0.02)
        place = lambda shape, s=s: Pos(0, ya, za) * Rot(0, 90 * s, 0) * shape
        out.append((place(ring), f"front_side_retainer_{side}"))
        out.append((place(annulus(zs + 0.05, zs + seal["width_mm"], seal["id_mm"] / 2, seal["od_mm"] / 2)), f"front_side_seal_{side}"))

    # --- the oil pan and its strainer ---------------------------------------------------------------------
    o, boss = spec["oil_pan"], tc["case"]["oil_pan_boss"]
    down = lambda shape: Pos(0, boss["y_mm"], boss["z_mm"]) * Rot(90, 0, 0) * shape      # local +Z down from the joint
    depth = boss["y_mm"] - o["to_y_mm"]
    pan = annulus(0.02, o["flange_mm"], 0, boss["d_mm"] / 2) + annulus(0.02, depth, 0, o["dish_d_mm"] / 2)
    pan -= annulus(-1, depth - o["wall_mm"], 0, o["dish_d_mm"] / 2 - o["wall_mm"])
    rp = (boss["d_mm"] + boss["bore_mm"]) / 4
    spots = [(rp * cos(radians(360 * (k + 0.5) / o["bolts"])), rp * sin(radians(360 * (k + 0.5) / o["bolts"]))) for k in range(o["bolts"])]
    out.append((down(pan), "oil_pan"))
    for k, (x, y) in enumerate(spots, 1):
        out.append((down(_hex(8, 4, x, y, o["flange_mm"] + 0.02)), f"oil_pan_bolt_{k}"))
    st = o["strainer"]
    top = depth - o["wall_mm"] - 4 - st["height_mm"]
    out.append((down(annulus(top, top + st["height_mm"], 0, st["d_mm"] / 2) + annulus(top - 14, top + 1, 0, 9)), "oil_strainer"))

    # --- the joint's bolts ------------------------------------------------------------------------------------
    zh = z1 + tc["case"]["front_flange"]["thickness_mm"] + 0.02
    for k, (x, y) in enumerate(bolts, 1):
        bolt = _hex(jb["head_af_mm"], jb["head_h_mm"], x, y, zh) + Pos(x, y, z0 - 12) * Cylinder(jb["d_mm"] / 2 - 0.1, zh - z0 + 12.5, align=A)
        out.append((bolt, f"front_joint_bolt_{k}"))
    res = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        res.append(shape)
    return res
