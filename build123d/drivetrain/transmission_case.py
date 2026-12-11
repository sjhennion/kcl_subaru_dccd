"""Transmission case (2004-2005 STi 6MT), step 1: its rear end, where the DCCD mounts, with the oil
pump cover and the oil pump.

specs/transmission_case_2004_2005.yaml. The 6MT has no separate transfer case: the DCCD sits on the
transmission case's rear face behind the oil pump, and the extension case (drivetrain/extension_case.py)
closes over it. Here: the case's rear section (the joint flange the extension case bolts to, the shell
round the DCCD's front half, the bulkhead with the gearbox shafts' rear bearing bores and the pump's
rotor pocket), the oil pump cover with its tall cup for the transfer driven gear's front bearing, the
pump's rotors, its driven gear on its shaft (meshing with the DCCD's oil pump drive gear) and plate,
and their bolts. Every part is static for now (no simulation body). The DCCD's CAD frame throughout.
"""
from math import cos, hypot, radians, sin, sqrt
from pathlib import Path

import yaml
from build123d import Align, Circle, Cylinder, Pos, RegularPolygon, Rot, Solid, extrude, make_hull

from dccd.dccd_0405.details import annulus
from dccd.dccd_0405.layout import Px
from dccd.dccd_0405.layout import load as load_dccd
from drivetrain import bearings, casting, extension_case, transfer
from drivetrain.rear_diff import _slots
from drivetrain.extension_case import _face, _inset_points, _prism

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "transmission_case_2004_2005.yaml"
A = (Align.CENTER, Align.CENTER, Align.MIN)

COLOURS = {
    "transmission_case": (0.80, 0.81, 0.83),          # aluminium casting, as the extension case
    "oil_pump_cover": (0.72, 0.73, 0.75),
    "oil_pump_cover_bolt_": (0.35, 0.36, 0.38),
    "oil_pump_outer_rotor": (0.55, 0.57, 0.60),
    "oil_pump_inner_rotor": (0.62, 0.64, 0.68),
    "oil_pump_driven_gear": (0.90, 0.75, 0.35),
    "oil_pump_plate": (0.55, 0.57, 0.60),
    "oil_pump_plate_bolt_": (0.35, 0.36, 0.38),
    "transmission_driven_shaft": (0.62, 0.64, 0.68),
    "transmission_driven_shaft_bearing_": (0.16, 0.16, 0.17),
    "transmission_driven_shaft_bearing_balls": (0.55, 0.56, 0.58),
}
_M = "service manual 6MT"
EVIDENCE = {
    "transmission_case": ("estimate", f"Transmission case, the \"main case\" ({_M}-5 MT-00436, 6MT-6 MT-00438), its side profile "
                                      "from the cross section MT-00981, widths and ribs from photos: the DCCD's front half sits inside it on the rear face (MT-00952); joint outline and "
                                      "bolt holes as the extension case's; bulkhead with the driven and main shafts' rear bearing bores and the "
                                      "oil pump's rotor pocket (outer rotor in the case, 6MT-62); sizes estimated"),
    "oil_pump_cover": ("figure", f"Oil pump cover ({_M}-6 MT-00438 item 2): a lobed plate on the case's rear face, 12 bolts at 25 N.m "
                                 "(6MT-62, MT-00522); its tall cup holds the transfer driven gear's front bearing round the main shaft's "
                                 "rear end (MT-00953; 6MT-62 B 5: replacing the cover means selecting the driven gear's shims); shape and sizes estimated"),
    "oil_pump_cover_bolt_": ("documented", "Oil pump cover bolt, 25 N.m (6MT-62); 12 (MT-00522); drawn as heads, M6 estimated"),
    "oil_pump_outer_rotor": ("documented", f"Oil pump outer rotor, in the transmission case ({_M}-62 MT-00523); sizes estimated"),
    "oil_pump_inner_rotor": ("documented", f"Oil pump inner rotor (MT-00523), on the oil pump shaft; lobes and sizes estimated"),
    "oil_pump_driven_gear": ("documented", "Oil pump driven gear ASSY / shaft assembly (MT-00438 item 4, MT-00521): driven by the centre "
                                           "differential's oil pump drive gear (6MT-60 C); 44 teeth and sizes estimated; drawn still (no simulation body yet)"),
    "oil_pump_plate": ("documented", "Plate holding the oil pump shaft assembly, 2 bolts at 25 N.m (MT-00438 item 9, MT-00521, 6MT-62); shape estimated"),
    "oil_pump_plate_bolt_": ("documented", "Oil pump plate bolt, 25 N.m (6MT-62); drawn as heads, M6 estimated"),
    "transmission_driven_shaft": ("figure", f"Driven shaft, the gearbox's output ({_M}-3 MT-00981): hollow, the drive pinion shaft inside; "
                                            "its rear end splined into the DCCD's case (the oil pump drive gear's internal spline: \"driven off "
                                            "of the output shaft of the transmission\", the DCCD spec); read off MT-00981 at 1.893 mm/pt; its "
                                            "gears and synchroniser are the gearbox's (drivetrain/gearbox.py); turns with the DCCD's case"),
    "transmission_driven_shaft_bearing_": ("documented", "Driven shaft's rear ball bearing in the case's bulkhead (MT-00443 item 24); "
                                                         "outer ring, inner ring, balls in their cage; 40 x 68 estimated"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def geometry(spec: dict, dccd: dict | None = None) -> dict:
    """Where the pump sits: its axis meshes the DCCD's oil pump drive gear (pitch radii from the
    teeth, the same transverse module); the transfer driven gear's axis and front bearing."""
    dccd = dccd or load_dccd()
    px = Px(dccd)
    g = dccd["rings"]["oil_pump_drive_gear"]["gear"]
    tip = px.r(g["tip_r_px"])
    mt = 2 * tip / (g["teeth"] + 2)                       # tip = m (z/2 + 1)
    p = spec["oil_pump"]
    r_drive, r_driven = mt * g["teeth"] / 2, mt * p["driven_gear"]["teeth"] / 2
    cd = r_drive + r_driven
    a = radians(p["angle_deg"])
    ts = transfer.load()
    tg = transfer.geometry(ts, dccd)
    zb = tg["z0"] - ts["driven_gear"]["front_stub"]["length"]          # the front bearing's cone, as transfer.py
    return {"mt": mt, "r_drive": r_drive, "r_driven": r_driven, "tip_driven": r_driven + mt, "tip_drive": tip, "centre_distance": cd,
            "pump": (cd * cos(a), cd * sin(a)), "gear_z": (px.z(g["x_px"][0]), px.z(g["x_px"][1])),
            "cup_axis": tg["axis"], "bearing_z": zb, "bearing": ts["bearings"]["front"]}


def _head(af, h, x, y, z):
    return Pos(x, y, z) * extrude(RegularPolygon(af / sqrt(3), 6), amount=h)


def front_bolts(spec, ext):
    """The bolts through the case's front flange, the adapter plate and the clutch housing: (x, y)."""
    c = spec["case"]
    shell = extension_case.stretched(ext, c["shell_mm"])
    return _inset_points(casting.inset(shell[0][1], -c["front_flange"]["width_mm"]), 6.2, c["front_flange"]["bolts"])


def _cover_face(spec, G):
    """The cover's outline: the hull of circles round the DCCD's axis, the pump and the cup."""
    r = spec["oil_pump"]["cover"]["hull_r_mm"]
    (px_, py_), (cx, cy) = G["pump"], G["cup_axis"]
    circles = [Circle(r["centre"]).edges()[0], Pos(px_, py_) * Circle(r["pump"]).edges()[0],
               Pos(cx, cy) * Circle(r["cup"]).edges()[0]]
    return make_hull(circles).faces()[0]


def driven_shaft(spec, dccd, gb, spline):
    """Step 2: the gearbox's hollow driven shaft (its output; MT-00981), the drive pinion shaft inside
    (front_diff.py): from just behind the adapter plate back through its ball bearing in the bulkhead
    to the external spline that drives the DCCD's case, its teeth matching the oil pump drive gear's
    internal spline (the DCCD spec) and phased into its spaces."""
    from dccd.gears import SPLINE, external
    ds = spec["driven_shaft"]
    px, sp = Px(dccd), dccd["rings"]["oil_pump_drive_gear"]["internal_spline"]
    ms = 2 * px.r(sp["tip_r_px"]) / (sp["teeth"] - 2 * SPLINE.addendum)        # as details.oil_pump_drive_gear
    r_root = ms * sp["teeth"] / 2 - SPLINE.dedendum * ms
    rb, (zb0, zb1), (zs0, zs1) = ds["bore_mm"] / 2, ds["bearing"]["z_mm"], ds["spline"]["z_mm"]
    shaft = annulus(ds["front_z_mm"], zb0, rb, ds["od_mm"] / 2)
    shaft += annulus(zb0 - 0.01, zb1 + 0.01, rb, ds["bearing"]["bore_mm"] / 2)
    shaft += annulus(zb1, zs0 + 0.01, rb, r_root)
    shaft += external(sp["teeth"], ms, zs0, zs1, SPLINE, backlash=0.1 * ms) - annulus(zs0 - 1, zs1 + 1, 0, rb)
    # the 1st-2nd synchroniser's hub is splined to it (gearbox.py builds this shaft, with its spec gb and its
    # spline maker): the spline cut into the shaft
    t, (h0, h1) = gb["shaft_splines"]["driven"], gb["synchros"]["12"]["hub_z"]
    shaft = shaft - annulus(h0, h1, t["module"] * t["teeth"] / 2 - 2, ds["od_mm"] / 2 + 1)
    shaft += spline(t["teeth"], t["module"], h0 - 0.01, h1 + 0.01, SPLINE, 0.1) - annulus(h0 - 1, h1 + 1, 0, rb)
    ball = bearings.ball(ds["bearing"]["bore_mm"] + 0.1, ds["bearing"]["od_mm"], zb1 - zb0)
    return [(shaft, "transmission_driven_shaft")] + [(Pos(0, 0, zb0) * v, f"transmission_driven_shaft_bearing_{k}")
                                                    for k, v in ball.items()]


def parts(spec: dict | None = None, dccd: dict | None = None) -> list[Solid]:
    spec, dccd = spec or load(), dccd or load_dccd()
    G = geometry(spec, dccd)
    ext = extension_case.load()
    pts = extension_case.outline_points(ext)
    c, op = spec["case"], spec["oil_pump"]
    if c["joint_z_mm"] != ext["joint_z_mm"]:
        raise ValueError("transmission case spec: its joint must be the extension case's")
    zj, w_in = c["joint_z_mm"], ext["case"]["flange"]["width_mm"]
    w_out = w_in - c["wall_mm"]
    zb0, zb1 = c["bulkhead"]["z_mm"]
    (pxp, pyp), (cx, cy) = G["pump"], G["cup_axis"]
    out = []

    # --- the case's rear section ------------------------------------------------------------
    zf0 = zj - c["flange_mm"]
    case = _prism(_face(pts), zf0, zj) - _prism(_face(pts, w_in), zf0 - 1, zj + 1)
    holes = _inset_points(pts, 6.0, ext["case"]["flange"]["bolts"])                 # the extension case's bolts, on bosses
    for x, y in holes:
        case += Pos(x, y, zf0) * Cylinder(10, zj - zf0, align=A)
    shell = extension_case.stretched(ext, c["shell_mm"])
    z0, ff, rb = shell[0][0], c["front_flange"], c["ribs"]
    body = casting.solid(shell)
    body += Pos(0, 0, z0) * extrude(_face(casting.inset(shell[0][1], -ff["width_mm"])), amount=ff["thickness_mm"])
    for z in rb["z_mm"]:
        body += Pos(0, 0, z) * extrude(_face(casting.inset(casting.at(shell, z), -rb["height_mm"])), amount=rb["width_mm"])
    op_b = c["oil_pan_boss"]
    body += Pos(0, op_b["y_mm"], op_b["z_mm"]) * Rot(-90, 0, 0) * Cylinder(op_b["d_mm"] / 2, 30, align=A)
    body -= casting.solid(shell, c["wall_mm"], ends=(-1, 1))
    body -= Pos(0, op_b["y_mm"] - 1, op_b["z_mm"]) * Rot(-90, 0, 0) * Cylinder(op_b["bore_mm"] / 2, 32, align=A)
    for x, y in front_bolts(spec, ext):
        body -= Pos(x, y, z0 - 1) * Cylinder(5.25, ff["thickness_mm"] + 2, align=A)
    case += body
    case += Pos(0, 0, zb0) * extrude(_face(casting.at(shell, zb0), c["wall_mm"] - 1), amount=zb1 - zb0)   # the bulkhead
    sb = spec["shaft_bores"]
    case -= Pos(0, 0, zb0 - 1) * Cylinder(sb["driven"]["od_mm"] / 2 + 0.05, zb1 - zb0 + 2, align=A)
    case -= Pos(cx, cy, zb0 - 1) * Cylinder(sb["main"]["od_mm"] / 2 + 0.05, zb1 - zb0 + 2, align=A)
    ro = op["rotor"]["od_mm"] / 2
    case -= Pos(pxp, pyp, zb1 - op["pocket_depth_mm"]) * Cylinder(ro + 0.2, op["pocket_depth_mm"] + 1, align=A)
    for x, y in holes:
        case -= Pos(x, y, zj - 21) * Cylinder(c["bolt_hole_d_mm"] / 2, 22, align=A)
    from drivetrain import shifter_bores                            # the fork rods', striking rod's and shifter arm shaft's bores
    for cut in shifter_bores.bulkhead_cuts():
        case -= cut
    out.append((case, "transmission_case"))

    # --- the oil pump cover and its cup -----------------------------------------------------
    cv, cup = op["cover"], op["cup"]
    zc1 = zb1 + cv["thickness_mm"]
    cover = extrude(Pos(0, 0, zb1) * _cover_face(spec, G), amount=cv["thickness_mm"])
    cover -= Pos(0, 0, zb1 - 1) * Cylinder(cv["hole_d_mm"] / 2, cv["thickness_mm"] + 2, align=A)
    b = G["bearing"]
    zbr = G["bearing_z"]
    cup_r = cup["od_mm"] / 2
    cover += Pos(cx, cy, zc1 - 0.01) * Cylinder(cup_r, zbr + b["cone_width"] - zc1 + 0.01, align=A)
    cover -= Pos(cx, cy, zbr) * Cylinder(b["cup_od"] / 2 + 0.05, b["cone_width"] + 1, align=A)
    cover -= Pos(cx, cy, zb1 - 1) * Cylinder(cup["bore_below_mm"] / 2, zbr - zb1 + 1.01, align=A)
    r_dccd = 58.5 + cup["clear_of_dccd_mm"]                       # the DCCD's case (117 mm) and its oil pump gear
    zc = G["gear_z"][0] - 4
    cover -= Pos(0, 0, zc) * Cylinder(r_dccd, zbr + b["cone_width"] + 10 - zc, align=A)
    cover -= Pos(pxp, pyp, zb1 - 1) * Cylinder(op["driven_gear"]["shaft_d_mm"] / 2 + 0.3, cv["thickness_mm"] + 2, align=A)
    mb = spec["shaft_bores"]["main"]                               # the main shaft's rear bearing reaches into it
    cover -= Pos(cx, cy, zb1 - 1) * Cylinder(mb["od_mm"] / 2 + 0.05, mb["recess_to_z_mm"] - zb1 + 1, align=A)
    out.append((cover, "oil_pump_cover"))

    # --- the pump: rotors in the pocket, the driven gear on its shaft, the plate -------------
    w = op["rotor"]["width_mm"]
    zr0 = zb1 - op["pocket_depth_mm"] + 0.1
    sh = op["driven_gear"]["shaft_d_mm"] / 2
    ri = ro * 0.62
    outer = annulus(zr0, zr0 + w, ri + 0.1, ro)
    inner = annulus(zr0, zr0 + w, sh + 0.05, ri)
    for i in range(op["rotor"]["lobes"]):
        a = radians(360 * i / op["rotor"]["lobes"])
        lobe = Pos((ri + 0.1) * cos(a), (ri + 0.1) * sin(a), zr0 - 1) * Cylinder(2.6, w + 2, align=A)
        outer -= lobe
        inner -= Pos(ri * cos(a + radians(36)), ri * sin(a + radians(36)), zr0 - 1) * Cylinder(2.2, w + 2, align=A)
    out += [(Pos(pxp, pyp, 0) * outer, "oil_pump_outer_rotor"), (Pos(pxp, pyp, 0) * inner, "oil_pump_inner_rotor")]
    pl = op["plate"]
    zp1 = zc1 + pl["thickness_mm"]
    gz0, gz1 = G["gear_z"]
    # drawn just clear of the DCCD's drive gear's tips: its slots are not phased to that helical gear
    tip = min(G["tip_driven"], G["centre_distance"] - G["tip_drive"] - 0.3)
    gear = annulus(gz0, gz1, 0, tip)
    gear -= _slots(op["driven_gear"]["teeth"], tip - G["mt"] * 1.1, 2.4 * G["mt"], 0.55 * 3.14159 * G["mt"], (gz0 + gz1) / 2, gz1 - gz0 + 2)
    gear += annulus(zr0 + 0.5, gz0 + 0.01, 0, sh)                                  # its shaft, down to the inner rotor
    gear += annulus(zp1 + 0.3, gz0 + 0.01, 0, sh + 4)                              # hub above the plate
    out.append((Pos(pxp, pyp, 0) * gear, "oil_pump_driven_gear"))
    # the plate: a strap round the shaft with two bolt ears, toward the DCCD's axis (MT-00521)
    toward = (-pxp / G["centre_distance"], -pyp / G["centre_distance"])
    nx, ny = -toward[1], toward[0]
    ears = [(pxp + toward[0] * 8 + s * nx * 20, pyp + toward[1] * 8 + s * ny * 20) for s in (-1, 1)]
    plate = Pos(pxp, pyp, zc1) * Cylinder(pl["r_mm"], pl["thickness_mm"], align=A)
    for ex, ey in ears:
        plate += Pos(ex, ey, zc1) * Cylinder(7, pl["thickness_mm"], align=A)
        mx, my = (ex + pxp) / 2, (ey + pyp) / 2
        plate += Pos(mx, my, zc1) * Cylinder(9, pl["thickness_mm"], align=A)
    plate -= Pos(pxp, pyp, zc1 - 1) * Cylinder(sh + 0.3, pl["thickness_mm"] + 2, align=A)
    out.append((plate, "oil_pump_plate"))
    bh = spec["bolt_head"]
    for i, (ex, ey) in enumerate(ears, 1):
        out.append((_head(bh["across_flats_mm"], bh["height_mm"], ex, ey, zp1), f"oil_pump_plate_bolt_{i}"))

    # --- the cover's bolts: round its edge, clear of the cup, the plate and the shaft hole ----
    face = _cover_face(spec, G)
    wire = face.outer_wire()
    n, cand = cv["bolts"], []
    for i in range(64):
        p = wire.position_at(i / 64)
        # step in from the edge toward the hull's inside
        q = wire.position_at((i + 0.5) / 64)
        tx, ty = q.X - p.X, q.Y - p.Y
        L = hypot(tx, ty) or 1
        x, y = p.X - ty / L * 7, p.Y + tx / L * 7
        if not face.is_inside((x, y, 0)):
            x, y = p.X + ty / L * 7, p.Y - tx / L * 7
        # clear of the cup, the shaft hole and the plate (the pump gear sits behind the heads' level)
        if hypot(x - cx, y - cy) < cup_r + 6 or hypot(x, y) < cv["hole_d_mm"] / 2 + 6 \
                or hypot(x - pxp, y - pyp) < pl["r_mm"] + 7 or any(hypot(x - ex, y - ey) < 13 for ex, ey in ears):
            continue
        cand.append((x, y))
    picked = []
    for x, y in cand:                                  # spread: keep each at least the edge length / n from the others
        if all(hypot(x - a, y - b_) > wire.length / n * 0.5 for a, b_ in picked):
            picked.append((x, y))
    for i, (x, y) in enumerate(picked[:n], 1):
        out.append((_head(bh["across_flats_mm"], bh["height_mm"], x, y, zc1), f"oil_pump_cover_bolt_{i}"))

    res = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        res.append(shape)
    return res


if __name__ == "__main__":
    s = load()
    print({k: (tuple(round(x, 2) for x in v) if isinstance(v, tuple) else v) for k, v in geometry(s).items() if k != "bearing"})
    for p in parts(s):
        bb = p.bounding_box()
        print(p.label, len(p.solids()), p.is_valid, round(p.volume),
              [round(v, 1) for v in (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)])
