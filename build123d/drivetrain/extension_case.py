"""Extension case (2004-2005 STi 6MT) and the parts in it on the power path: CAD parts.

specs/extension_case_2004_2005.yaml. Everything here is static (no simulation body): the casting,
the transfer drive gear's flanged ball bearing with its bolts and snap ring, the extension guides
either side of the DCCD's stopper loop, the oil plate, the propeller shaft oil seal and dust cover,
and the case's flange bolts. The DCCD's CAD frame throughout (case axis +Z, +Y toward the transfer
driven gear).
"""
from math import atan2, cos, hypot, radians, sin
from pathlib import Path

import yaml
from build123d import (Align, Box, Cylinder, Polyline, Pos, RegularPolygon, Rot, Solid, extrude,
                       make_face)

from dccd.dccd_0405.details import annulus
from dccd.dccd_0405.layout import Px
from dccd.dccd_0405.layout import load as load_dccd
from drivetrain import casting, transfer

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "extension_case_2004_2005.yaml"
A = (Align.CENTER, Align.CENTER, Align.MIN)

COLOURS = {
    "extension_case": (0.80, 0.81, 0.83),            # aluminium casting
    "extension_drive_bearing": (0.62, 0.64, 0.68),
    "extension_drive_bearing_bolt": (0.35, 0.36, 0.38),
    "extension_drive_snap_ring": (0.30, 0.30, 0.32),
    "extension_guide": (0.55, 0.57, 0.60),
    "extension_oil_plate": (0.70, 0.72, 0.74),
    "extension_propshaft_seal": (0.16, 0.16, 0.17),
    "extension_dust_cover": (0.25, 0.26, 0.28),
    "extension_case_bolt": (0.35, 0.36, 0.38),
    "needle_bearing": (0.62, 0.64, 0.68),
}
EVIDENCE = {
    "extension_case": ("estimate", "Extension case (service manual 2004, MT-00945 item 14): joint-face outline from the rear face seen square on (video sWKKvqmp4TA 21:32), its height from MT-00981, 10 bolts (MT-00476); the shell tapers as the 6MT's cross section draws it (MT-00981); rear wall, bearing bosses and output neck estimated. Bosses for the reverse check and selector rod (parts left to the gearbox)"),
    "extension_drive_bearing": ("documented", "Transfer drive gear ball bearing with 4-bolt flange (MT-00945 item 11; Subaru 806245030); 45 x 85 x 18 mm from a parts listing (not confirmed); flange shape estimated"),
    "extension_drive_bearing_bolt": ("documented", "Flanged bearing bolts, 4, 25 N.m (service manual 6MT-7, 6MT-56); size estimated"),
    "extension_drive_snap_ring": ("documented", "Snap ring holding the bearing on the drive gear (MT-00945 item 12); 1.76-2.00 mm selectable (6MT-57)"),
    "extension_guide": ("estimate", "Extension guides (MT-00945 item 13): the DCCD's stopper loop sits between them (MT-00973, 6MT-47); sizes estimated"),
    "extension_oil_plate": ("estimate", "Oil plate behind the transfer driven gear's rear bearing washer (MT-00945 item 5, 6MT-48); sizes estimated"),
    "extension_propshaft_seal": ("estimate", "Propeller shaft oil seal (MT-00945 item 16; Subaru 806735210); size estimated"),
    "extension_dust_cover": ("estimate", "Dust cover on the output neck (MT-00945 item 17); sizes estimated"),
    "extension_case_bolt": ("documented", "Extension case bolts, 10 (MT-00476), 48 N.m (6MT-7, 6MT-47); 14 mm heads (video XobyzwOsyno 01:18), so M10"),
    "needle_bearing": ("estimate", "Needle bearings (MT-00945 items 8, 9), split cages on the front drive pinion shaft's journals: the lower inside the carrier hub, the upper inside the transfer drive gear's stub (videos sWKKvqmp4TA 30:49-31:35); 16 x 20 x 13 estimated"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def outline_points(spec: dict) -> list[tuple[float, float]]:
    """The joint face's corners in mm, counter-clockwise, in the DCCD frame."""
    pts = [tuple(p) for p in spec["case"]["joint_outline_mm"]]
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    return pts if area > 0 else pts[::-1]


def stretched(spec: dict, rows: list) -> list:
    """Stations [(z, corners)] from [z, right, left, bottom, top] rows: the joint's outline stretched to each."""
    pts = outline_points(spec)
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    unit = [((x - min(xs)) / (max(xs) - min(xs)), (y - min(ys)) / (max(ys) - min(ys))) for x, y in pts]
    return [(z, casting.outline(unit, [r, l], [b, t])) for z, r, l, b, t in rows]


def _face(pts, inset=0.0):
    return make_face(Polyline(*casting.rounded(casting.inset(pts, inset), 14 - min(inset, 10)), close=True)).faces()[0]


def _prism(face, z0, z1):
    return Pos(0, 0, z0) * extrude(face, amount=z1 - z0)


def _inset_points(pts, d, n):
    """n points evenly spaced along the outline inset by d (for the flange bolts)."""
    f = _face(pts, d)
    w = f.outer_wire()
    return [(p.X, p.Y) for p in (w.position_at(i / n) for i in range(n))]


def _wall_radius(pts, inset, angle_deg, lateral=0.0, half_width=0.0):
    """How far out along a line at `angle_deg` (shifted sideways by `lateral`) a strip of the given
    half width stays inside the shell (for the guides)."""
    f = _face(pts, inset)
    a = radians(angle_deg)
    ux, uy, nx, ny = cos(a), sin(a), -sin(a), cos(a)
    r = 1.0
    while r < 400:
        for w in (lateral - half_width, lateral + half_width):
            if not f.is_inside((r * ux + w * nx, r * uy + w * ny, 0)):
                return r - 0.5
        r += 0.25
    return r


def _hex(af, z0, h, x, y):
    return Pos(x, y, z0) * extrude(RegularPolygon(af / 3 ** 0.5, 6), amount=h)


def parts(spec: dict | None = None, dccd: dict | None = None) -> list[Solid]:
    spec, dccd = spec or load(), dccd or load_dccd()
    px, c = Px(dccd), spec["case"]
    tg = transfer.geometry(transfer.load(), dccd)
    ts = transfer.load()
    pts = outline_points(spec)
    zj = spec["joint_z_mm"]
    fl, wall = c["flange"], c["wall_mm"]
    w_in = fl["width_mm"]                        # the cavity: the outline inset by the flange width
    w_out = w_in - wall                          # the shell's outside
    zr = c["rear_wall_z_mm"]
    ax, ay = tg["axis"]                          # transfer driven gear axis
    out = []

    # --- the casting --------------------------------------------------------------------------
    case = _prism(_face(pts), zj, zj + fl["thickness_mm"]) - _prism(_face(pts, w_in), zj - 1, zj + fl["thickness_mm"] + 1)
    shell = stretched(spec, c["shell_mm"])                                        # tapering to its rear wall
    holes = _inset_points(pts, 6.0, fl["bolts"])
    for x, y in holes:                                                           # the bolts' bosses on the flange's edge
        case += Pos(x, y, zj) * Cylinder(10, fl["thickness_mm"], align=A)
    case += casting.solid(shell)
    case -= casting.solid(shell[:-1] + [(zr, casting.at(shell, zr))], wall, ends=(-1, 0))
    case += Pos(0, 0, zr) * extrude(_face(casting.at(shell, zr), 1.0), amount=5)   # rear wall
    tw = transfer.load()["bearings"]
    z1 = tg["z1"]
    zw = z1 + 0.5 + tw["rear"]["cone_width"]                                     # rear of the rear bearing
    case += Pos(ax, ay, z1 + 0.5) * Cylinder(38, zr - z1 - 0.5, align=A)          # driven gear rear bearing boss
    db = spec["drive_gear_bearing"]
    hub = dccd["rings"]["transfer_drive_gear"]["hub"]
    zb1 = z1 + 0.5 + db["width"]                                                  # drive bearing rear face
    case += Pos(0, 0, zb1) * Cylinder(62, zr - zb1, align=A)                      # pad for the bearing flange
    neck = c["neck"]
    case += Pos(ax, ay, zr) * Cylinder(neck["od_mm"] / 2, neck["end_z_mm"] - zr, align=A)
    from drivetrain import shifter_bores
    for cut in shifter_bores.extension_cuts():                                   # the gear lever bracket's bolts
        case -= cut
    for name, b in c["bosses"].items():
        if b.get("axis") == "reverse_check":
            body, cuts = shifter_bores.reverse_check_housing()
            case += body
            for cut in cuts:
                case -= cut
            continue
        if b.get("axis") == "shifter_arm_shaft":
            bx, by = shifter_bores.arm_shaft_xy()
        else:
            a = radians(b["angle_deg"])
            bx, by = b["r_mm"] * cos(a), b["r_mm"] * sin(a)
        case += Pos(bx, by, b["z_mm"][0]) * Cylinder(b["d_mm"] / 2, b["z_mm"][1] - b["z_mm"][0], align=A)
        lead = 10 if "bore_d_mm" in b else 1                                      # a shaft through it starts in the wall ahead
        case -= Pos(bx, by, b["z_mm"][0] - lead) * Cylinder(b.get("bore_d_mm", b["d_mm"] / 2) / 2, b["z_mm"][1] - b["z_mm"][0] + lead + 1, align=A)
        if "seal" in b:                                                          # its oil seal's seat, at the outer end
            sw = b["seal"]["width_mm"]
            case -= Pos(bx, by, b["z_mm"][1] - sw) * Cylinder(b["seal"]["od_mm"] / 2 + 0.05, sw + 1, align=A)
    # bores: rear bearing cup, washer and oil plate; the shaft through the wall and neck; the seal
    rb = tw["rear"]
    case -= Pos(ax, ay, z1) * Cylinder(rb["cup_od"] / 2, zw + 0.9 + spec["oil_plate"]["thickness_mm"] - z1 + 0.01, align=A)
    case -= Pos(ax, ay, z1) * Cylinder(neck["bore_mm"] / 2, neck["end_z_mm"] - z1 + 1, align=A)   # the sleeve yoke's room
    seal = spec["propshaft_oil_seal"]
    zs = neck["end_z_mm"] - seal["width_mm"]
    case -= Pos(ax, ay, zs) * Cylinder(seal["od_mm"] / 2, seal["width_mm"] + 1, align=A)
    # recess behind the drive gear's hub and snap ring, and the four flange bolt holes
    case -= Pos(0, 0, zb1 - 1) * Cylinder(hub["od_mm"] / 2 + 4.5, zr - zb1 + 1 + 2, align=A)
    bc = db["flange"]["bolt_circle_mm"] / 2
    bolt_angles = [30, 150, 210, 330]
    for a in bolt_angles:
        case -= Pos(bc * cos(radians(a)), bc * sin(radians(a)), zb1 - 6) * Cylinder(4.25, zr + 6 - zb1 + 7, align=A)
    # flange bolts: holes through the flange, counterbores for the heads into the shell
    for x, y in holes:
        case -= Pos(x, y, zj - 1) * Cylinder(5.25, fl["thickness_mm"] + 2, align=A)
        case -= Pos(x, y, zj + fl["thickness_mm"]) * Cylinder(8.6, 7.4, align=A)
    out.append((case, "extension_case"))

    # --- transfer drive gear bearing, flange, bolts, snap ring --------------------------------
    zb0 = z1 + 0.5
    brg = annulus(zb0, zb1, db["bore"] / 2, db["od"] / 2)
    ft = db["flange"]["thickness_mm"]
    flange = Pos(0, 0, zb1 - ft) * Cylinder(db["od"] / 2 + 4, ft, align=A)
    for a in bolt_angles:
        flange += Pos(bc * cos(radians(a)), bc * sin(radians(a)), zb1 - ft) * Cylinder(9, ft, align=A)
        flange += Pos(0, 0, zb1 - ft) * Rot(0, 0, a) * Box(bc, 18, ft, align=(Align.MIN, Align.CENTER, Align.MIN))
    flange -= Pos(0, 0, zb1 - ft - 1) * Cylinder(db["od"] / 2 - 2, ft + 2, align=A)
    for a in bolt_angles:
        flange -= Pos(bc * cos(radians(a)), bc * sin(radians(a)), zb1 - ft - 1) * Cylinder(4.25, ft + 2, align=A)
    out.append((brg + flange, "extension_drive_bearing"))
    for i, a in enumerate(bolt_angles, 1):
        x, y = bc * cos(radians(a)), bc * sin(radians(a))
        bolt = _hex(12, zb1 - ft - 5.5, 5.5, x, y) + Pos(x, y, zb1 - ft) * Cylinder(3.9, 14, align=A)
        out.append((bolt, f"extension_drive_bearing_bolt_{i}"))
    sr = spec["drive_gear_snap_ring"]
    out.append((annulus(zb1, zb1 + sr["thickness_mm"], hub["od_mm"] / 2, hub["od_mm"] / 2 + 3), "extension_drive_snap_ring"))

    # --- extension guides either side of the DCCD's stopper loop -----------------------------
    g = spec["extension_guides"]
    stop = dccd["rings"]["electromagnet_yoke"]["stopper"]
    zst = px.z(stop["x_px"])
    r0 = px.r(313) + 4
    for i, side in enumerate((-1, 1), 1):
        lat = side * (g["gap_mm"] / 2 + g["thickness_mm"] / 2)
        r1 = _wall_radius(casting.at(shell, zst), wall, g["angle_deg"], lat, g["thickness_mm"] / 2)
        plate = Pos((r0 + r1) / 2, side * (g["gap_mm"] / 2 + g["thickness_mm"] / 2), zst - 11) * Box(
            r1 - r0, g["thickness_mm"], 22, align=(Align.CENTER, Align.CENTER, Align.MIN))
        out.append((Rot(0, 0, g["angle_deg"]) * plate, f"extension_guide_{i}"))

    # --- oil plate, propeller shaft seal, dust cover (round the driven shaft) -----------------
    op = spec["oil_plate"]
    zo = zw + 0.9
    out.append((Pos(ax, ay, 0) * annulus(zo, zo + op["thickness_mm"], op["id_mm"] / 2, op["od_mm"] / 2), "extension_oil_plate"))
    out.append((Pos(ax, ay, 0) * annulus(zs, zs + seal["width_mm"], seal["id_mm"] / 2, seal["od_mm"] / 2), "extension_propshaft_seal"))
    dc = spec["dust_cover"]
    zd1 = neck["end_z_mm"] + 10
    cover = annulus(zd1 - dc["length_mm"], zd1, neck["od_mm"] / 2 + 0.3, dc["od_mm"] / 2)
    cover += annulus(zd1 - 2, zd1, seal["id_mm"] / 2 + 1, dc["od_mm"] / 2)
    out.append((Pos(ax, ay, 0) * cover, "extension_dust_cover"))

    # --- the case's flange bolts --------------------------------------------------------------
    for i, (x, y) in enumerate(holes, 1):            # M10: 14 mm across flats
        bolt = _hex(14, zj + fl["thickness_mm"], 6.4, x, y) + Pos(x, y, zj - 20) * Cylinder(4.9, 20 + fl["thickness_mm"], align=A)
        out.append((bolt, f"extension_case_bolt_{i}"))

    # --- needle bearings on the front drive pinion shaft (MT-00945 items 8, 9) ---------------
    nb = spec["needle_bearings"]
    for name, (x0, x1) in dccd["rings"]["front_drive_pinion_shaft"]["journals_x_px"].items():
        z0 = px.z(x0)
        out.append((annulus(z0, z0 + nb["width"], nb["bore"] / 2, nb["od"] / 2), f"needle_bearing_{name}"))

    res = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        res.append(shape)
    return res


if __name__ == "__main__":
    for p in parts():
        b = p.bounding_box()
        print(p.label, round(p.volume), p.is_valid, [round(v, 1) for v in (b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z)])
