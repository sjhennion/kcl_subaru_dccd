"""Chassis (2004-2005 USDM WRX STi), first pass: the underbody's main members and the mounting points of everything on it.

specs/chassis_2004_2005.yaml. The body's mounting holes are documented (service manual BS-12, BS-13): their spacing
across, their heights from the standard line and their spacing along. `datum` solves them into points of the body
frame (x the car's right, h up from the standard line, l rearward from the front crossmember's holes (82)), and
`frame` places that frame in the drivetrain's CAD frame: level with the car (the wheels' frame), the standard line
a set height above the ground, (82) a set distance ahead of the front wheels. The members between the holes, the
crossmembers and the brackets are estimates, each drawn to reach the part it holds: the front transverse links'
bushings, the rear lateral and trailing links', the struts' top mounts, the transmission's rear mount, the rear
differential's front and rear mounts, the propeller shaft's centre bearing and the gear lever's stay.

`parts("body")`: the body's members; `parts("mounts")`: crossmembers, brackets, cushions and their bolts.
"""
from math import sqrt
from pathlib import Path

import numpy as np
import yaml
from build123d import Align, Box, Cylinder, Location, Plane, Pos, Solid, extrude, RegularPolygon

from drivetrain import drive_shafts as ds, suspension, wheels
from drivetrain.drive_shafts import _frame, _tube, _unit

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "chassis_2004_2005.yaml"
SIDES = {"left": -1, "right": 1}
MIN = (Align.CENTER, Align.CENTER, Align.MIN)

COLOURS = {
    "body_": (0.62, 0.64, 0.68),
    "body_strut_tower_": (0.58, 0.60, 0.64),
    "chassis_": (0.30, 0.31, 0.33),
    "chassis_engine_mount_": (0.12, 0.12, 0.13),
    "chassis_transmission_cushion": (0.12, 0.12, 0.13),
    "chassis_bolt_": (0.55, 0.56, 0.58),
    "chassis_tower_nuts_": (0.55, 0.56, 0.58),
}
_DATUM = "the body's documented datum points (service manual BS-12, BS-13)"
EVIDENCE = {
    "body_front_frame_": ("documented", f"Front side frame: its underside on (81) and (82) ({_DATUM}), down under the toe board to (83); section and path estimated"),
    "body_floor_frame_": ("documented", f"Floor frame through (84), (94) to (87) ({_DATUM}); section estimated"),
    "body_rear_frame_": ("documented", f"Rear frame from (87) up over the axle through (88) to (89) ({_DATUM}); section estimated"),
    "body_strut_tower_": ("documented", f"Strut tower: its top at (90) or (91)'s height ({_DATUM}); its centre on the strut's top mount; the tub's size estimated"),
    "body_": ("estimate", "Body panel (sill, floor, tunnel, toe board, dash, rear floor): placed round the drivetrain and the documented holes; shapes estimated"),
    "chassis_front_crossmember": ("documented", f"Front suspension crossmember (FS-00107): on (82) ({_DATUM}), the transverse links' front bushings in its clevises; shape estimated"),
    "chassis_engine_mount_": ("estimate", "Engine mount on the front crossmember (the engine is not drawn); place and size estimated"),
    "chassis_front_support_": ("documented", f"The transverse link's rear bushing's housing bolted up at (83) ({_DATUM}); the pad between them estimated"),
    "chassis_sub_frame_bracket_": ("documented", f"Sub frame attaching point (92) ({_DATUM}); the bracket estimated"),
    "chassis_transmission_": ("documented", f"Transmission rear mount: a crossmember on (85) ({_DATUM}) under the extension case's neck, the cushion and saddle; shapes estimated"),
    "chassis_rear_crossmember": ("documented", f"Rear crossmember (RS-00122): on (88) ({_DATUM}), over the differential, the lateral links' inner ends in its clevises; shape estimated"),
    "chassis_diff_rear_mount": ("estimate", "The rear differential's rear mount: a plate on its two studs, hung from the rear crossmember; shape estimated"),
    "chassis_diff_front_member": ("documented", f"The rear differential's front member on (87) ({_DATUM}), its nose on it; shape estimated"),
    "chassis_trailing_link_bracket_": ("estimate", "The trailing link's front bracket on the sill's inside; shape estimated"),
    "chassis_center_bearing_bracket": ("estimate", "The propeller shaft's centre bearing's strap across the tunnel (bolted to the body, DS-4); shape estimated"),
    "chassis_lever_bracket": ("estimate", "The gear lever stay's cushion rubber's bracket under the tunnel; shape estimated"),
    "chassis_bolt_": ("estimate", "Bolts at the chassis's mounting points; sizes estimated"),
    "chassis_tower_nuts_": ("estimate", "Nuts on the strut top mount's studs, above the tower; sizes estimated"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


# ---- where the body is ----------------------------------------------------------------------------------------------

def frame(spec: dict | None = None) -> dict:
    """The body frame in the CAD frame: U up and R rearward (the car's, from the hubs), O its origin (on the standard
    line, under (82)'s line, at x 0), loc the Location that takes body-frame shapes (x, h, l) there."""
    spec = spec or load()
    P = spec["placement"]
    f = ds.hub_frame(ds.load(), "front", "left")
    U = np.array(f["u"], float); U[0] = 0; U = _unit(U)
    R = -np.array(f["f"], float); R[0] = 0; R = _unit(R)
    W = np.array(f["W"], float)
    rr = wheels.load()["tyre"]["rolling_radius_mm"]
    O = (W @ U - rr + P["standard_line_above_ground"]) * U + (W @ R - P["front_holes_ahead_of_front_wheels"]) * R
    loc = Location(Plane(origin=tuple(map(float, O)), x_dir=(1, 0, 0), z_dir=tuple(map(float, R))))
    return {"U": U, "R": R, "O": O, "loc": loc}


def to_model(F, b):
    return F["O"] + b[0] * np.array([1.0, 0, 0]) + b[1] * F["U"] + b[2] * F["R"]


def to_body(F, p):
    d = np.asarray(p, float) - F["O"]
    return np.array([p[0], d @ F["U"], d @ F["R"]])


def datum(spec: dict | None = None) -> dict:
    """Each documented point: half its spacing across, its height and its place along (body frame)."""
    spec = spec or load()
    pts = spec["datum"]["points"]

    def along(k):
        ref, d = pts[k]["along"]
        return d if ref == k else along(ref) + d
    out = {k: {"half": None if p["across"] is None else p["across"] / 2, "h": p["height"], "l": along(k)} for k, p in pts.items()}
    a, _, b, _, d = spec["datum"]["diagonals"][0]                # (81) across, from its diagonal to (92)
    dz, dh = out[b]["l"] - out[a]["l"], out[a]["h"] - out[b]["h"]
    out[a]["half"] = sqrt(d ** 2 - dz ** 2 - dh ** 2) - out[b]["half"]
    return out


def point(D, k, s):
    """Datum point k on side s (-1 left, +1 right), body frame."""
    return np.array([s * D[k]["half"], D[k]["h"], D[k]["l"]])


# ---- shapes in the body frame ---------------------------------------------------------------------------------------

def _box(x, h, l):
    """An axis-aligned box from ranges [x0, x1], [h0, h1], [l0, l1] (body frame)."""
    return Pos((x[0] + x[1]) / 2, (h[0] + h[1]) / 2, (l[0] + l[1]) / 2) * Box(x[1] - x[0], h[1] - h[0], l[1] - l[0])


def _seg(p, q, w, ht, ext=0.0):
    """A box from p to q (body frame), w across, ht up (square to its run), ext longer at each end."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    d = _unit(q - p)
    p, q = p - ext * d, q + ext * d
    n = _unit(np.cross(d, (0, 1, 0)))
    pl = Plane(origin=tuple((p + q) / 2), x_dir=tuple(d), z_dir=tuple(n))
    return pl.location * Box(float(np.linalg.norm(q - p)), ht, w)


def _member(pts, w, ht, t):
    """A closed-section member along a polyline (body frame), its underside on the points, wall t."""
    pts = [np.asarray(p, float) for p in pts]
    outer = inner = None
    n = len(pts) - 1
    for i, (p, q) in enumerate(zip(pts, pts[1:])):
        e0, e1 = (0.0 if i == 0 else w / 2), (0.0 if i == n - 1 else w / 2)
        d = _unit(q - p)
        up = np.cross(_unit(np.cross(d, (0, 1, 0))), d)                         # square to the run: the underside on the line
        p, q = p + up * ht / 2, q + up * ht / 2
        o = _seg(p - e0 * d, q + e1 * d, w, ht)
        k = _seg(p - (e0 + (1.0 if i == 0 else 0)) * d, q + (e1 + (1.0 if i == n - 1 else 0)) * d, w - 2 * t, ht - 2 * t)
        outer = o if outer is None else outer + o
        inner = k if inner is None else inner + k
    # nothing below any run's underside (where the next run's end, extended to close the bend, would overshoot it)
    for p, q in zip(pts, pts[1:]):
        d = _unit(q - p)
        up = np.cross(_unit(np.cross(d, (0, 1, 0))), d)
        outer -= _seg(p - up * 200.02, q - up * 200.02, w + 20, 400)
    return outer - inner


def _bolt(P, axis, length, d, head_af, nut=True):
    return suspension._bolt(P, axis, length, d, head_af, nut)


def _up_bolt(p, below, bt):
    """A bolt up into the body at hole p (body frame): its head `below` under the hole, 30 into the body."""
    head = Pos(p[0], p[1] - below - bt["head_h"], p[2]) * extrude(RegularPolygon(bt["head_af"] / sqrt(3), 6), bt["head_h"])
    return _tube(-below, 30, 0, bt["d"] / 2, p, (0, 1, 0)) + head


# ---- the body ------------------------------------------------------------------------------------------------------

def _tunnel_at(B, l):
    """The tunnel's inside half width and roof at l."""
    st = B["tunnel"]
    row = st[0]
    for r in st:
        if r[0] <= l:
            row = r
    return row[1], row[2]


def _body(spec, F, D):
    B, t = spec["body"], spec["body"]["sheet"]
    out = []
    ff, fl, rf = B["front_frame"], B["floor_frame"], B["rear_frame"]
    k0, k1 = ff["kick_l"]
    for side, s in SIDES.items():
        P = lambda k: point(D, k, s)
        front = [np.array([s * D["81"]["half"], D["81"]["h"], ff["front_l"]]), P("81"), P("82"),
                 np.array([s * D["82"]["half"], D["82"]["h"], k0]), np.array([s * D["83"]["half"], D["83"]["h"], k1]), P("84")]
        fr = _member(front, ff["width"], ff["height"], t)
        mid = _member([P("84"), P("94"), P("87")], fl["width"], fl["height"], t) - fr        # each joined to the one before
        rear = [P("87"), P("88"), P("89"), np.array([s * D["89"]["half"], D["89"]["h"], rf["end_l"]])]
        rr = _member(rear, rf["width"], rf["height"], t) - mid
        out += [(fr, f"body_front_frame_{side}"), (mid, f"body_floor_frame_{side}"), (rr, f"body_rear_frame_{side}")]
        sl = B["sill"]
        x = sorted([s * sl["x"][0], s * sl["x"][1]])
        sill = _box(x, sl["h"], sl["l"]) - _box([x[0] + t, x[1] - t], [sl["h"][0] + t, sl["h"][1] - t], [sl["l"][0] - 1, sl["l"][1] + 1])
        out.append((sill, f"body_sill_{side}"))
    frames = [p for p, lab in out if "frame" in lab]
    sills = [p for p, lab in out if "sill" in lab]

    # the tunnel: walls and roof in steps, each step's end closed where the next is smaller
    st = B["tunnel"]
    fh = B["floor"]["h"]
    tunnel = None
    inside = None
    for (l0, w0, r0), (l1, w1, r1) in zip(st, st[1:]):
        seg = _box([-w0 - t, w0 + t], [fh, r0 + t], [l0, l1]) - _box([-w0, w0], [fh - 1, r0], [l0 - 1, l1 + 1])
        tunnel = seg if tunnel is None else tunnel + seg
        room = _box([-w0, w0], [fh - 60, r0], [l0, l1])
        inside = room if inside is None else inside + room
        if (w1, r1) != (w0, r0) and l1 != st[-1][0]:
            tunnel += _box([-w0 - t, w0 + t], [fh, r0 + t], [l1 - t, l1]) - _box([-w1, w1], [fh - 1, r1], [l1 - t - 1, l1 + 1])
    lr = B["rear_floor"]
    tunnel += _box([-st[-1][1] - t, st[-1][1] + t], [fh, lr["h"] + t], [st[-1][0] - t, st[-1][0]]) - \
        _box([-st[-1][1], st[-1][1]], [fh - 1, st[-1][2]], [st[-1][0] - t - 1, st[-1][0] + 1])   # closed up to the rear floor
    # the gear lever's way out
    from drivetrain import shifter
    pv = to_body(F, shifter.load()["lever"]["pivot"])
    tunnel -= _box([pv[0] - B["lever_hole"], pv[0] + B["lever_hole"]], [fh, 2000], [pv[2] - B["lever_hole"], pv[2] + B["lever_hole"]])
    out.append((tunnel, "body_tunnel"))

    # the floor pans on the frames, either side of the tunnel, up to the sills
    fl_l = B["floor"]["l"]
    floor = _box([-B["sill"]["x"][0], B["sill"]["x"][0]], [fh, fh + t], fl_l) - _box([-st[0][1] - t, st[0][1] + t], [fh - 1, fh + 2 * t], [fl_l[0] - 1, fl_l[1] + 1])
    floor = floor + _box([-st[0][1] - t, st[0][1] + t], [fh, fh + t], fl_l) - inside   # under the narrower steps too
    for p in frames + sills + [tunnel]:
        floor -= p
    out.append((floor, "body_floor"))

    # the toe board and the dash, cut round the tunnel's front
    tb, da = B["toe_board"], B["dash"]
    w0, r0 = st[0][1], st[0][2]
    toe = _seg(np.array([0, tb["top_h"], tb["l"][0]]), np.array([0, fh, tb["l"][1]]), 2 * da["x"], t)
    toe -= _box([-w0 - t - 0.2, w0 + t + 0.2], [fh - 10, r0 + 2 * t], [tb["l"][0] - 20, tb["l"][1] + 20])
    for p in frames + [floor]:
        toe -= p
    out.append((toe, "body_toe_board"))
    dash = _box([-da["half"], da["half"]], da["h"], [tb["l"][0] - t, tb["l"][0]]) - _box([-w0 - t - 0.2, w0 + t + 0.2], [da["h"][0] - 1, r0 + t + 0.2], [tb["l"][0] - t - 1, tb["l"][0] + 1])
    out.append((dash, "body_dash"))

    # the rear floor: a kick up over the axle, then flat between the rear frames
    k0, k1 = lr["kick_l"]
    half = lr["half"]
    kick = _seg(np.array([0, fh, k0]), np.array([0, lr["h"], k1]), 2 * half, t)
    kick -= _box([-st[-1][1] - t - 0.2, st[-1][1] + t + 0.2], [fh - 10, st[-1][2] + 2 * t], [k0 - 20, st[-1][0] + 0.01])
    kick -= _box([-lr["clear_half"], lr["clear_half"]], [fh - 10, lr["clear_h"]], [k0 - 20, k1 + 20])   # the propeller shaft's and diff's way
    rear = _box([-half, half], [lr["h"] - t / 2, lr["h"] + t / 2], [k1 - 6, lr["end_l"]])   # overlapping the kick's top end
    sh = lr["spare_hole"]
    rear -= _tube(lr["h"] - 10, lr["h"] + 10, 0, sh["r"], np.array([0.0, 0.0, sh["l"]]), (0, 1, 0))
    rf_parts = [p for p, lab in out if "rear_frame" in lab]
    for p in rf_parts + [floor]:
        kick -= p
        rear -= p
    out.append((kick + rear, "body_rear_floor"))
    return out


def _towers(spec, F, D):
    """Each strut's tower: its top plate on the strut's top mount (square to the strut), the mount's studs through it,
    a skirt down round the spring; the nuts on the studs."""
    B, sus, wsp = spec["body"], suspension.load(), wheels.load()
    out = []
    for axle in ("front", "rear"):
        tw, m = B["towers"][axle], sus["strut"][axle]["mount"]
        for side in SIDES:
            C = wheels.corner(axle, side, wsp)
            K, T, a, fb = wheels.strut_axis(C, wsp)
            sd = _unit(np.cross(a, fb))
            z0 = m["height_mm"] / 2 + 0.2
            plate = _tube(z0, z0 + tw["plate"], tw["hole_r"], tw["r"], T, a)
            skirt = _tube(z0 + tw["plate"] - tw["depth"], z0 + tw["plate"], tw["r"] - B["sheet"], tw["r"], T, a)
            tower = plate + skirt
            studs = []
            for k in range(m["studs"]):
                th = 2 * np.pi * k / m["studs"]
                Ps = T + m["stud_pcd_mm"] / 2 * (np.cos(th) * sd + np.sin(th) * fb)
                tower -= _tube(z0 - 5, z0 + tw["plate"] + 5, 0, m["stud_d_mm"] / 2 + 0.6, Ps, a)
                nut = _frame(Ps + (z0 + tw["plate"] + 0.1) * a, a) * extrude(RegularPolygon(14 / sqrt(3), 6), 8)
                studs.append(nut - _tube(z0, z0 + 30, 0, m["stud_d_mm"] / 2 + 0.05, Ps, a))
            out.append((tower, f"body_strut_tower_{axle}_{side}"))
            nuts = studs[0]
            for n in studs[1:]:
                nuts += n
            out.append((nuts, f"chassis_tower_nuts_{axle}_{side}"))
    return out


# ---- mounts --------------------------------------------------------------------------------------------------------

def _clevis(F, P, axis_b, eye_half, ear, size, gap=0.3, across=None):
    """Two ears square to a bushing's bolt (along the body frame's axis index axis_b: 0 x, 2 l) either side of it,
    eye_half from its middle (P, body frame); ear thick; size [across, up] of each ear (or `across` an explicit
    range of x, for ears along l); the bolt's hole through."""
    ears = None
    for sg in (-1, 1):
        lo, hi = sorted([sg * (eye_half + gap), sg * (eye_half + gap + ear)])
        if axis_b == 2:
            xr = across or [P[0] - size[0] / 2, P[0] + size[0] / 2]
            e = _box(xr, [P[1] - size[1] / 2, P[1] + size[1] / 2], [P[2] + lo, P[2] + hi])
        else:
            e = _box([P[0] + lo, P[0] + hi], [P[1] - size[1] / 2, P[1] + size[1] / 2], [P[2] - size[0] / 2, P[2] + size[0] / 2])
        ears = e if ears is None else ears + e
    return ears


def _mounts(spec, F, D):
    out, bolts = [], []
    sus, wsp, bt = suspension.load(), wheels.load(), spec["bolt"]
    U, R, X = F["U"], F["R"], np.array([1.0, 0, 0])
    loc = F["loc"]
    body = lambda shape: loc * shape                      # body frame -> CAD frame

    # front crossmember: a clevis round each transverse link's front bushing, an inboard plate joining its ears, an arm
    # forward to the beam ahead of the bellhousing, a leg up to the front frame's (82)
    fp = sus["front_link"]["front_pivot"]
    cf = spec["crossmember_front"]
    hgt, wid = cf["section"]
    beam_l = -60.0
    cross = None
    for side, s in SIDES.items():
        C = wheels.corner("front", side, wsp)
        Pb = to_body(F, C["pt"](*fp["at"]))
        ex = fp["eye_mm"] / 2 + 2
        xi = abs(Pb[0]) - fp["eye_r_mm"] - 2                                  # inboard of the link's eye
        cl = _clevis(F, Pb, 2, ex, cf["clevis"]["thickness"], [2 * fp["eye_r_mm"], 2 * fp["eye_r_mm"] + 6], cf["clevis"]["gap"],
                     across=sorted([s * (xi - 5), s * (abs(Pb[0]) + fp["eye_r_mm"])]))
        plate = _box(sorted([s * (xi - 10), s * xi]), [Pb[1] - hgt / 2, Pb[1] + hgt / 2], [Pb[2] - ex - 6.9, Pb[2] + ex + 6.9])
        arm = _box(sorted([s * (xi - 10 - wid), s * (xi - 10)]), [Pb[1] - hgt / 2, Pb[1] + hgt / 2], [beam_l - wid / 2, Pb[2] + ex + 6.9])
        corner = np.array([s * (xi - 10 - wid / 2), Pb[1] + hgt / 2 - 5, beam_l + wid / 2 - 5])
        top = point(D, "82", s)
        leg = _seg(corner, top - [0, 7 + (hgt - 30) / 2, 0], wid - 10, hgt - 30, ext=0)   # its top 5 into the pad
        pad = _box([top[0] - 40, top[0] + 40], [top[1] - 12, top[1]], [top[2] - 40, top[2] + 40])
        post = _box([top[0] - 28, top[0] + 28], [top[1] - 75, top[1] - 6], [top[2] - 28, top[2] + 28])   # the leg's end into the pad
        part = cl + plate + arm + leg + post + pad
        part -= _tube(-60, 60, 0, fp["bolt_d_mm"] / 2 + 0.3, Pb, (0, 0, 1))  # the bolt's hole
        cross = part if cross is None else cross + part
        bolts.append(body(_up_bolt(top, 12, bt)))
        xb = abs(Pb[0]) - fp["eye_r_mm"] - 2 - 10 - wid
    beam = _box([-xb, xb], [Pb[1] - hgt / 2, Pb[1] + hgt / 2], [beam_l - wid / 2, beam_l + wid / 2])
    cross += beam
    out.append((body(cross), "chassis_front_crossmember"))
    for side, s in SIDES.items():                                            # engine mounts on the beam (no engine yet)
        out.append((body(_tube(0.05, 40, 0, 32, np.array([s * cf["engine_mount_x"], Pb[1] + hgt / 2, beam_l]), (0, 1, 0))), f"chassis_engine_mount_{side}"))

    # front supports: a pad from each transverse link's rear bushing's flange up to the front frame at (83), its bolts
    rp, sf = sus["front_link"]["rear_pivot"], spec["support_front"]
    rb = rp["bracket"]
    for side, s in SIDES.items():
        C = wheels.corner("front", side, wsp)
        Rp = C["pt"](*rp["at"])
        top = Rp + (rp["eye_r_mm"] + rb["thickness_mm"] - 0.5) * np.asarray(C["u"])
        tb = to_body(F, top)
        frame_h = _frame_bottom(spec, D, s, tb[2])
        pad = _box([tb[0] - rb["width_mm"] / 2, tb[0] + rb["width_mm"] / 2], [tb[1] + 1.0, max(frame_h, tb[1] + 1.0 + sf["pad"])], [tb[2] - rp["eye_mm"] / 2, tb[2] + rp["eye_mm"] / 2])
        holes = []
        for sg in (-1, 1):
            Pb = to_body(F, top + sg * rb["bolts_mm"] / 2 * np.asarray(C["h"]))
            pad -= _tube(-30, 120, 0, rb["bolt_d_mm"] / 2 + 0.3, Pb, (0, 1, 0))
            holes.append(Pb)
        out.append((body(pad), f"chassis_front_support_{side}"))
        for i, Pb in enumerate(holes):
            bolts.append(body(_tube(-rb["thickness_mm"] - 4, frame_h - Pb[1] + 12, 0, rb["bolt_d_mm"] / 2, Pb, (0, 1, 0)) +
                              Pos(Pb[0], Pb[1] - rb["thickness_mm"] - 4 - 0.6 * rb["bolt_d_mm"], Pb[2]) * Cylinder(rb["bolt_d_mm"] * 0.8, 0.6 * rb["bolt_d_mm"], align=MIN)))

    # sub frame attaching points (92): a bracket down from the front frame to the hole's height
    for side, s in SIDES.items():
        p = point(D, "92", s)
        fb_h = D["81"]["h"]
        br = _box([p[0] - 30, p[0] + 30], [p[1], fb_h], [p[2] - 30, p[2] + 30])
        out.append((body(br), f"chassis_sub_frame_bracket_{side}"))

    # transmission rear mount: a crossmember under (85), a cushion on it, a saddle under the extension case's neck
    A = spec["attach"]
    tm = spec["transmission_mount"]
    th_, tw_ = tm["section"]
    p85 = point(D, "85", 1)
    beam = _box([-p85[0] - 30, p85[0] + 30], [p85[1] - th_, p85[1]], [p85[2] - tw_ / 2, p85[2] + tw_ / 2])
    fh = spec["body"]["floor"]["h"]
    for side, s in SIDES.items():
        out.append((body(_box([s * p85[0] - 30, s * p85[0] + 30], [p85[1], fh], [p85[2] - 30, p85[2] + 30])), f"body_transmission_mount_bracket_{side}"))
    neck = A["extension_neck"]
    zc = (neck["z"][0] + neck["z"][1]) / 2
    nb = to_body(F, (0, neck["y"] - neck["r"], zc))                         # the neck's underside
    cu = tm["cushion"]
    cushion = _tube(0, cu["height"], 0, cu["r"], np.array([0, p85[1] + 0.05, p85[2]]), (0, 1, 0))
    post_top = np.array([0, nb[1] - 22, nb[2]])                            # the post's top face under the saddle's plate
    saddle = _seg(np.array([0, p85[1] + cu["height"] + 15.2, p85[2]]), post_top, 40, 30, ext=0)
    saddle += _box([-neck["r"] - 6, neck["r"] + 6], [nb[1] - 10, nb[1] - 1.5], [nb[2] - 17, nb[2] + 17])
    saddle += _box([-20, 20], [nb[1] - 24, nb[1] - 9], [nb[2] - 17, nb[2] + 17])                  # the post's head
    saddle += _box([-20, 20], [p85[1] + cu["height"] + 0.2, p85[1] + cu["height"] + 24], [p85[2] - 20, p85[2] + 20])   # its foot on the cushion
    out.append((body(beam), "chassis_transmission_crossmember"))
    out.append((body(cushion), "chassis_transmission_cushion"))
    out.append((body(saddle), "chassis_transmission_saddle"))
    for s in (-1, 1):
        p = point(D, "85", s)
        bolts.append(body(_up_bolt(p, th_ + 4, bt)))

    # rear crossmember: a beam over the differential, its ends down to (88); a clevis round each lateral link's inner
    # bushing hung from it; the differential's rear mount on its studs, behind it
    lt = sus["rear_links"]["lateral"]
    cr = spec["crossmember_rear"]
    rh, rw = cr["section"]
    beam_h = None
    hangers = None
    lat = []
    for side, s in SIDES.items():
        C = wheels.corner("rear", side, wsp)
        for f_in in (lt["front_f_mm"][1], lt["rear_f_mm"][1]):
            lat.append((s, to_body(F, C["pt"](lt["inner_t_mm"], lt["inner_u_mm"], f_in))))
    p88 = point(D, "88", 1)
    diff_top = 253.0 + 10                                                     # the carrier's top (envelope) and room
    centre = _box([-200, 200], [diff_top, diff_top + rh], [p88[2] - rw / 2, p88[2] + rw / 2])
    rc = centre
    for s in (-1, 1):
        a0 = np.array([s * 200, diff_top + rh / 2, p88[2]])
        a1 = np.array([s * p88[0], p88[1] - 12 - (rh - 10) / 2, p88[2]])
        rc += _seg(a0, a1, rw, rh - 10, ext=0)
        rc += _box([s * p88[0] - 40, s * p88[0] + 40], [p88[1] - 12, p88[1]], [p88[2] - 40, p88[2] + 40])
    for s, E in lat:
        e = lt["eye_mm"] / 2
        cl = _clevis(F, E, 2, e, cr["clevis"]["thickness"], [2 * lt["eye_r_mm"] - 1, 2 * lt["eye_r_mm"] + 4], cr["clevis"]["gap"] + 0.4)
        ear_l = E[2] + (-1 if E[2] < p88[2] else 1) * (e + cr["clevis"]["gap"] + cr["clevis"]["thickness"] / 2)   # the ear away from the shaft
        base = _box([E[0] - lt["eye_r_mm"] + 0.5, E[0] + lt["eye_r_mm"] - 0.5], [E[1] - lt["eye_r_mm"] - 8, E[1] - lt["eye_r_mm"] - 1],
                    sorted([E[2] - e - 6.6, E[2] + e + 6.6]))
        x0, x1 = 200.0, p88[0]                                              # the beam's outer run's centre line at the hanger
        h0, h1 = diff_top + rh / 2, p88[1] - 12 - (rh - 10) / 2
        h_at = h0 + (h1 - h0) * (abs(E[0]) - x0) / (x1 - x0)
        hanger = _box([E[0] - 12, E[0] + 12], [E[1], h_at + 10], sorted([ear_l - cr["clevis"]["thickness"] / 2, ear_l + cr["clevis"]["thickness"] / 2]))
        bridge = _box([E[0] - 12, E[0] + 12], [h_at - 10, h_at + 10], sorted([ear_l, p88[2]]))   # along to the beam
        rc += cl + base + hanger + bridge
        rc -= _tube(-60, 60, 0, lt["bolt_d_mm"] / 2 + 0.3, E, (0, 0, 1))
        bolts.append(body(_bolt(E, (0, 0, 1), lt["eye_mm"] + 2 * cr["clevis"]["thickness"] + 2.0, lt["bolt_d_mm"], 21)))
    out.append((body(rc), "chassis_rear_crossmember"))
    for s in (-1, 1):
        p = point(D, "88", s)
        bolts.append(body(_up_bolt(p, 16, bt)))
    ds_ = A["diff_rear_studs"]
    zp0, zp1 = ds_["z"][0] + 10.5, ds_["z"][0] + 20.5                       # beyond the studs' nuts
    xs = ds_["x"]
    plate = None
    for x in xs:
        c = to_body(F, (x, ds_["y"], (zp0 + zp1) / 2))
        blk = _box([c[0] - 22, c[0] + 22], [c[1] - 22, c[1] + 22], [c[2] - 5, c[2] + 5])
        plate = blk if plate is None else plate + blk
    c0, c1 = to_body(F, (xs[0], ds_["y"], zp1)), to_body(F, (xs[1], ds_["y"], zp1))
    plate += _box([c0[0] - 22, c1[0] + 22], [c0[1] - 10, c0[1] + 10], [c0[2] - 10, c0[2]])
    plate += _box([-20, 20], [c0[1], diff_top + 2], [c0[2] - 10, c0[2]])
    plate += _seg(np.array([0, diff_top + 5, c0[2] - 5]), np.array([0, diff_top + rh / 2, p88[2] + rw / 2]), 40, 10)
    mount = body(plate - rc)                                                 # welded to the crossmember
    for x in xs:
        mount -= Pos(x, ds_["y"], zp0 - 5) * Cylinder(ds_["d"] / 2 + 0.3, zp1 - zp0 + 10, align=MIN)
    out.append((mount, "chassis_diff_rear_mount"))

    # the differential's front member on (87), an arm back under the propeller shaft to the carrier's nose
    dm = spec["diff_front_member"]
    mh, mw = dm["section"]
    p87 = point(D, "87", 1)
    nose = to_body(F, (A["diff_nose"]["x"], A["diff_nose"]["y"][0] + 20, A["diff_nose"]["z"]))
    low = dm["middle_top"]
    fm = None
    for s in (-1, 1):                                                         # its ends up to the holes, its middle low
        end = _box(sorted([s * (p87[0] + 30), s * (p87[0] - 60)]), [p87[1] - mh, p87[1]], [p87[2] - mw / 2, p87[2] + mw / 2])
        drop = _seg(np.array([s * (p87[0] - 60), p87[1] - mh / 2, p87[2]]), np.array([s * (p87[0] - 160), low - mh / 2, p87[2]]), mw, mh, ext=mh / 2)
        fm = end + drop if fm is None else fm + end + drop
    fm += _box([-(p87[0] - 160), p87[0] - 160], [low - mh, low], [p87[2] - mw / 2, p87[2] + mw / 2])
    out.append((body(fm), "chassis_diff_front_member"))
    for s in (-1, 1):
        p = point(D, "87", s)
        bolts.append(body(_up_bolt(p, mh + 4, bt)))

    # the trailing links' front brackets: a clevis round each bushing (its bolt across), out to the sill's inside
    tr = sus["rear_links"]["trailing"]
    sill_x = spec["body"]["sill"]["x"][0]
    for side, s in SIDES.items():
        C = wheels.corner("rear", side, wsp)
        E = to_body(F, C["pt"](*tr["front"]))
        e = tr["front_eye_mm"] / 2 + 2
        cl = _clevis(F, E, 0, e, 6.3, [2 * tr["front_eye_r_mm"], 2 * tr["front_eye_r_mm"] + 20], 0.3)
        x_out = abs(E[0]) + e + 0.3 + 6.3
        arm = _box(sorted([s * (x_out - 0.5), s * sill_x]), [E[1] - tr["front_eye_r_mm"], E[1] + tr["front_eye_r_mm"]], [E[2] - tr["front_eye_r_mm"], E[2] + tr["front_eye_r_mm"]])
        topp = _box(sorted([s * (abs(E[0]) - e - 6.6), s * x_out]), [E[1] + tr["front_eye_r_mm"] + 2, E[1] + tr["front_eye_r_mm"] + 10], [E[2] - tr["front_eye_r_mm"], E[2] + tr["front_eye_r_mm"]])
        br = cl + arm + topp - _tube(-80, 80, 0, tr["bolt_d_mm"] / 2 + 0.3, E, (1, 0, 0))
        out.append((body(br), f"chassis_trailing_link_bracket_{side}"))
        bolts.append(body(_bolt(E, (1, 0, 0), 2 * e + 13.2, tr["bolt_d_mm"], 21)))

    # the propeller shaft's centre bearing: a strap across the tunnel under it
    pb = A["propshaft_bearing"]
    cb = to_body(F, (0, pb["y"] - pb["r"], (pb["z"][0] + pb["z"][1]) / 2))
    w_t, _ = _tunnel_at(spec["body"], cb[2])
    strap = _box([-w_t + 0.1, w_t - 0.1], [cb[1] - 7.5, cb[1] - 1.5], [cb[2] - 20, cb[2] + 20])
    out.append((body(strap), "chassis_center_bearing_bracket"))

    # the gear lever stay's cushion: a post up from its top to the tunnel's roof
    lc = A["lever_cushion"]
    ct = to_body(F, (lc["x"], lc["y"][1], lc["z"]))
    _, roof = _tunnel_at(spec["body"], ct[2])
    out.append((body(_box([ct[0] - 15, ct[0] + 15], [ct[1] + 1.5, roof], [ct[2] - 15, ct[2] + 15])), "chassis_lever_bracket"))

    for i, b in enumerate(bolts):
        out.append((b, f"chassis_bolt_{i + 1}"))
    return out


def _frame_bottom(spec, D, s, l):
    """The front frame's underside's height at l (along its kick down to (83))."""
    ff = spec["body"]["front_frame"]
    k0, k1 = ff["kick_l"]
    h0, h1 = D["82"]["h"], D["83"]["h"]
    if l <= k0:
        return h0
    if l >= k1:
        return h1
    return h0 + (h1 - h0) * (l - k0) / (k1 - k0)


def parts(arg: str | None = None, spec: dict | None = None) -> list[Solid]:
    """The body's members ("body") or the crossmembers, brackets and bolts ("mounts")."""
    spec = spec or load()
    F, D = frame(spec), datum(spec)
    towers = _towers(spec, F, D)
    body = [(F["loc"] * s, lab) for s, lab in _body(spec, F, D)] + [x for x in towers if x[1].startswith("body_")]
    mounts = _mounts(spec, F, D)
    body += [x for x in mounts if x[1].startswith("body_")]
    mounts = [x for x in mounts if not x[1].startswith("body_")] + [x for x in towers if x[1].startswith("chassis_")]
    bolts = [s for s, lab in mounts if "bolt" in lab]
    hit = lambda a, b: all(tuple(a.bounding_box().min)[i] < tuple(b.bounding_box().max)[i] and
                           tuple(b.bounding_box().min)[i] < tuple(a.bounding_box().max)[i] for i in range(3))
    if arg == "mounts":                     # each mount stops where it meets the body, with holes for the bolts
        items = []
        for s, lab in mounts:
            if not any(k in lab for k in ("bolt", "nuts")):
                for b, _ in body:
                    if hit(s, b):
                        s = s - b
                for b in bolts:
                    if hit(s, b):
                        s = s - b
            items.append((s, lab))
    else:                                   # the body with holes for the bolts
        items = []
        for s, lab in body:
            for b in bolts:
                if hit(s, b):
                    s = s - b
            items.append((s, lab))
    out = []
    for s, lab in items:
        sol = list(s.solids())
        if len(sol) > 1 and not any(k in lab for k in ("bolt", "nuts")):    # slivers a cut leaves at a joint: dropped
            big = max(v.volume for v in sol)
            sol = [v for v in sol if v.volume > min(0.01 * big, 2000)]
            s = sol[0] if len(sol) == 1 else s
        if len(sol) > 1 and not any(k in lab for k in ("bolt", "nuts")):    # a panel cut through: each piece by side
            sol.sort(key=lambda v: (v.center().X, v.center().Z))
            names = (["left", "right"] if len(sol) == 2 else
                     ["left_outer", "left_inner", "right_inner", "right_outer"] if len(sol) == 4 else [str(i + 1) for i in range(len(sol))])
            for v, nm in zip(sol, names):
                v.label = f"{lab}_{nm}"
                out.append(v)
            continue
        s = sol[0] if len(sol) == 1 else s
        s.label = lab
        out.append(s)
    return out
