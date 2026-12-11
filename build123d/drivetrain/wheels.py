"""Hubs, wheel bearings, axle housings, brake discs, wheels and tyres (2004-2005 STi): CAD parts and their
simulation components.

specs/wheels_2004_2005.yaml. At each corner the BJ's stub (drivetrain/drive_shafts.py) runs through the hub;
the axle nut clamps the hub's web, the hub's nose and the bearing's two inner rings against the BJ's shoulder.
The bearing's outer ring sits in the housing's bore, kept by a snap ring (inboard of it at the front, outboard
at the rear) and closed by oil seals either side. The disc's hat sits on the hub's flange, the wheel on the
hat, both centred by the hub's pilot and held by the five hub bolts and nuts; the tyre on the wheel's rim.

Where things sit: drive_shafts.hub_frame() gives each corner's frame (the wheel's centre W, the hub's axis h
tilted by the camber, up u, forward f, the mounting face M); axial places are s, mm from M along h.
"""
import json
from math import cos, pi, radians, sin, sqrt, tan
from pathlib import Path

import numpy as np
import yaml
from build123d import (Align, Axis, Box, Circle, Compound, Cone, Cylinder, Location, Plane, Polygon, Polyline, RegularPolygon,
                       Solid, Torus, extrude, make_face, offset, revolve)

from drivetrain import drive_shafts as ds
from drivetrain.drive_shafts import AXLES, SIDES, _frame, _sphere, _tube, _turned, _unit

_C, _MIN = Align.CENTER, Align.MIN
ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "wheels_2004_2005.yaml"

_KIND = {   # part kind -> (colour, evidence level, note)
    "hub": ((0.55, 0.57, 0.60), "documented", "Hub (DS-6 (20), DS-7 (22)): flange, pilot into the wheel's 56 mm centre hole (WT-3), nose through the bearing, splined on the BJ's stub; shape estimated"),
    "hub_bolts": ((0.75, 0.75, 0.70), "documented", "Hub bolts, five on P.C.D. 100 (WT-3), 12 mm (DS-20); pressed into the flange"),
    "axle_nut": ((0.70, 0.70, 0.66), "documented", "Axle nut (DS-6 (21), DS-7 (23)): 220 N*m front, 190 rear (DS-19); staked collar; size from the BJ's thread"),
    "bearing_outer_ring": ((0.78, 0.79, 0.82), "documented", "Wheel bearing outer ring (DS-6 (16), DS-7 (17)), pressed into the housing; double-row angular contact; sizes estimated (rear 42 x 72 from vendor listings)"),
    "bearing_inner_rings": ((0.78, 0.79, 0.82), "documented", "Wheel bearing inner rings, two, clamped between the BJ's shoulder and the hub"),
    "bearing_balls": ((0.92, 0.92, 0.94), "estimate", "Wheel bearing balls, two rows; sizes estimated"),
    "bearing_cages": ((0.25, 0.25, 0.27), "estimate", "Wheel bearing cages (polyamide), two"),
    "snap_ring": ((0.30, 0.30, 0.32), "documented", "Snap ring holding the bearing in the housing (DS-6 (15) inboard of it, DS-7 (18) outboard)"),
    "oil_seal_in": ((0.12, 0.12, 0.13), "documented", "Oil seal (IN) (DS-6 (14), DS-7 (15)); its lip on the BJ's shoulder"),
    "oil_seal_in_no2": ((0.12, 0.12, 0.13), "documented", "Oil seal (IN. No. 2) (DS-7 (14))"),
    "oil_seal_out": ((0.12, 0.12, 0.13), "documented", "Oil seal (OUT) (DS-6 (18), DS-7 (19)); its lip on the hub's neck"),
    "housing": ((0.36, 0.37, 0.39), "estimate", "Axle housing (knuckle; DS-6 (17), DS-7 (16)): the bearing's bore, the strut's clamp (two bolts), the front's transverse link ball joint and tie-rod arm, the rear's lateral and trailing links' bosses, the caliper's ears; shape and hardpoints estimated"),
    "disc": ((0.46, 0.44, 0.42), "documented", "Brake disc, ventilated: 30 x 326 front, 20 x 316 rear with the parking brake's 170 mm drum in its hat (BR-2, BR-3); hat and vanes estimated"),
    "tone_wheel": ((0.40, 0.42, 0.46), "documented", "ABS tone wheel: on the BJ's race at the front (DS-6 (12)), bolted to the hub's back at the rear (DS-7 (20)); teeth estimated"),
    "wheel": ((0.78, 0.66, 0.30), "documented", "Wheel, aluminium, 17 x 7 1/2JJ, offset 53, P.C.D. 100 x 5, centre hole 56 (WT-3): rim contour from WT-00031, ten spokes in five V pairs (WT-00036 (D)); thicknesses estimated. Gold (SPC)"),
    "lug_nuts": ((0.72, 0.72, 0.70), "estimate", "Wheel nuts, five, 60 degree seats; 90 N*m (DS-19)"),
    "tyre": ((0.10, 0.10, 0.11), "documented", "Tyre 225/45R17 90W (WT-2); section, carcass and tread grooves estimated"),
}
PREFIXES = [f"{a}_wheel_{s}_" for a in AXLES for s in SIDES]
COLOURS = {p + k: c for p in PREFIXES for k, (c, _, _) in _KIND.items()}
EVIDENCE = {p + k: (lvl, note) for p in PREFIXES for k, (_, lvl, note) in _KIND.items()}

# The simulation bodies, by part kind: everything on the hub turns with it; the balls and cages at their own
# speed; the housing, the outer ring, the snap ring and seals stand still.
BODY_OF = {k: "hub" for k in ("hub", "hub_bolts", "axle_nut", "bearing_inner_rings", "disc", "tone_wheel", "wheel",
                              "lug_nuts", "tyre")}
BODY_OF.update({"bearing_balls": "balls", "bearing_cages": "balls"})
BODY_OF.update({k: "ground" for k in ("housing", "bearing_outer_ring", "snap_ring", "oil_seal_in", "oil_seal_in_no2",
                                      "oil_seal_out")})
DENSITY = {"tyre": 1150, "wheel": 2700, "disc": 7200, "bearing_cages": 1140, "oil_seal_in": 1300, "oil_seal_in_no2": 1300,
           "oil_seal_out": 1300}             # kg/m^3; the rest steel (spec simulation.density_kg_m3)


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


# ---- the corner ------------------------------------------------------------------------------------------

def corner(axle: str, side: str, spec: dict | None = None, dspec: dict | None = None, F: dict | None = None) -> dict:
    """The corner's frame and the BJ's stations: W, h, u, f, M (drive_shafts.hub_frame), Jb the BJ's centre,
    S(w) the axial place s of the BJ's station w, the BJ's shoulder face (s_sh, where the inner ring bears)
    and thread (s_nut, where the axle nut bears on the hub's web)."""
    dspec = dspec or ds.load()
    F = F or ds._diff_frames(dspec)
    Lo = ds.layout(dspec, axle, side, F)
    H = Lo["hub"]
    out = dspec["bj"][axle]["outline_mm"]
    w_end = out[-1][0]
    stub = dspec["car"]["stub_inside_hub_face_mm"]
    S = lambda w: -stub - (w_end - w)
    i_sh = next(i for i in range(len(out) - 1) if out[i + 1][1] < 20)          # the shoulder, before the stub
    i_th = max(i for i in range(len(out) - 1) if out[i + 1][0] - out[i][0] > 10 and out[i][1] == out[i + 1][1])
    C = dict(H)
    C.update({"Jb": Lo["j_bj"], "S": S, "s_sh": S(out[i_sh][0]), "r_sh": out[i_sh][1], "s_nut": S(out[i_th][0]),
              "cone_mm": out[i_sh + 1][0] - out[i_sh][0], "r_cone": out[i_sh + 1][1],
              "r_thread": out[i_th][1], "axle": axle, "side": side})
    C["at"] = lambda s, r=0.0, th=0.0: C["M"] + s * C["h"] + r * _rad(C, th)
    C["pt"] = lambda t, u, f: C["W"] + t * C["h"] + u * C["u"] + f * C["f"]
    return C


def seat_offset(C, B) -> float:
    """How far outboard of the BJ's shoulder the bearing's inner ring sits: the shoulder's face is drawn as a
    shallow cone, and the ring's bore edge bears on it."""
    return C["cone_mm"] * (C["r_sh"] - B["id_mm"] / 2) / (C["r_sh"] - C["r_cone"]) + 0.02


def _rad(C, th_deg):
    """The radial direction at th degrees round the hub's axis, from up toward the rear."""
    t = radians(th_deg)
    return cos(t) * C["u"] - sin(t) * C["f"]


def _ring(C, pts, seam: float | None = None) -> Solid:
    """A solid of revolution about the hub's axis from a closed [s, r] outline (not through the axis). `seam`:
    the angle (degrees round the axis) of its seam, to keep it off another's that it is joined to."""
    clean = []
    for z, r in pts:                                  # no repeated points (zero-length edges)
        if not clean or abs(z - clean[-1][0]) + abs(r - clean[-1][1]) > 1e-6:
            clean.append((float(z), float(r)))
    if abs(clean[0][0] - clean[-1][0]) + abs(clean[0][1] - clean[-1][1]) <= 1e-6:
        clean.pop()
    i = 0
    while i < len(clean) and len(clean) > 3:          # no point on a line through its neighbours: the revolved
        a, b, c = clean[i - 1], clean[i], clean[(i + 1) % len(clean)]   # faces either side would be one surface
        cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        if abs(cross) < 1e-6 * (1 + abs(b[0] - a[0]) + abs(b[1] - a[1])) * (1 + abs(c[0] - b[0]) + abs(c[1] - b[1])):
            clean.pop(i)
        else:
            i += 1
    s = revolve(make_face(Polyline(*[(r, 0, z) for z, r in clean], close=True)), Axis.Z, 360)
    return (_frame(C["M"], C["h"]) if seam is None else _frame(C["M"], C["h"], x=_rad(C, seam))) * s


def _wheel_plane(C, s) -> Location:
    """The plane square to the hub's axis at s: local x up (u), local y toward the rear (-f)."""
    x, y = C["u"], -C["f"]
    return Location(Plane(origin=tuple(map(float, C["M"] + s * C["h"])), x_dir=tuple(map(float, x)),
                          z_dir=tuple(map(float, np.cross(x, y)))))


def _rod(P, axis, length, r) -> Solid:
    """A cylinder of radius r, `length` long, centred on P along axis."""
    return _tube(-length / 2, length / 2, 0, r, P, axis)


def _limb(P0, P1, r0, r1) -> Solid:
    """A cast arm: a cone from P0 to P1, rounded at both ends."""
    d = np.asarray(P1, float) - np.asarray(P0, float)
    L = float(np.linalg.norm(d))
    phi = np.arccos(np.clip((r0 - r1) / L, -1, 1))           # where the cone meets each sphere
    pts = [(r0 * cos(t), r0 * sin(t)) for t in np.linspace(pi, phi, 10)]
    pts += [(L + r1 * cos(t), r1 * sin(t)) for t in np.linspace(phi, 0, 8)]
    pts = [(-r0, 0.0)] + pts[1:-1] + [(L + r1, 0.0)]
    outline = revolve(make_face(Polyline(*[(r, 0, z) for z, r in pts], close=True)), Axis.Z, 360)
    return _frame(P0, d) * outline                         # one solid of revolution: a tapered capsule


def _hex(C, s0, length, af, r_bore) -> Solid:
    """A hexagon prism (`af` across flats) along h from s0, bored."""
    prism = _frame(C["M"] + s0 * C["h"], C["h"], x=C["u"]) * extrude(RegularPolygon(af / sqrt(3), 6), length)
    return prism - _tube(s0 - 1, s0 + length + 1, 0, r_bore, C["M"], C["h"])


# ---- the hub, bearing, seals --------------------------------------------------------------------------------

def _hub_parts(C, spec) -> list:
    ax = C["axle"]
    hs, B, D = spec["hub"][ax], spec["bearing"][ax], spec["disc"][ax]
    hat = D["hat"]["thickness_mm"]
    s_sh = C["s_sh"] + seat_offset(C, B)                  # the bearing's inboard face
    s_bo = s_sh + B["width_mm"]
    s_ff, s_fb = -hat, -hat - hs["flange"]["thickness_mm"]
    R_id = B["id_mm"] / 2
    pr = hs["pilot"]["d_mm"] / 2
    hub = _turned([(C["s_sh"] + C["cone_mm"] + hs["nose_gap_mm"], R_id - 0.02), (s_bo, R_id - 0.02), (s_bo, hs["neck_r_mm"]),
                   (s_fb, hs["neck_r_mm"]), (s_fb, hs["flange"]["r_mm"]), (s_ff, hs["flange"]["r_mm"]), (s_ff, pr),
                   (hs["pilot"]["length_mm"], pr)], C["M"], C["h"])
    hub -= _turned([(s_sh - 1, hs["bore_r_mm"]), (C["s_nut"], hs["bore_r_mm"]), (C["s_nut"], hs["recess_r_mm"]),
                    (hs["pilot"]["length_mm"] + 1, hs["recess_r_mm"])], C["M"], C["h"])
    bt = hs["bolt"]
    pcr = spec["wheel"]["pcd_mm"] / 2
    angles = [72.0 * k for k in range(spec["wheel"]["nuts"])]
    for th in angles:
        hub -= _tube(s_fb - 1, s_ff + 1, 0, bt["d_mm"] / 2, C["at"](0, pcr, th), C["h"])
    out = [(hub, "hub")]
    bolts = [_tube(s_fb - bt["head_mm"], s_fb, 0, bt["head_d_mm"] / 2, C["at"](0, pcr, th), C["h"]) +
             _tube(s_fb - 0.01, s_fb + bt["length_mm"], 0, bt["d_mm"] / 2 - 0.02, C["at"](0, pcr, th), C["h"]) for th in angles]
    out.append((Compound(bolts), "hub_bolts"))
    an = hs["axle_nut"]
    nut = _hex(C, C["s_nut"] + 0.02, an["length_mm"], an["hex_mm"], C["r_thread"] + 0.05)
    nut += _tube(C["s_nut"] + 0.02 + an["length_mm"] - 0.01, C["s_nut"] + an["length_mm"] + an["collar_mm"],
                 C["r_thread"] + 0.05, an["hex_mm"] / 2 * 0.92, C["M"], C["h"])
    out.append((nut, "axle_nut"))

    # The bearing: two rows of balls on the rings' mean radius; grooves where they run.
    rb, pc = B["ball_d_mm"] / 2, B["pcr_mm"]
    rows = [s_sh + B["width_mm"] / 4, s_sh + 3 * B["width_mm"] / 4]
    rr = rb + 0.05                                          # the grooves: arcs in the rings' outlines

    def groove(s_row, r_edge, up):
        """The groove's arc where it cuts the ring's edge at r_edge, ordered along the edge (inner rings
        outboard to inboard along their outside, the outer ring inboard to outboard along its bore)."""
        a = np.arcsin((r_edge - pc) / rr)
        phis = np.linspace(np.pi - a, a, 25) if up else np.linspace(a, -np.pi - a, 25)
        return [(s_row + rr * np.cos(f), pc + rr * np.sin(f)) for f in phis]

    s_mid = s_sh + B["width_mm"] / 2
    ri = B["inner_od_mm"] / 2
    inner = [_ring(C, [(s0, R_id), (s1, R_id), (s1, ri)] + groove(row, ri, False) + [(s0, ri)])
             for s0, s1, row in ((s_sh + 0.02, s_mid - 0.01, rows[0]), (s_mid + 0.01, s_bo, rows[1]))]
    out.append((Compound(inner), "bearing_inner_rings"))
    ro, R_o = B["outer_id_mm"] / 2, B["od_mm"] / 2 - 0.02
    outer = _ring(C, [(s_sh, ro)] + groove(rows[0], ro, True) + groove(rows[1], ro, True) + [(s_bo, ro), (s_bo, R_o), (s_sh, R_o)])
    out.append((outer, "bearing_outer_ring"))
    balls, cages = [], []
    n = B["balls"]
    for i, s in enumerate(rows):
        centres = [C["at"](s, pc, 360.0 * (k + 0.5 * i) / n) for k in range(n)]
        balls += [_sphere(P, rb, C["h"]) for P in centres]
        cw = spec["bearing"]["cage_mm"]
        cage = _tube(s - rb - 1.2, s + rb + 1.2, pc - cw, pc + cw, C["M"], C["h"])
        for P in centres:
            cage -= _sphere(P, rb + 0.1, C["h"])
        cages.append(cage)
    out.append((Compound(balls), "bearing_balls"))
    out.append((Compound(cages), "bearing_cages"))

    # Housing's bore, snap ring and seals.
    Hs = spec["housing"][ax]
    inb, outb = Hs["boss"]["inboard_mm"], Hs["boss"]["outboard_mm"]
    R_od = B["od_mm"] / 2
    r_sh = C["r_sh"]
    if ax == "front":                       # snap ring inboard of the bearing, one inner seal
        sr = Hs["snap_ring_mm"]
        out.append((_tube(s_sh - sr, s_sh - 0.02, R_od - 2.5, R_od + 1.5, C["M"], C["h"]), "snap_ring"))
        out.append((_tube(inb + 0.1, s_sh - sr - 0.1, r_sh + 0.05, R_od - 0.02, C["M"], C["h"]), "oil_seal_in"))
        so = Hs["seal_out"]
        out.append((_tube(s_bo + 1.0, outb - 0.2, hs["neck_r_mm"] + 0.05, so["bore_r_mm"] - 0.02, C["M"], C["h"]), "oil_seal_out"))
    else:                                   # rear: snap ring outboard, two inner seals against a shoulder
        sr, sh = Hs["snap_ring_mm"], Hs["seal_shoulder"]
        out.append((_tube(s_bo + 0.02, s_bo + sr, R_od - 2.5, R_od + 1.5, C["M"], C["h"]), "snap_ring"))
        s0, s1 = inb + 0.1, s_sh - sh["length_mm"] - 0.05
        sm = (s0 + s1) / 2
        out.append((_tube(s0, sm - 0.05, r_sh + 0.05, R_od - 0.02, C["M"], C["h"]), "oil_seal_in_no2"))
        out.append((_tube(sm + 0.05, s1, r_sh + 0.05, R_od - 0.02, C["M"], C["h"]), "oil_seal_in"))
        out.append((_tube(s_bo + sr + 0.1, outb - 0.2, hs["neck_r_mm"] + 0.05, R_od - 0.02, C["M"], C["h"]), "oil_seal_out"))
    return out


def _tone_wheel(C, spec, dspec):
    if C["axle"] == "front":                # pressed on the BJ's race, behind the housing
        T = spec["tone_wheel_front"]
        w0, w1 = T["w_mm"]
        ring = _tube(C["S"](w0), C["S"](w1), T["r_in_mm"], T["r_out_mm"], C["M"], C["h"])
        pitch = 360.0 / T["teeth"]
        depth = 2.5
        for k in range(T["teeth"]):
            P = C["at"]((C["S"](w0) + C["S"](w1)) / 2, T["r_out_mm"], k * pitch)
            ring -= _frame(P, C["h"], x=_rad(C, k * pitch)) * Box(2 * depth, 2 * pi * T["r_out_mm"] / T["teeth"] / 2, 20)
        return ring
    T, hs = spec["hub"]["rear"]["tone_wheel"], spec["hub"]["rear"]
    s_fb = -spec["disc"]["rear"]["hat"]["thickness_mm"] - hs["flange"]["thickness_mm"]
    disc = _tube(s_fb - T["thickness_mm"], s_fb - 0.02, T["r_in_mm"], T["r_out_mm"], C["M"], C["h"])
    skirt = _tube(s_fb - T["thickness_mm"] - T["skirt_mm"], s_fb - T["thickness_mm"] + 0.01, T["r_out_mm"] - T["wall_mm"], T["r_out_mm"], C["M"], C["h"])
    pitch = 360.0 / T["teeth"]
    sm = s_fb - T["thickness_mm"] - T["skirt_mm"] / 2
    for k in range(T["teeth"]):            # windows through the skirt between the teeth
        P = C["at"](sm, T["r_out_mm"] - T["wall_mm"] / 2, k * pitch)
        skirt -= _frame(P, C["h"], x=_rad(C, k * pitch)) * Box(T["wall_mm"] * 3, 2 * pi * T["r_out_mm"] / T["teeth"] / 2, T["skirt_mm"] - 4)
    disc += skirt
    for k in range(spec["wheel"]["nuts"]):  # round the hub bolts' heads
        disc -= _tube(s_fb - 10, s_fb + 1, 0, hs["bolt"]["head_d_mm"] / 2 + 0.6, C["at"](0, spec["wheel"]["pcd_mm"] / 2, 72.0 * k), C["h"])
    return disc


# ---- the housing ---------------------------------------------------------------------------------------------

def strut_axis(C, spec):
    """The strut on this corner's housing: K the clamp's centre, T its top mount's centre (front: on the
    steering axis through the ball joint, at kingpin_u_mm; rear: given), a the strut's axis from K to T, fb the
    clamp's bolts' direction (forward, square to a)."""
    Hs = spec["housing"][C["axle"]]
    sc = Hs["strut_clamp"]
    K = C["pt"](*sc["at"])
    top = sc["top"]
    if "kingpin_u_mm" in top:
        al = spec["alignment"]
        kp = -tan(radians(al["kingpin_deg"])) * C["h"] + C["u"] - tan(radians(al["caster_deg"])) * C["f"]   # per unit of u
        T = C["pt"](*Hs["ball_joint"]["at"]) + (top["kingpin_u_mm"] - Hs["ball_joint"]["at"][1]) * kp
    else:
        T = C["pt"](*top["at"])
    a = _unit(T - K)
    fb = _unit(C["f"] - np.dot(C["f"], a) * a)
    return K, T, a, fb


def _housing(C, spec) -> Solid:
    ax = C["axle"]
    Hs, B = spec["housing"][ax], spec["bearing"][ax]
    s_sh = C["s_sh"] + seat_offset(C, B)
    s_bo = s_sh + B["width_mm"]
    inb, outb, Rb = Hs["boss"]["inboard_mm"], Hs["boss"]["outboard_mm"], Hs["boss"]["r_mm"]
    R_od = B["od_mm"] / 2
    if ax == "front":                                    # the boss's outline [s, r]: its bore, snap ring groove
        so, sr = Hs["seal_out"]["bore_r_mm"], Hs["snap_ring_mm"]
        bore = [(inb, R_od), (s_sh - sr - 0.05, R_od), (s_sh - sr - 0.05, R_od + 1.6), (s_sh, R_od + 1.6), (s_sh, R_od),
                (s_bo, R_od), (s_bo, so), (outb, so)]
    else:
        sh, sr = Hs["seal_shoulder"], Hs["snap_ring_mm"]
        bore = [(inb, R_od), (s_sh - sh["length_mm"], R_od), (s_sh - sh["length_mm"], sh["r_mm"]), (s_sh, sh["r_mm"]),
                (s_sh, R_od), (s_bo, R_od), (s_bo, R_od + 1.6), (s_bo + sr + 0.05, R_od + 1.6), (s_bo + sr + 0.05, R_od), (outb, R_od)]
    boss = _ring(C, bore + [(outb, Rb), (inb, Rb)])
    body = _tube(inb + 2, outb - 2, R_od + 4, Rb - 1, C["M"], C["h"])     # a core to join the arms to
    rl = Hs["limb_r_mm"]
    pt = lambda p: C["pt"](*p)
    al = spec["alignment"]
    kp = _unit(-tan(radians(al["kingpin_deg"])) * C["h"] + C["u"] - tan(radians(al["caster_deg"])) * C["f"])
    sc = Hs["strut_clamp"]
    clamp_c, _, sa, fb = strut_axis(C, spec)              # the tongue along the strut, its bolts along fb
    body += _frame(clamp_c - sc["below_mm"] / 2 * sa, fb, x=np.cross(sa, fb)) * \
        Box(sc["width_mm"], sc["height_mm"] + sc["below_mm"], sc["thickness_mm"])
    # The web: a plate square to the hub's axis round the boss, inboard of the disc, with a lobe to each
    # arm and to the caliper's ears; the arms run on from the lobes' tips to the hardpoints further inboard.
    web = Hs["web"]
    s_root = web["s_mm"]
    cal = Hs["caliper"]
    lobes = [(th, r, w) for th, r, w in web["lobes"]] + [(th, cal["r_mm"], 2 * cal["ear_r_mm"]) for th in cal["at_deg"]]
    plate = Circle(Rb)
    for th, r, w in lobes:
        c, sn = cos(radians(th)), sin(radians(th))
        n = (-sn, c)
        q = [(n[0] * 0.8 * Rb, n[1] * 0.8 * Rb), (r * c + n[0] * w / 2, r * sn + n[1] * w / 2),
             (r * c - n[0] * w / 2, r * sn - n[1] * w / 2), (-n[0] * 0.8 * Rb, -n[1] * 0.8 * Rb)]
        plate = plate + Polygon(*q, align=None) + Circle(w / 2).moved(Location((r * c, r * sn)))
    plate = offset(offset(plate, web["round_mm"]), -web["round_mm"])                 # round the roots
    body += _wheel_plane(C, s_root) * extrude(plate, web["thickness_mm"] / 2, both=True)
    tip = {name: C["at"](s_root - web["thickness_mm"] / 2, r - w / 2, th) for name, (th, r, w) in zip(web["arms"], web["lobes"])}
    clamp_foot = clamp_c - (sc["height_mm"] / 2 + sc["below_mm"] - 14) * sa   # under the strut's bracket
    body += _limb(tip["strut"], clamp_foot, rl + 4, sc["thickness_mm"] / 2 - 1)
    for th in cal["at_deg"]:
        body += _rod(C["at"](cal["s_mm"], cal["r_mm"], th), C["h"], cal["ear_mm"], cal["ear_r_mm"])
    holes = [_rod(clamp_c + d * sc["bolts_mm"] / 2 * sa, fb, sc["thickness_mm"] + 20, sc["bolt_d_mm"] / 2) for d in (-1, 1)]
    holes += [_rod(C["at"](cal["s_mm"], cal["r_mm"], th), C["h"], cal["ear_mm"] + 10, cal["bolt_d_mm"] / 2) for th in cal["at_deg"]]
    if ax == "front":
        bj, tr = Hs["ball_joint"], Hs["tie_rod"]
        P = pt(bj["at"])
        body += _limb(tip["ball_joint"], P + bj["length_mm"] / 2 * kp, rl + 4, rl + 3)
        body += _rod(P, kp, bj["length_mm"], bj["r_mm"])
        holes.append(_rod(P, kp, bj["length_mm"] + 10, bj["stud_d_mm"] / 2))
        Q = pt(tr["at"])
        body += _limb(tip["tie_rod"], Q + 18 * _unit(tip["tie_rod"] - Q), rl + 2, rl - 4)
        body += _rod(Q, C["u"], tr["length_mm"], tr["r_mm"])
        holes.append(_frame(Q - (tr["length_mm"] / 2 + 1) * C["u"], C["u"]) *
                     Cone(tr["stud_d_mm"] / 2 + 1.5, tr["stud_d_mm"] / 2 - 1, tr["length_mm"] + 2, align=(_C, _C, _MIN)))
    else:
        ll, tl = Hs["lateral_links"], Hs["trailing_link"]
        P = pt(ll["at"])
        body += _limb(tip["lateral_links"], P + 0.5 * ll["r_mm"] * C["u"], rl + 6, rl + 4)
        body += _rod(P, C["f"], ll["length_mm"], ll["r_mm"])
        holes.append(_rod(P, C["f"], ll["length_mm"] + 10, ll["bolt_d_mm"] / 2))
        Q = pt(tl["at"])
        body += _limb(tip["trailing_link"], Q, rl + 2, rl)
        body += _rod(Q, C["h"], tl["length_mm"], tl["r_mm"])
        holes.append(_rod(Q, C["h"], tl["length_mm"] + 10, tl["bolt_d_mm"] / 2))
    holes.append(_frame(C["M"] + (inb - 5) * C["h"], C["h"], x=_rad(C, 7.0)) *
                 Cylinder(R_od + 3, outb - inb + 10, align=(_C, _C, _MIN)))          # clear of the bore
    for hole in holes:
        body -= hole
    return body + boss


# ---- the disc ---------------------------------------------------------------------------------------------

def _disc(C, spec) -> Solid:
    ax = C["axle"]
    D, hs = spec["disc"][ax], spec["hub"][ax]
    hat = D["hat"]
    Ro, Ri = D["od_mm"] / 2, D["ring_id_mm"] / 2
    m, T, p = D["ring_mid_mm"], D["thickness_mm"], D["plate_mm"]
    s_in, s_out = m - T / 2, m + T / 2
    r_wall = hat["r_out_mm"] - hat["wall_mm"]
    pr = hs["pilot"]["d_mm"] / 2 + 0.1
    disc = _tube(-hat["thickness_mm"], -0.02, pr, hat["r_out_mm"], C["M"], C["h"])
    disc += _tube(s_out - 0.01, -hat["thickness_mm"] + 0.01, r_wall, hat["r_out_mm"], C["M"], C["h"])
    disc += _tube(s_out - p, s_out, r_wall, Ro, C["M"], C["h"])
    disc += _tube(s_in, s_in + p, Ri, Ro, C["M"], C["h"])
    n = D["vanes"]
    rc, ln = (Ri + Ro) / 2, Ro - Ri - 2
    for k in range(n):
        th = 360.0 * k / n
        disc += _frame(C["at"]((s_in + s_out) / 2, rc, th), C["h"], x=_rad(C, th)) * Box(ln, D["vane_mm"], T - 2 * p + 0.2)
    pcr = spec["wheel"]["pcd_mm"] / 2
    for k in range(spec["wheel"]["nuts"]):
        disc -= _tube(-hat["thickness_mm"] - 1, 1, 0, hs["bolt"]["d_mm"] / 2 + 0.3, C["at"](0, pcr, 72.0 * k), C["h"])
    return disc


# ---- the wheel and nuts ---------------------------------------------------------------------------------------

def _chaikin(pts, n=3):
    pts = [np.asarray(p, float) for p in pts]
    for _ in range(n):
        new = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            new += [0.75 * a + 0.25 * b, 0.25 * a + 0.75 * b]
        new.append(pts[-1])
        pts = new
    return [tuple(p) for p in pts]


def rim_contour(spec) -> list:
    """The rim's tyre-side contour [t, r] (t from the rim's centre plane) between the flanges' inner faces:
    WT-00031's points, scaled to the rim's width (between the flanges) and diameter (at the bead seats)."""
    W = spec["wheel"]
    x0, x1 = W["flange_inner_pt"]
    xc, kx = (x0 + x1) / 2, W["rim_width_mm"] / (x1 - x0)
    seat = W["bead_seat_pt"]
    top = max(y for x, y in W["contour_pt"] if x0 <= x <= x1)
    r_seat = W["rim_d_mm"] / 2
    pts = []
    for x, y in W["contour_pt"]:
        if x0 <= x <= x1:
            k = r_seat / seat if y <= seat else W["flange_height_mm"] / (top - seat) * 0.6   # the face to the fillet
            pts.append(((x - xc) * kx, r_seat + (y - seat) * k))
    return pts


def _wheel(C, spec) -> Solid:
    W = spec["wheel"]
    off = W["offset_mm"]
    ti, to = -W["rim_width_mm"] / 2, W["rim_width_mm"] / 2
    r_seat = W["rim_d_mm"] / 2
    r_tip = r_seat + W["flange_height_mm"]
    Fl, bar = W["flange_mm"], W["barrel_mm"]
    con = rim_contour(spec)
    outline = [(ti - Fl, r_seat - bar), (ti - Fl, r_tip - 3), (ti - Fl + 3, r_tip), (ti - 1, r_tip), (ti, r_tip - 1)]
    outline += con
    outline += [(to, r_tip - 1), (to + 1, r_tip), (to + Fl - 3, r_tip), (to + Fl, r_tip - 3), (to + Fl, r_seat - bar)]
    outline += [(t, r - bar) for t, r in reversed(con) if r <= r_seat + 0.01 and ti + 3 < t < to - 3]
    rim = _ring(C, [(t - off, r) for t, r in outline])
    # the face: the pad round the hub and the spokes' sheet, from the centre hole into the barrel
    back = [(r, s) for r, s in W["spoke_back"]]
    front = [(r, s) for r, s in W["spoke_front"]]
    r_c = W["centre_bore_mm"] / 2
    r_in = r_seat - bar + 2.0
    ext = lambda pts: pts[-1][1] + (pts[-1][1] - pts[-2][1]) / (pts[-1][0] - pts[-2][0]) * (r_in - pts[-1][0])
    face_pts = [(0.0, r_c)] + [(s, r) for r, s in back] + [(ext(back), r_in), (ext(front), r_in)] + \
        [(s, r) for r, s in reversed(front)] + [(front[0][1], r_c)]
    face = _ring(C, face_pts, seam=18.0)                 # its seam off the rim's: OCC fuses them reliably
    # windows between the spokes (ten spokes in five V pairs; the nut holes at the foot of each V)
    sp = W["spokes"]
    rad2 = lambda r, th: (r * cos(radians(th)), r * sin(radians(th)))
    spokes = None
    for k in range(sp["pairs"]):
        th = 72.0 * k
        f0 = np.array(rad2(sp["foot_r_mm"], th))
        pieces = []
        for sg in (-1, 1):
            tip = np.array(rad2(sp["rim_r_mm"] + 15, th + sg * sp["spread_deg"]))
            d = _unit(tip - f0)
            nrm = np.array([-d[1], d[0]])
            q = [f0 + nrm * sp["width_mm"] / 2, tip + nrm * sp["rim_width_mm"] / 2, tip - nrm * sp["rim_width_mm"] / 2,
                 f0 - nrm * sp["width_mm"] / 2]
            pieces.append(Polygon(*[tuple(map(float, v)) for v in q], align=None))
        d = np.array(rad2(1, th))
        nrm = np.array([-d[1], d[0]])
        a0, a1 = d * (W["pad"]["r_mm"] - 10), f0 + d * 12
        pieces.append(Polygon(*[tuple(map(float, v)) for v in (a0 + nrm * sp["foot_mm"] / 2, a1 + nrm * sp["foot_mm"] / 2,
                                                                a1 - nrm * sp["foot_mm"] / 2, a0 - nrm * sp["foot_mm"] / 2)], align=None))
        for pc in pieces:
            spokes = pc if spokes is None else spokes + pc
    windows = Circle(sp["rim_r_mm"]) - Circle(W["pad"]["r_mm"]) - spokes
    R = sp["round_mm"]
    windows = offset(offset(windows, -R), R)       # rounded corners
    keep = Circle(r_in + 5) - windows                    # the pad and spokes, kept from the face's sheet
    face = face & (_wheel_plane(C, 25.0) * extrude(keep, 60, both=True))
    wheel = rim + face
    # the centre hole, the cap's recess, the nut holes with their seats and pockets
    P = W["pad"]
    wheel -= _tube(-5, 80, 0, r_c, C["M"], C["h"])
    s_face = front[0][1]
    wheel -= _tube(s_face - P["cap_depth_mm"], 80, 0, P["cap_bore_mm"] / 2, C["M"], C["h"])
    pcr = W["pcd_mm"] / 2
    ta = tan(radians(P["nut_seat_deg"] / 2))
    for k in range(W["nuts"]):
        Q = C["at"](0, pcr, 72.0 * k)
        rh = P["hole_mm"] / 2
        wheel -= _tube(-5, 3.01, 0, rh, Q, C["h"])
        wheel -= _frame(Q + 3.0 * C["h"], C["h"]) * Cone(rh, rh + 7 * ta, 7.0, align=(_C, _C, _MIN))
        wheel -= _tube(9.99, 80, 0, 13.5, Q, C["h"])
    return wheel


def _lug_nuts(C, spec):
    W = spec["wheel"]
    N = W["lug_nut"]
    ta = tan(radians(N["seat_deg"] / 2))
    rh = W["pad"]["hole_mm"] / 2
    pcr = W["pcd_mm"] / 2
    nuts = []
    for k in range(W["nuts"]):
        Q = C["at"](0, pcr, 72.0 * k)
        s0 = 3.6
        cone = _frame(Q + s0 * C["h"], C["h"]) * Cone(rh + (s0 - 3.0) * ta - 0.05, rh + 7 * ta - 0.05, 10.0 - s0, align=(_C, _C, _MIN))
        hexa = _frame(Q + 10.0 * C["h"], C["h"], x=C["u"]) * extrude(RegularPolygon(N["hex_mm"] / sqrt(3), 6), s0 + N["length_mm"] - 10.0)
        nut = cone + hexa
        nut -= _tube(s0 - 1, s0 + N["length_mm"] + 1, 0, spec["hub"][C["axle"]]["bolt"]["d_mm"] / 2, Q, C["h"])
        nuts.append(nut)
    return Compound(nuts)


# ---- the tyre ---------------------------------------------------------------------------------------------

def tyre_section(spec) -> tuple[list, list]:
    """The tyre's outside and inside, [t, r] half outlines from the bead (t < 0) to the centre plane."""
    T, W = spec["tyre"], spec["wheel"]
    r_seat = W["rim_d_mm"] / 2 + 0.05
    r_tip = W["rim_d_mm"] / 2 + W["flange_height_mm"]
    ti = -W["rim_width_mm"] / 2 + 0.05
    R = 25.4 * T["rim_in"] / 2 + T["width_mm"] * T["aspect"]
    half = T["width_mm"] / 2
    tw = T["tread_width_mm"] / 2
    sh = T["shoulder_r_mm"]
    bw = T["bead"]["width_mm"]
    con = rim_contour(spec)
    fillet = [p for p in con if p[0] < ti + 8 and p[1] < r_tip]
    # the bead along the rim's flange face and fillet, then the sidewall over the flange, the shoulder, tread
    bead = [(ti, r_tip + 0.6), (ti, con[0][1] + 0.05)] + [(t + 0.05, r + 0.07) for t, r in fillet[1:]] + [(ti + bw, r_seat)]
    side = [(ti - 1.5, r_tip + 2.0), (ti - 9.5, r_tip + 3.5), (-half, r_seat + 0.48 * (R - r_seat)),
            (-half + 3, R - 30), (-tw - sh * 0.35, R - sh * 0.45), (-tw, R)]
    outside = [(ti + bw, r_seat)] + list(reversed(bead[1:-1])) + [(ti, r_tip + 0.6)] + _chaikin(side + [(-tw + 20, R), (0.0, R)], 3)[1:]
    sw, cr = T["sidewall_mm"], T["crown_mm"]
    inside = [(ti + bw, r_seat), (ti + bw - 1, r_tip + 1), (-half + sw - 2, r_seat + 0.48 * (R - r_seat)),
              (-half + sw + 6, R - cr - 22), (-tw + 8, R - cr), (0.0, R - cr)]
    return outside, _chaikin(inside, 3)


def _tyre(C, spec) -> Solid:
    T, W = spec["tyre"], spec["wheel"]
    off = W["offset_mm"]
    o, i = tyre_section(spec)
    full_o = o + [(-t, r) for t, r in reversed(o[:-1])]
    full_i = i + [(-t, r) for t, r in reversed(i[:-1])]
    outline = full_o + list(reversed(full_i))
    tyre = _ring(C, [(t - off, r) for t, r in outline])
    R = 25.4 * T["rim_in"] / 2 + T["width_mm"] * T["aspect"]
    g = T["grooves"]
    for t in g["t_mm"]:
        tyre -= _tube(t - off - g["width_mm"] / 2, t - off + g["width_mm"] / 2, R - g["depth_mm"], R + 5, C["M"], C["h"])
    return tyre


# ---- all parts ------------------------------------------------------------------------------------------------

def corner_parts(axle: str, side: str, spec: dict | None = None, dspec: dict | None = None, F=None) -> list:
    spec = spec or load()
    dspec = dspec or ds.load()
    C = corner(axle, side, spec, dspec, F)
    out = _hub_parts(C, spec)
    out.append((_tone_wheel(C, spec, dspec), "tone_wheel"))
    out.append((_housing(C, spec), "housing"))
    out.append((_disc(C, spec), "disc"))
    out.append((_wheel(C, spec), "wheel"))
    out.append((_lug_nuts(C, spec), "lug_nuts"))
    out.append((_tyre(C, spec), "tyre"))
    return out


def parts(axle: str | None = None, spec: dict | None = None) -> list:
    """Every part of the front or rear corners (both when axle is None), labelled <axle>_wheel_<side>_<kind>."""
    spec = spec or load()
    dspec = ds.load()
    F = ds._diff_frames(dspec)
    out = []
    for ax in ([axle] if axle else AXLES):
        for side in SIDES:
            for shape, kind in corner_parts(ax, side, spec, dspec, F):
                shape.label = f"{ax}_wheel_{side}_{kind}"
                out.append(shape)
    return out


# ---- simulation -------------------------------------------------------------------------------------------

def cage_ratio(spec: dict, axle: str) -> float:
    """The balls' (and cages') speed per hub speed, the outer ring still: (1 - d/D)/2."""
    B = spec["bearing"][axle]
    return (1 - B["ball_d_mm"] / (2 * B["pcr_mm"])) / 2


def component(spec: dict, axle: str, side: str, built: list, dccd_component: dict) -> dict:
    """One corner as a drivetrain-component/1 document (SI units): the hub with all that turns on it (bearing
    inner rings, disc, wheel, tyre, nuts), the bearing's balls and cages, the still housing."""
    C = corner(axle, side, spec)
    h = C["h"] if C["h"][0] >= 0 else -C["h"]            # every axis toward the car's right
    prefix = f"{axle}_wheel_{side}_"
    mine = [p for p in built if p.label.startswith(prefix)]
    steel = spec["simulation"]["density_kg_m3"]
    bodies = []
    for bid in ["hub", "balls", "ground"]:
        ps = [p for p in mine if BODY_OF[p.label[len(prefix):]] == bid]
        body = {"id": bid}
        if bid == "ground":
            body["fixed"] = True
        else:
            I, m = 0.0, 0.0
            for p in ps:
                rho = DENSITY.get(p.label[len(prefix):], steel) * 1e-9
                for sld in p.solids():
                    M = np.array(sld.matrix_of_inertia)
                    r = np.array(tuple(sld.center())) - C["W"]
                    dist2 = float(np.dot(np.cross(r, h), np.cross(r, h)))
                    I += (float(h @ M @ h) + sld.volume * dist2) * rho
                    m += sld.volume * rho
            body.update({"inertia": I * 1e-6, "mass": m, "axis": [round(float(x), 6) for x in h],
                         "origin": [round(float(x) / 1000, 6) for x in C["W"]]})
        body["parts"] = sorted(p.label for p in ps)
        bodies.append(body)
    T = spec["tyre"]
    return {
        "format": "drivetrain-component/1",
        "id": f"{axle}_wheel_{side}",
        "name": f"{axle.capitalize()} {side} hub, bearing, disc, wheel and tyre ({T['width_mm']}/{round(T['aspect'] * 100)}R{T['rim_in']}, 2004-2005 STi)",
        "frame": {"axis": [1, 0, 0], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; each body turns about its own `axis` through `origin`"},
        "integration": dccd_component["integration"],
        "coordinates": ["hub"],
        "bodies": bodies,
        "relations": [{"type": "ratio", "a": "balls", "b": "hub", "ratio": round(cage_ratio(spec, axle), 6)}],
        "ports": [
            {"id": "in", "type": "rotational", "body": "hub", "role": "the hub, splined on the drive shaft's BJ stub",
             "via": {"kind": "spline", "part": prefix + "hub", "outside": f"{axle} {side} drive shaft BJ"}},
            {"id": "out", "type": "rotational", "body": "hub", "role": "the tyre on the road",
             "rolling_radius_m": T["rolling_radius_mm"] / 1000,
             "via": {"kind": "shaft", "part": prefix + "tyre", "outside": "the road"}},
        ],
        "elements": [],
        "provenance": {"spec": "specs/wheels_2004_2005.yaml",
                       "documented": "tyre and wheel sizes, offset, P.C.D. (WT-2, WT-3); disc sizes (BR-2); parts (DS-6, DS-7)",
                       "estimate": "bearing insides, hub and housing shapes, the disc's hat and vanes, the wheel's spokes, the tyre's section; "
                                   "inertia from the CAD parts (tyre 1150, wheel 2700, disc 7200, steel 7850 kg/m^3)",
                       "balls": "the bearing's balls and cages, the outer ring still: (1 - d/D)/2 of the hub's speed",
                       "camber_deg": spec["alignment"]["camber_deg"][axle],
                       "wheel_centre_mm": [round(float(x), 2) for x in C["W"]]},
    }


def component_path(axle: str, side: str) -> Path:
    return ROOT / "sim" / "components" / f"{axle}_wheel_{side}.json"


def write_components(built: list | None = None) -> list[Path]:
    spec = load()
    built = built or parts(spec=spec)
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    out = []
    for axle in AXLES:
        for side in SIDES:
            p = component_path(axle, side)
            p.write_text(json.dumps(component(spec, axle, side, built, dccd_component), indent=1) + "\n", encoding="utf-8", newline="\n")
            out.append(p)
    return out
