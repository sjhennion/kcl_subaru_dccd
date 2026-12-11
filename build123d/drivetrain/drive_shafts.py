"""Front and rear drive shafts (2004-2005 STi): CAD parts and their simulation components.

specs/drive_shafts_2004_2005.yaml. Each shaft: a DOJ (double offset joint) at the differential, its race's
stem splined into the side gear (rear) or face cam (front) through the side seal; a solid shaft; a BJ
(Birfield joint) at the hub, its stub in the hub. Both joints are built at the angle the shaft stands at,
as constant-velocity joints sit: the balls in the plane that halves the angle between the race and the
shaft, held there by the cage.

DOJ: the race is a cylinder with six straight grooves, so it lets the shaft slide (plunge); the inner race's
six grooves are straight too; the cage's outer sphere (on the race's lands) and inner sphere (on the inner
race) have their centres either side of the balls' plane. BJ: the race's inside is a sphere with six grooves
on arcs whose centre lies toward the mouth, the inner race's on arcs whose centre lies toward the stub, so
the tracks open toward the mouth and the cage holds the balls in the halving plane.

Where things sit (DCCD frame, mm): the DOJ's stem shoulder just outside the differential's seal, the BJ's
stub end just inside the hub's face, the hubs from the treads and the wheels' offset. The shaft's length
between the joints' centres (the documented bare length plus the boots' reach) fixes where the DOJ's
centre sits in its race; layout() returns it and the tests check it is inside the joint's travel.
"""
import json
from math import cos, radians, sin, sqrt
from pathlib import Path

import numpy as np
import yaml
from build123d import Box, Edge, Location, Plane, Polyline, Solid, Sphere, Torus, Wire, Axis, make_face, revolve

from drivetrain import clutch_housing, front_diff, rear_diff

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "drive_shafts_2004_2005.yaml"
WHEELS_SPEC = ROOT / "specs" / "wheels_2004_2005.yaml"
AXLES = ("front", "rear")
SIDES = {"left": -1, "right": 1}

_KIND = {   # part kind -> (colour, evidence level, note)
    "doj_outer_race": ((0.62, 0.64, 0.68), "documented", "DOJ outer race (DOJ87: 87 mm across, service manual 2004 DS-3, DS-4) with its stem into the differential (DI-22, DI-24); six straight grooves; proportions from DS-00199 / DS-00224, insides estimated"),
    "doj_inner_race": ((0.80, 0.55, 0.25), "estimate", "DOJ inner race: a sphere with six straight grooves, splined on the shaft (DS-7 (5)); sizes estimated"),
    "doj_cage": ((0.85, 0.78, 0.35), "estimate", "DOJ cage (DS-7 (7)): outer and inner spheres with offset centres, six windows; sizes estimated"),
    "doj_balls": ((0.90, 0.90, 0.92), "documented", "DOJ balls, six (service manual 2004 DS-7 (6)); size from DS-00199 (B)"),
    "doj_snap_ring": ((0.30, 0.30, 0.32), "documented", "Snap ring holding the DOJ's inner race on the shaft (DS-7 (4)); size estimated"),
    "doj_circlip": ((0.30, 0.30, 0.32), "documented", "Circlip in the DOJ race's mouth, keeping the cage in (DS-7 (8)); size estimated"),
    "stem_circlip": ((0.30, 0.30, 0.32), "documented", "Circlip on the stem's end, holding it in the differential (DS-7 (1)); size estimated"),
    "doj_baffle_plate": ((0.45, 0.47, 0.50), "documented", "Baffle plate on the DOJ's stem (DS-7 (2)); size from DS-00224"),
    "boot_band_": ((0.72, 0.74, 0.78), "documented", "Boot band (DS-6 (8), DS-7 (9)); size estimated"),
    "boot_doj": ((0.12, 0.12, 0.13), "documented", "DOJ boot (DS-7 (10)): convolutions and length estimated (drawn in DS-00199 / DS-00224). Drawn still: it is round about its bent axis"),
    "boot_bj": ((0.12, 0.12, 0.13), "documented", "BJ boot (DS-7 (11)): convolutions and length estimated (drawn in DS-00199 / DS-00224). Drawn still: it is round about its bent axis"),
    "shaft": ((0.40, 0.42, 0.46), "documented", "Shaft: front 28 mm, 250 mm between the boots' bands (service manual 2004 DS-3); rear 25 mm, 295.2 mm, one identification ring (DS-4); splined ends (splines not drawn)"),
    "bj_outer_race": ((0.62, 0.64, 0.68), "documented", "BJ outer race and stub (front BJ92, rear BJ87: 92 and 87 mm across, DS-3, DS-4): the hub spline, thread and pilot from DS-00199 / DS-00224; six arc grooves, insides estimated"),
    "bj_inner_race": ((0.80, 0.55, 0.25), "estimate", "BJ inner race: a sphere with six arc grooves, splined on the shaft; sizes estimated"),
    "bj_cage": ((0.85, 0.78, 0.35), "estimate", "BJ cage: a spherical shell with six windows; sizes estimated"),
    "bj_balls": ((0.90, 0.90, 0.92), "estimate", "BJ balls, six; size from DS-00199 (B)"),
    "bj_circlip": ((0.30, 0.30, 0.32), "estimate", "Circlip holding the BJ's inner race on the shaft; size estimated"),
    "bj_baffle_plate": ((0.45, 0.47, 0.50), "documented", "Baffle plate on the BJ's back (DS-6 (13), DS-7 (13)); drawn in DS-00199"),
}
PREFIXES = [f"{a}_drive_shaft_{s}_" for a in AXLES for s in SIDES]
COLOURS = {p + k: c for p in PREFIXES for k, (c, _, _) in _KIND.items()}
EVIDENCE = {p + k: (lvl, note) for p in PREFIXES for k, (_, lvl, note) in _KIND.items()}

# The simulation bodies, by part kind: each turns about its own axis (the race's, the shaft's, or the line
# halving the angle between them for the cages and balls). The boots stay still (they are round about their
# bent axis, so turning them shows nothing; their mass is small).
BODY_OF = {"doj_outer_race": "doj", "stem_circlip": "doj", "doj_baffle_plate": "doj", "doj_circlip": "doj",
           "boot_band_doj_large": "doj",
           "doj_cage": "doj_cage", "doj_balls": "doj_cage",
           "shaft": "shaft", "doj_inner_race": "shaft", "doj_snap_ring": "shaft", "bj_inner_race": "shaft",
           "bj_circlip": "shaft", "boot_band_doj_small": "shaft", "boot_band_bj_small": "shaft",
           "bj_cage": "bj_cage", "bj_balls": "bj_cage",
           "bj_outer_race": "bj", "bj_baffle_plate": "bj", "boot_band_bj_large": "bj",
           "boot_doj": "ground", "boot_bj": "ground"}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _frame(origin, z, x=None) -> Location:
    """A location whose local Z is `z` at `origin` (any X across it unless given)."""
    z = _unit(z)
    if x is None:
        x = np.cross(z, (0, 1, 0)) if abs(z[1]) < 0.9 else np.cross(z, (1, 0, 0))
    x = _unit(np.asarray(x, float) - np.dot(x, z) * z)
    return Location(Plane(origin=tuple(map(float, origin)), x_dir=tuple(map(float, x)), z_dir=tuple(map(float, z))))


def _turned(points, origin, axis) -> Solid:
    """A solid of revolution from [z, r] points (closed through the axis), its local Z along `axis`."""
    pts = [(z, r) for z, r in points]
    pts = [(pts[0][0], 0.0)] + pts + [(pts[-1][0], 0.0)]
    s = revolve(make_face(Polyline(*[(r, 0, z) for z, r in pts], close=True)), Axis.Z, 360)
    return _frame(origin, axis) * s


def _tube(t0, t1, r0, r1, origin, axis) -> Solid:
    """An annulus (or a rod when r0 is 0) from t0 to t1 along `axis` from `origin`."""
    s = _turned([(t0, r1), (t1, r1)], origin, axis)
    return s - _turned([(t0 - 1, r0), (t1 + 1, r0)], origin, axis) if r0 > 0 else s


def _slab(centre, axis, half) -> Solid:
    """A thick plate across `axis`, `half` either side of `centre`."""
    return _frame(centre, axis) * Box(400, 400, 2 * half)


def _sphere(centre, r, axis=(0, 0, 1)) -> Solid:
    """A sphere with its poles along `axis` (a part's own axis: the poles then fall where the part is cut
    away, and its seam between the balls, which keeps the booleans clean)."""
    return _frame(centre, axis) * Sphere(r)


# ---- where everything sits ---------------------------------------------------------------------------------

def _diff_frames(spec):
    """Per axle: the differential's axle (y, z), its centre along X, its seals' faces (distance from the
    centre), and the hubs' axis (y, z) and centre along X."""
    fd, ch, rd = front_diff.load(), clutch_housing.load(), rear_diff.load()
    rl = rear_diff.layout(rd)
    ya_r, za_r = rl["axle"]
    hs = rd["housing"]
    rear_seal = hs["box"]["half_width_mm"] + hs["side_retainer"]["flange"]["thickness_mm"] + hs["side_retainer"]["seal_boss"]["length_mm"]
    front_seal = ch["clutch_housing"]["retainer_bosses"]["to_x_mm"] + ch["side_retainers"]["flange"]["thickness_mm"]
    P = fd["placement"]
    return {
        "front": {"axle": (P["axle_y_mm"], P["axle_z_mm"]), "centre_x": 0.0, "seal": front_seal,
                  "hub": (P["axle_y_mm"], za_r - spec["car"]["wheelbase_mm"])},
        "rear": {"axle": (ya_r, za_r), "centre_x": rl["case_x"], "seal": rear_seal, "hub": (ya_r, za_r)},
        "front_diff": fd, "rear_diff": rd, "rear_layout": rl,
    }


def hub_frame(spec: dict, axle: str, side: str, F: dict | None = None) -> dict:
    """The corner's frame: W the wheel's centre (the rim's centre plane on the hub's axis), h the hub's axis
    outboard, u up in the wheel's plane, f forward, M the wheel's mounting face (W + offset along h).
    The car's up and forward lie in the YZ plane, square to the line through the front and rear hubs (the
    ground is level under same-size tyres); the camber (specs/wheels_2004_2005.yaml) tilts h and u about f,
    the top of the wheel inward when it is negative."""
    F = F or _diff_frames(spec)
    s, car = SIDES[side], spec["car"]
    (yf, zf), (yr, zr) = F["front"]["hub"], F["rear"]["hub"]
    fwd = _unit((0.0, yf - yr, zf - zr))
    up = np.array([0.0, -fwd[2], fwd[1]])
    if up[1] < 0:
        up = -up
    g = -radians(yaml.safe_load(WHEELS_SPEC.read_text(encoding="utf-8"))["alignment"]["camber_deg"][axle])
    x = np.array([1.0, 0.0, 0.0])
    h = s * cos(g) * x + sin(g) * up
    u = -s * sin(g) * x + cos(g) * up
    yh, zh = F[axle]["hub"]
    W = np.array([F[axle]["centre_x"] + s * car["tread_mm"][axle] / 2, yh, zh])
    return {"W": W, "h": h, "u": u, "f": fwd, "up": up, "M": W + car["wheel_offset_mm"] * h, "s": s}


def _stem_stretches(spec, axle, side, F):
    """The stem inside the differential: [(x where the stretch ends, its radius)] going inward, and the
    stem's end x (world)."""
    s, st = SIDES[side], spec["stem"]
    cx = F[axle]["centre_x"]
    if axle == "front":
        D = F["front_diff"]["differential"]
        S, back, fx = D["scale_mm_per_pt"], F["front_diff"]["hypoid"]["gear"]["back_z_mm"], D["drawing"]["flange_x_pt"]
        X = lambda x_pt: back + (x_pt - fx) * S
        cam, hub = D["cams"][side], D[f"hub_{side}"]
        hub_out = X((min if s < 0 else max)(p[0] for p in hub["outline_pt"]))
        # the cam's spline bore: from its outline's first point (its outer end) to its inner outline's last
        cam_out, cam_in = X(cam["outline_pt"][0][0]), X(cam["inner_pt"][-1][0])
        fs = st["front"]
        end = cam_in + s * fs["end_gap_mm"]
        return [(hub_out, st["seal_r_mm"]), (cam_out, fs["hub_r_mm"]), (end, fs["spline_r_mm"])], end
    rs = st["rear"]
    spl = cx + s * rs["spline_from_case_centre_mm"]
    end = cx + s * rs["end_from_case_centre_mm"]
    return [(spl, st["seal_r_mm"]), (end, rs["spline_r_mm"])], end


def layout(spec: dict, axle: str, side: str, F: dict | None = None) -> dict:
    F = F or _diff_frames(spec)
    s, f = SIDES[side], F[axle]
    car, d, st = spec["car"], spec["doj"], spec["stem"]
    bj = spec["bj"][axle]
    ya, za = f["axle"]
    yh, zh = f["hub"]
    cx = f["centre_x"]
    a = np.array([s, 0.0, 0.0])                          # outboard, along the axle and the hub
    neck = spec["stem"][f"{axle}_neck_mm"]
    neck_len = -min(v for v, _ in neck)
    seal_x = cx + s * f["seal"]
    v0 = np.array([seal_x + s * (st["gap_to_seal_mm"] + st["baffle_plate"]["thickness_mm"] + neck_len), ya, za])
    H = hub_frame(spec, axle, side, F)
    h = H["h"]                                           # the hub's axis: the BJ's race and stub turn on it
    w_end = bj["outline_mm"][-1][0]
    j_bj = H["M"] - (car["stub_inside_hub_face_mm"] + w_end) * h
    sh = spec["shaft"][axle]
    L = d["boot"]["joint_to_band_mm"] + sh["bare_mm"] + bj["boot"]["joint_to_band_mm"]
    dv = j_bj - v0                                       # the DOJ's centre: on the axle, L from the BJ's
    k = float(np.dot(dv, a))
    disc = k * k - float(np.dot(dv, dv)) + L * L
    if disc < 0:
        raise ValueError(f"drive shafts: {axle} {side}: the shaft cannot reach the hub")
    plunge = k - sqrt(disc)
    j_doj = v0 + plunge * a
    b = _unit(j_bj - j_doj)
    stretches, stem_end = _stem_stretches(spec, axle, side, F)
    return {"a": a, "b": b, "v0": v0, "j_doj": j_doj, "j_bj": j_bj, "L": L, "plunge": plunge, "seal_x": seal_x,
            "h": h, "hub": H, "neck": neck, "stretches": stretches, "stem_end": stem_end,
            "angle_deg": float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1, 1)))),
            "bj_angle_deg": float(np.degrees(np.arccos(np.clip(np.dot(h, b), -1, 1))))}


# ---- the joints' insides ----------------------------------------------------------------------------------

def _plane_dirs(n, k, count=6, phase=30.0):
    """The k-th ball's direction in the plane across `n`."""
    u = _unit(np.cross(n, (0, 1, 0)) if abs(n[1]) < 0.9 else np.cross(n, (1, 0, 0)))
    w = np.cross(n, u)
    t = radians(phase + 360.0 * k / count)
    return cos(t) * u + sin(t) * w


def _doj_balls(J, a, b, pcr):
    """DOJ: each ball in the halving plane, pcr from both axes (its grooves are straight along each)."""
    n = _unit(a + b)
    out = []
    for k in range(6):
        e = _plane_dirs(n, k)
        r = pcr / sqrt(1 - float(np.dot(e, a)) ** 2)
        out.append(J + r * e)
    return out


def _bj_balls(J, a, b, pcr, e):
    """BJ: each ball in the halving plane where its outer track (an arc of radius rho about J - e a) and its
    inner track (about J + e b) cross."""
    n = _unit(a + b)
    rho2 = pcr * pcr + e * e
    out = []
    for k in range(6):
        d = _plane_dirs(n, k)
        c = float(np.dot(d, a))
        r = -e * c + sqrt(e * e * c * c + rho2 - e * e)
        out.append(J + r * d)
    return out


def _turned_rod(length, r) -> Solid:
    return revolve(make_face(Polyline((0, 0, 0), (r, 0, 0), (r, 0, length), (0, 0, length), close=True)), Axis.Z, 360)


def _arc_grooves(shape, balls, J, axis, centre, rho, r):
    """Cut six arc grooves: each a ring of radius rho about `centre` (on the axis) in the plane holding the
    axis and its ball, clipped to the ball's neighbourhood."""
    for P in balls:
        radial = P - J - float(np.dot(P - J, axis)) * axis
        t = _unit(np.cross(axis, radial))
        ring = _frame(centre, t, x=axis) * Torus(rho, r)
        clip = _frame(P, axis, x=radial) * Box(2 * (r + 2.5), 2 * (r + 2.5), 52)
        shape = shape - (ring & clip)
    return shape


def _boot(J, big, small, cuff_big, conv_end, cuff_small, r_big_in, r_small_in, B):
    """A boot from its big cuff (on the race, along `big` from J) to its small cuff (on the shaft, along
    `small`): sections round a centreline that bends from one axis to the other over the convolutions, lofted
    ruled through the outer and the inner surface."""
    wall, sc = B["wall_mm"], B["small_cuff"]
    t0, t1 = cuff_big
    t2, t3 = cuff_small
    big_out, small_out = r_big_in + wall + 0.8, r_small_in + sc["wall_mm"]
    knots = [big_out]
    for c, rr in zip(B["crests_r_mm"], B["roots_r_mm"]):
        knots += [c, rr]
    knots.append(small_out)
    n_int = len(knots) - 1
    samples = []                                        # (t, outer r): cosine-smoothed between the knots
    for i in range(n_int):
        for j in range(4):
            u = j / 4
            ta = t1 + (t2 - t1) * (i + u) / n_int
            samples.append((ta, knots[i] + (knots[i + 1] - knots[i]) * (1 - cos(np.pi * u)) / 2))
    samples.append((t2, small_out))

    def bent(t):
        w = 0.0 if t <= t1 else 1.0 if t >= t2 else (t - t1) / (t2 - t1)
        w = w * w * (3 - 2 * w)                          # smooth start and end
        n = _unit((1 - w) * big + w * small)
        return J + t * n, n

    def loft(rows):
        ws = []
        for t, r in rows:
            c, n = bent(t)
            ws.append(Wire([Edge.make_circle(r, Plane(origin=tuple(map(float, c)), z_dir=tuple(map(float, n))))]))
        return Solid.make_loft(ws, ruled=True)

    outer = [(t0, big_out), (t1, big_out)] + samples[1:] + [(t3, small_out)]
    inner = [(t0 - 0.5, r_big_in), (t1, r_big_in)]
    inner += [(t, max(r - wall, r_small_in)) for t, r in samples[1:-1]]
    inner += [(t2, r_small_in), (t3 + 0.5, r_small_in)]
    return loft(outer) - loft(inner)


# ---- one shaft ----------------------------------------------------------------------------------------------

def shaft_parts(spec: dict, axle: str, side: str, F: dict | None = None) -> list[tuple[Solid, str]]:
    Lo = layout(spec, axle, side, F)
    s = SIDES[side]
    a, b, v0, Jd, Jb, L = Lo["a"], Lo["b"], Lo["v0"], Lo["j_doj"], Lo["j_bj"], Lo["L"]
    d, bj, st, sh = spec["doj"], spec["bj"][axle], spec["stem"], spec["shaft"][axle]
    over = spec["shaft"]["spline_over_mm"]
    r_sh = sh["d_mm"] / 2
    r_sp = r_sh + over                                    # the ends' splines
    out = []
    pv = Lo["plunge"]

    # DOJ outer race and stem, along a from the race's back face (v 0); the stem's stretches go inward.
    R = d["od_mm"] / 2
    g0, g1 = d["boot_groove"]["v_mm"]
    rg = R - d["boot_groove"]["depth_mm"]
    prof = [(v, r) for v, r in reversed(Lo["neck"])]      # neck, from its inner end out to the race
    prof = [(prof[0][0], st["seal_r_mm"])] + prof + [(2, R), (g0, R), (g0, rg), (d["length_mm"], rg)]
    race = _turned(prof, v0, a)
    stem_v = lambda x: (x - v0[0]) * s                   # world x on the axle -> v
    v_prev = prof[0][0]
    for x_end, r in Lo["stretches"]:
        v_end = stem_v(x_end)
        race += _tube(v_end, v_prev + 0.01, 0, r, v0, a)
        v_prev = v_end
    v_tip = stem_v(Lo["stem_end"])
    race -= _tube(v_tip - 1, v_tip + 1.2, 0, Lo["stretches"][-1][1], v0, a) - \
        _turned([(v_tip + 1.2, Lo["stretches"][-1][1]), (v_tip, Lo["stretches"][-1][1] - 1.0)], v0, a)   # the chamfer
    sc = st["circlip"]
    r_spl = Lo["stretches"][-1][1]
    vc = v_tip + sc["from_end_mm"]
    race -= _tube(vc, vc + sc["wire_mm"] + 0.1, r_spl - 1.2, r_spl + 1, v0, a)
    out.append((_tube(vc + 0.05, vc + 0.05 + sc["wire_mm"], r_spl - 1.15, r_spl - 0.1, v0, a), "stem_circlip"))
    # the inside: the lands' bore, the six straight grooves, the circlip's groove
    race -= _tube(d["floor_mm"], d["length_mm"] + 1, 0, d["land_r_mm"], v0, a)
    balls = _doj_balls(Jd, a, b, d["pcr_mm"])
    rb = d["ball_d_mm"] / 2
    for P in balls:
        vp = float(np.dot(P - v0, a))
        race -= _frame(P + (d["floor_mm"] - vp) * a, a) * _turned_rod(d["length_mm"] + 1 - d["floor_mm"], rb + 0.05)
    c = d["circlip"]
    race -= _tube(c["v_mm"] - c["wire_mm"] / 2 - 0.05, c["v_mm"] + c["wire_mm"] / 2 + 0.05, d["land_r_mm"] - 0.1, d["land_r_mm"] + 1.2, v0, a)
    out.append((race, "doj_outer_race"))
    out.append((_tube(c["v_mm"] - c["wire_mm"] / 2, c["v_mm"] + c["wire_mm"] / 2, d["land_r_mm"] - c["proud_mm"], d["land_r_mm"] + 1.15, v0, a), "doj_circlip"))
    bp = st["baffle_plate"]
    vb = prof[0][0]
    out.append((_tube(vb - bp["thickness_mm"], vb, st["seal_r_mm"] + 0.05, bp["od_mm"] / 2, v0, a), "doj_baffle_plate"))

    # DOJ cage, inner race, balls (t along b from the joint's centre)
    n = _unit(a + b)
    cg, ir = d["cage"], d["inner_race"]
    cage = (_sphere(Jd + cg["offset_mm"] * n, cg["outer_r_mm"], n) & _slab(Jd, n, cg["half_width_mm"])) - _sphere(Jd - cg["offset_mm"] * n, cg["inner_r_mm"], n)
    out.append((_windows_at(cage, balls, Jd, n, d["ball_d_mm"], cg["window_mm"]), "doj_cage"))
    inner = (_sphere(Jd - cg["offset_mm"] * b, ir["sphere_r_mm"], b) & _slab(Jd, b, ir["half_width_mm"]))
    inner -= _tube(-30, 30, 0, r_sp + 0.05, Jd, b)
    for P in balls:
        tp = float(np.dot(P - Jd, b))
        inner -= _frame(P - (tp + 20) * b, b) * _turned_rod(40, rb + 0.05)
    out.append((inner, "doj_inner_race"))
    out.append((_balls(balls, rb), "doj_balls"))
    sr = d["snap_ring"]
    t_sr = -ir["half_width_mm"] - 0.05
    out.append((_tube(t_sr - sr["wire_mm"], t_sr, r_sp - 1.2 + 0.05, sr["od_mm"] / 2, Jd, b), "doj_snap_ring"))

    # Shaft: along b from the DOJ's centre; the BJ's centre at L.
    ir_b = bj["inner_sphere_r_mm"]
    hw_b = bj["cage_half_width_mm"] + 1
    w = spec["shaft"]["circlip"]["wire_mm"]
    t_s0 = t_sr - sr["wire_mm"] - 1.5
    t_c = L + hw_b + 0.05
    prof = [(t_s0, r_sp - 0.7), (t_s0 + 0.7, r_sp), (t_sr - sr["wire_mm"] - 0.05, r_sp), (t_sr - sr["wire_mm"] - 0.05, r_sp - 1.2),
            (t_sr + 0.05, r_sp - 1.2), (t_sr + 0.05, r_sp), (ir["half_width_mm"] + 1, r_sp), (ir["half_width_mm"] + 2, r_sh),
            (L - hw_b - 2, r_sh), (L - hw_b - 1, r_sp), (t_c, r_sp), (t_c, r_sp - 1.2), (t_c + w + 0.1, r_sp - 1.2),
            (t_c + w + 0.1, r_sp), (t_c + w + 1.0, r_sp), (t_c + w + 1.7, r_sp - 0.7)]
    shaft = _turned(prof, Jd, b)
    idr = sh.get("id_ring")
    if idr:
        tr = d["boot"]["joint_to_band_mm"] + d["boot"]["band"]["width_mm"] / 2 + idr["from_doj_band_mm"]
        shaft += _tube(tr - idr["width_mm"] / 2, tr + idr["width_mm"] / 2, r_sh - 0.5, idr["d_mm"] / 2, Jd, b)
    out.append((shaft, "shaft"))
    out.append((_tube(t_c + 0.05, t_c + w, r_sp - 1.15, r_sp + 2.0, Jd, b), "bj_circlip"))

    ha = Lo["h"]
    # BJ: race and stub along the hub's axis h from the joint's centre (w), the cavity, the arc grooves; inner race, cage, balls.
    e, pcr = bj["track_offset_mm"], bj["pcr_mm"]
    rho = sqrt(pcr * pcr + e * e)
    rbb = bj["ball_d_mm"] / 2
    race = _turned(bj["outline_mm"], Jb, ha)
    race -= _sphere(Jb, bj["outer_sphere_r_mm"], ha) & _frame(Jb + (bj["cavity_to_w_mm"] - 60) / 2 * ha, ha) * Box(200, 200, 60 + bj["cavity_to_w_mm"])
    bballs = _bj_balls(Jb, ha, b, pcr, e)
    race = _arc_grooves(race, bballs, Jb, ha, Jb - e * ha, rho, rbb + 0.05)
    out.append((race, "bj_outer_race"))
    bpl = bj["baffle_plate"]
    shoulder = next(r for w_, r in bj["outline_mm"] if w_ > bpl["w_mm"])
    out.append((_tube(bpl["w_mm"] + 0.05, bpl["w_mm"] + 0.05 + bpl["thickness_mm"], shoulder + 0.05, bpl["od_mm"] / 2, Jb, ha), "bj_baffle_plate"))
    inner = _sphere(Jb, ir_b, b) & _slab(Jb, b, bj["cage_half_width_mm"] + 1)
    inner -= _tube(-30, 30, 0, r_sp + 0.05, Jb, b)
    inner = _arc_grooves(inner, bballs, Jb, b, Jb + e * b, rho, rbb + 0.05)
    out.append((inner, "bj_inner_race"))
    nb = _unit(ha + b)
    cage = (_sphere(Jb, bj["outer_sphere_r_mm"] - 0.2, nb) - _sphere(Jb, ir_b + 0.2, nb)) & _slab(Jb, nb, bj["cage_half_width_mm"])
    out.append((_windows_at(cage, bballs, Jb, nb, bj["ball_d_mm"], bj["window_mm"]), "bj_cage"))
    out.append((_balls(bballs, rbb), "bj_balls"))

    # Boots and bands. DOJ: from the race's groove (along a) to the shaft (along b); BJ: from its mouth seat
    # (along -h) to the shaft (along -b), its distances from the BJ's centre.
    B, bd = d["boot"], d["boot"]["band"]
    tb = B["joint_to_band_mm"]
    sc_len = B["small_cuff"]["length_mm"]
    r_cuff = rg + 0.02
    out.append((_boot(Jd, a, b, (g0 - pv, g1 - pv), None, (tb - sc_len / 2, tb + sc_len / 2), r_cuff, r_sh + 0.02, B), "boot_doj"))
    big_out = r_cuff + B["wall_mm"] + 0.8
    vm = (g0 + g1) / 2
    out.append((_tube(vm - bd["width_mm"] / 2, vm + bd["width_mm"] / 2, big_out + 0.02, big_out + 0.02 + bd["thickness_mm"], v0, a), "boot_band_doj_large"))
    so = r_sh + 0.02 + B["small_cuff"]["wall_mm"]
    out.append((_tube(tb - bd["width_mm"] / 2, tb + bd["width_mm"] / 2, so + 0.02, so + 0.02 + bd["thickness_mm"], Jd, b), "boot_band_doj_small"))
    B, bd = bj["boot"], bj["boot"]["band"]
    tb = B["joint_to_band_mm"]
    sc_len = B["small_cuff"]["length_mm"]
    m0, m1 = -bj["outline_mm"][1][0], -bj["outline_mm"][0][0]        # the mouth's seat, from the centre inward
    r_cuff = bj["outline_mm"][0][1] + 0.02
    out.append((_boot(Jb, -ha, -b, (m0, m1), None, (tb - sc_len / 2, tb + sc_len / 2), r_cuff, r_sh + 0.02, B), "boot_bj"))
    big_out = r_cuff + B["wall_mm"] + 0.8
    wm = -(m0 + m1) / 2
    out.append((_tube(wm - bd["width_mm"] / 2, wm + bd["width_mm"] / 2, big_out + 0.02, big_out + 0.02 + bd["thickness_mm"], Jb, ha), "boot_band_bj_large"))
    so = r_sh + 0.02 + B["small_cuff"]["wall_mm"]
    out.append((_tube(L - tb - bd["width_mm"] / 2, L - tb + bd["width_mm"] / 2, so + 0.02, so + 0.02 + bd["thickness_mm"], Jd, b), "boot_band_bj_small"))
    return out


def _windows_at(cage, balls, J, n, ball_d, length):
    """Cut the cage's six windows: each the ball's width along n, `length` round, through the wall."""
    for P in balls:
        d = P - J
        radial = d - float(np.dot(d, n)) * n
        cage = cage - _frame(P, radial, x=n) * Box(ball_d + 0.1, length, 30)
    return cage


def _balls(centres, r):
    from build123d import Compound
    return Compound([_sphere(P, r) for P in centres])


def parts(axle: str | None = None, spec: dict | None = None) -> list[Solid]:
    """Every part of the front or rear shafts (both when axle is None), labelled
    <axle>_drive_shaft_<side>_<kind>."""
    spec = spec or load()
    F = _diff_frames(spec)
    out = []
    for ax in ([axle] if axle else AXLES):
        for side in SIDES:
            for shape, kind in shaft_parts(spec, ax, side, F):
                shape.label = f"{ax}_drive_shaft_{side}_{kind}"
                out.append(shape)
    return out


# ---- simulation ---------------------------------------------------------------------------------------------

def component(spec: dict, axle: str, side: str, built: list, dccd_component: dict) -> dict:
    """One drive shaft as a drivetrain-component/1 document (SI units): the DOJ's race, its cage, the shaft,
    the BJ's cage and race, each turning about its own axis at the same speed (constant-velocity joints)."""
    Lo = layout(spec, axle, side)
    a, b, h = Lo["a"], Lo["b"], Lo["h"]
    pos = lambda v: v if v[0] >= 0 else -v               # every axis toward the car's right, as the differentials'
    n_d, n_b = _unit(a + b), _unit(h + b)
    axes = {"doj": (pos(a), Lo["j_doj"]), "doj_cage": (pos(n_d), Lo["j_doj"]), "shaft": (pos(b), Lo["j_doj"]),
            "bj_cage": (pos(n_b), Lo["j_bj"]), "bj": (pos(h), Lo["j_bj"])}
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    prefix = f"{axle}_drive_shaft_{side}_"
    mine = [p for p in built if p.label.startswith(prefix)]
    bodies = []
    for bid in ["doj", "doj_cage", "shaft", "bj_cage", "bj", "ground"]:
        ps = [p for p in mine if BODY_OF[p.label[len(prefix):]] == bid]
        body = {"id": bid}
        if bid == "ground":
            body["fixed"] = True
        else:
            ax, o = axes[bid]
            I, m = 0.0, 0.0
            for p in ps:
                M = np.array(p.matrix_of_inertia)            # about the part's centre of mass (mm^5)
                cm = np.array(tuple(p.center()))
                r = cm - o
                dist2 = float(np.dot(np.cross(r, ax), np.cross(r, ax)))
                I += float(ax @ M @ ax) + p.volume * dist2
                m += p.volume
            body.update({"inertia": I * rho * 1e-6, "mass": m * rho, "axis": [round(float(x), 6) for x in ax],
                         "origin": [round(float(x) / 1000, 6) for x in o]})
        body["parts"] = sorted(p.label for p in ps)
        bodies.append(body)
    inner = "face cam" if axle == "front" else "side gear"
    return {
        "format": "drivetrain-component/1",
        "id": f"{axle}_axle_{side}",
        "name": f"{axle.capitalize()} {side} drive shaft: DOJ{spec['doj']['od_mm']} + BJ{spec['bj'][axle]['od_mm']} (2004-2005 STi)",
        "frame": {"axis": [1, 0, 0], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; each body turns about its own `axis` through `origin`"},
        "integration": dccd_component["integration"],
        "coordinates": ["doj"],
        "bodies": bodies,
        "relations": [{"type": "ratio", "a": "doj", "b": k, "ratio": 1} for k in ("doj_cage", "shaft", "bj_cage", "bj")],
        "ports": [
            {"id": "in", "type": "rotational", "body": "doj", "role": f"the DOJ's stem, splined into the differential's {inner}",
             "via": {"kind": "spline", "part": prefix + "doj_outer_race", "outside": f"{axle} differential {side} {inner}"}},
            {"id": "out", "type": "rotational", "body": "bj", "role": "the BJ's stub, splined into the hub",
             "via": {"kind": "spline", "part": prefix + "bj_outer_race", "outside": f"{axle} {side} hub"}},
        ],
        "elements": [],
        "provenance": {"spec": "specs/drive_shafts_2004_2005.yaml",
                       "documented": "joint sizes, shaft diameter and bare length (service manual 2004 DS-3, DS-4); parts (DS-6, DS-7)",
                       "estimate": "the hubs' places, the joints' insides, the boots; inertia from the CAD parts (steel)",
                       "angle_deg": round(Lo["angle_deg"], 2), "bj_angle_deg": round(Lo["bj_angle_deg"], 2), "plunge_mm": round(Lo["plunge"], 2),
                       "joint_centres_mm": [[round(float(x), 2) for x in Lo["j_doj"]], [round(float(x), 2) for x in Lo["j_bj"]]]},
    }


def component_path(axle: str, side: str) -> Path:
    return ROOT / "sim" / "components" / f"{axle}_axle_{side}.json"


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


if __name__ == "__main__":
    sp = load()
    for ax in AXLES:
        for sd in SIDES:
            Lo = layout(sp, ax, sd)
            print(ax, sd, "plunge", round(Lo["plunge"], 1), "angle", round(Lo["angle_deg"], 2), "L", round(Lo["L"], 1))
