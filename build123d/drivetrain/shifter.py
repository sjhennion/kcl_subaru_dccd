"""Shift and select mechanism of the 2004-2005 STi 6MT: fork rods and forks, shifter arms, the striking rod with its
interlock arms and blocks, the selector arms on the shifter arm shaft, the neutral set spring and the detent plungers.

specs/shifter_2004_2005.yaml says what each part does and where the positions come from. Every part is drawn in
neutral; `shifts` gives, for each gear, what slides (the selected rod with its fork, arm and sleeve, and the striking
rod with what it carries) and what turns (the striking rod's parts about its axis, the shifter arm shaft's about its
own), for the viewer. Nothing here turns with the drivetrain: the simulation does not see these parts.
"""
from math import atan2, cos, degrees, hypot, radians, sin
from pathlib import Path

import yaml
from build123d import Align, Box, Cylinder, Polyline, Pos, Rot, Solid, Sphere, Torus, extrude, make_face

from dccd.dccd_0405.details import annulus
from drivetrain import gearbox

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "shifter_2004_2005.yaml"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)
KEYS = ["12", "34", "56", "R"]                       # the fork rods, as the synchronisers are named
GEAR_KEY = {"1": "12", "2": "12", "3": "34", "4": "34", "5": "56", "6": "56", "R": "R"}

COLOURS = {
    "shifter_fork_rod_": (0.70, 0.72, 0.75),
    "shifter_fork_": (0.78, 0.80, 0.83),             # aluminium die castings
    "shifter_arm_": (0.42, 0.44, 0.47),
    "shifter_striking_rod": (0.70, 0.72, 0.75),
    "shifter_interlock_arm": (0.85, 0.55, 0.20),
    "shifter_reverse_interlock_arm": (0.85, 0.55, 0.20),
    "shifter_interlock_block": (0.30, 0.55, 0.75),
    "shifter_reverse_interlock_block": (0.30, 0.55, 0.75),
    "shifter_selector_arm_": (0.42, 0.44, 0.47),
    "shifter_arm_shaft": (0.70, 0.72, 0.75),
    "shifter_arm_shaft_seal": (0.12, 0.12, 0.13),
    "shifter_support": (0.50, 0.51, 0.53),
    "shifter_neutral_set_spring": (0.25, 0.25, 0.27),
    "shifter_plunger_": (0.55, 0.56, 0.58),
    "shifter_plunger_ball_": (0.80, 0.81, 0.83),
    "shifter_plunger_spring_": (0.25, 0.25, 0.27),
    "shifter_plunger_plug_": (0.35, 0.36, 0.38),
}
_HOW = "service manual 6MT-7 to 6MT-13 (MT-00897 to MT-00901), parts MT-00980"
_WHERE = ("placed beside the gears (the plate's three bosses, sWKKvqmp4TA 05:34; the three detent plugs on its rim, photo 02); "
          "sizes estimated")
EVIDENCE = {
    "shifter_fork_rod_": ("photo", f"Fork rods (MT-00980 13, 16, 19, 23), selected by length to set each sleeve's neutral (6MT-117 to 6MT-124): {_WHERE}; "
                                   "the reverse rod over the reverse idler (estimate)"),
    "shifter_fork_": ("figure", f"Shift forks, aluminium die castings (6MT-7; MT-00980 11, 18, 22, 24), in each sleeve's groove; shape after MT-00897, sizes estimated"),
    "shifter_arm_": ("estimate", f"Shifter arms pinned to the fork rods (MT-00980 12, 17, 20, 21): the interlock arm's finger sits in one arm's notch ({_HOW}); "
                                 "shapes and paths estimated to clear the gears"),
    "shifter_striking_rod": ("figure", f"Striking rod (MT-00980 6): turns to select a shifter arm and slides to shift it ({_HOW}); place estimated"),
    "shifter_interlock_arm": ("documented", f"Interlock arm (MT-00980 2): its finger moves the selected shifter arm ({_HOW}); size estimated"),
    "shifter_reverse_interlock_arm": ("documented", f"Reverse interlock arm (MT-00980 5; 6MT-113): reaches the reverse shifter arm beyond the 5th-6th gate ({_HOW}); size estimated"),
    "shifter_interlock_block": ("documented", f"Interlock block (MT-00980 3): turns with the finger but does not slide, so it holds the other arms ({_HOW}, MT-00900); size estimated"),
    "shifter_reverse_interlock_block": ("documented", f"Reverse interlock block (MT-00980 4): holds the reverse shifter arm while a forward gate is selected (MT-00901); size estimated"),
    "shifter_selector_arm_": ("figure", "Selector arms No. 1 (on the shifter arm shaft) and No. 2 (on the striking rod) with its ball (MT-00980 7, 14; MT-00899); "
                                        "sizes estimated; No. 1's leg to the reverse check plunger not drawn"),
    "shifter_arm_shaft": ("figure", "Shifter arm shaft, hollow (6MT-7; MT-00980 15): the gear lever's joint is pinned to its rear end (CS-33); above the main shaft "
                                    "as MT-00953 and the rear face (sWKKvqmp4TA 21:32) show it; sizes estimated"),
    "shifter_arm_shaft_seal": ("estimate", "Its oil seal in the extension case (MT-00945 item 15); size estimated"),
    "shifter_support": ("estimate", "Support for the neutral set spring (MT-00980 9, held by a snap ring); shape estimated"),
    "shifter_neutral_set_spring": ("documented", "Neutral set spring, a U-shaped leaf pinching the No. 1 selector arm back to the 3rd-4th gate (6MT-7, 6MT-10, MT-00899); "
                                                 "sizes estimated"),
    "shifter_plunger_": ("documented", "Shift detent (MT-00898): plunger, check ball, spring and plug in the adapter plate's rim, into three grooves on each "
                                      "forward rod (photo 02 shows the three plugs); sizes estimated"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


# ---- shapes ----------------------------------------------------------------------------------------------------------

def _u(a_deg):
    return cos(radians(a_deg)), sin(radians(a_deg))


def _at(p, r, a_deg):
    ux, uy = _u(a_deg)
    return p[0] + r * ux, p[1] + r * uy


def _cyl(x, y, z0, z1, r):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=MIN)


def _tube(x, y, z0, z1, r0, r1):
    return Pos(x, y, 0) * annulus(z0, z1, r0, r1)


def _bar(p, q, w, z0, z1, round_ends=True):
    """A flat bar from p to q in plan, w wide, between z0 and z1."""
    L = hypot(q[0] - p[0], q[1] - p[1])
    s = Pos((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (z0 + z1) / 2) * Rot(0, 0, degrees(atan2(q[1] - p[1], q[0] - p[0]))) * Box(L, w, z1 - z0)
    if round_ends:
        s = s + _cyl(*p, z0, z1, w / 2) + _cyl(*q, z0, z1, w / 2)
    return s


def _block(c, a_deg, r0, r1, w, z0, z1):
    """A block about centre c, from r0 to r1 along the direction a, w across."""
    m = _at(c, (r0 + r1) / 2, a_deg)
    return Pos(m[0], m[1], (z0 + z1) / 2) * Rot(0, 0, a_deg) * Box(r1 - r0, w, z1 - z0)


def _sector(c, r0, r1, a0, a1, z0, z1):
    """An annular sector about c from angle a0 to a1 (degrees, a0 < a1)."""
    n = max(2, int((a1 - a0) / 20) + 1)
    pts = [c] + [_at(c, 3 * r1, a0 + (a1 - a0) * i / n) for i in range(n + 1)]
    wedge = Pos(0, 0, z0) * extrude(make_face(Polyline(*pts, close=True)), amount=z1 - z0)
    return (Pos(c[0], c[1], 0) * annulus(z0, z1, r0, r1)) & wedge


def _along_x(x0, x1, y, z, r):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=MIN)


def _coil(x0, x1, y, z, mean_r, wire_d):
    """A coil spring along +X from x0 to x1 (constant pitch, the wire's ends ground flat against x0 and x1)."""
    from build123d import Circle, Helix, Plane, sweep
    h = x1 - x0
    pitch = h / max(2, round(h / (2.4 * wire_d)))
    path = Helix(pitch, h + pitch, mean_r, center=(0, 0, -pitch / 2))
    prof = Plane(origin=path.position_at(0), z_dir=path.tangent_at(0)) * Circle(wire_d / 2)
    coil = sweep(prof, path=path, is_frenet=True)
    coil = coil & Pos(0, 0, 0) * Cylinder(mean_r + wire_d, h, align=MIN)
    return Pos(x0, y, z) * Rot(0, 90, 0) * coil


def _one(shape, label):
    s = shape.solids()[0] if len(shape.solids()) == 1 else shape
    s.label = label
    return s


# ---- where things are -----------------------------------------------------------------------------------------------

def geometry(spec: dict | None = None) -> dict:
    """Axes, each rod's sleeve (axis, groove radius and middle), each shifter arm's notch angle, the gates' turns."""
    spec = spec or load()
    gb = gearbox.load()
    G = gearbox.geometry(gb)
    L, I = spec["layout"], spec["interlock"]
    axis = {"main": G["main"], "driven": G["driven"], "idler": G["idler"]}
    sleeves = {}
    for key in KEYS:
        s = gb["synchros"][key]
        sleeves[key] = {"at": axis[s["shaft"]], "ro": s["sleeve_od"] / 2, "c": sum(s["hub_z"]) / 2}
    turn = {k: I["gate_deg"] * g for k, g in I["gates"].items()}
    notch = {k: I["finger_deg"] + turn[k] for k in ("12", "34", "56")}
    notch["R"] = I["reverse_notch_deg"]
    travel = {GEAR_KEY[g]: abs(v[1]) for g, v in gearbox.shifts(gb).items()}
    return {"S": tuple(L["striking_rod"]["at"]), "A": tuple(L["shifter_arm_shaft"]["at"]), "zi": L["z_interlock"],
            "z_rev": L["z_interlock"] + I["reverse_band_dz"],
            "rods": {k: tuple(v["at"]) for k, v in L["fork_rods"].items()}, "sleeves": sleeves,
            "turn": turn, "notch": notch, "reverse_finger": I["reverse_notch_deg"] - turn["R"], "travel": travel}


def plate_edge_x(y: float) -> float:
    """The adapter plate's right edge at height y (its outline is the case's front flange)."""
    from drivetrain import casting, extension_case, transmission_case
    tc, ext = transmission_case.load(), extension_case.load()
    joint = casting.inset(extension_case.stretched(ext, tc["case"]["shell_mm"])[0][1], -tc["case"]["front_flange"]["width_mm"])
    lo, hi = 60.0, 200.0
    while hi - lo > 0.01:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if casting.inside(joint, mid, y) else (lo, mid)
    return hi + 0.1


# ---- the parts ---------------------------------------------------------------------------------------------------------

def _fork(spec, g, key):
    F, L = spec["forks"], spec["layout"]
    sl, rod = g["sleeves"][key], g["rods"][key]
    C, ro, c = sl["at"], sl["ro"], sl["c"]
    a = degrees(atan2(rod[1] - C[1], rod[0] - C[0]))
    h, t = F["yoke_half_deg"], F["yoke_thickness"] / 2
    yoke = _sector(C, ro + 0.5, ro + F["yoke_radial"], a - h, a + h, c - t, c + t)
    pad = _sector(C, ro - F["pad"]["depth"], ro + 0.6, a - h, a + h, c - F["pad"]["thickness"] / 2, c + F["pad"]["thickness"] / 2)
    arm = _bar(_at(C, ro + F["yoke_radial"] - 1, a), rod, F["arm"]["width"], c - F["arm"]["thickness"] / 2, c + F["arm"]["thickness"] / 2)
    hl = F["hub"]["length"]
    z0, z1 = (c - 2, c - 2 + hl * 0.75) if key == "R" else (c - hl / 2, c + hl / 2)   # the reverse arm's hub sits ahead of it
    hub = _cyl(*rod, z0, z1, F["hub"]["r"])
    r_rod = L["rod_d"] / 2
    return (yoke + pad + arm + hub) - _cyl(*rod, z0 - 30, z1 + 30, r_rod + 0.05)


def _shifter_arm(spec, g, key):
    I = spec["interlock"]
    S, R = g["S"], I["finger_r"]
    rod, a = g["rods"][key], g["notch"][key]
    zc = g["z_rev"] if key == "R" else g["zi"]
    A, T, N = I["arm"], I["tip"], I["notch"]
    body = _block(S, a, R - 4, R - 4 + T["length"], T["width"], zc - T["thickness"] / 2, zc + T["thickness"] / 2)
    path = [rod] + [tuple(p) for p in I["waypoints"][key]] + [_at(S, R + T["length"] - 6, a)]   # into the tip
    za, zb = zc - A["thickness"] / 2, zc + A["thickness"] / 2
    for p, q in zip(path, path[1:]):
        body += _bar(p, q, A["width"], za, zb, round_ends=False) + _cyl(*p, za, zb, A["width"] / 2)
    body -= _block(S, a, R - 6, R - 4 + N["depth"], T["width"] + 2, zc - N["width"] / 2, zc + N["width"] / 2)   # the notch
    r_rod = spec["layout"]["rod_d"] / 2
    h = A["hub_length"] / 2
    hub = _cyl(*rod, zc - h, zc + (3 if key == "R" else h), A["hub_r"])     # the reverse fork's hub is just behind
    return (body + hub) - _cyl(*rod, zc - 20, zc + 20, r_rod + 0.05)


def _rod(spec, g, key):
    L, D = spec["layout"], spec["detent"]
    x, y = g["rods"][key]
    z0, z1 = L["fork_rods"][key]["z"]
    r = L["rod_d"] / 2
    rod = _cyl(x, y, z0, z1, r)
    if key != "R":                                  # three detent grooves: the ball sits in the middle one in neutral
        t, rg = g["travel"][key], D["ball_d"] / 2 + 0.125
        for dz in (-t, 0.0, t):
            rod -= Pos(x, y, D["z"] + dz) * Rot(0, 0, 37) * Torus(r - D["groove_depth"] + rg, rg)
    return rod


def _interlock(spec, g):
    """The two interlock arms (boss and finger on the striking rod) and the two blocks that turn with them."""
    I = spec["interlock"]
    S, R, zi, zr = g["S"], I["finger_r"], g["zi"], g["z_rev"]
    r_rod = spec["layout"]["striking_rod"]["d"] / 2
    bo, ft, fw = I["boss_r"], I["finger"]["thickness"] / 2, I["finger"]["width"]
    tip_half = degrees(I["tip"]["width"] / 2 / R) + 2
    gate = I["gate_deg"]
    out = []
    # forward: boss ahead of and through the notches' band, the finger down to the notch
    a = I["finger_deg"]
    arm = _cyl(*S, zi - 14, zi + ft + 0.2, bo) + _block(S, a, bo - 1, R + 3.4, fw, zi - ft, zi + ft)
    out.append((arm - _cyl(*S, zi - 20, zi + 20, r_rod + 0.05), "shifter_interlock_arm"))
    # its block: the arc over every other arm's notch, whichever gate is selected (gates -1..+2: -3..+2 gates away)
    lo, hi = min(I["gates"].values()), max(I["gates"].values())
    a0, a1 = a + (lo - hi) * gate - tip_half, a + (hi - lo - 1) * gate + tip_half
    reach = max(spec["interlock"]["finger"]["thickness"] / 2 + max(g["travel"].values()), 0) + 0.5   # the finger's, sliding
    block = _sector(S, bo + 0.5, R + 3.4, a0, a1, zi - ft, zi + ft) + _sector(S, bo + 0.5, R - 5, a0, a1, zi - reach, zi - ft)
    tw = I["tip"]["width"] + 1.0                     # the selected arm's tip slides through it
    block -= _block(S, a, 0, R + 6, tw, zi - reach - 0.5, zi + ft + 1)
    block += _sector(S, bo + 0.5, R - 5, a0, a1, zi - reach - 7, zi - reach)      # the bridge, ahead of the finger's reach
    out.append((block, "shifter_interlock_block"))
    # reverse: boss behind, its finger in the reverse arm's notch band
    ar = g["reverse_finger"]
    arm = _cyl(*S, zi + ft + 0.4, zr + ft + 3, bo) + _block(S, ar, bo - 1, R + 3.4, fw, zr - ft, zr + ft)
    out.append((arm - _cyl(*S, zi - 20, zr + 20, r_rod + 0.05), "shifter_reverse_interlock_arm"))
    # its block covers the reverse notch while a forward gate is selected (1 to 3 gates past the finger)
    rb = _sector(S, bo + 0.5, R + 3.4, ar + gate - tip_half, ar + 3 * gate + tip_half, zr - ft, zr + ft)
    rb -= _block(S, ar, 0, R + 6, I["tip"]["width"] + 1.0, zr - ft - 1, zr + ft + 1)
    out.append((rb, "shifter_reverse_interlock_block"))
    return out


def selector_turns(spec: dict | None = None) -> dict:
    """For each gate, the No. 1 selector arm's (shifter arm shaft's) turn when the striking rod turns into it: the ball
    on No. 2 stays on the line along No. 1's slot. Also where the ball is along the slot (from the shaft)."""
    spec = spec or load()
    g = geometry(spec)
    S, A = g["S"], g["A"]
    r2 = spec["selector"]["ball_from_striking_rod"]
    a_sa = degrees(atan2(A[1] - S[1], A[0] - S[0]))
    B = _at(S, r2, a_sa)
    a_ab = degrees(atan2(B[1] - A[1], B[0] - A[0]))
    out = {}
    for key, t in g["turn"].items():
        Bt = _at(S, r2, a_sa + t)
        out[key] = {"deg": degrees(atan2(Bt[1] - A[1], Bt[0] - A[0])) - a_ab, "ball": hypot(Bt[0] - A[0], Bt[1] - A[1])}
    return out


def _selector(spec, g):
    """No. 2 selector arm (striking rod) with its ball in No. 1's slot (shifter arm shaft), the support and spring."""
    C = spec["selector"]
    S, A = g["S"], g["A"]
    r_s, r_a = spec["layout"]["striking_rod"]["d"] / 2, spec["layout"]["shifter_arm_shaft"]["d"] / 2
    a_sa = degrees(atan2(A[1] - S[1], A[0] - S[0]))
    B = _at(S, C["ball_from_striking_rod"], a_sa)
    a_as = degrees(atan2(B[1] - A[1], B[0] - A[0]))          # along No. 1, from the shaft to the ball
    bo, w, br, nr, zb = C["boss_r"], C["arm_width"], C["ball_r"], C["neck_r"], C["ball_z"]
    out = []
    # No. 2: boss on the striking rod's end, an arm to the post, the ball on top
    (n0, n1), (m0, m1) = C["no2_z"], C["no2_arm_z"]
    no2 = _cyl(*S, n0, n1, bo) + _bar(S, B, w, m0, m1) + _cyl(*B, m0, zb, nr) + Pos(B[0], B[1], zb) * Rot(23, 37, 11) * Sphere(br)
    out.append((no2 - _cyl(*S, n0 - 1, n1 + 1, r_s + 0.05), "shifter_selector_arm_2"))
    # No. 1: boss on the shaft, the lug the spring pinches, an arm to the slot block; the slot along it holds the ball
    balls = [v["ball"] for v in selector_turns(spec).values()]
    sb, lg = C["slot_block"], C["lug"]
    s0, s1 = min(balls) - br - 0.4, max(balls) + br + 0.4
    (z0, z1), (a0, a1) = C["no1_z"], C["no1_arm_z"]
    no1 = _cyl(*A, z0, z1, bo) + _bar(A, _at(A, s0, a_as), w, a0, a1)
    no1 += _block(A, a_as, s0 - sb["wall"], s1 + sb["wall"], sb["width"], *sb["z"])
    no1 -= _block(A, a_as, s0, s1, 2 * br + 0.4, zb - br - 0.2, zb + br + 0.2)         # the slot
    no1 -= _block(A, a_as, s0, s1, 2 * nr + 0.8, sb["z"][0] - 1, zb)                  # the post's way through its floor
    no1 += _block(A, a_as, lg["from"] - 4, lg["to"], lg["width"], *lg["z"])
    out.append((no1 - _cyl(*A, z0 - 1, z1 + 1, r_a + 0.05), "shifter_selector_arm_1"))
    (si, so), (sz0, sz1) = C["support"]["r"], C["support"]["z"]
    out.append((_tube(*S, sz0, sz1, si, so), "shifter_support"))
    # the spring: hooked round the support on the side away from the shaft, its legs closing on No. 1's lug
    sp = C["spring"]
    t, sw = sp["thickness"], sp["width"]
    zs0 = (sz0 + sz1) / 2 - sw / 2
    rc = so + sp["gap"] + t / 2
    spring = _sector(S, rc - t / 2, rc + t / 2, a_sa + 90, a_sa + 270, zs0, zs0 + sw)
    d = hypot(A[0] - S[0], A[1] - S[1])
    for side in (1, -1):
        p = _at(S, rc, a_sa + side * 90)
        across = lg["width"] / 2 + sp["gap"] + t / 2
        q = _at(_at(S, sp["reach"], a_sa), across, a_sa + side * 90)
        spring += _bar(p, q, t, zs0, zs0 + sw, round_ends=False) + _cyl(*q, zs0, zs0 + sw, t / 2)
    assert sp["reach"] < d - lg["from"] and d - lg["to"] < sp["reach"], "the legs end along the lug"
    out.append((spring, "shifter_neutral_set_spring"))
    return out


def _detents(spec, g):
    D = spec["detent"]
    P = D["plug"]
    out = []
    for key in ("12", "34", "56"):
        x, y = g["rods"][key]
        z = D["z"]
        rg = D["ball_d"] / 2 + 0.125
        bc = x + spec["layout"]["rod_d"] / 2 - D["groove_depth"] + rg      # the ball's centre, in the groove's
        edge = plate_edge_x(y)
        ball = lambda r: Pos(bc, y, z) * Rot(23, 37, 11) * Sphere(r)      # poles off the axes (seams)
        out.append((ball(D["ball_d"] / 2), f"shifter_plunger_ball_{key}"))
        plunger = _along_x(bc + 1.0, bc + 13, y, z, 4.5) - ball(D["ball_d"] / 2 + 0.05)
        out.append((plunger, f"shifter_plunger_{key}"))
        body = _along_x(bc + 8, edge, y, z, P["d"] / 2) - _along_x(bc + 7, edge - 5, y, z, 4.6)
        head = _along_x(edge, edge + P["head_h"], y, z, P["head_d"] / 2)
        head -= Pos(edge + P["head_h"] - 3.5, y, z) * Rot(0, 90, 0) * extrude(
            make_face(Polyline(*[_at((0, 0), P["hex_af"] / 3 ** 0.5, 30 + 60 * i) for i in range(6)], close=True)), amount=4)
        out.append((body + head, f"shifter_plunger_plug_{key}"))
        out.append((_coil(bc + 13.2, edge - 5.2, y, z, D["spring"]["mean_r_mm"], D["spring"]["wire_d_mm"]), f"shifter_plunger_spring_{key}"))
    return out


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    g = geometry(spec)
    L = spec["layout"]
    out = []
    for key in KEYS:
        k = key.lower()
        out.append((_rod(spec, g, key), f"shifter_fork_rod_{k}"))
        out.append((_fork(spec, g, key), f"shifter_fork_{k}"))
        out.append((_shifter_arm(spec, g, key), f"shifter_arm_{k}"))
    st = L["striking_rod"]
    out.append((_cyl(*g["S"], *st["z"], st["d"] / 2), "shifter_striking_rod"))
    out += _interlock(spec, g)
    sh = L["shifter_arm_shaft"]
    shaft = _tube(*g["A"], *sh["z"], sh["bore"] / 2, sh["d"] / 2)
    ax, ay = g["A"]
    shaft -= Pos(ax - 20, ay, sh["pin_z"]) * Rot(0, 90, 0) * Cylinder(2.5, 40, align=MIN)     # the joint's spring pin
    out.append((shaft, "shifter_arm_shaft"))
    from drivetrain import extension_case
    boss = extension_case.load()["case"]["bosses"]["selector_rod"]
    se, zb = boss["seal"], boss["z_mm"][1]
    out.append((_tube(ax, ay, zb - se["width_mm"], zb, se["id_mm"] / 2 + 0.05, se["od_mm"] / 2), "shifter_arm_shaft_seal"))
    out += _selector(spec, g)
    out += _detents(spec, g)
    return [_one(s, lab) for s, lab in out]


# ---- what the castings need: drivetrain/shifter_bores.py (plate_cuts, bulkhead_cuts, arm_shaft_xy) -------------------

# ---- motion for the viewer --------------------------------------------------------------------------------------------

ON_STRIKING_ROD = ["shifter_striking_rod", "shifter_interlock_arm", "shifter_reverse_interlock_arm", "shifter_selector_arm_2"]
ON_ARM_SHAFT = ["shifter_arm_shaft", "shifter_selector_arm_1"]
BLOCKS = ["shifter_interlock_block", "shifter_reverse_interlock_block"]


def shifts(spec: dict | None = None) -> dict:
    """Gear -> {"slide": {part: mm along +Z}, "turn": [{"at": [x, y], "deg": turn about +Z, "parts": [...]}]}: the lever
    moved across to the gear's gate (both shafts turn, the blocks with the striking rod), then along it (the selected
    rod with its fork, arm and sleeve, and the striking rod and shifter arm shaft with what they carry). The neutral set
    spring stays as drawn (it would open out of the 3rd-4th gate)."""
    spec = spec or load()
    g, sel = geometry(spec), selector_turns(spec)
    out = {}
    for gear, (sleeve, dz) in gearbox.shifts(gearbox.load()).items():
        key = GEAR_KEY[gear]
        k = key.lower()
        moving = [sleeve, f"shifter_fork_rod_{k}", f"shifter_fork_{k}", f"shifter_arm_{k}"] + ON_STRIKING_ROD + ON_ARM_SHAFT
        t, ta = g["turn"][key], sel[key]["deg"]
        out[gear] = {"slide": {p: dz for p in moving},
                     "turn": [{"at": list(g["S"]), "deg": t, "parts": ON_STRIKING_ROD + BLOCKS},
                              {"at": list(g["A"]), "deg": round(ta, 3), "parts": ON_ARM_SHAFT}]}
    return out
