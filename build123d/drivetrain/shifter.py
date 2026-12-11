"""Shift and select mechanism of the 2004-2005 STi 6MT: fork rods and forks, shifter arms, the striking rod with its
interlock arms and blocks, the selector arms on the shifter arm shaft, the neutral set spring and the detent plungers.

specs/shifter_2004_2005.yaml says what each part does and where the positions come from. Every part is drawn in
neutral; `shifts` gives, for each gear, what slides (the selected rod with its fork, arm and sleeve, and the striking
rod with what it carries) and what turns (the striking rod's parts about its axis, the shifter arm shaft's about its
own), for the viewer. Nothing here turns with the drivetrain: the simulation does not see these parts.
"""
from math import asin, atan2, cos, degrees, hypot, radians, sin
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
    "shifter_reverse_check_": (0.55, 0.56, 0.58),
    "shifter_reverse_check_seal": (0.12, 0.12, 0.13),
    "shifter_reverse_check_spring": (0.25, 0.25, 0.27),
    "shifter_reverse_check_fail_safe_spring": (0.25, 0.25, 0.27),
    "shifter_reverse_check_lever": (0.42, 0.44, 0.47),
    "shift_lever": (0.30, 0.31, 0.33),
    "shift_lever_knob": (0.08, 0.08, 0.09),
    "shift_lever_slider": (0.55, 0.56, 0.58),
    "shift_lever_joint": (0.42, 0.44, 0.47),
    "shift_lever_rod": (0.30, 0.31, 0.33),
    "shift_lever_stay": (0.25, 0.26, 0.28),
    "shift_lever_cushion_rubber": (0.12, 0.12, 0.13),
    "shift_lever_bracket": (0.42, 0.44, 0.47),
    "shift_lever_reverse_check_cable": (0.10, 0.10, 0.11),
    "shift_lever_reverse_check_inner_cable": (0.70, 0.72, 0.75),
    "shift_lever_": (0.55, 0.56, 0.58),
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
    "shifter_reverse_check_": ("documented", "Reverse check (6MT-14 to 6MT-17, MT-00902 to MT-00905; parts MT-00945 18 to 31): No. 1's leg meets the plunger at "
                                            "the 5th-6th gate; the interlock plunger, held by the shaft's cam, stops it going on until the cable turns the shaft; "
                                            "its spring frees it if the cable breaks. Place and sizes estimated"),
    "shift_lever": ("documented", "Gear shift lever (CS-5, CS-00218 item 9): its ball in the stay, the rod pinned to it above; knob (1) and slider (4), lifted for "
                                  "reverse. Place and sizes estimated (above the propeller shaft, behind the extension case)"),
    "shift_lever_joint": ("documented", "Joint (CS-00218 item 26), spring-pinned (27) on the shifter arm shaft's end (CS-33): a crank, so the rod swinging across "
                                        "turns the shaft. Shape and sizes estimated"),
    "shift_lever_rod": ("documented", "Rod (CS-00218 item 28) from the lever to the joint (11.8 N*m, CS-41). Shape and sizes estimated"),
    "shift_lever_boss": ("documented", "Boss (CS-00218 item 31) on the rod's rear end, with its bushes and spacer on the lever. Shape and sizes estimated"),
    "shift_lever_stay": ("documented", "Stay (CS-00218 item 18): the lever's ball sits in it; its front bush (20) on the transmission's bracket (24), its rear "
                                       "on the cushion rubber (19) to the body (18 N*m). Shape and sizes estimated"),
    "shift_lever_cushion_rubber": ("documented", "Cushion rubber (CS-00218 item 19), to the body. Shape and sizes estimated"),
    "shift_lever_bracket": ("documented", "Bracket (CS-00218 item 24) bolted to the transmission (32 N*m), carrying the stay's front and the cable plate. Place "
                                          "estimated"),
    "shift_lever_cable_plate": ("documented", "Cable plate (CS-00218 item 25). Shape estimated"),
    "shift_lever_reverse_check_": ("documented", "Reverse check cable (CS-00218 item 21) from the lever's slider to the reverse check lever (snap pin 23, washer "
                                                 "22). Route estimated"),
    "shift_lever_": ("estimate", "Bolts and pins of the gear lever's linkage (CS-00218); sizes estimated"),
    "shifter_plunger_": ("documented", "Shift detent (MT-00898): plunger, check ball, spring and plug in the adapter plate's rim, into three grooves on each "
                                      "forward rod (photo 02 shows the three plugs); sizes estimated"),
}


def load(path: Path = SPEC) -> dict:
    """The mechanism's spec: shifter_2004_2005.yaml with shifter_layout_2004_2005.yaml (where it runs in the castings,
    which read that one alone) merged in."""
    from drivetrain import shifter_bores

    def merge(a, b):
        for k, v in b.items():
            a[k] = merge(a[k], v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
        return a
    return merge(yaml.safe_load(path.read_text(encoding="utf-8")), shifter_bores.load())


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
    leg = C["leg"]                                                                  # to the reverse check plunger
    no1 += _bar(A, _at(A, leg["length"], 180), leg["width"], *leg["z"])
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


def _cyl_y(x, y0, y1, z, r):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=MIN)


def _rod3(p, q, r):
    """A round bar from p to q (3D)."""
    from build123d import Plane
    d = [q[i] - p[i] for i in range(3)]
    L = sum(v * v for v in d) ** 0.5
    return Solid.make_cylinder(r, L, Plane(origin=tuple(map(float, p)), z_dir=tuple(v / L for v in d)))


def _tube_along(pts, r):
    """A round cable swept along a smooth curve through pts."""
    from build123d import Circle, Plane, Spline, sweep
    path = Spline(*[tuple(map(float, q)) for q in pts])
    prof = Plane(origin=path.position_at(0), z_dir=path.tangent_at(0)) * Circle(r)
    return sweep(prof, path=path)


def reverse_check_geometry(spec: dict | None = None) -> dict:
    """Where the reverse check's parts are: the plunger's axis (x, z), its tip's height (resting on No. 1's leg at
    the 5th-6th gate), how far the leg pushes it in reverse, the shaft's axis (y, z)."""
    spec = spec or load()
    R, C = spec["reverse_check"], spec["selector"]
    A = tuple(spec["layout"]["shifter_arm_shaft"]["at"])
    sel = selector_turns(spec)
    top = lambda key: A[1] + C["leg"]["length"] * sin(radians(-sel[key]["deg"])) + C["leg"]["width"] / 2
    from drivetrain import shifter_bores
    ax = shifter_bores.reverse_check_axes(spec)
    tip = top("56") + R["plunger"]["clear"]
    return {**ax, "tip": tip, "push": top("R") + R["plunger"]["clear"] - tip, "retreat": R["shaft"]["cam_r"] - R["shaft"]["d"] / 2}


def _reverse_check(spec, g):
    R = spec["reverse_check"]
    G = reverse_check_geometry(spec)
    P, I, Sh, H, Pl = R["plunger"], R["interlock_plunger"], R["shaft"], R["housing"], R["plug"]
    x, z, gy = G["x"], G["z"], G["gy"]
    sy, sz = G["shaft_yz"]
    out = []
    pr = P["d"] / 2
    top = H["y"][1] + 2
    plunger = _cyl_y(x, G["tip"], top, z, pr)                         # its flat nose on No. 1's leg
    plunger -= Pos(x, gy, z) * Rot(-90, 0, 0) * Rot(0, 0, 41) * Torus(pr, I["d"] / 2 + 0.1)
    out.append((plunger, "shifter_reverse_check_plunger"))
    z0, z1 = G["ip_z"]
    ip = Pos(x, gy, z0) * Cylinder(I["d"] / 2, z1 - z0, align=MIN) + Pos(x, gy, z0) * Rot(31, 0, 0) * Sphere(I["d"] / 2)
    out.append((ip, "shifter_reverse_check_interlock_plunger"))
    spring = Pos(x, top + 0.2, z) * Rot(0, 0, 90) * _coil(0, H["plug_to_y"] - 4 - top - 0.4, 0, 0, 3.2, 1.0)   # along +Y
    out.append((spring, "shifter_reverse_check_spring"))
    yb = H["plug_to_y"] - 4                                             # the plug's inner face
    plug = _cyl_y(x, yb, H["plug_to_y"] + 1.3, z, Pl["d"] / 2) + _cyl_y(x, H["plug_to_y"] + 1.2, H["plug_to_y"] + 1.2 + Pl["head_h"], z, Pl["head_d"] / 2)
    plug -= Pos(x, H["plug_to_y"] + 1.2 + Pl["head_h"] - 3.5, z) * Rot(-90, 0, 0) * extrude(
        make_face(Polyline(*[_at((0, 0), 6 / 3 ** 0.5, 30 + 60 * i) for i in range(6)], close=True)), amount=4)
    out.append((plug, "shifter_reverse_check_plug"))
    out.append((_cyl_y(x, H["plug_to_y"], H["plug_to_y"] + 1.2, z, Pl["head_d"] / 2) - _cyl_y(x, H["plug_to_y"] - 1, H["plug_to_y"] + 2, z, Pl["d"] / 2 + 0.05),
                "shifter_reverse_check_gasket"))
    # the shaft along X with its cam toward the interlock plunger, bearing and seal in its bore, the lever outside
    r = Sh["d"] / 2
    x_in, x_out = H["x"][1] - 3, Sh["to_x"]
    shaft = _along_x(x_out, x_in, sy, sz, r)
    shaft += Pos(x, sy, sz - (Sh["cam_r"] - 0.2) / 2) * Box(6, 2 * r, Sh["cam_r"] - 0.2)   # the cam's lobe, toward -Z
    shaft += _along_x(x - 3, x + 3, sy, sz, r)
    out.append((shaft, "shifter_reverse_check_shaft"))
    xw = H["x"][0]
    rb = Sh["cam_r"] + 1.4                                              # the bore (room for the cam to turn)
    out.append((_along_x(xw + 6, xw + 12, sy, sz, rb) - _along_x(xw + 5, xw + 13, sy, sz, r + 0.05), "shifter_reverse_check_bearing"))
    out.append((_along_x(xw, xw + 4, sy, sz, rb) - _along_x(xw - 1, xw + 5, sy, sz, r + 0.05), "shifter_reverse_check_seal"))
    L = R["lever"]
    xl0, xl1 = x_out + 1, x_out + 1 + L["thickness"]
    lever = _along_x(xl0, xl1, sy, sz, r + 4) + Pos((xl0 + xl1) / 2, sy + L["length"] / 2, sz) * Box(L["thickness"], L["length"], L["width"])
    lever += _along_x(xl0, xl1, sy + L["length"], sz, L["width"] / 2)
    lever -= _along_x(xl0 - 1, xl1 + 1, sy, sz, r + 0.05) + _along_x(xl0 - 1, xl1 + 1, sy + L["length"], sz, 1.6)
    out.append((lever, "shifter_reverse_check_lever"))
    out.append((_coil(xl1 + 0.3, xw - 0.4, sy, sz, r + 1.6, 1.2), "shifter_reverse_check_fail_safe_spring"))
    return out


def _lever_parts(spec, g):
    """Outside the case: the joint on the shifter arm shaft, the rod, the gear lever with its knob and slider, the stay
    with its socket and cushion rubber, the bracket and cable plate, the reverse check cable."""
    V, L = spec["lever"], spec["layout"]
    A = g["A"]
    sh = L["shifter_arm_shaft"]
    (jz0, jz1), J = V["joint"]["z"], V["joint"]
    jzc = (jz0 + jz1) / 2
    ra = sh["d"] / 2
    tip = (A[0], A[1] + J["arm"])
    P = tuple(V["pivot"])
    C = (P[0], P[1] + V["rod_on_lever"], P[2])
    out = []
    # joint: a sleeve on the shaft's end pinned through it, a crank arm up to a clevis; the rod's eye between its ears
    # on a bolt along X (its rubber bush lets the rod swing as the crank turns)
    ew, ei = 4, 7                                                       # ear thickness, half gap between the ears
    joint = _cyl(*A, jz0, jz1, J["r"]) + Pos(A[0], (A[1] + tip[1] - 10) / 2, jzc) * Box(2 * (ei + ew), tip[1] - 10 - A[1], jz1 - jz0 - 4)
    for sgn in (-1, 1):
        xe = tip[0] + sgn * (ei + ew / 2)
        joint += Pos(xe, tip[1] - 2, jzc) * Box(ew, 20, jz1 - jz0 - 4) + _along_x(xe - ew / 2, xe + ew / 2, tip[1], jzc, J["tip_r"])
    joint -= _cyl(*A, jz0 - 1, jz1 + 1, ra + 0.05)
    joint -= _along_x(A[0] - 20, A[0] + 20, A[1], sh["pin_z"], 2.5)
    joint -= _along_x(tip[0] - 20, tip[0] + 20, tip[1], jzc, V["pin_d"] / 2 + 0.05)
    out.append((joint, "shift_lever_joint"))
    out.append((_along_x(A[0] - J["r"] + 0.5, A[0] + J["r"] - 0.5, A[1], sh["pin_z"], 2.45), "shift_lever_joint_pin"))
    # the rod: its eye in the clevis, a tube back to the yoke on the lever
    rr, er = V["rod"]["r"], V["rod"]["eye_r"]
    yoke_z = C[2] - 18
    rod = _along_x(tip[0] - 4, tip[0] + 4, tip[1], jzc, er) + _rod3((tip[0], tip[1], jzc + er - 2), (C[0], C[1], yoke_z - 0.4), rr)
    rod -= _along_x(tip[0] - 20, tip[0] + 20, tip[1], jzc, V["pin_d"] / 2 + 0.05)
    out.append((rod, "shift_lever_rod"))
    out.append((_along_x(tip[0] - ei - ew - 2, tip[0] + ei + ew + 2, tip[1], jzc, V["pin_d"] / 2) + _along_x(tip[0] + ei + ew, tip[0] + ei + ew + 5, tip[1], jzc, 6.5),
                "shift_lever_rod_bolt"))
    # the rod's boss (31): a yoke whose ears straddle the lever's cross boss, pinned through along X
    lr = V["lever_r"]
    cb = lr + 0.6                                                       # the lever's cross boss's half length beyond its shaft
    ear_in, ear_t = cb + 2.4, 4                                         # room for the lever to lean across the gate
    yoke = Pos(C[0], C[1], yoke_z + 4) * Box(2 * (ear_in + ear_t), 16, 8)
    for sgn in (-1, 1):
        xe = C[0] + sgn * (ear_in + ear_t / 2)
        yoke += Pos(xe, C[1], (yoke_z + 8 + C[2]) / 2) * Box(ear_t, 16, C[2] - yoke_z - 8) + _along_x(xe - ear_t / 2, xe + ear_t / 2, C[1], C[2], 8)
    yoke -= _along_x(C[0] - 30, C[0] + 30, C[1], C[2], V["pin_d"] / 2 + 0.05)
    out.append((yoke, "shift_lever_boss"))
    out.append((_along_x(C[0] - ear_in - ear_t - 3, C[0] + ear_in + ear_t + 3, C[1], C[2], V["pin_d"] / 2), "shift_lever_pin"))
    # the lever: ball, shaft, cross boss for the rod, the slider and the knob
    ky = V["knob_y"]
    lever = Pos(*P) * Rot(17, 29, 0) * Sphere(V["ball_r"]) + _cyl_y(P[0], P[1], ky, P[2], lr)
    lever += _along_x(C[0] - cb, C[0] + cb, C[1], C[2], 7.5)
    lever -= _along_x(C[0] - 30, C[0] + 30, C[1], C[2], V["pin_d"] / 2 + 0.05)
    out.append((lever, "shift_lever"))
    K = V["knob"]
    knob = Pos(P[0], ky + K["height"] - K["r"], P[2]) * Rot(13, 0, 21) * Sphere(K["r"]) + _cyl_y(P[0], ky - 6, ky + 6, P[2], 13)
    knob -= _cyl_y(P[0], ky - 7, ky + 4, P[2], lr + 0.05)
    out.append((knob, "shift_lever_knob"))
    Sl = V["slider"]
    ys1 = ky - 6 - Sl["below_knob"]
    out.append((_cyl_y(P[0], ys1 - Sl["length"], ys1, P[2], Sl["r"][1]) - _cyl_y(P[0], ys1 - Sl["length"] - 1, ys1 + 1, P[2], Sl["r"][0]), "shift_lever_slider"))
    # the stay: front eye on the bracket's bolt, bars to the socket round the lever's ball, back to the cushion rubber
    St, Bk = V["stay"], V["bracket"]
    F = tuple(St["front"])
    sr = St["socket_r"]
    socket = _cyl_y(P[0], P[1] - 14, P[1] + 12, P[2], sr)
    socket -= Pos(*P) * Rot(17, 29, 0) * Sphere(V["ball_r"] + 0.1)
    from build123d import Cone
    socket -= Pos(P[0], P[1] + 4, P[2]) * Rot(-90, 0, 0) * Cone(lr + 3.5, lr + 7, 9, align=MIN)          # the lever's way out, room to tilt
    eye_x = (Bk["web_x"][1] + 0.5, Bk["web_x"][1] + 12)
    stay = socket + _along_x(*eye_x, F[1], F[2], 9) + _rod3((eye_x[1] - 0.5, F[1], F[2]), (P[0], P[1], P[2] - sr + 2), St["r"])
    stay += _rod3((P[0], P[1], P[2] + sr - 2), (P[0], P[1], St["rear_z"]), St["r"])
    stay -= _along_x(eye_x[0] - 1, eye_x[1] + 1, F[1], F[2], 4.05)
    out.append((stay, "shift_lever_stay"))
    Cu = V["cushion"]
    out.append((_cyl_y(P[0], P[1] + St["r"] + 0.05, P[1] + St["r"] + 0.05 + Cu["height"], St["rear_z"], Cu["r"]) - _cyl_y(P[0], P[1], P[1] + 40, St["rear_z"], 4),
                "shift_lever_cushion_rubber"))
    # bracket: a foot bolted to the extension case's rear wall, a web up to the stay's bolt, the cable plate on top
    zr = 164.0                                                          # the extension case's rear face
    t = Bk["thickness"]
    (fx0, fx1), (fy0, fy1), (wx0, wx1) = Bk["foot"]["x"], Bk["foot"]["y"], Bk["web_x"]
    bracket = Pos((fx0 + fx1) / 2, (fy0 + fy1) / 2, zr + t / 2) * Box(fx1 - fx0, fy1 - fy0, t)
    bracket += Pos((wx0 + wx1) / 2, (fy0 + Bk["top_y"]) / 2, (zr + Bk["ear_z"] + 8) / 2) * Box(wx1 - wx0, Bk["top_y"] - fy0, Bk["ear_z"] + 8 - zr)
    bracket -= _along_x(wx0 - 1, wx1 + 1, F[1], F[2], 4.05)
    for yb in (fy0 + 6, fy1 - 6):
        bracket -= _cyl((fx0 + fx1) / 2 - 3, yb, zr - 1, zr + t + 1, 4.25)
    out.append((bracket, "shift_lever_bracket"))
    out.append((_along_x(wx0 - 4, eye_x[1] - 1, F[1], F[2], 4.0) + _along_x(wx0 - 9, wx0 - 4, F[1], F[2], 6.5), "shift_lever_stay_bolt"))
    for i, yb in enumerate((fy0 + 6, fy1 - 6)):
        out.append((_cyl((fx0 + fx1) / 2 - 3, yb, zr + t, zr + t + 5.5, 6.5) + _cyl((fx0 + fx1) / 2 - 3, yb, zr - 12, zr + t, 4.0), f"shift_lever_bracket_bolt_{i + 1}"))
    cp = (wx0 - 6, Bk["top_y"] + 4, 176.0)
    plate = Pos(cp[0] + 3, cp[1], cp[2]) * Box(wx1 - wx0 + 6, 8, 18) - Pos(cp[0], cp[1], cp[2]) * Box(4, 2 * V["cable"]["r"] + 0.4, 30)
    out.append((plate, "shift_lever_cable_plate"))
    # the reverse check cable: its sheath from the cable plate back to the lever, the inner cable forward to the reverse
    # check lever's end
    G = reverse_check_geometry(spec)
    sy, sz = G["shaft_yz"]
    R = spec["reverse_check"]
    xl = R["shaft"]["to_x"] + 1 + R["lever"]["thickness"] / 2
    end = (xl, sy + R["lever"]["length"], sz)
    cr = V["cable"]["r"]
    sheath = _tube_along([(cp[0], cp[1], cp[2] + 9), (cp[0] + 4, cp[1] + 14, 240), (P[0] - 20, C[1] + 22, 330),
                          (P[0] - 1, C[1] + 30, P[2] - 24), (P[0], C[1] + 40, P[2] - lr - cr - 0.3)], cr)
    out.append((sheath, "shift_lever_reverse_check_cable"))
    w2 = R["lever"]["width"] / 2
    inner = _rod3((cp[0], cp[1], cp[2] - 9), (end[0], end[1], end[2] + w2 + 4), 1.0) + Pos(end[0], end[1], end[2] + w2 + 0.3 + 2.5) * Box(3, 5, 5)
    inner -= _along_x(end[0] - 5, end[0] + 5, end[1], end[2], 1.6)
    out.append((inner, "shift_lever_reverse_check_inner_cable"))
    out.append((_along_x(end[0] - 4, end[0] + 4, end[1], end[2], 1.5), "shift_lever_snap_pin"))
    return out


def parts(arg: str | None = None, spec: dict | None = None) -> list[Solid]:
    """The mechanism in the case (default), or with arg "lever" the gear lever and its linkage outside it."""
    spec = spec or load()
    g = geometry(spec)
    L = spec["layout"]
    if arg == "lever":
        return [_one(s, lab) for s, lab in _lever_parts(spec, g)]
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
    out += _reverse_check(spec, g)
    return [_one(s, lab) for s, lab in out]


# ---- what the castings need: drivetrain/shifter_bores.py (plate_cuts, bulkhead_cuts, arm_shaft_xy) -------------------

# ---- motion for the viewer --------------------------------------------------------------------------------------------

ON_STRIKING_ROD = ["shifter_striking_rod", "shifter_interlock_arm", "shifter_reverse_interlock_arm", "shifter_selector_arm_2"]
ON_ARM_SHAFT = ["shifter_arm_shaft", "shifter_selector_arm_1", "shift_lever_joint", "shift_lever_joint_pin"]
BLOCKS = ["shifter_interlock_block", "shifter_reverse_interlock_block"]
ROD = ["shift_lever_rod", "shift_lever_rod_bolt"]
ROD_BOSS = ["shift_lever_boss", "shift_lever_pin"]
LEVER = ["shift_lever", "shift_lever_knob", "shift_lever_slider"]
RC_SHAFT = ["shifter_reverse_check_shaft", "shifter_reverse_check_lever", "shifter_reverse_check_fail_safe_spring"]
RC_CABLE_END = ["shift_lever_reverse_check_inner_cable", "shift_lever_snap_pin"]


def shifts(spec: dict | None = None) -> dict:
    """Gear -> {"gate": [...], "engage": [...]}: what moving the lever across to the gear's gate does (from the 3rd-4th
    gate, where neutral is), and what moving it along into the gear does. Each item: {"id", "kind": "turn", "at": [x, y,
    z], "axis": [...], "deg", "parts"} or {"id", "kind": "move", "d": [dx, dy, dz] (mm), "parts"}; on a part, moves come
    first, then the turns in order (gate, then engage). Across: the striking rod turns (the interlock blocks with it),
    the shifter arm shaft turns by the selector arms' geometry, the joint's crank swings the rod sideways and the lever
    over on its ball; for reverse the slider is lifted, the cable turns the reverse check shaft, its interlock plunger
    backs off and No. 1's leg pushes the plunger up. Along: the selected rod, fork, arm and sleeve slide with the striking
    rod, the shifter arm shaft, the joint and the rod, and the lever tilts on its ball. The neutral set spring stays as
    drawn (it would open out of the 3rd-4th gate)."""
    spec = spec or load()
    g, sel = geometry(spec), selector_turns(spec)
    V, R = spec["lever"], spec["reverse_check"]
    S, A, P, h, J = g["S"], g["A"], tuple(V["pivot"]), V["rod_on_lever"], V["joint"]["arm"]
    rc = reverse_check_geometry(spec)
    sy, sz = rc["shaft_yz"]
    turn = lambda i, at, axis, deg, parts: {"id": i, "kind": "turn", "at": [round(v, 3) for v in at], "axis": axis, "deg": round(deg, 4), "parts": parts}
    move = lambda i, d, parts: {"id": i, "kind": "move", "d": [round(v, 4) for v in d], "parts": parts}
    out = {}
    for gear, (sleeve, dz) in gearbox.shifts(gearbox.load()).items():
        key = GEAR_KEY[gear]
        k = key.lower()
        t, ta = g["turn"][key], sel[key]["deg"]
        dxj, dyj = -J * sin(radians(ta)), J * (cos(radians(ta)) - 1)        # the crank's tip (it points up)
        phi = degrees(asin(-dxj / h))                                       # the lever over, so its rod pin follows
        gate = [turn("striking_rod", (*S, 0), [0, 0, 1], t, ON_STRIKING_ROD + BLOCKS),
                turn("arm_shaft", (*A, 0), [0, 0, 1], ta, ON_ARM_SHAFT),
                move("rod", (dxj, dyj, 0), ROD), move("rod_boss", (dxj, h * (cos(radians(phi)) - 1), 0), ROD_BOSS),
                turn("lever_across", P, [0, 0, 1], phi, LEVER)]
        if key == "R":
            th, L = R["shaft"]["turn_deg"], R["lever"]["length"]
            gate += [move("slider", (0, V["slider"]["lift"], 0), ["shift_lever_slider"]),
                     turn("reverse_check_shaft", (0, sy, sz), [1, 0, 0], th, RC_SHAFT),
                     move("cable_end", (0, L * (cos(radians(th)) - 1), L * sin(radians(th))), RC_CABLE_END),
                     move("interlock_plunger", (0, 0, rc["retreat"] - 0.2), ["shifter_reverse_check_interlock_plunger"]),
                     move("plunger", (0, rc["push"], 0), ["shifter_reverse_check_plunger"])]
        slide = [sleeve, f"shifter_fork_rod_{k}", f"shifter_fork_{k}", f"shifter_arm_{k}"] + ON_STRIKING_ROD + ON_ARM_SHAFT + ROD + ROD_BOSS
        engage = [move("slide", (0, 0, dz), slide), turn("lever_along", P, [1, 0, 0], degrees(asin(dz / h)), LEVER)]
        out[gear] = {"gate": gate, "engage": engage}
    return out


def posed(by: dict, gear: str) -> dict:
    """The parts (label -> solid) that move, placed as in `gear` (shifts)."""
    from build123d import Axis
    m = shifts()[gear]
    items = m["gate"] + m["engage"]
    out = {}
    for lab in {p for it in items for p in it["parts"]} & set(by):
        s = by[lab]
        d = [sum(it["d"][i] for it in items if it["kind"] == "move" and lab in it["parts"]) for i in range(3)]
        s = Pos(*d) * s
        for it in items:
            if it["kind"] == "turn" and lab in it["parts"]:
                s = s.rotate(Axis(tuple(it["at"]), tuple(it["axis"])), it["deg"])
        out[lab] = s
    return out
