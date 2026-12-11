"""Suspension, first step (2004-2005 STi): struts with their coil springs and mounts, the front L-shaped
transverse links with their ball joints and bushings, the rear lateral and trailing links. CAD parts only:
they hold the wheels; the drivetrain's simulation does not move them.

specs/suspension_2004_2005.yaml; the housings' hardpoints and the struts' top mounts in
specs/wheels_2004_2005.yaml. Each strut is built along its own axis, from the clamp's centre on the housing to
its top mount (wheels.strut_axis): the bracket round the housing's tongue, the outer tube with the lower spring
seat, the damping tube (the STi's struts are upside down: FS-5) up into the mount, the helper and dust cover on
it, the coil spring between the seats.
"""
from math import cos, pi, radians, sin

import numpy as np
import yaml
from build123d import Box, Circle, Compound, Helix, Location, Plane, Polygon, Polyline, RegularPolygon, Solid, extrude, \
    make_face, offset, revolve, sweep, Axis

from drivetrain import wheels
from drivetrain.drive_shafts import AXLES, SIDES, _frame, _sphere, _tube, _turned, _unit

SPEC = wheels.ROOT / "specs" / "suspension_2004_2005.yaml"

_KIND = {   # part kind -> (colour, evidence level, note)
    "strut_outer_tube": ((0.20, 0.22, 0.26), "documented", "Damper strut, outer tube with the bracket and the lower spring seat (FS-3 (25), RS-3 (27)); upside down on the STi (FS-5, FS-00101: its proportions); sizes estimated"),
    "strut_damping_tube": ((0.75, 0.76, 0.78), "documented", "Damper strut, damping tube (FS-00101 (1)): the piston rod's place in an upside-down strut, nearly the outer tube's diameter; up into the top mount"),
    "strut_bolts": ((0.70, 0.70, 0.66), "documented", "Strut to housing bolts, two (one the camber adjusting bolt, FS-3 (26)), with their self-locking nuts; 175 N*m front, 200 rear"),
    "coil_spring": ((0.78, 0.12, 0.12), "estimate", "Coil spring (FS-3 (24), RS-3 (24)): wire, diameter and coils estimated (no spring data in the manual)"),
    "upper_spring_seat": ((0.30, 0.31, 0.33), "documented", "Upper spring seat (FS-3 (20)) and rubber seat (21); sizes estimated"),
    "helper": ((0.85, 0.72, 0.20), "documented", "Helper (bump stop, urethane: RS-4) on the damping tube (FS-3 (23), RS-3 (25)); size estimated"),
    "dust_cover": ((0.12, 0.12, 0.13), "documented", "Dust cover (FS-3 (22), RS-3 (23)); folds estimated"),
    "strut_mount": ((0.25, 0.25, 0.27), "documented", "Strut mount (FS-3 (18), RS-3 (21)) with its studs; on the steering axis at the front (FS-2: kingpin angle, caster); place and size estimated"),
    "transverse_link": ((0.70, 0.72, 0.75), "documented", "Front transverse link, L-shaped aluminium forging (STi: FS-3 (34), FS-5); its inner points estimated"),
    "ball_joint": ((0.45, 0.46, 0.48), "documented", "Transverse link ball joint (FS-3 (8)) into the housing; size estimated"),
    "front_bushing": ((0.12, 0.12, 0.13), "documented", "Transverse link front bushing (FS-3 (11)) and its sleeve and bolt; size estimated"),
    "rear_bushing": ((0.12, 0.12, 0.13), "documented", "Transverse link rear bushing (FS-3 (6), the STi's hard type: FS-5) in its bracket to the body; size estimated"),
    "lateral_link_front": ((0.35, 0.36, 0.40), "documented", "Front lateral link (RS-3 (11)), steel pipe (RS-4); its inner end estimated"),
    "lateral_link_rear": ((0.35, 0.36, 0.40), "documented", "Rear lateral link, STi (RS-3 (30)); its inner end estimated"),
    "lateral_link_bushings": ((0.12, 0.12, 0.13), "documented", "Lateral links' bushings (RS-3 (9), (10), (12)) with sleeves; sizes estimated"),
    "link_bolts": ((0.70, 0.70, 0.66), "documented", "Link bolts: the lateral links' outer bolt through the housing, the trailing link's at the housing"),
    "trailing_link": ((0.35, 0.36, 0.40), "documented", "Trailing link (RS-3 (14)): rear bushing (13) on the housing, front bushing (15) in its bracket (16) on the body; its front point estimated"),
    "trailing_link_bushings": ((0.12, 0.12, 0.13), "documented", "Trailing link bushings (RS-3 (13), (15)); sizes estimated"),
}
PREFIXES = [f"{a}_suspension_{s}_" for a in AXLES for s in SIDES]
COLOURS = {p + k: c for p in PREFIXES for k, (c, _, _) in _KIND.items()}
EVIDENCE = {p + k: (lvl, note) for p in PREFIXES for k, (_, lvl, note) in _KIND.items()}


def load(path=SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _rev(origin, axis, pts, x=None) -> Solid:
    """A solid of revolution about `axis` from a closed [z, r] outline (not through the axis)."""
    clean = []
    for z, r in pts:
        if not clean or abs(z - clean[-1][0]) + abs(r - clean[-1][1]) > 1e-6:
            clean.append((float(z), float(r)))
    s = revolve(make_face(Polyline(*[(r, 0, z) for z, r in clean], close=True)), Axis.Z, 360)
    return _frame(origin, axis, x=x) * s


def _hexnut(P, axis, af, length, r_bore) -> Solid:
    nut = _frame(P, axis) * extrude(RegularPolygon(af / np.sqrt(3), 6), length)
    return nut - _tube(-1, length + 1, 0, r_bore, P, axis) if r_bore > 0 else nut


def _bolt(P, axis, length, d, head_af, nut=True) -> Solid:
    """A hexagon-headed bolt centred on P along axis, its head at -length/2, a nut at +length/2."""
    a = _unit(axis)
    b = _tube(-length / 2, length / 2 + (4 if nut else 0), 0, d / 2 - 0.05, P, a)
    b += _hexnut(P - (length / 2 + 0.6 * d) * a, a, head_af, 0.6 * d, 0)
    if nut:
        b += _frame(P + (length / 2) * a, a) * extrude(RegularPolygon(head_af / np.sqrt(3), 6), 0.8 * d)
    return b


# ---- the strut ---------------------------------------------------------------------------------------------

def _strut(C, wspec, S) -> list:
    K, T, a, fb = wheels.strut_axis(C, wspec)
    L = float(np.dot(T - K, a))
    side = _unit(np.cross(a, fb))                      # across the bracket (its width)
    sc = wspec["housing"][C["axle"]]["strut_clamp"]
    br, ot, cap, dt = S["bracket"], S["outer_tube"], S["cap"], S["damping_tube"]
    out = []
    # The bracket: two plates either side of the housing's tongue, joined by a web on the inboard side,
    # its bolts along fb; then the outer tube from its top, with the lower spring seat.
    h2, w2, g = br["height_mm"] / 2, br["width_mm"] / 2, br["gap_mm"]
    tk = sc["thickness_mm"] / 2
    plates = [_frame(K + s_ * (tk + g + br["plate_mm"] / 2) * fb, fb, x=side) * Box(br["width_mm"], br["height_mm"], br["plate_mm"])
              for s_ in (-1, 1)]
    inb = -C["h"] if np.dot(side, C["h"]) > 0 else C["h"]
    sgn = 1 if np.dot(side, inb) > 0 else -1          # which way along `side` is inboard
    web = _frame(K + sgn * (sc["width_mm"] / 2 + g + br["web_mm"] / 2) * side, fb, x=side) * \
        Box(br["web_mm"], br["height_mm"], 2 * (tk + g + br["plate_mm"]))
    body = plates[0] + plates[1] + web
    top = K + h2 * a
    cup = _frame(top + (g + 0.5) * a, a) * Box(2 * w2, 2 * (tk + g + br["plate_mm"]), 1.0)   # clear of the tongue's top
    body += cup                                         # the bracket's top, where the tube stands on it
    z_floor = h2 + g + 0.5                              # the tube stands on the bracket's top
    tube = _rev(K, a, [(z_floor, ot["r_mm"] - ot["wall_mm"]), (ot["top_mm"] - cap["length_mm"], ot["r_mm"] - ot["wall_mm"]),
                       (ot["top_mm"] - cap["length_mm"], dt["r_mm"] + 0.3), (ot["top_mm"], dt["r_mm"] + 0.3),
                       (ot["top_mm"], cap["r_mm"]), (ot["top_mm"] - cap["length_mm"], cap["r_mm"]),
                       (ot["top_mm"] - cap["length_mm"], ot["r_mm"]), (z_floor, ot["r_mm"])], x=side)
    tube += _tube(z_floor, z_floor + 5, 0, ot["r_mm"] - ot["wall_mm"] + 0.01, K, a)    # the tube's floor
    ls = S["lower_seat"]
    zs = ls["z_mm"]
    tube += _rev(K, a, [(zs - ls["cone_mm"], ot["r_mm"] - 0.5), (zs, ls["r_mm"] - 8), (zs, ls["r_mm"]),
                        (zs + 6, ls["r_mm"] + 1.5), (zs + 6, ls["r_mm"] + 1.5 - ls["sheet_mm"]),
                        (zs + ls["sheet_mm"], ls["r_mm"] - ls["sheet_mm"]), (zs + ls["sheet_mm"], ls["r_mm"] - 8),
                        (zs - ls["cone_mm"] + ls["sheet_mm"] + 2, ot["r_mm"] - 0.5)], x=side)
    for s_ in (-1, 1):                                  # the bolts' holes through the plates and web-free side
        for P in (K + s_ * sc["bolts_mm"] / 2 * a,):
            body -= _rod(P, fb, 2 * (tk + br["plate_mm"]) + 10, sc["bolt_d_mm"] / 2 + 0.3)
    out.append((body + tube, "strut_outer_tube"))
    # The damping tube: in the outer tube by into_mm, up into the mount; its stud through the mount.
    m = S["mount"]
    z_mount = L - m["height_mm"] / 2
    z0 = ot["top_mm"] - dt["into_mm"]
    damp = _rev(K, a, [(z0, 0.0), (z0, dt["r_mm"]), (z_mount - 0.05, dt["r_mm"]), (z_mount - 0.05, S["stud"]["r_mm"]),
                       (L + m["height_mm"] / 2 + S["stud"]["length_mm"] - m["height_mm"], S["stud"]["r_mm"]),
                       (L + m["height_mm"] / 2 + S["stud"]["length_mm"] - m["height_mm"], 0.0)], x=side)
    out.append((damp, "strut_damping_tube"))
    # Helper and dust cover on the damping tube; the upper seat, the rubber seat; the mount.
    hp = S["helper"]
    zh = ot["top_mm"] + hp["gap_mm"]
    out.append((_rev(K, a, [(zh, dt["r_mm"] + 0.05), (zh + hp["length_mm"], dt["r_mm"] + 0.05),
                            (zh + hp["length_mm"], hp["r_mm"] - 4), (zh + hp["length_mm"] - 6, hp["r_mm"]),
                            (zh + 6, hp["r_mm"]), (zh, hp["r_mm"] - 4)], x=side), "helper"))
    us = S["upper_seat"]
    zu = L - us["from_top_mm"]
    dc = S["dust_cover"]
    z_dc0, z_dc1 = ot["top_mm"] - 4, zu - S["rubber_seat_mm"] - 0.1
    n = dc["folds"]
    zz = np.linspace(z_dc0, z_dc1, 2 * n + 1)
    outer = [(z, dc["r_out_mm"] if k % 2 else dc["r_in_mm"] + dc["wall_mm"]) for k, z in enumerate(zz)]
    outer[0] = (z_dc0, cap["r_mm"] + 0.1 + dc["wall_mm"])
    inner = [(z, r - dc["wall_mm"]) for z, r in reversed(outer)]
    out.append((_rev(K, a, outer + inner, x=side), "dust_cover"))
    seat = _rev(K, a, [(zu, S["stud"]["r_mm"] + 8), (zu, us["r_mm"]),
                       (zu - 8, us["r_mm"] + 2), (zu - 8, us["r_mm"] + 2 - us["sheet_mm"]), (zu - us["sheet_mm"], us["r_mm"] - us["sheet_mm"]),
                       (zu - us["sheet_mm"], S["stud"]["r_mm"] + 8)], x=side)
    seat += _tube(zu - S["rubber_seat_mm"] - us["sheet_mm"], zu - us["sheet_mm"], S["spring"]["mean_r_mm"] - 10,
                  us["r_mm"] - 4, K, a)                 # the rubber seat (21), the spring's top on it
    seat -= _tube(zu - 20, zu + 1, 0, dt["r_mm"] + 0.3, K, a)
    out.append((seat, "upper_spring_seat"))
    mount = _rev(K, a, [(z_mount, S["stud"]["r_mm"] + 0.1), (z_mount, m["r_mm"] - 10), (z_mount + 6, m["r_mm"]),
                        (L + m["height_mm"] / 2 - 4, m["r_mm"]), (L + m["height_mm"] / 2, m["r_mm"] - 4),
                        (L + m["height_mm"] / 2, S["stud"]["r_mm"] + 0.1)], x=side)
    for k in range(m["studs"]):
        th = 2 * pi * k / m["studs"]
        P = T + m["stud_pcd_mm"] / 2 * (cos(th) * side + sin(th) * fb) + (m["height_mm"] / 2 - 0.01) * a
        mount += _tube(0, m["stud_mm"], 0, m["stud_d_mm"] / 2, P, a)
    out.append((mount, "strut_mount"))
    # The coil spring between the seats, a helix of round wire, its ends' dead coils closed.
    sp = S["spring"]
    z_lo = zs + ls["sheet_mm"] + sp["wire_d_mm"] / 2 + 0.2
    z_hi = zu - us["sheet_mm"] - S["rubber_seat_mm"] - sp["wire_d_mm"] / 2 - 0.2
    out.append((_spring(K + z_lo * a, a, side, z_hi - z_lo, sp), "coil_spring"))
    # The bolts through the bracket and the housing's tongue.
    bt = S["bolts"]
    out.append((Compound([_bolt(K + s_ * sc["bolts_mm"] / 2 * a, fb, 2 * (tk + g + br["plate_mm"]) + 0.2, bt["d_mm"], bt["head_mm"])
                          for s_ in (-1, 1)]), "strut_bolts"))
    return out


def _rod(P, axis, length, r):
    return _tube(-length / 2, length / 2, 0, r, P, axis)


def _spring(P0, axis, x, height, sp) -> Solid:
    """A coil spring from P0 up `axis`: the active coils' pitch spread over the height, a dead coil at each end
    (pitch the wire's diameter), round wire swept along the centreline."""
    R, d = sp["mean_r_mm"], sp["wire_d_mm"]
    dead, n = sp["dead_coils"], sp["coils"]
    active_h = height - 2 * dead * d
    turns = n + 2 * dead
    pts = []
    steps = int(turns * 36)
    for i in range(steps + 1):
        t = turns * i / steps                       # turns from the bottom
        if t < dead:
            z = t * d
        elif t > turns - dead:
            z = height - (turns - t) * d
        else:
            z = dead * d + (t - dead) / n * active_h
        th = 2 * pi * t
        pts.append((R * cos(th), R * sin(th), z))
    from build123d import Spline
    path = Spline(*pts)
    t0 = path.tangent_at(0)
    prof = Plane(origin=path.position_at(0), z_dir=t0) * Circle(d / 2)
    coil = sweep(prof, path=path, is_frenet=False)
    loc = Location(Plane(origin=tuple(map(float, P0)), x_dir=tuple(map(float, _unit(x))), z_dir=tuple(map(float, _unit(axis)))))
    return loc * coil


# ---- links ---------------------------------------------------------------------------------------------------

def _plate(points_w, origin, ex, ey, thickness, round_mm, widths):
    """A forged arm: stadiums along the given 2D polylines (in the plane ex, ey at origin), joined and rounded,
    `thickness` thick."""
    sk = None
    for (p, q), w in zip(points_w, widths):
        d = np.array(q, float) - np.array(p, float)
        n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
        quad = Polygon(*[tuple(map(float, v)) for v in (np.array(p) + n * w / 2, np.array(q) + n * w / 2,
                                                         np.array(q) - n * w / 2, np.array(p) - n * w / 2)], align=None)
        piece = quad + Circle(w / 2).moved(Location((float(p[0]), float(p[1])))) + Circle(w / 2).moved(Location((float(q[0]), float(q[1]))))
        sk = piece if sk is None else sk + piece
    sk = offset(offset(sk, round_mm), -round_mm)
    z = _unit(np.cross(ex, ey))
    loc = Location(Plane(origin=tuple(map(float, origin)), x_dir=tuple(map(float, ex)), z_dir=tuple(map(float, z))))
    return loc * extrude(sk, thickness / 2, both=True)


def _front_links(C, wspec, S) -> list:
    L = S["front_link"]
    Hs = wspec["housing"]["front"]
    bjs, bj = Hs["ball_joint"], L["ball_joint"]
    pt = lambda p: C["pt"](*p)
    al = wspec["alignment"]
    kp = _unit(-np.tan(radians(al["kingpin_deg"])) * C["h"] + C["u"] - np.tan(radians(al["caster_deg"])) * C["f"])
    P = pt(bjs["at"])                                     # the housing's boss centre
    boss_bottom = P - bjs["length_mm"] / 2 * kp
    hb = boss_bottom - bj["below_boss_mm"] * kp            # the ball joint housing's top
    ball = hb - bj["housing_mm"] / 2 * kp
    out = []
    # The ball joint: its housing in the link's eye, the ball, the stud up through the boss.
    joint = _tube(-bj["housing_mm"], 0, 0, bj["housing_r_mm"], hb, kp)
    joint += _tube(0, bj["below_boss_mm"] + bjs["length_mm"] + 2, 0, bj["stud_r_mm"], hb, kp)
    out.append((joint, "ball_joint"))
    # The link: in the plane square to u through the ball's centre; arms to the front and rear pivots.
    fp, rp = L["front_pivot"], L["rear_pivot"]
    Fp, Rp = pt(fp["at"]), pt(rp["at"])
    ex, ey = C["h"], C["f"]
    to2 = lambda X: (float(np.dot(X - ball, ex)), float(np.dot(X - ball, ey)))
    b2, f2 = to2(ball), to2(Fp)
    A = L["arm"]
    r2 = to2(Rp + (rp["eye_mm"] / 2 + A["rear_mm"] / 2 + 2) * C["f"])                     # the arm stops short of the bushing
    knee = (f2[0] * 0.75 + b2[0] * 0.25, f2[1] * 0.75 + b2[1] * 0.25)
    link = _plate([(b2, f2), (knee, r2)], ball, ex, ey, A["thickness_mm"], A["round_mm"], [A["outer_mm"], A["rear_mm"]])
    link += _tube(-bj["housing_mm"], 0, bj["housing_r_mm"] - 0.01, bj["housing_r_mm"] + 9, hb, kp)          # the eye round the joint
    link -= _tube(-bj["housing_mm"] - 30, 30, 0, bj["housing_r_mm"] + 0.05, hb, kp)
    link += _tube(-bj["housing_mm"], 0, bj["housing_r_mm"] + 0.05, bj["housing_r_mm"] + 9, hb, kp)
    link += _rod(Fp, C["f"], fp["eye_mm"], fp["eye_r_mm"])
    link -= _rod(Fp, C["f"], fp["eye_mm"] + 2, fp["bush_r_mm"] + 0.05)
    stem = Rp + 5 * C["f"]                                # the stem from the arm's end into the rear bushing
    link += _rod(stem, C["f"], rp["eye_mm"] + 10 + A["rear_mm"], rp["sleeve_r_mm"] - 0.05)
    out.append((link, "transverse_link"))
    bush = _tube(-fp["eye_mm"] / 2, fp["eye_mm"] / 2, fp["sleeve_r_mm"] + 0.05, fp["bush_r_mm"], Fp, C["f"])
    bush += _tube(-fp["eye_mm"] / 2 - 2, fp["eye_mm"] / 2 + 2, fp["bolt_d_mm"] / 2 + 0.05, fp["sleeve_r_mm"], Fp, C["f"])
    bush += _bolt(Fp, C["f"], fp["eye_mm"] + 4.2 + 2 * fp["clevis_mm"], fp["bolt_d_mm"], 22)   # through the crossmember's clevis
    out.append((bush, "front_bushing"))
    # The rear bushing: rubber round the arm's stem in a housing with a flange bolted to the body.
    rb = rp["bracket"]
    rear = _tube(-rp["eye_mm"] / 2, rp["eye_mm"] / 2, rp["sleeve_r_mm"], rp["bush_r_mm"], Rp, C["f"])
    rear += _tube(-rp["eye_mm"] / 2, rp["eye_mm"] / 2, rp["bush_r_mm"], rp["eye_r_mm"], Rp, C["f"])
    flange = _frame(Rp + (rp["eye_r_mm"] + rb["thickness_mm"] / 2 - 0.5) * C["u"], C["u"], x=C["h"]) * Box(rb["width_mm"], rp["eye_mm"], rb["thickness_mm"])
    for s_ in (-1, 1):
        flange -= _rod(Rp + (rp["eye_r_mm"] + rb["thickness_mm"] / 2) * C["u"] + s_ * rb["bolts_mm"] / 2 * C["h"], C["u"], 20, rb["bolt_d_mm"] / 2)
    rear += flange - _tube(-rp["eye_mm"], rp["eye_mm"], 0, rp["eye_r_mm"] - 0.5, Rp, C["f"])
    out.append((rear, "rear_bushing"))
    return out


def _rear_links(C, wspec, S) -> list:
    R = S["rear_links"]
    Hs = wspec["housing"]["rear"]
    pt = lambda p: C["pt"](*p)
    out = []
    lt, ll = R["lateral"], Hs["lateral_links"]
    P = pt(ll["at"])
    half = ll["length_mm"] / 2
    links, bushes = {}, []
    for name, sgn, (f_out, f_in) in (("lateral_link_front", 1, lt["front_f_mm"]), ("lateral_link_rear", -1, lt["rear_f_mm"])):
        eo = P + sgn * (half + 0.3 + lt["eye_mm"] / 2) * C["f"]                  # the outer eye beside the boss
        ei = pt([lt["inner_t_mm"], lt["inner_u_mm"], f_in])
        link = _rod(eo, C["f"], lt["eye_mm"], lt["eye_r_mm"]) + _rod(ei, C["f"], lt["eye_mm"], lt["eye_r_mm"])
        d = _unit(ei - eo)
        a0, a1 = eo + (lt["eye_r_mm"] - 4) * d, ei - (lt["eye_r_mm"] - 4) * d
        link += _tube(0, float(np.linalg.norm(a1 - a0)), lt["tube_r_mm"] - lt["wall_mm"], lt["tube_r_mm"], a0, d)
        for E in (eo, ei):
            link -= _rod(E, C["f"], lt["eye_mm"] + 2, lt["bush_r_mm"] + 0.05)
            bushes.append(_tube(-lt["eye_mm"] / 2, lt["eye_mm"] / 2, lt["sleeve_r_mm"] + 0.05, lt["bush_r_mm"], E, C["f"]) +
                          _tube(-lt["eye_mm"] / 2, lt["eye_mm"] / 2, lt["bolt_d_mm"] / 2 + 0.05, lt["sleeve_r_mm"], E, C["f"]))
        links[name] = link
    out += [(links["lateral_link_front"], "lateral_link_front"), (links["lateral_link_rear"], "lateral_link_rear")]
    out.append((Compound(bushes), "lateral_link_bushings"))
    span = ll["length_mm"] + 2 * (lt["eye_mm"] + 0.3) + 0.4
    bolts = [_bolt(P, C["f"], span, ll["bolt_d_mm"], 21)]
    # The trailing link: a pressed bar from its rear eye on the housing's boss forward to the body's bushing.
    tr, tl = R["trailing"], Hs["trailing_link"]
    Q = pt(tl["at"])
    e_rear = Q - (tl["length_mm"] / 2 + 0.3 + tr["eye_mm"] / 2) * _unit(C["h"])            # inboard of the boss
    e_front = pt(tr["front"])
    d = _unit(e_front - e_rear)
    link = _rod(e_rear, C["h"], tr["eye_mm"], tr["eye_r_mm"]) + _rod(e_front, C["h"], tr["front_eye_mm"], tr["front_eye_r_mm"])
    w, th = tr["bar_mm"]
    mid = (e_rear + e_front) / 2
    length = float(np.linalg.norm(e_front - e_rear))
    link += _frame(mid, C["h"], x=d) * Box(length, w, th)
    link -= _rod(e_rear, C["h"], tr["eye_mm"] + 2, tl["bolt_d_mm"] / 2 + 0.3)
    link -= _rod(e_front, C["h"], tr["front_eye_mm"] + 2, tr["bush_r_mm"] + 0.05)
    out.append((link, "trailing_link"))
    tb = _tube(-tr["front_eye_mm"] / 2, tr["front_eye_mm"] / 2, tr["sleeve_r_mm"] + 0.05, tr["bush_r_mm"], e_front, C["h"])
    tb += _tube(-tr["front_eye_mm"] / 2 - 2, tr["front_eye_mm"] / 2 + 2, tr["bolt_d_mm"] / 2 + 0.05, tr["sleeve_r_mm"], e_front, C["h"])
    out.append((tb, "trailing_link_bushings"))
    # its bolt from the link's side through the eye into the boss (threaded there: no nut by the housing's arm)
    head = Q - (tl["length_mm"] / 2 + 0.3 + tr["eye_mm"]) * _unit(C["h"])
    tip = Q + (tl["length_mm"] / 2 - 2) * _unit(C["h"])
    bolts.append(_bolt((head + tip) / 2, C["h"], float(np.linalg.norm(tip - head)), tl["bolt_d_mm"], 21, nut=False))
    out.append((Compound(bolts), "link_bolts"))
    return out


def corner_parts(axle: str, side: str, spec=None, wspec=None) -> list:
    spec, wspec = spec or load(), wspec or wheels.load()
    C = wheels.corner(axle, side, wspec)
    out = _strut(C, wspec, spec["strut"][axle])
    out += _front_links(C, wspec, spec) if axle == "front" else _rear_links(C, wspec, spec)
    return out


def parts(axle: str | None = None, spec: dict | None = None) -> list:
    """Every suspension part of the front or rear (both when axle is None), labelled <axle>_suspension_<side>_<kind>."""
    spec, wspec = spec or load(), wheels.load()
    out = []
    for ax in ([axle] if axle else AXLES):
        for side in SIDES:
            for shape, kind in corner_parts(ax, side, spec, wspec):
                shape.label = f"{ax}_suspension_{side}_{kind}"
                out.append(shape)
    return out
