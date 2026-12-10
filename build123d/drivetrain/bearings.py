"""Rolling bearings drawn as their parts: rings, rollers and cage.

Taper roller bearings: the cup's and the cone's raceways and every roller are cones with one apex on
the bearing's axis, so the rollers roll without sliding; the rollers' large ends bear on the cone's
back rib. Cylindrical roller bearings: rollers between two cylindrical raceways, guided by ribs on
the outer ring. The rollers are joined into one part by their cage (a thin band through them at the
pitch line), so a bearing is three parts: outer ring (cup), inner ring (cone) and roller set.

Local frame: the axis is +Z from 0 to the bearing's width. A taper bearing's cone back face (the
rollers' large ends) is at z = 0, its cup's back face at z = width; turn it over to mount it the
other way round. Proportions not given (the cone's and cup's widths, the roller size, the ribs)
follow usual catalogue proportions: estimates.
"""
from math import cos, degrees, floor, pi, radians, sin, tan

from build123d import Align, Axis, Cone, Cylinder, Polyline, Pos, Rot, Solid, Sphere, make_face, revolve

MIN = (Align.CENTER, Align.CENTER, Align.MIN)
CLEAR = 0.05                                       # rollers to raceways


def _rev(points):
    return revolve(make_face(Polyline(*[(r, 0, z) for r, z in points], close=True)), Axis.Z, 360)


def _one(shape):
    return shape.solids()[0] if len(shape.solids()) == 1 else shape


def taper(bore: float, od: float, width: float, contact_deg: float) -> dict[str, Solid]:
    """A taper roller bearing: {'cup', 'cone', 'rollers'}; contact_deg is the cup's raceway angle."""
    T = width
    B, C = 0.92 * T, 0.80 * T                      # cone and cup widths
    a = radians(contact_deg)
    b = radians(contact_deg - 5)                   # the cone's raceway
    g, d = (a + b) / 2, (a - b) / 2                # the rollers' axes, their half-angle
    rm = (bore + od) / 4                           # pitch radius at mid-width
    za = T / 2 + rm / tan(g)                       # the apex, beyond the front face
    r_cup = lambda z: (za - z) * tan(a)
    r_cone = lambda z: (za - z) * tan(b)
    w_rib, w_s = 0.16 * B, 0.08 * B                # the back (large) rib, the front (small) rib
    s_of = lambda z: (za - z) / cos(g)             # distance from the apex along a roller's axis
    rho = lambda s: s * sin(d) - CLEAR             # a roller's radius there
    # the rollers' end faces are square to their axes: keep their edges clear of both ribs
    s_big = s_of(w_rib + 0.25)
    s_big -= rho(s_big) * sin(g) / cos(g)
    s_small = s_of(B - w_s - 0.25)
    s_small += rho(s_small) * sin(g) / cos(g)
    dw = 2 * rho((s_big + s_small) / 2)
    cup = _rev([(r_cup(T - C), T - C), (od / 2, T - C), (od / 2, T), (r_cup(T), T)])
    r_rib = r_cone(w_rib) + 0.45 * dw
    cone = _rev([(bore / 2, 0), (r_rib, 0), (r_rib, w_rib), (r_cone(w_rib), w_rib), (r_cone(B - w_s), B - w_s),
                 (r_cone(B - w_s) + 0.25 * dw, B - w_s), (r_cone(B - w_s) + 0.25 * dw, B), (bore / 2, B)])
    length = s_big - s_small
    roller = Pos(s_big * sin(g), 0, za - s_big * cos(g)) * Rot(0, -degrees(g), 0) * Cone(rho(s_big), rho(s_small), length, align=MIN)
    r_pitch = ((s_big + s_small) / 2) * sin(g)
    n = floor(2 * pi * r_pitch / (dw * 1.2))
    z1, z2 = za - (s_big - 0.3 * length) * cos(g), za - (s_small + 0.3 * length) * cos(g)
    t = 0.35 * dw                                  # the cage band, through the rollers at the pitch cone
    cage = _rev([((za - z1) * tan(g) - t / 2, z1), ((za - z1) * tan(g) + t / 2, z1),
                 ((za - z2) * tan(g) + t / 2, z2), ((za - z2) * tan(g) - t / 2, z2)])
    rollers = cage
    for k in range(n):
        rollers += roller.rotate(Axis.Z, 360 * k / n)
    return {"cup": _one(cup), "cone": _one(cone), "rollers": _one(rollers)}


def cylindrical(bore: float, od: float, width: float) -> dict[str, Solid]:
    """A cylindrical roller bearing (ribs on the outer ring): {'outer', 'inner', 'rollers'}."""
    rm = (bore + od) / 4
    dw = 0.30 * (od - bore) / 2 * 1.4             # roller diameter
    r_o, r_i = rm + dw / 2 + CLEAR, rm - dw / 2 - CLEAR
    w_rib = 0.15 * width
    outer = _rev([(r_o - 0.4 * dw, 0), (od / 2, 0), (od / 2, width), (r_o - 0.4 * dw, width),
                  (r_o - 0.4 * dw, width - w_rib), (r_o, width - w_rib), (r_o, w_rib), (r_o - 0.4 * dw, w_rib)])
    inner = _rev([(bore / 2, 0), (r_i, 0), (r_i, width), (bore / 2, width)])
    length = width - 2 * w_rib - 0.4
    roller = Pos(rm, 0, w_rib + 0.2) * Cylinder(dw / 2, length, align=MIN)
    n = floor(2 * pi * rm / (dw * 1.2))
    t = 0.35 * dw
    rollers = _rev([(rm - t / 2, w_rib + 0.2 + 0.3 * length), (rm + t / 2, w_rib + 0.2 + 0.3 * length),
                    (rm + t / 2, w_rib + 0.2 + 0.7 * length), (rm - t / 2, w_rib + 0.2 + 0.7 * length)])
    for k in range(n):
        rollers += roller.rotate(Axis.Z, 360 * k / n)
    return {"outer": _one(outer), "inner": _one(inner), "rollers": _one(rollers)}


def ball(bore: float, od: float, width: float) -> dict[str, Solid]:
    """A deep groove ball bearing: {'outer', 'inner', 'balls'} (the balls in their cage)."""
    rm = (bore + od) / 4
    dw = 0.30 * (od - bore)                        # ball diameter
    groove = dw / 2 + CLEAR                        # the raceways' groove radius, just over the ball's
    depth = 0.22 * dw
    ring = lambda r0, r1: _rev([(r0, 0), (r1, 0), (r1, width), (r0, width)])
    outer = ring(rm + dw / 2 - depth, od / 2) - Pos(0, 0, width / 2) * _torus(rm, groove)
    inner = ring(bore / 2, rm - dw / 2 + depth) - Pos(0, 0, width / 2) * _torus(rm, groove)
    n = floor(2 * pi * rm / (dw * 1.35))
    t = 0.35 * dw
    balls = _rev([(rm - t / 2, width / 2 - 0.3 * dw), (rm + t / 2, width / 2 - 0.3 * dw),
                  (rm + t / 2, width / 2 + 0.3 * dw), (rm - t / 2, width / 2 + 0.3 * dw)])
    for k in range(n):
        a = 2 * pi * k / n
        balls += Pos(rm * cos(a), rm * sin(a), width / 2) * Sphere(dw / 2)
    return {"outer": _one(outer), "inner": _one(inner), "balls": _one(balls)}


def drawn_cup(bore: float, od: float, width: float) -> dict[str, Solid]:
    """A drawn cup needle roller bearing (it runs on the shaft itself): its pressed steel cup with a
    lip each end, and the needles in their cage: {'cup', 'needles'}; z from 0 to width."""
    t = 0.18 * (od - bore) / 2                     # the cup's wall
    r0, r1 = bore / 2, od / 2
    ri = r1 - t                                    # the needles' outer raceway
    dw = ri - r0 - 2 * CLEAR
    cup = _rev([(r0 + 0.3 * dw, 0), (r1, 0), (r1, width), (r0 + 0.3 * dw, width), (r0 + 0.3 * dw, width - t),
                (ri, width - t), (ri, t), (r0 + 0.3 * dw, t)])
    rm = (r0 + ri) / 2
    length = width - 2 * t - 0.6
    needle = Pos(rm, 0, t + 0.3) * Cylinder(dw / 2, length, align=MIN)
    n = floor(2 * pi * rm / (dw * 1.15))
    c = 0.35 * dw
    needles = _rev([(rm - c / 2, t + 0.3 + 0.25 * length), (rm + c / 2, t + 0.3 + 0.25 * length),
                    (rm + c / 2, t + 0.3 + 0.75 * length), (rm - c / 2, t + 0.3 + 0.75 * length)])
    for k in range(n):
        needles += needle.rotate(Axis.Z, 360 * k / n)
    return {"cup": _one(cup), "needles": _one(needles)}


def needle_thrust(bore: float, od: float, width: float) -> dict[str, Solid]:
    """A needle thrust bearing (no races of its own: it runs on the faces either side), its needles
    radial in a flat cage: {'needles'}; z from 0 to width."""
    dw = width - 2 * CLEAR                          # the needles fill the gap between the two faces
    r0, r1 = bore / 2, od / 2
    rc = r0 + 0.12 * (r1 - r0)                      # the cage's inner and outer bands
    rc1 = r1 - 0.12 * (r1 - r0)
    n = floor(2 * pi * (rc + 0.3) / (dw * 1.25))
    t = 0.35 * dw
    zc = width / 2
    needles = _rev([(r0, zc - t / 2), (r1, zc - t / 2), (r1, zc + t / 2), (r0, zc + t / 2)])
    needle = Pos(rc + 0.3, 0, zc) * Rot(0, 90, 0) * Cylinder(dw / 2, rc1 - rc - 0.6, align=MIN)
    for k in range(n):
        needles += needle.rotate(Axis.Z, 360 * k / n)
    return {"needles": _one(needles)}


def _torus(r_major: float, r_minor: float) -> Solid:
    """A ring of circular section about Z, in the plane z = 0 (the raceways' grooves)."""
    from build123d import Circle, Plane
    return revolve(Plane.XZ * Pos(r_major, 0) * Circle(r_minor), Axis.Z, 360)


def flipped(parts: dict[str, Solid], width: float) -> dict[str, Solid]:
    """The bearing turned over within its width (its back face at z = width)."""
    return {k: Pos(0, 0, width) * Rot(180, 0, 0) * v for k, v in parts.items()}
