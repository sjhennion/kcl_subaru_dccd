"""Straight bevel gears with exact tooth form, for the differential's pinions and side gears.

A straight bevel gear's teeth are conical: every line on a flank runs through the apex (the
differential's centre, where the pinions' and side gears' axes meet). On a sphere about the apex the
flank is a spherical involute: the curve a point of a great circle traces as the circle rolls on the
base cone (sin(base) = sin(pitch) cos(pressure angle)). Two such gears on intersecting axes are
conjugate: they turn at the tooth ratio with line contact. Below the base cone the flank runs on
radially to the root.

Built exactly and quickly: the tooth outline on the sphere is projected from the apex onto two
planes across the gear's axis, beyond both ends of the gear, and the two planar wires are joined by
straight lines (a ruled loft), which are the lines through the apex. That ring is cut once to the
gear's outline of revolution: the teeth between the back cone (the heel, square to the pitch cone)
and the front cone (the toe), the body inside the root cone. Face and root cones come out exact, as
circles in the two planes.

Gear-local frame: the axis +Z, the apex at the origin, the teeth on a cone opening toward +Z;
tooth 0 centred on azimuth `phase` (degrees from +X).
"""
from math import acos, asin, atan2, cos, pi, radians, sin, sqrt, tan

from build123d import Line, Solid, Spline, ThreePointArc, Wire, make_face, revolve, Axis, Polyline

__all__ = ["geometry", "gear", "band", "behind_heel", "back_cone", "front_cone", "cone_point"]


def pitch_angles(n: int, n_mate: int) -> float:
    """Pitch cone half-angle (radians) of a gear of n teeth against one of n_mate, axes at 90 degrees."""
    return atan2(n, n_mate)


def geometry(n: int, n_mate: int, module: float, pressure_deg: float, addendum: float, dedendum: float,
             face_width: float) -> dict:
    """Cone angles (radians) and distances of one gear of the pair."""
    dp = pitch_angles(n, n_mate)
    R = module * sqrt(n * n + n_mate * n_mate) / 2                  # cone distance at the heel
    return {"n": n, "R": R, "b": face_width, "dp": dp,
            "db": asin(sin(dp) * cos(radians(pressure_deg))),       # the base cone
            "da": dp + addendum / R, "df": dp - dedendum / R}


def _involute(db: float, theta: float) -> float:
    """Azimuth of the spherical involute on base cone db (starting at azimuth 0) where it reaches
    polar angle theta (>= db), on the unit sphere."""
    a = acos(min(1.0, cos(theta) / cos(db)))                       # the great circle's unrolled arc
    d = a / sin(db)                                                # the roll about the axis
    cx, cy = sin(db) * cos(d), sin(db) * sin(d)
    px, py = cx * cos(a) + sin(d) * sin(a), cy * cos(a) - cos(d) * sin(a)
    return atan2(py, px)


def _half_angle(g: dict, theta: float, half_at_pitch: float) -> float:
    """Half the tooth's angular thickness (about the axis) at polar angle theta."""
    off = half_at_pitch + _involute(g["db"], g["dp"])               # left flank: -half at the pitch cone
    return off - _involute(g["db"], max(theta, g["db"]))


def outline(g: dict, backlash: float, land: float, points: int = 12):
    """Tooth 0's flank on the unit sphere as (polar, half-angle) pairs from root to tip, the tip
    lowered to a small land if the flanks would meet below the face cone."""
    R, n = g["R"], g["n"]
    half = pi / n / 2 - backlash / 2 / (R * sin(g["dp"]))          # at the pitch cone, at the heel
    tip = g["da"]
    if _half_angle(g, tip, half) * 2 * R * sin(tip) < land:        # pointed: find the land
        lo, hi = g["dp"], g["da"]
        for _ in range(60):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if _half_angle(g, m, half) * 2 * R * sin(m) > land else (lo, m)
        tip = lo
    t0 = max(g["df"], g["db"])
    flank = [(t0 + (tip - t0) * i / (points - 1),) for i in range(points)]
    flank = [(t, _half_angle(g, t, half)) for (t,) in flank]
    radial = g["df"] < g["db"]                                     # below the base cone: radial to the root
    return flank, radial, tip


def _profile_wire(g: dict, h: float, phase: float, backlash: float, land: float) -> Wire:
    """The whole gear's outline projected from the apex onto the plane z = h."""
    n = g["n"]
    flank, radial, tip = outline(g, backlash, land)
    P = lambda t, a: (h * tan(t) * cos(a), h * tan(t) * sin(a), h)
    edges = []
    for k in range(n):
        c = radians(phase) + 2 * pi * k / n
        nxt = c + 2 * pi / n
        root_half = flank[0][1]
        left = [P(t, c - a) for t, a in flank]
        right = [P(t, c + a) for t, a in reversed(flank)]
        if radial:
            edges.append(Line(P(g["df"], c - root_half), left[0]))
        edges += [Spline(*left), ThreePointArc(left[-1], P(tip, c), right[0]), Spline(*right)]
        if radial:
            edges.append(Line(right[-1], P(g["df"], c + root_half)))
        a0, a1 = c + root_half, nxt - root_half
        edges.append(ThreePointArc(P(g["df"], a0), P(g["df"], (a0 + a1) / 2), P(g["df"], a1)))
    return Wire(edges)


def _rz_face(points):
    return make_face(Polyline(*[(r, 0, z) for r, z in points], close=True))


BEHIND = 0.01                                      # radians inside the root cone, behind the heel


def band(g: dict) -> list[tuple[float, float]]:
    """The teeth's outline in (r, z), for a gear's outline of revolution: from the toe at the tips to
    the heel at the tips, then down the heel to just inside the root cone (not on it: a face along
    the ring's own root surface upsets the boolean)."""
    hi = g["da"] + 0.02
    return [front_cone(g, hi), back_cone(g, hi), back_cone(g, g["df"] - BEHIND)]


def behind_heel(g: dict, rho: float) -> tuple[float, float]:
    """(r, z) at distance rho from the apex, just inside the root cone: the body's edge behind the heel."""
    return cone_point(g, rho, g["df"] - BEHIND)


def gear(g: dict, phase: float, backlash: float, land: float, outline_rz: list[tuple[float, float]],
         extra_rz: list[list[tuple[float, float]]] = ()) -> Solid:
    """The gear: the toothed ring (lofted through the apex, so it reaches the gear's whole length,
    solid inside the root cone) cut once to an outline of revolution in (r, z), which takes in the
    teeth (band(g)) and the body behind the root cone; then any further bodies of revolution reaching
    past the tips (a rim), fused by overlapping volume."""
    zs = [z for _, z in outline_rz]
    ring = Solid.loft([_profile_wire(g, min(zs) - 1, phase, backlash, land),
                       _profile_wire(g, max(zs) + 1, phase, backlash, land)], ruled=True)
    seam = phase + 90 / g["n"]                     # turned so the seams fall on a flank, not a tooth's or
    rev = lambda pts: revolve(_rz_face(pts), Axis.Z, 360).rotate(Axis.Z, seam)   # space's centre line
    out = ring & rev(outline_rz)
    for pts in extra_rz:
        out += rev(pts)
    return out.solids()[0] if len(out.solids()) == 1 else out


def cone_point(g: dict, rho: float, polar: float) -> tuple[float, float]:
    """(r, z) of the point at distance rho from the apex on the cone of the given polar angle."""
    return rho * sin(polar), rho * cos(polar)


def back_cone(g: dict, polar: float) -> tuple[float, float]:
    """(r, z) where the cone of the given polar angle meets the back cone (the heel)."""
    return cone_point(g, g["R"] / cos(polar - g["dp"]), polar)


def front_cone(g: dict, polar: float) -> tuple[float, float]:
    """(r, z) where the cone of the given polar angle meets the front cone (the toe)."""
    return cone_point(g, (g["R"] - g["b"]) / cos(polar - g["dp"]), polar)

