"""Gearbox castings as lofted shells: ten-cornered outlines with rounded corners, one per station along Z.

The joint face's outline (the extension case spec, traced from MT-00476) gives the corners; each station
stretches them to its own extent, read off the side profile MT-00981 (height) and the photos (width). All
outlines have the same number of points in the same order, so any two stations can be joined.
"""
from math import acos, cos, hypot, pi, sin, tan

from build123d import Polyline, loft, make_face

ARC = 4                                              # points on each rounded corner


def outline(corners, x, y):
    """The normalised corners stretched to x = [right, left] (car's right +) and y = [bottom, top], mm."""
    return [(x[1] + (x[0] - x[1]) * u, y[0] + (y[1] - y[0]) * v) for u, v in corners]


def inset(pts, d):
    """The polygon moved in by d (out if negative), corners mitred; pts counter-clockwise or not."""
    n = len(pts)
    area = sum(pts[i - 1][0] * pts[i][1] - pts[i][0] * pts[i - 1][1] for i in range(n))
    s = 1 if area > 0 else -1
    out = []
    for i in range(n):
        (ax, ay), (bx, by), (cx, cy) = pts[i - 1], pts[i], pts[(i + 1) % n]
        l1, l2 = hypot(bx - ax, by - ay), hypot(cx - bx, cy - by)
        n1, n2 = (-(by - ay) / l1 * s, (bx - ax) / l1 * s), (-(cy - by) / l2 * s, (cx - bx) / l2 * s)
        k = d / (1 + n1[0] * n2[0] + n1[1] * n2[1])
        out.append((bx + k * (n1[0] + n2[0]), by + k * (n1[1] + n2[1])))
    return out


def rounded(pts, r):
    """The polygon with its corners rounded (radius r, less where an edge is short), ARC + 1 points each."""
    n, out = len(pts), []
    for i in range(n):
        a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
        u = ((a[0] - b[0]), (a[1] - b[1])); v = ((c[0] - b[0]), (c[1] - b[1]))
        lu, lv = hypot(*u), hypot(*v)
        u, v = (u[0] / lu, u[1] / lu), (v[0] / lv, v[1] / lv)
        half = acos(max(-1, min(1, u[0] * v[0] + u[1] * v[1]))) / 2
        t = min(r / tan(half), 0.45 * lu, 0.45 * lv)
        rr = t * tan(half)
        m = (u[0] + v[0], u[1] + v[1]); lm = hypot(*m)
        o = (b[0] + m[0] / lm * rr / sin(half), b[1] + m[1] / lm * rr / sin(half))
        p, q = (b[0] + u[0] * t, b[1] + u[1] * t), (b[0] + v[0] * t, b[1] + v[1] * t)
        w = pi - 2 * half                                        # the arc's angle
        e0, e1 = (p[0] - o[0], p[1] - o[1]), (q[0] - o[0], q[1] - o[1])
        for k in range(ARC + 1):
            f = k / ARC
            s0, s1 = sin((1 - f) * w) / sin(w), sin(f * w) / sin(w)
            out.append((o[0] + s0 * e0[0] + s1 * e1[0], o[1] + s0 * e0[1] + s1 * e1[1]))
    return out


def solid(stations, d=0.0, r=14.0, ends=(0.0, 0.0)):
    """A solid through the stations [(z, corners)], moved in by d; ends: its two faces moved along z."""
    z = [s[0] for s in stations]
    z[0] += ends[0]
    z[-1] += ends[1]
    faces = [make_face(Polyline(*[(x, y, zz) for x, y in rounded(inset(p, d), max(2.0, r - d))], close=True))
             for zz, (_, p) in zip(z, stations)]
    return loft(faces, ruled=True)


def at(stations, z):
    """The corners at z, between two stations."""
    for (z0, a), (z1, b) in zip(stations, stations[1:]):
        if min(z0, z1) <= z <= max(z0, z1):
            f = (z - z0) / (z1 - z0)
            return [(p[0] + (q[0] - p[0]) * f, p[1] + (q[1] - p[1]) * f) for p, q in zip(a, b)]
    raise ValueError(f"no station at z {z}")


def inside(pts, x, y):
    """Is (x, y) inside the polygon?"""
    hit = False
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
        if (ay > y) != (by > y) and x < (bx - ax) * (y - ay) / (by - ay) + ax:
            hit = not hit
    return hit


def clearance(pts, x, y):
    """Distance from (x, y) to the polygon's edges."""
    best = 1e9
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
        l2 = (bx - ax) ** 2 + (by - ay) ** 2
        f = max(0, min(1, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / l2))
        best = min(best, hypot(x - ax - f * (bx - ax), y - ay - f * (by - ay)))
    return best
