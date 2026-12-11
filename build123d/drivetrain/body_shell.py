"""Body shell (2004-2005 USDM WRX STi sedan), first pass: the upper body round its documented datum points.

specs/body_shell_2004_2005.yaml. The service manual's upper body datum points (BS-14 to BS-16, BS-19, BS-20) are
given as distances between holes: `solve` fits them into points of the body frame (chassis.py: x the car's right,
h up from the standard line, l rearward from (82)), anchored on the underbody's documented points. The panels are
drawn round them and round photos of an empty shell: the side panels (pillars, roof rail, sill, quarter; the door
openings and the rear wheel's arch cut from them), the roof and its headers, the windshield's and the rear window's
frames, the cowl, the front aprons with the fender rails on their documented holes, the radiator panel, the rear
wheelhouses, the parcel shelf, the bulkhead behind the rear seat, the trunk's floor, gutters and rear panel.
The doors, the hood, the fenders, the trunk lid and the glass bolt or bond on: they are not drawn.

`parts()`: the shell's panels, in the CAD frame.
"""
from functools import lru_cache
from math import atan2, cos, pi, sin, tan, acos
from pathlib import Path

import numpy as np
import yaml
from build123d import Edge, Face, Plane, Solid, Vector, Wire, extrude, mirror, thicken

from drivetrain import chassis, wheels
from drivetrain.drive_shafts import _tube, _unit

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "body_shell_2004_2005.yaml"
SIDES = {"left": -1, "right": 1}

COLOURS = {
    "shell_": (0.62, 0.64, 0.68),
    "shell_roof": (0.66, 0.68, 0.72),
    "shell_side_": (0.66, 0.68, 0.72),
    "shell_front_apron_": (0.56, 0.58, 0.62),
    "shell_rear_wheelhouse_": (0.56, 0.58, 0.62),
}
_UP = "the body's upper datum points (service manual BS-14 to BS-16, BS-19, BS-20; solved from their distances)"
EVIDENCE = {
    "shell_side_": ("estimate", f"Body side outer panel: through the centre pillar's gauge holes (20), (21), its door openings round (22), (73) ({_UP}); its rear arch 366 above the wheel's centre (documented, FS); shape from photos of an empty shell"),
    "shell_roof": ("documented", f"Roof: its front edge on (24) and (12), its rear on (50) and (51) ({_UP}); its crown estimated"),
    "shell_front_header": ("estimate", "The roof's front header under its edge, over the windshield; section estimated"),
    "shell_rear_header": ("estimate", "The roof's rear header under its edge, over the rear window; section estimated"),
    "shell_front_pillar_": ("documented", f"Front pillar's face to the windshield: from the side panel to the glass's edge by (12), (74) ({_UP}); shape estimated"),
    "shell_rear_pillar_": ("documented", f"Rear pillar's face to the rear window: from the side panel to the glass's edge by (51), (63) ({_UP}); shape estimated"),
    "shell_front_pillar_inner_": ("documented", f"Front pillar inner along the front door opening, the trim clip hole (74) on its inner face ({_UP}); section estimated"),
    "shell_rear_pillar_inner_": ("documented", f"Rear pillar inner along the rear door opening, the feeder line hole (63) on its inner face ({_UP}); section estimated"),
    "shell_roof_rail_": ("documented", f"Roof rail inner under the roof's edge, by (70) ({_UP}); section estimated"),
    "shell_centre_pillar_": ("documented", f"Centre pillar inner: the belt anchor (62) and trim clip (70) on it ({_UP}); section estimated"),
    "shell_hinge_pillar_": ("estimate", f"Hinge (front) pillar inner behind the side panel, by the fender's holes (18), (19) ({_UP}); section estimated"),
    "shell_cowl": ("documented", f"Cowl plenum ahead of the dash, the cowl panel's hole (10) on its lip ({_UP}); shape estimated"),
    "shell_cowl_top": ("estimate", "The windshield's lower flange over the dash; shape estimated"),
    "shell_fender_rail_": ("documented", f"Fender rail (the apron's upper member): its top through the fender's holes (2), (3) and the hood hinge's (4) ({_UP}); section estimated"),
    "shell_front_apron_": ("documented", f"Front wheel apron round the tyre, from the fender rail to its inner wall, the strut tower (90) on it ({_UP}, BS-13); shape estimated"),
    "shell_radiator_panel": ("documented", f"Radiator panel ahead of the front frames, the radiator's hole (1) and the side gauge holes (5) on it ({_UP}); shape estimated"),
    "shell_rear_wheelhouse_": ("documented", f"Rear wheelhouse round the tyre, (73) on its front, the strut tower (91) on its top ({_UP}, BS-13); shape estimated"),
    "shell_parcel_shelf": ("documented", f"Parcel shelf, its harness hole (60) at its middle ({_UP}); the rear window's lower flange on its rear edge; shape estimated"),
    "shell_bulkhead": ("documented", f"Bulkhead behind the rear seat, its gauge holes (66) ({_UP}); its opening estimated"),
    "shell_trunk_floor_": ("estimate", "Trunk floor outboard of the rear floor, round the wheelhouses; shape estimated"),
    "shell_spare_well": ("estimate", "Spare wheel well in the trunk floor (photos: round, at the rear); size estimated"),
    "shell_gutter_": ("estimate", "Trunk opening's gutter between the quarter and the opening; shape estimated"),
    "shell_rear_panel": ("documented", f"Rear panel: from the rear skirt's holes (68), (76) up to the trunk opening's lip (69) ({_UP}); tail light openings estimated"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


# ---- the datum points -----------------------------------------------------------------------------------------------

def _ref(name):
    """'12R' -> ('12', 1); '12L' -> ('12', -1); '10' -> ('10', 0)."""
    if name[-1] in "RL" and name[:-1].isdigit():
        return name[:-1], (1 if name[-1] == "R" else -1)
    return name, 0


def solve(spec: dict | None = None) -> dict:
    """Each upper datum point (its right-side copy: half across, h, l), fitted to every documented distance."""
    if spec is None:
        return dict(_solved())
    return _solve(spec)


@lru_cache(maxsize=1)
def _solved():
    return tuple(_solve(load()).items())


def _solve(spec):
    dt = spec["datum"]
    D = chassis.datum()
    known = {k: np.array([v["half"], v["h"], v["l"]], float) for k, v in D.items()}
    for a, b in dt["same"].items():
        known[a] = known[b]
    start = {k: np.array(v, float) for k, v in dt["start"].items()}
    centre = set(dt["centre"])
    keys, idx, n = list(start), {}, 0
    for k in keys:
        idx[k] = n
        n += 2 if k in centre else 3
    x0 = np.concatenate([start[k][1:] if k in centre else start[k] for k in keys])
    E = [(*_ref(a), *_ref(b), d) for a, b, d in dt["distances"]]
    sig = dt["start_sigma"]

    def pt(v, k, s):
        if k in known:
            p = known[k]
        elif k in centre:
            p = np.array([0.0, v[idx[k]], v[idx[k] + 1]])
        else:
            p = v[idx[k]:idx[k] + 3]
        return np.array([s * p[0], p[1], p[2]])

    def res_jac(v):
        r, J = np.zeros(len(E) + n), np.zeros((len(E) + n, n))
        for i, (a, sa, b, sb, d) in enumerate(E):
            u = pt(v, a, sa) - pt(v, b, sb)
            dist = np.linalg.norm(u)
            r[i] = dist - d
            g = u / dist
            for k, s, sg in ((a, sa, 1.0), (b, sb, -1.0)):
                if k in known:
                    continue
                j = idx[k]
                if k in centre:
                    J[i, j:j + 2] += sg * g[1:]
                else:
                    J[i, j:j + 3] += sg * g * np.array([s, 1.0, 1.0])
        r[len(E):] = (v - x0) / sig
        J[len(E):, :] = np.eye(n) / sig
        return r, J

    v, lam = x0.copy(), 1e-3                               # Levenberg-Marquardt
    r, J = res_jac(v)
    cost = r @ r
    for _ in range(2000):
        A, g = J.T @ J, J.T @ r
        step = np.linalg.solve(A + lam * np.diag(np.diag(A)), -g)
        r2, J2 = res_jac(v + step)
        if r2 @ r2 < cost:
            done = cost - r2 @ r2 < 1e-14 * max(cost, 1.0)
            v, r, J, cost, lam = v + step, r2, J2, r2 @ r2, max(lam / 3, 1e-12)
            if done:
                break
        else:
            lam *= 4
            if lam > 1e12:
                break
    return {k: pt(v, k, 1) for k in keys}


def point(P, k, s=1):
    """Upper datum point k on side s (-1 left, +1 right; centre points either), body frame."""
    p = P[k]
    return np.array([s * p[0], p[1], p[2]])


def distance_errors(spec: dict | None = None) -> list:
    """(a, b, documented, solved) for every documented distance."""
    spec = spec or load()
    P = solve(spec)
    D = chassis.datum()
    known = {k: np.array([v["half"], v["h"], v["l"]], float) for k, v in D.items()}
    for a, b in spec["datum"]["same"].items():
        known[a] = known[b]
    at = lambda k, s: np.array([s * (known[k] if k in known else P[k])[0], *(known[k] if k in known else P[k])[1:]])
    out = []
    for a, b, d in spec["datum"]["distances"]:
        (ka, sa), (kb, sb) = _ref(a), _ref(b)
        out.append((a, b, d, float(np.linalg.norm(at(ka, sa) - at(kb, sb)))))
    return out


# ---- shapes in the body frame ---------------------------------------------------------------------------------------

def _smooth(t):
    t = min(max(t, 0.0), 1.0)
    return t * t * (3 - 2 * t)


def _box(x, h, l):
    return chassis._box(x, h, l)


def _poly(pts):
    return Face(Wire.make_polygon([Vector(*map(float, p)) for p in pts], close=True))


def _prism_x(lh, x0, x1):
    """A side-view outline (l, h) as a prism across x from x0 to x1."""
    return extrude(_poly([(x0, h, l) for l, h in lh]), amount=x1 - x0, dir=(1, 0, 0))


def _prism_l(xh, l0, l1):
    """A front-view outline (x, h) as a prism along l."""
    return extrude(_poly([(x, h, l0) for x, h in xh]), amount=l1 - l0, dir=(0, 0, 1))


def _prism_h(xl, h0, h1):
    """A plan outline (x, l) as a prism up h."""
    return extrude(_poly([(x, h0, l) for x, l in xl]), amount=h1 - h0, dir=(0, 1, 0))


def _surface(rows):
    # smoothed: the plain fit oscillates up to ~14 mm off the points near an edge; smoothed, within 0.5 mm
    return Face.make_surface_from_array_of_points([[Vector(*map(float, p)) for p in row] for row in rows], smoothing=(1, 1, 1))


def _sheet(rows, t, toward):
    """A sheet t thick through a grid of points (rows of body-frame points), thickened toward a direction."""
    return thicken(_surface(rows), t, normal_override=tuple(map(float, toward)))


def _corner(p0, p1, p2, r, n=6):
    """Points rounding the corner at p1 (between p0 and p2) to r (less where its sides are short)."""
    a, b = _unit(p0 - p1), _unit(p2 - p1)
    ang = acos(float(np.clip(a @ b, -1, 1)))
    if ang > pi - 1e-3:
        return [p1]
    rr = min(r, 0.45 * np.linalg.norm(p0 - p1) * tan(ang / 2), 0.45 * np.linalg.norm(p2 - p1) * tan(ang / 2))
    d = rr / tan(ang / 2)
    t0, t1 = p1 + a * d, p1 + b * d
    c = p1 + _unit(a + b) * rr / sin(ang / 2)
    th0, th1 = atan2(*(t0 - c)[::-1]), atan2(*(t1 - c)[::-1])
    dth = (th1 - th0 + pi) % (2 * pi) - pi
    return [c + rr * np.array([cos(th0 + dth * k / n), sin(th0 + dth * k / n)]) for k in range(n + 1)]


def _rounded(pts, r, n=6):
    """A closed outline (2D points) with its corners rounded to r."""
    pts = [np.asarray(p, float) for p in pts]
    return [q for i in range(len(pts)) for q in _corner(pts[i - 1], pts[i], pts[(i + 1) % len(pts)], r, n)]


def _round_open(pts, r, n=6):
    """An open polyline (2D points) with its inner corners rounded to r."""
    pts = [np.asarray(p, float) for p in pts]
    return [pts[0]] + [q for i in range(1, len(pts) - 1) for q in _corner(pts[i - 1], pts[i], pts[i + 1], r, n)] + [pts[-1]]


def _resample(pts, n):
    """n points equally spaced along a polyline."""
    pts = np.asarray(pts, float)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    u = np.linspace(0, s[-1], n)
    return np.array([[np.interp(x, s, pts[:, i]) for i in range(pts.shape[1])] for x in u])


def _vault(inner, outer, t, centre):
    """A sheet t thick from an inner edge to an outer edge (body-frame points, station by station along a profile
    in side view), its thickness away from `centre` (l, h): a loft of thin sections, no offset surface."""
    def normals(P):
        P2 = np.array([[p[2], p[1]] for p in P])
        out = []
        for j in range(len(P2)):
            tg = _unit(P2[min(j + 1, len(P2) - 1)] - P2[max(j - 1, 0)])
            n = np.array([-tg[1], tg[0]])
            out.append(n if n @ (P2[j] - centre) > 0 else -n)
        return out
    ni, no = normals(inner), normals(outer)
    secs = []
    for i, o, a, b in zip(inner, outer, ni, no):
        q = [i, o, (o[0], o[1] + t * b[1], o[2] + t * b[0]), (i[0], i[1] + t * a[1], i[2] + t * a[0])]
        secs.append(Wire.make_polygon([Vector(*map(float, p)) for p in q], close=True))
    return Solid.make_loft(secs)


def _outward(prof, centre, d):
    """A side-view profile (l, h) moved d along its normal, away from centre (l, h)."""
    P2 = np.asarray(prof, float)
    out = []
    for j in range(len(P2)):
        tg = _unit(P2[min(j + 1, len(P2) - 1)] - P2[max(j - 1, 0)])
        n = np.array([-tg[1], tg[0]])
        out.append(P2[j] + d * (n if n @ (P2[j] - centre) > 0 else -n))
    return out


def _hit(a, b):
    A, B = a.bounding_box(), b.bounding_box()
    a0, a1, b0, b1 = tuple(A.min), tuple(A.max), tuple(B.min), tuple(B.max)
    return all(a0[i] < b1[i] and b0[i] < a1[i] for i in range(3))


def _less(part, *others):
    for o in others:
        if o is not None and _hit(part, o):
            part = part - o
    return part


# ---- the shell -------------------------------------------------------------------------------------------------------

class _Shell:
    """The shell's shapes (body frame), built once."""

    def __init__(self, spec, F):
        self.S, self.F, self.P = spec, F, solve(spec)
        self.t = spec["sheet"]
        P = self.P
        self.x21, self.h21 = P["21"][0], P["21"][1]
        self.x20, self.h20 = P["20"][0], P["20"][1]

    # the side panel's surface: x at (h, l)
    def X(self, h, l):
        sd = self.S["side"]
        sl = (self.x20 - self.x21) / (self.h20 - self.h21)
        if h <= self.h21:
            x = sd["sill_x"] + (self.x21 - sd["sill_x"]) * h / self.h21
        elif h <= self.h20:
            x = self.x21 + sl * (h - self.h21)
        else:
            x = self.x20 + sl * (h - self.h20) - sd["tumble"] * (h - self.h20) ** 2
        q = sd["quarter"]
        ha, hb, hc = q["h"]
        hump = _smooth((h - 50) / (ha - 50)) if h < ha else (1.0 if h <= hb else 1 - _smooth((h - hb) / (hc - hb)))
        x += q["bulge"] * _smooth((l - q["from_l"][0]) / (q["from_l"][1] - q["from_l"][0])) * hump
        rr = sd["rear_round"]
        if l > rr["from_l"]:
            x -= rr["in"] * ((l - rr["from_l"]) / (rr["to_l"] - rr["from_l"])) ** 2
        return x

    def rail_top(self, l):
        rr = self.S["side"]["roof_rail"]
        return rr["top"] - rr["drop"] * (l - rr["at"]) ** 2

    # the roof's surface
    def Hc(self, l):
        c = self.S["roof"]["centre"]
        (lf, hf), (lp, hp), (lr, hr) = c["front"], c["peak"], c["rear"]
        if l <= lp:
            return hp - (hp - hf) * ((l - lp) / (lf - lp)) ** 2
        return hp - (hp - hr) * ((l - lp) / (lr - lp)) ** 2

    def roof_l(self, x):
        R = self.S["roof"]
        k = (x / R["half"]) ** 2
        return (R["front_l"]["centre"] + (R["front_l"]["corner"] - R["front_l"]["centre"]) * k,
                R["rear_l"]["centre"] + (R["rear_l"]["corner"] - R["rear_l"]["centre"]) * k)

    def Hr(self, x, l):
        k = (x / self.S["roof"]["half"]) ** 2
        he = self.rail_top(l) + 2.0
        return he + (self.Hc(l) - he) * (1 - k)

    # the fender rail's top line (through (2), (3), (4))
    def rail_line(self):
        S, P = self.S["fender_rail"], self.P
        p2, p3, p4 = P["2"], P["3"], P["4"]
        f = np.array([p2[0] - 20, p2[1], S["front_l"]])                 # level ahead of (2), to the radiator panel
        r = p4 + (p4 - p3) * (S["rear_l"] - p4[2]) / (p4[2] - p3[2])
        return np.array([f, p2, p3, p4, r])

    def rail_at(self, l):
        L = self.rail_line()
        return np.interp(l, L[:, 2], L[:, 0]), np.interp(l, L[:, 2], L[:, 1])

    def strut(self, axle, side):
        """The strut's clamp K, top T, axis a (body frame) on this corner."""
        wsp = wheels.load()
        C = wheels.corner(axle, side, wsp)
        K, T, a, fb = wheels.strut_axis(C, wsp)
        F = self.F
        b = lambda p: chassis.to_body(F, p)
        A = np.array([a[0], np.asarray(a) @ F["U"], np.asarray(a) @ F["R"]])
        return b(K), b(T), _unit(A)

    def wheel(self, axle, side):
        wsp = wheels.load()
        return chassis.to_body(self.F, wheels.corner(axle, side, wsp)["pt"](0, 0, 0))

    # ---- the side panel ----
    def side_sheet(self):
        """The side panel's sheet before its outline and openings: a loft of thin sections along the car, each a
        spline through the surface's x at its heights and the same moved in by the sheet (no offset surface)."""
        S, t = self.S["side"], self.t
        wires = []
        for l in np.linspace(S["outline"][0][0], 3605, 40):
            o = [Vector(self.X(h, l), h, l) for h in np.linspace(-5, 1135, 30)]
            i = [Vector(p.X - t, p.Y, p.Z) for p in reversed(o)]
            wires.append(Wire([Edge.make_spline(o), Edge.make_line(o[-1], i[0]), Edge.make_spline(i), Edge.make_line(i[-1], o[0])]))
        return Solid.make_loft(wires)

    def side_outline(self):
        S = self.S["side"]
        rr = S["roof_rail"]
        pts = [tuple(p) for p in S["outline"]]
        l0, l1 = rr["l"]
        pts += [(l, self.rail_top(l)) for l in np.linspace(l1 - 5, l0, 14)]
        pts += [tuple(S["front_pillar"]["foot"]), (S["outline"][0][0], S["front_pillar"]["foot"][1])]
        return pts

    def side(self):
        S, t = self.S["side"], self.t
        panel = self.side_sheet() & _prism_x(self.side_outline(), 500, 950)
        for door in ("front_door", "rear_door"):
            panel -= _prism_x([tuple(p) for p in _rounded(S[door], S["door_corner_r"])], 500, 950)
        W = self.wheel("rear", "right")
        panel -= _tube(500 - 1, 950, 0, S["rear_arch"]["r"], np.array([0.0, W[1], W[2]]), (1, 0, 0))
        return panel

    def Xin(self, h, l):
        """Just inside the side panel (where the panels inboard of it stop)."""
        return self.X(h, l) - self.t - 0.3

    def roof(self):
        R, t = self.S["roof"], self.t
        rows = []
        for x in np.linspace(-R["half"], R["half"], 21):
            lf, lr = self.roof_l(x)
            rows.append([(x, self.Hr(x, l), l) for l in np.linspace(lf, lr, 24)])
        return _sheet(rows, t, (0, -1, 0))

    def _strip(self, a0, a1, b0, b1, toward, n=8):
        A = [np.asarray(a0, float) + (np.asarray(a1, float) - np.asarray(a0, float)) * u for u in np.linspace(0, 1, n)]
        B = [np.asarray(b0, float) + (np.asarray(b1, float) - np.asarray(b0, float)) * u for u in np.linspace(0, 1, n)]
        return _sheet([A, [(p + q) / 2 for p, q in zip(A, B)], B], self.t, toward)

    def front_pillar(self):
        S, G = self.S["side"], self.S["glass"]["windshield"]
        fl, fh = S["front_pillar"]["foot"]
        l1 = S["roof_rail"]["l"][0]
        h1 = self.rail_top(l1)
        return self._strip((self.X(fh, fl), fh, fl), (self.X(h1, l1), h1, l1), G["foot"], G["top"], (-1, 0, 1))

    def rear_pillar(self):
        S, G = self.S["side"], self.S["glass"]["rear"]
        l0 = S["roof_rail"]["l"][1] - 5
        h0 = self.rail_top(l0)
        lb, hb = S["outline"][-1]
        return self._strip((self.X(h0, l0), h0, l0), (self.X(hb, lb), hb, lb), G["top"], G["foot"], (-1, 0, -1))

    def headers(self):
        Hd, t = self.S["header"], self.t
        out = []
        for end, sg in (("front", 1), ("rear", -1)):
            pts = []
            for x in np.linspace(-600, 600, 13):
                edge = self.roof_l(x)[0 if end == "front" else 1] + sg * 3        # the roof lowest at its edge
                h = min(self.Hr(x, edge), self.Hr(x, edge + sg * Hd["width"]))
                pts.append(np.array([x, h - t - 3 - Hd["height"], edge + sg * Hd["width"] / 2]))
            out.append((chassis._member(pts, Hd["width"], Hd["height"], t), f"shell_{end}_header"))
        return out

    def rail_inner(self):
        R = self.S["rail_inner"]
        pts = [np.array([R["x"], self.rail_top(l) - R["below"], l]) for l in np.linspace(*R["l"], 7)]
        return chassis._member(pts, R["width"], R["height"], self.t)

    def _pillar(self, sections, x_in=None):
        """A channel inside the side panel (open toward it): sections (h, l front, l rear, depth or None for x_in)."""
        t = self.t

        def rect(h, l0, l1, x0, x1):
            return Wire.make_polygon([Vector(x0, h, l0), Vector(x1, h, l0), Vector(x1, h, l1), Vector(x0, h, l1)], close=True)

        def xs(h, l0, l1, depth):
            xo = self.X(h, (l0 + l1) / 2) - t - 0.3
            return (x_in if depth is None else xo - depth), xo
        outer = Solid.make_loft([rect(h, l0, l1, *xs(h, l0, l1, d)) for h, l0, l1, d in sections], ruled=True)
        # the cavity: the same sections less the walls, carried past both ends, open outboard
        def lerp(s0, s1, h):
            u = (h - s0[0]) / (s1[0] - s0[0])
            return [h] + [a + (b - a) * u if a is not None else None for a, b in zip(s0[1:], s1[1:])]
        ext = [lerp(sections[0], sections[1], sections[0][0] - 40)] + [list(s) for s in sections] + \
              [lerp(sections[-2], sections[-1], sections[-1][0] + 40)]
        inner = []
        for h, l0, l1, d in ext:
            x0, x1 = xs(h, l0, l1, d)
            inner.append(rect(h, l0 + t, l1 - t, x0 + t, x1 + 30))
        cav = Solid.make_loft(inner, ruled=True)
        return outer - cav

    def centre_pillar(self):
        B = self.S["pillar_b"]
        return self._pillar([(h, l0, l1, d) for (h, l0, l1), d in zip(B["l"], B["depth"])])

    def _door_edge(self, door, h, rear):
        """Where a door opening's edge (its front edge, or its rear: rear=True) is at height h (l)."""
        pts = self.S["side"][door]
        best = None
        for p, q in zip(pts, pts[1:] + pts[:1]):
            (l0, h0), (l1, h1) = p, q
            if h1 != h0 and min(h0, h1) <= h <= max(h0, h1):
                l = l0 + (l1 - l0) * (h - h0) / (h1 - h0)
                if best is None or (l > best if rear else l < best):
                    best = l
        return best

    def front_pillar_inner(self):
        A, P, t = self.S["pillar_a"], self.P, self.t
        p = P[A["through"]]
        depth = self.X(p[1], p[2]) - t - 0.3 - p[0]
        secs = []
        for h in A["h"]:
            l1 = self._door_edge("front_door", h, rear=False) + A["behind_door"]
            secs.append((h, l1 - A["length"], l1, depth))
        return self._pillar(secs)

    def rear_pillar_inner(self):
        C, P, t = self.S["pillar_c"], self.P, self.t
        p = P[C["through"]]
        depth = self.X(p[1], p[2]) - t - 0.3 - p[0]
        secs = []
        for h in C["h"]:
            l0 = self._door_edge("rear_door", h, rear=True) + C["ahead_of_door"]
            secs.append((h, l0, l0 + C["length"], depth))
        return self._pillar(secs)

    def hinge_pillar(self):
        H = self.S["hinge_pillar"]
        l0, l1 = H["l"]
        return self._pillar([(H["h"][0], l0, l1, None), (H["h"][1], l0, l1, None)], x_in=H["x_in"])

    def cowl(self):
        C, t = self.S["cowl"], self.t
        l0, l1 = C["l"]
        h0, h1 = C["h"]
        x = [-C["half"], C["half"]]
        return _box(x, [h0, h0 + t], [l0, l1]) + _box(x, [h0, h1], [l0, l0 + t]) + _box(x, [h1 - t, h1], [l0, l0 + C["lip"]])

    def cowl_top(self):
        G = self.S["glass"]["windshield"]
        gx, gh, gl = G["foot"]
        base = lambda x: (x, 651.5 + (gh - 650) * (x / gx) ** 2, 421 + (gl - 420) * (x / gx) ** 2)
        A = [base(x) for x in np.linspace(-gx, gx, 13)]
        B = [(x, h, l - 70) for x, h, l in A]                     # level forward, over the dash's top
        return _sheet([A, [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2) for a, b in zip(A, B)], B], self.t, (0, -1, 0))

    def fender_rail(self):
        R = self.S["fender_rail"]
        pts = [p - np.array([0, R["height"], 0]) for p in self.rail_line()]
        return chassis._member(pts, R["width"], R["height"], self.t)

    def front_apron(self, side):
        """The wheel apron: a vault from its inner wall's top edge (an arch round the wheel) out to the fender rail's
        underside, front and rear walls down to their feet; the inner wall; the strut's way through, housed inboard."""
        A, t, s = self.S["front_apron"], self.t, SIDES[side]
        W = self.wheel("front", "right")
        lf, lr = A["ends_l"]
        rw = self.S["fender_rail"]["width"]
        # the outer edge: up the front wall, along the rail's underside, down the rear wall
        rb = lambda l: self.rail_at(l)[1] - self.S["fender_rail"]["height"] - 2
        outer = [(lf, A["foot_h"])] + [(l, rb(l)) for l in np.linspace(lf, lr, 16)] + [(lr, A["foot_h"])]
        # the inner edge: an arch round the wheel's centre
        R = A["arch_r"]
        th0, th1 = acos((lf - W[2]) / R), acos((lr - W[2]) / R)
        arch = [(W[2] + R * cos(th), W[1] + R * sin(th)) for th in np.linspace(th0, th1, 16)]
        inner = [(lf, A["wall_foot_h"])] + arch + [(lr, A["wall_foot_h"])]
        n = 36
        Ro, Ri = _resample(_round_open(outer, 60), n), _resample(_round_open(inner, 60), n)
        vault = _vault([(A["x_in"], i[1], i[0]) for i in Ri], [(self.rail_at(o[0])[0] - rw / 2 - 0.5, o[1], o[0]) for o in Ro],
                       t, np.array([W[2], W[1]]))
        wall = _prism_x(_outward(Ri, np.array([W[2], W[1]]), t / 2), A["x_in"] - t, A["x_in"] + 0.5)   # into the vault's edge
        apron = vault + wall
        if s < 0:
            apron = mirror(apron, Plane.YZ)
        # the strut's way through, and its housing inboard of the wall
        K, T, a = self.strut("front", side)
        L = float(np.linalg.norm(T - K))
        r = self.S_tower("front")
        apron -= _tube(-200, L + 80, 0, r, K, a)
        z0, z1 = (A["wall_foot_h"] - K[1]) / a[1], (self.skirt_h("front") + 2 - K[1]) / a[1]
        house = _tube(z0, z1, r, r + t, K, a) & _box(sorted([s * (A["x_in"] - 0.01), s * 200]), [-100, 1000], [-1000, 1500])
        return apron + house

    def S_tower(self, axle):
        return chassis.load()["body"]["towers"][axle]["r"]

    def skirt_h(self, axle):
        """The strut tower's skirt's foot (its tower's documented top less its depth)."""
        cs = chassis.load()
        D = chassis.datum(cs)
        return D["90" if axle == "front" else "91"]["h"] - cs["body"]["towers"][axle]["depth"]

    def radiator_panel(self):
        R, t = self.S["radiator_panel"], self.t
        l0, l1 = R["l"]
        U, Lo = R["upper"], R["lower"]
        up = _box([-U["half"], U["half"]], U["h"], [l0, l1]) - _box([-U["half"] + t, U["half"] - t], [U["h"][0] - 1, U["h"][1] - t], [l0 + t, l1 - t])
        lo = _box([-Lo["half"], Lo["half"]], Lo["h"], [l0, l1]) - _box([-Lo["half"] + t, Lo["half"] - t], [Lo["h"][0] + t, Lo["h"][1] + 1], [l0 + t, l1 - t])
        part = up + lo
        px = R["post_x"]
        wg = R["wing"]
        for s in (-1, 1):
            x = sorted([s * px[0], s * px[1]])
            post = _box(x, [Lo["h"][0] + t - 0.5, U["h"][1] - t + 0.5], [l0 + t - 0.5, l1 - t + 0.5])
            post -= _box([x[0] + t, x[1] - t], [Lo["h"][1] - 2, U["h"][0] + 2], [l0 + 5 + t, l1 + 1])
            wx = sorted([s * wg["x"][0], s * wg["x"][1]])
            wing = _box(wx, [wg["h"][0], U["h"][0] + 0.5], [l1 - t, l1])
            lt = wg["light"]
            wing -= _box(sorted([s * lt["x"][0], s * lt["x"][1]]), lt["h"], [l1 - 10, l1 + 10])
            part += post + wing
        return part

    def rear_wheelhouse(self, side):
        Wh, t, s = self.S["rear_wheelhouse"], self.t, SIDES[side]
        W = self.wheel("rear", side)
        r_lip, r_top = Wh["r"]
        rad = lambda th: r_lip + (r_top - r_lip) * sin(th) ** 4

        def angle(h, lo, hi):                                 # where the arch comes down to h
            for _ in range(60):
                m = (lo + hi) / 2
                if (W[1] + rad(m) * sin(m) - h) * (W[1] + rad(lo) * sin(lo) - h) <= 0:
                    hi = m
                else:
                    lo = m
            return (lo + hi) / 2
        th0 = angle(Wh["front_foot_h"], pi / 2, pi)
        th1 = angle(Wh["rear_foot_h"], 0.0, pi / 2)
        prof = [(W[2] + rad(th) * cos(th), W[1] + rad(th) * sin(th)) for th in np.linspace(th0, th1, 40)]
        xi = Wh["x_in"]
        arch = _vault([(s * xi, h, l) for l, h in prof], [(s * self.Xin(h, l), h, l) for l, h in prof], t, np.array([W[2], W[1]]))
        wx = sorted([s * (xi - t), s * (xi + 0.5)])
        wall = _prism_x(_outward(prof, np.array([W[2], W[1]]), t / 2), *wx)
        house = arch + wall
        K, T, a = self.strut("rear", side)
        L = float(np.linalg.norm(T - K))
        r = self.S_tower("rear")
        house -= _tube(-200, L + 80, 0, r, K, a)
        z0, z1 = (Wh["floor_h"] - K[1]) / a[1], (self.skirt_h("rear") + 2 - K[1]) / a[1]
        house += _tube(z0, z1, r, r + t, K, a) & _box(sorted([s * (xi - 0.01), s * 200]), [-100, 1000], [1500, 4000])
        return house

    def strut_ways(self):
        """Every strut's way through (cylinders round their axes), for the floors and bulkhead they pass."""
        out = []
        for side in SIDES:
            K, T, a = self.strut("rear", side)
            out.append(_tube(-200, float(np.linalg.norm(T - K)) + 80, 0, self.S_tower("rear") + 0.2, K, a))
        return out

    def parcel_shelf(self):
        Sh, t = self.S["parcel_shelf"], self.t
        l0, l1 = Sh["l"]
        h = Sh["h"]
        L = np.linspace(l0, l1, 8)
        edge = [(self.Xin(h + t, l), l) for l in L]
        shelf = _prism_h(edge + [(-x, l) for x, l in reversed(edge)], h, h + t)
        xl = self.Xin(Sh["lip_h"], l1)
        shelf += _box([-xl, xl], [h, Sh["lip_h"]], [l1 - t, l1])
        sp = Sh["speakers"]
        for s in (-1, 1):
            shelf -= _tube(h - 10, h + 10, 0, sp["r"], np.array([s * sp["x"], 0.0, sp["l"]]), (0, 1, 0))
        return shelf

    def bulkhead(self):
        B, t = self.S["bulkhead"], self.t
        h0, h1 = B["h"]
        xi = self.S["rear_wheelhouse"]["x_in"]
        r_top = self.S["rear_wheelhouse"]["r"][1]
        top_arch = self.wheel("rear", "right")[1] + r_top
        half = [(xi, h0), (xi, top_arch)] + [(self.Xin(h, B["l"]), h) for h in np.linspace(top_arch + 40, h1, 6)]
        out = [(x, h) for x, h in half] + [(-x, h) for x, h in reversed(half)]
        wall = _prism_l(out, B["l"] - t, B["l"])
        o = B["opening"]
        return wall - _box([-o["half"], o["half"]], o["h"], [B["l"] - 10, B["l"] + 10])

    def trunk_floor(self):
        T, t = self.S["trunk_floor"], self.t
        Wh = self.S["rear_wheelhouse"]
        W = self.wheel("rear", "right")
        l0, l1 = T["l"]
        back = W[2] + Wh["r"][0] - 5                       # behind the wheelhouse's rear foot
        xi = Wh["x_in"]
        edge = [(self.Xin(T["h"] + t, l), l) for l in np.linspace(back, l1, 8)]
        return _prism_h([(T["half_in"], l0), (xi, l0), (xi, back)] + edge + [(T["half_in"], l1)], T["h"], T["h"] + t)

    def spare_well(self):
        W, t = self.S["spare_well"], self.t
        h1 = self.S["trunk_floor"]["h"] - 0.9
        c = np.array([0.0, 0.0, W["l"]])
        return _tube(h1 - W["depth"], h1, W["r"] - t, W["r"], c, (0, 1, 0)) + _tube(h1 - W["depth"], h1 - W["depth"] + t, 0, W["r"], c, (0, 1, 0))

    def gutter(self):
        G, t = self.S["gutter"], self.t
        l0, l1 = self.S["parcel_shelf"]["l"][1], self.S["rear_panel"]["top"][0]
        edge = [(self.Xin(G["h"], l), l) for l in np.linspace(l0, l1, 8)]
        top = _prism_h([(G["x_in"], l0)] + edge + [(G["x_in"], l1)], G["h"] - t, G["h"])
        return top + _box([G["x_in"], G["x_in"] + t], [G["h"] - G["lip"], G["h"] - t], [l0, l1])

    def rear_panel(self):
        Rp, t = self.S["rear_panel"], self.t
        (lf, hf), (lt, ht) = Rp["foot"], Rp["top"]
        lat = lambda h: lf + (h - hf) * (lt - lf) / (ht - hf)
        edge = [(self.Xin(h, lat(h)), h, lat(h)) for h in np.linspace(hf, ht, 10)]
        face = _poly(edge + [(-x, h, l) for x, h, l in reversed(edge)])
        nrm = _unit(np.array([0.0, -(lt - lf), ht - hf]))          # square to it, forward
        panel = extrude(face, amount=t, dir=tuple(-nrm))
        panel += _box([-600, 600], [ht - t, ht], [lt - Rp["lip"], lt - 0.6])
        lt_ = Rp["lights"]
        for s in (-1, 1):
            panel -= _box(sorted([s * lt_["x"][0], s * lt_["x"][1]]), lt_["h"], [3300, 3800])
        return panel


def _build(spec, F):
    B = _Shell(spec, F)
    out = []
    side_r = B.side()
    roof = B.roof()
    side_r = _less(side_r, roof)
    fp_r = _less(B.front_pillar(), side_r, roof)
    rp_r = _less(B.rear_pillar(), side_r, roof)
    sides = {"right": side_r, "left": mirror(side_r, Plane.YZ)}
    fps = {"right": fp_r, "left": mirror(fp_r, Plane.YZ)}
    rps = {"right": rp_r, "left": mirror(rp_r, Plane.YZ)}
    out.append((roof, "shell_roof"))
    for side in SIDES:
        out += [(sides[side], f"shell_side_{side}"), (fps[side], f"shell_front_pillar_{side}"), (rps[side], f"shell_rear_pillar_{side}")]
    ri = _less(B.rail_inner(), side_r, roof)
    for h, lab in B.headers():
        out.append((_less(h, roof, *fps.values(), *rps.values(), ri, mirror(ri, Plane.YZ)), lab))

    cp = _less(B.centre_pillar(), side_r, ri)
    hp = _less(B.hinge_pillar(), side_r, fp_r)
    ai = _less(B.front_pillar_inner(), side_r, ri, fp_r, hp)
    ci = _less(B.rear_pillar_inner(), side_r, ri, rp_r)
    fr = B.fender_rail()
    for part, name in ((ri, "roof_rail"), (cp, "centre_pillar"), (hp, "hinge_pillar"), (ai, "front_pillar_inner"),
                       (ci, "rear_pillar_inner"), (fr, "fender_rail")):
        out += [(part, f"shell_{name}_right"), (mirror(part, Plane.YZ), f"shell_{name}_left")]
    rails = [fr, mirror(fr, Plane.YZ)]
    hps = [hp, mirror(hp, Plane.YZ)]

    aprons = {side: _less(B.front_apron(side), *rails) for side in SIDES}
    out += [(aprons[side], f"shell_front_apron_{side}") for side in SIDES]
    out.append((_less(B.cowl(), *aprons.values(), *rails, *hps), "shell_cowl"))
    out.append((_less(B.cowl_top(), *fps.values(), *aprons.values(), *rails), "shell_cowl_top"))
    out.append((B.radiator_panel(), "shell_radiator_panel"))

    houses = {side: _less(B.rear_wheelhouse(side), sides[side]) for side in SIDES}
    out += [(houses[side], f"shell_rear_wheelhouse_{side}") for side in SIDES]
    ways = B.strut_ways()
    shelf = _less(B.parcel_shelf(), *rps.values())
    out.append((shelf, "shell_parcel_shelf"))
    bulk = _less(B.bulkhead(), *houses.values(), shelf, *ways)
    out.append((bulk, "shell_bulkhead"))
    rear = _less(B.rear_panel(), *sides.values())
    out.append((rear, "shell_rear_panel"))
    tf = B.trunk_floor()
    out += [(_less(tf, houses["right"], bulk, rear, *ways), "shell_trunk_floor_right"),
            (_less(mirror(tf, Plane.YZ), houses["left"], bulk, rear, *ways), "shell_trunk_floor_left")]
    out.append((B.spare_well(), "shell_spare_well"))
    gt = _less(B.gutter(), rear, shelf)
    out += [(gt, "shell_gutter_right"), (mirror(gt, Plane.YZ), "shell_gutter_left")]
    return out


def parts(arg: str | None = None, spec: dict | None = None) -> list[Solid]:
    """The shell's panels, in the CAD frame."""
    spec = spec or load()
    F = chassis.frame()
    out = []
    for s, lab in _build(spec, F):
        sol = sorted(s.solids(), key=lambda v: -v.volume)
        if not sol:
            raise ValueError(f"{lab}: no solid left")
        if len(sol) > 1:                                    # slivers a cut leaves: dropped
            sol = [v for v in sol if v.volume > min(0.05 * sol[0].volume, 5000)]
        s = sol[0] if len(sol) == 1 else _fuse(sol)
        s = F["loc"] * s
        s.label = lab
        out.append(s)
    return out


def _fuse(sol):
    s = sol[0]
    for v in sol[1:]:
        s = s + v
    return s
