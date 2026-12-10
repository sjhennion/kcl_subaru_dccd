"""The rear differential's hypoid gear pair: a Formate crown gear and a pinion generated from it.

specs/rear_diff_2004_2005.yaml, `hypoid`. The crown gear (39 teeth) is cut the way gears above
about 2.5:1 usually are: each tooth space is straight-sided in section and curved lengthwise along a
face-mill cutter's circle, with the cutter tilted to follow the root cone, so the teeth taper in
depth from heel to toe. The pinion (10 teeth) is generated, not drawn: a slightly fuller copy of the
crown gear (spaces narrower by the backlash, tips higher and roots shallower by the clearance) turns
against it at 39:10 on the real hypoid offset, and the pinion is what that leaves. Rather than cut
the gear's poses from a blank one by one (minutes of booleans, and faceted), each section across the
pinion's axis is computed from points on the gear's tooth flanks: a point crosses the section's plane
at a gear angle found in closed form, so the region the flanks sweep there is exact, and its edge is
the tooth's flank (the meshing flank, then the fillet the gear's tip edge leaves). The sections are
lofted into the head in seconds, and the pair meshes with the backlash and clearance asked for.

Frames. Gear-local: +Z along the axle (the car's right), the origin on the axle at the pinion axis's
place along it, the teeth facing +Z. The pinion's frame: its axis is Z through the origin (z along
the car, the axle at z = 0), the axle along X through (0, offset, 0); gear-local (x, y, z) is
(z, y + offset, -x) there. The sense of rotation: the crown gear turning +phi about +X turns the
pinion -ratio*phi about +Z (the simulation's -3.9).
"""
from math import atan2, cos, pi, radians, sin, tan

from build123d import Align, Axis, Cylinder, Polyline, Pos, Solid, extrude, make_face, revolve

A = (Align.CENTER, Align.CENTER, Align.MIN)


def _cones(g):
    """Tip (face) and root cone heights along the axle at a radius r (gear-local z)."""
    kf, kr = 1 / tan(radians(g["face_angle_deg"])), 1 / tan(radians(g["root_angle_deg"]))
    zf = lambda r: g["face_z_heel_mm"] + (g["heel_r_mm"] - r) * kf
    zr = lambda r: g["face_z_heel_mm"] - g["heel_depth_mm"] + (g["heel_r_mm"] - r) * kr
    return zf, zr


def _revolve_rz(points, axis=Axis.Z):
    """A solid of revolution from (r, z) points about the Z axis."""
    face = make_face(Polyline(*[(r, 0, z) for r, z in points], close=True))
    return revolve(face, axis, 360)


def _wedge(a0_deg, a1_deg, r, z0, z1):
    """A prism of the angular sector a0..a1 (degrees from gear-local +X), from z0 to z1."""
    n = max(2, int((a1_deg - a0_deg) / 10) + 1)
    arc = [(r * 1.06 * cos(radians(a0_deg + (a1_deg - a0_deg) * i / n)), r * 1.06 * sin(radians(a0_deg + (a1_deg - a0_deg) * i / n)))
           for i in range(n + 1)]
    pts = [(0, 0)] + arc
    return Pos(0, 0, z0) * extrude(make_face(Polyline(*[(x, y, 0) for x, y in pts], close=True)), amount=z1 - z0)


def _cutter(h: dict, cutting: bool) -> dict:
    """The face-mill cutter that forms one crown gear tooth space, centred on gear-local +X at the
    mean radius: a blade ring of trapezoid section (the pressure angle each side) whose tip plane runs
    through the root at the mean point, tilted to follow the root cone. `cutting`: the fuller gear the
    pinion is generated from: the same cutter in the same place, its point narrower by the backlash
    (every flank of the spaces moved in by half of it); the clearance is applied where the pinion's
    root and tips are found (`c`). Moving the cutter itself along the gear's axis would also turn the
    spaces round the gear, the cutter being tilted and the spaces curved."""
    g, gen = h["gear"], h["generation"]
    n = h["crown_teeth"]
    c = gen["clearance_mm"] if cutting else 0.0
    zf, zr = _cones(g)
    rh, rt = g["heel_r_mm"], g["toe_r_mm"]
    rm = (rh + rt) / 2
    alpha = radians(g["pressure_deg"])
    pitch_z = zf(rm) - g["addendum_mm"]
    space_w = pi * rm / n - (gen["backlash_mm"] if cutting else 0.0)        # at the pitch line, mean radius
    ded = pitch_z - zr(rm)
    w_tip = space_w - 2 * ded * tan(alpha)
    if w_tip <= 0.2:
        raise ValueError(f"hypoid spec: the cutter's point width {w_tip:.2f} mm is too small")
    rc, psi = g["cutter_r_mm"], radians(g["mean_spiral_deg"])
    s = 1 if g["hand"] == "right" else -1
    return {"c": c, "rm": rm, "alpha": alpha, "w": w_tip, "rc": rc,
            "cx": rm - s * rc * sin(psi), "cy": rc * cos(psi),                # the cutter's centre (gear-local XY)
            "z0": zr(rm), "tilt": 90 - g["root_angle_deg"],                    # tip plane along the root cone
            "H": (zf(rt) + 3) - zr(rm) + 6}                                    # blade height, well above the tips


def crown_gear(h: dict) -> Solid:
    """The crown gear in its local frame, with its bolt holes."""
    g = h["gear"]
    n = h["crown_teeth"]
    k = _cutter(h, False)
    zf, zr = _cones(g)
    rh, rt, rb = g["heel_r_mm"], g["toe_r_mm"], g["bore_d_mm"] / 2
    zb = g["back_z_mm"]
    blank = _revolve_rz([(rb, zb), (rh, zb), (rh, zf(rh)), (rt, zf(rt)), (rt, zr(rt) - 1), (rb, zr(rt) - 1)])
    rc, w, H, ta = k["rc"], k["w"], k["H"], tan(k["alpha"])
    ring = _revolve_rz([(rc - w / 2, 0), (rc + w / 2, 0), (rc + w / 2 + H * ta, H), (rc - w / 2 - H * ta, H)])
    ring = Pos(k["cx"], k["cy"], k["z0"]) * ring
    ring = ring.rotate(Axis((k["rm"], 0, k["z0"]), (0, 1, 0)), k["tilt"])
    span = 360 / n * 1.2
    space = ring & _wedge(-span, span, rh + 5, zb - 1, zf(rt) + 10)
    gear = blank - [space.rotate(Axis.Z, 360 * i / n) for i in range(n)]
    b = g["bolts"]
    for i in range(b["count"]):
        a = radians(360 / b["count"] * (i + 0.5))
        r = b["circle_d_mm"] / 2
        gear -= Pos(r * cos(a), r * sin(a), zb - 0.01) * Cylinder(b["d_mm"] / 2, b["depth_mm"], align=A)
    return gear.solids()[0] if len(gear.solids()) == 1 else gear


def _flank_samples(h: dict, side: int, nb: int = 2000, nt: int = 100):
    """Gear-local points over one flank of the cutting gear's tooth space at +X (side -1: the blade
    ring's inner cone, +1: its outer), from the root to the tooth tip, the tip edge included. The
    flank runs on past the heel and toe, so the pinion's teeth run its whole length."""
    import numpy as np
    g = h["gear"]
    k = _cutter(h, True)
    zf, _ = _cones(g)
    ta, a = tan(k["alpha"]), radians(k["tilt"])

    def at(beta, t):
        rho = k["rc"] + side * (k["w"] / 2 + t * ta)
        dx, y, dz = k["cx"] + rho * np.cos(beta) - k["rm"], k["cy"] + rho * np.sin(beta), t
        return dx * cos(a) + dz * sin(a) + k["rm"], y, -dx * sin(a) + dz * cos(a) + k["z0"]
    b0 = atan2(-k["cy"], k["rm"] - k["cx"])                                 # the blade at the mean point
    beta = b0 + np.radians(np.linspace(-32, 32, nb))
    lo, hi = np.zeros(nb), np.full(nb, k["H"])                               # the tip: where the flank meets
    for _ in range(40):                                                     # the tip cone (and the clearance)
        mid = (lo + hi) / 2
        x, y, z = at(beta, mid)
        above = z > zf(np.hypot(x, y)) + k["c"]
        hi, lo = np.where(above, mid, hi), np.where(above, lo, mid)
    t = lo[:, None] * np.linspace(0, 1, nt)[None, :]
    return at(beta[:, None], t)


def _bottom_samples(h: dict, nb: int = 2000, nr: int = 12):
    """Gear-local points over the bottom of the cutting gear's tooth space at +X: the cutter's tip plane
    between its two blades (the space's floor is that plane, tilted to the root cone, not the root
    cone itself, except at the mean point), raised by the clearance."""
    import numpy as np
    k = _cutter(h, True)
    a = radians(k["tilt"])
    b0 = atan2(-k["cy"], k["rm"] - k["cx"])
    beta = (b0 + np.radians(np.linspace(-32, 32, nb)))[:, None]
    rho = k["rc"] + np.linspace(-k["w"] / 2, k["w"] / 2, nr)[None, :]
    dx, y = k["cx"] + rho * np.cos(beta) - k["rm"], k["cy"] + rho * np.sin(beta)
    return dx * cos(a) + k["rm"], y, -dx * sin(a) + k["z0"] + k["c"]       # the clearance above the floor


def _sweep_section(pts, h: dict, Z: float):
    """Where the cutting gear's flank points pass through the plane z = Z of the pinion's frame (the
    pinion's axis is Z, the axle along X at y = offset), as the pair turns: each point crosses it at
    two gear angles phi (closed form), the one on the pinion's side, and the pinion has turned ratio*phi by then.
    Returns (r, theta) in the pinion's frame."""
    import numpy as np
    x, y, z = (np.ravel(v) for v in pts)
    off, ratio = h["pinion_offset_mm"], h["crown_teeth"] / h["pinion_teeth"]
    # Gear-local (x, y, z) is (z, y + off, -x) in the pinion's frame; turned phi about the axle its
    # height along the pinion's axis is y sin(phi) - x cos(phi).
    rho, d = np.hypot(x, y), np.arctan2(y, -x)
    ok = np.abs(Z) <= rho
    c = np.arccos(np.clip(Z / np.where(ok, rho, 1), -1, 1))
    p1, p2 = d + c, d - c
    Y1, Y2 = (off + y * np.cos(p) + x * np.sin(p) for p in (p1, p2))
    near = np.abs(Y1) < np.abs(Y2)                                       # the crossing on the pinion's side
    phi, Y = np.where(near, p1, p2), np.where(near, Y1, Y2)
    return np.hypot(z, Y)[ok], (np.arctan2(Y, z) + ratio * phi)[ok]


def _cone_dist(h: dict, Z: float, zfun) -> float:
    """Nearest distance from the pinion's axis, in its plane z = Z, of a cone of revolution about the
    axle given as gear-local height zfun(r) (the cutting gear's tip or root cone, carried past its face)."""
    import numpy as np
    off = h["pinion_offset_mm"]
    r = np.linspace(abs(Z) + 1e-6, abs(Z) + 120, 6000)
    sa = np.sqrt(1 - (Z / r) ** 2)
    return float(np.minimum(np.hypot(zfun(r), r * sa + off), np.hypot(zfun(r), -r * sa + off)).min())


def _flank_angles(r, th, edges, period, side):
    """Per radius band: the pinion tooth flank's angle. Folded into one pitch, the swept flank points
    fill part of the circle and leave the tooth (and some of the space) empty: the largest gap. Its
    start is the tooth's left flank (side -1, swept by the gear's inner cone), its end the right."""
    import numpy as np
    out = np.full(len(edges) - 1, np.nan)
    f = th % period
    which = np.digitize(r, edges) - 1
    for i in range(len(edges) - 1):
        v = np.sort(f[which == i])
        if len(v) < 8:
            continue
        gaps = np.diff(np.append(v, v[0] + period))
        j = int(np.argmax(gaps))
        out[i] = v[j] if side < 0 else v[(j + 1) % len(v)]
    return out


def pinion_sections(h: dict, z0: float, z1: float):
    """The generated pinion's transverse sections, z0 (big end) to z1 (small end): for each, z, the
    root radius and the radii, left and right flank angles (radians) of tooth 0 from root to tip.

    Generation, done exactly: the cutting gear (the crown gear made fuller by the backlash and
    clearance) turned against the pinion at the ratio removes everything its tooth flanks pass
    through. In each plane across the pinion's axis that is the region the flank points sweep, so the
    tooth's flank is that region's edge: the meshing flank where the gear's flank touches it, and below
    that the fillet the gear's tooth tip edge leaves. The tip is the blank's cone, lowered where the
    gear's root (less the clearance) would reach it, and below the floor of the gear's tooth spaces as
    they pass (a plane, tilted to the root cone), and cut back to a small land where the flanks meet."""
    import numpy as np
    zf, zr = _cones(h["gear"])
    c = h["generation"]["clearance_mm"]
    pb, n_p = h["pinion_blank"], h["pinion_teeth"]
    T = 2 * pi / n_p
    land = h["generation"]["min_top_land_mm"]
    samples = [_flank_samples(h, side) for side in (-1, 1)]
    bottom = _bottom_samples(h)
    m = h["generation"]["profile_points"]
    out, prev = [], None
    for Z in np.linspace(z0, z1, h["generation"]["sections"]):
        r_root = _cone_dist(h, Z, lambda r: zf(r) + c)
        r_blank = pb["big_r_mm"] + (pb["small_r_mm"] - pb["big_r_mm"]) * (Z - z0) / (z1 - z0)
        r_tip = min(r_blank, _cone_dist(h, Z, lambda r: zr(r) + c))
        floor = _sweep_section(bottom, h, Z)[0]                            # the spaces' floors as they pass
        if len(floor):
            r_tip = min(r_tip, float(floor.min()))
        edges = np.linspace(r_root, r_tip + 0.5, 4 * m)
        mids = (edges[:-1] + edges[1:]) / 2
        left, right = (_flank_angles(*_sweep_section(s, h, Z), edges, T, side) for s, side in zip(samples, (-1, 1)))
        good = ~np.isnan(left) & ~np.isnan(right)
        mids, left, right = mids[good], np.unwrap(left[good], period=T), np.unwrap(right[good], period=T)
        d = (right - left) % T                                               # the tooth: left to right,
        right = left + np.where(d > 0.85 * T, d - T, d)                      # crossed past a point
        width = (right - left) * mids                                        # (negative past a point)
        r_top = r_tip
        if (width < land).any():                                             # pointed: stop at the land
            i = int(np.argmax(width < land))
            if i == 0:
                raise ValueError(f"hypoid spec: the pinion's teeth are too thin at z = {Z:.1f}")
            u = (width[i - 1] - land) / (width[i - 1] - width[i])
            r_top = min(r_tip, float(mids[i - 1] + u * (mids[i] - mids[i - 1])))
        rs = np.linspace(r_root, r_top, m)
        L_, R_ = np.interp(rs, mids, left), np.interp(rs, mids, right)
        if prev is not None:                                                 # keep the tooth continuous along z
            shift = np.round((prev - L_[m // 2]) / T) * T
            L_, R_ = L_ + shift, R_ + shift
        prev = L_[m // 2]
        out.append((float(Z), r_root, rs, L_, R_))
    return out


def pinion_head(h: dict, z0: float, z1: float) -> Solid:
    """The generated pinion head in the pinion's frame (axis Z, the axle along X at z = 0), z0 to z1:
    its sections (pinion_sections) lofted, every tooth the same."""
    from build123d import Line, Spline, ThreePointArc, Wire
    n_p = h["pinion_teeth"]
    T = 2 * pi / n_p
    wires = []
    for Z, r_root, rs, L_, R_ in pinion_sections(h, z0, z1):
        P = lambda r, a: (float(r * cos(a)), float(r * sin(a)), Z)
        edges = []
        for k in range(n_p):
            dk = k * T
            left = [P(r, a + dk) for r, a in zip(rs, L_)]
            right = [P(r, a + dk) for r, a in zip(rs[::-1], R_[::-1])]
            edges += [Spline(*left), Line(left[-1], right[0]), Spline(*right),
                      ThreePointArc(right[-1], P(r_root, (R_[0] + L_[0] + T) / 2 + dk), P(r_root, L_[0] + dk + T))]
        wires.append(Wire(edges))
    return Solid.loft(wires)
