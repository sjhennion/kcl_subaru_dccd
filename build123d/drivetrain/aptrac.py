"""APTRAC differential (2004-2005 STi 6MT front): the face cams and cam followers, from how they work.

Service manual 6MT-36 to 6MT-41: hexagonal cam followers sit between a left and a right face cam
(which take the side gears' place); their outer ends slide axially in slots inside the cage, so they
turn with it and push the cams round. When the wheels turn at different speeds, the cams' slopes push
each follower one way and then the other (MT-00930).

The geometry here follows from that. Local frame: the axle along +Z (z along it from the groove's
plane, then placed by the caller), angles theta about +Z. Each cam face is a zigzag of `lobes` lobes
(rise H over one follower pitch d = 2 pi / followers, so lobes = followers / 2) on a cone (the
faces lean in toward the axle, MT-00928), the two cams' peaks facing each other:

  left face   z = -c0 + k (r_ref - r) + H T(theta - psi_left)
  right face  z = +c0 - k (r_ref - r) - H T(theta - psi_right)

with T the unit triangle wave (0 at theta = 0, 1 at d, period 2 d). Follower i sits at
theta_i = (i + 1/2) d, mid-flank on both cams, and its ends are a V each way (the hexagon of
MT-00930) with the cams' slope H / d, so it touches each cam at its tip line. Because each theta_i is
mid-flank, T(theta_i - psi) + T(theta_i + psi) = 1: with the cams turning equally and oppositely
relative to the cage (psi_right = -psi_left) every follower keeps its length between them, and
slides by H (T(theta_i - psi_left) - 1/2); turning both cams the same way would squeeze them, so the
cage drives. The cage is then the cams' mean, as in a bevel differential.
"""
from math import cos, pi, radians, sin, tan

from build123d import Polyline, Pos, Solid, Wire, extrude, make_face


def geometry(a: dict) -> dict:
    """The cam set's numbers from the spec's `cams` block."""
    n_f = a["followers"]
    if n_f % 2:
        raise ValueError("APTRAC: the followers must be even (two per lobe)")
    d = 2 * pi / n_f
    k = tan(radians(a["cone_deg"]))
    r_in, r_out = a["r_in_mm"], a["r_out_mm"]
    r_ref = (r_in + r_out) / 2
    H, clr = a["lift_mm"], a["clearance_mm"]
    L_ref = a["follower_length_in_mm"] + 2 * k * (r_ref - r_in)      # tip to tip at r_ref
    return {"n": n_f, "lobes": n_f // 2, "d": d, "k": k, "r_in": r_in, "r_out": r_out, "r_ref": r_ref,
            "H": H, "clr": clr, "L_ref": L_ref, "c0": (L_ref + H + clr) / 2, "s": H / d,
            "r_fo": a["follower_r_out_mm"]}


def tri(u: float, d: float) -> float:
    v = u % (2 * d)
    return v / d if v <= d else 2 - v / d


def face_z(G: dict, side: int, r: float, theta: float, psi: float = 0.0) -> float:
    """A cam face's z (side -1 left, +1 right) at radius r, angle theta, the cam turned by psi."""
    return side * (G["c0"] - G["k"] * (G["r_ref"] - r) - G["H"] * tri(theta - psi, G["d"]))


def valley_z(G: dict, side: int, r: float) -> float:
    """The face's z at a valley (furthest from the middle) at radius r."""
    return side * (G["c0"] - G["k"] * (G["r_ref"] - r))


def follower_angle(G: dict, i: int) -> float:
    return (i + 0.5) * G["d"]


def follower_shift(G: dict, i: int, psi_left: float) -> float:
    """Follower i's axial position (its centre) with the left cam turned by psi_left relative to the
    cage (and the right by -psi_left): on the left cam's slope, its tip just clear of it."""
    return G["H"] * (tri(follower_angle(G, i) - psi_left, G["d"]) - 0.5)


def _section(points3d):
    return Wire.make_polygon(points3d, close=True)


def _at(r, theta, z):
    return (r * cos(theta), r * sin(theta), z)


def cam_teeth(G: dict, side: int, z_base: float, r0: float, r1: float, steps: int = 6) -> list[Solid]:
    """The toothed band of one cam, r0..r1, from z_base (inside the cam's body) to its face: one
    ruled loft per lobe, through sections at constant angle (the face is straight across r there)."""
    d, lobes = G["d"], G["lobes"]
    out = []
    for j in range(lobes):
        secs = []
        for q in range(2 * steps + 1):
            t = (2 * j + q / steps) * d
            secs.append(_section([_at(r0, t, z_base), _at(r1, t, z_base),
                                  _at(r1, t, face_z(G, side, r1, t)), _at(r0, t, face_z(G, side, r0, t))]))
        out.append(Solid.loft(secs, ruled=True))
    return out


def follower(G: dict, i: int, head: dict, steps: int = 6) -> Solid:
    """Follower i at rest: a wedge one pitch wide (less a gap), its ends a V each way at the cams'
    slope on their cone, and its head (a tapered key) out into the cage's slot."""
    d, k, s = G["d"], G["k"], G["s"]
    th = follower_angle(G, i)
    r0, r1 = G["r_in"], G["r_fo"]
    half = d / 2 - head["gap_mm"] / 2 / r0                       # side faces radial, the gap at the inside
    L, rr = G["L_ref"], G["r_ref"]
    zl = lambda r, t: -L / 2 + k * (rr - r) + s * abs(t - th)
    zr = lambda r, t: L / 2 - k * (rr - r) - s * abs(t - th)
    secs = []
    for q in range(-steps, steps + 1):
        t = th + half * q / steps
        secs.append(_section([_at(r0, t, zl(r0, t)), _at(r1, t, zl(r1, t)), _at(r1, t, zr(r1, t)), _at(r0, t, zr(r0, t))]))
    body = Solid.loft(secs, ruled=True)
    w0, w1, rh = head["width_root_mm"] / 2, head["width_tip_mm"] / 2, head["r_out_mm"]
    l0, l1 = head["length_root_mm"], head["length_tip_mm"]
    key = extrude(make_face(Polyline((r1 - 0.3, -w0), (rh, -w1), (rh, w1), (r1 - 0.3, w0), close=True)), amount=l0)
    key = Pos(0, 0, -l0 / 2) * key
    from build123d import Axis, Rot, revolve
    # tapering along the axle too: cut by a ring of that section
    m = (l1 - l0) / 2 / (rh - r1)                                # the half length's change per mm out
    half = lambda r: l0 / 2 + m * (r - r1)
    a0, a1 = r1 - 0.5, rh + 0.5
    taper = revolve(make_face(Polyline((a0, 0, -half(a0)), (a1, 0, -half(a1)), (a1, 0, half(a1)), (a0, 0, half(a0)),
                                       close=True)), Axis.Z, 360)
    return body + Rot(0, 0, th * 180 / pi) * (key & taper)


def slot_cutter(G: dict, i: int, head: dict, z0: float, z1: float, r_far: float) -> Solid:
    """The cage's slot for follower i's head: its key widened by the head's side clearance."""
    from build123d import Rot
    c = head["side_clearance_mm"]
    r0, rh = G["r_fo"] - 0.3, head["r_out_mm"]                 # the key's sides run from its root to its tip
    w0, w1 = head["width_root_mm"] / 2 + c, head["width_tip_mm"] / 2 + c
    slope = (w1 - w0) / (rh - r0)
    r1 = r0 - 0.7                                             # carried on inward, and out past the cage's bore
    prof = make_face(Polyline((r1, -(w0 + slope * (r1 - r0))), (r_far, -(w0 + slope * (r_far - r0))),
                              (r_far, w0 + slope * (r_far - r0)), (r1, w0 + slope * (r1 - r0)), close=True))
    return Rot(0, 0, follower_angle(G, i) * 180 / pi) * (Pos(0, 0, z0) * extrude(prof, amount=z1 - z0))
