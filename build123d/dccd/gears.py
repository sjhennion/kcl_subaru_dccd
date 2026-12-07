"""Involute gear and spline geometry.

All outlines are built as one closed polyline through points on the true
involute flanks, so a gear is a single extrude. Units are millimetres and
degrees.

External teeth: `external(...)`. Internal teeth (ring gears, splined bores):
`internal_space(...)` returns the *space* to cut out of a part: an
external-type outline whose "teeth" are the internal gear's tooth spaces.
"""
from dataclasses import dataclass
from math import acos, atan2, cos, hypot, pi, radians, sin, tan

from build123d import Polyline, Pos, Rot, Solid, extrude, make_face


def inv(a: float) -> float:
    """Involute function."""
    return tan(a) - a


@dataclass(frozen=True)
class ToothForm:
    """Basic rack proportions, in modules."""
    pressure_deg: float = 20.0
    addendum: float = 1.0
    dedendum: float = 1.25


GEAR = ToothForm()                                   # ISO 53 style gear teeth
SPLINE = ToothForm(30.0, 0.5, 0.75)                  # stub involute spline (ISO 4156 style)


def outline(z: int, m: float, form: ToothForm, half_angle_pitch: float,
            addendum: float, dedendum: float, n_flank: int = 7, n_arc: int = 3) -> list[tuple[float, float]]:
    """Closed outline of an external-type toothed profile, tooth 0 centred on +X.

    half_angle_pitch: half the tooth's angular thickness at the pitch circle (rad).
    """
    rp = m * z / 2
    a = radians(form.pressure_deg)
    rb = rp * cos(a)
    ra, rf = rp + addendum, rp - dedendum
    pitch = 2 * pi / z

    def half(r):  # half angular thickness of the tooth at radius r
        if r <= rb:
            return half_angle_pitch + inv(a)        # radial below the base circle
        return half_angle_pitch + inv(a) - inv(acos(rb / r))

    r_lo = max(rf, min(rb, ra))
    rs = [r_lo + (ra - r_lo) * i / n_flank for i in range(n_flank + 1)]
    pts = []
    for k in range(z):
        c = k * pitch
        # root arc from the previous space centre to this tooth's right flank
        h_root = half(r_lo)
        for i in range(n_arc):
            t = c - pitch / 2 + (pitch / 2 - h_root) * i / n_arc
            pts.append((rf * cos(t), rf * sin(t)))
        if rf < r_lo:
            pts.append((rf * cos(c - h_root), rf * sin(c - h_root)))
        for r in rs:                                   # right flank, root to tip
            t = c - half(r)
            pts.append((r * cos(t), r * sin(t)))
        h_tip = half(ra)
        for i in range(1, n_arc):                      # tip land
            t = c - h_tip + 2 * h_tip * i / n_arc
            pts.append((ra * cos(t), ra * sin(t)))
        for r in reversed(rs):                         # left flank, tip to root
            t = c + half(r)
            pts.append((r * cos(t), r * sin(t)))
        if rf < r_lo:
            pts.append((rf * cos(c + h_root), rf * sin(c + h_root)))
        for i in range(1, n_arc):
            t = c + h_root + (pitch / 2 - h_root) * i / n_arc
            pts.append((rf * cos(t), rf * sin(t)))
    return pts


def _solid(pts, z0, z1, phase_deg):
    face = make_face(Polyline(*pts, close=True))
    return Pos(0, 0, z0) * Rot(0, 0, phase_deg) * extrude(face, amount=z1 - z0)


def external(z: int, m: float, z0: float, z1: float, form: ToothForm = GEAR,
             backlash: float = 0.0, phase_deg: float = 0.0) -> Solid:
    """External teeth (gear or spline shaft), centred on the Z axis, from z0 to z1.

    backlash: circular thickness removed at the pitch circle (mm), split over both flanks.
    """
    rp = m * z / 2
    h = (pi * m / 2 - backlash) / 2 / rp
    return _solid(outline(z, m, form, h, form.addendum * m, form.dedendum * m), z0, z1, phase_deg)


def internal_space(z: int, m: float, z0: float, z1: float, form: ToothForm = GEAR,
                   backlash: float = 0.0, phase_deg: float = 0.0) -> Solid:
    """The cutting tool for internal teeth: subtract it from a ring or plate.

    The internal gear's tooth tip sits at pitch - addendum and its root at
    pitch + dedendum; its tooth spaces are this tool's teeth, widened by
    backlash. Tooth 0 of the internal gear sits half a pitch from +X.
    """
    rp = m * z / 2
    h = (pi * m / 2 + backlash) / 2 / rp
    return _solid(outline(z, m, form, h, form.dedendum * m, form.addendum * m), z0, z1, phase_deg)


def mesh_phase_external(z_fixed: int, phase_fixed_deg: float, z_moving: int, direction_deg: float) -> float:
    """Phase (deg) for a gear placed at `direction_deg` from a fixed external gear so they mesh.

    At the contact direction, a tooth of one must face a space of the other.
    Phases follow `external`: tooth 0 on +X, rotated by phase.
    """
    pf, pm = 360 / z_fixed, 360 / z_moving
    f = ((direction_deg - phase_fixed_deg) / pf) % 1.0          # fixed gear: tooth fraction at contact
    beta = direction_deg + 180                                   # contact direction seen from the moving gear
    return beta - (0.5 - f) * pm


def mesh_phase_internal(z_ring: int, z_pinion: int, pinion_phase_deg: float, direction_deg: float) -> float:
    """Phase (deg) of an internal gear so it meshes a pinion at `direction_deg` from the centre."""
    pr, pp = 360 / z_ring, 360 / z_pinion
    # pinion tooth fraction at the contact point, which lies on the pinion's outer side (same direction)
    f = ((direction_deg - pinion_phase_deg) / pp) % 1.0
    # internal_space's teeth are the ring's spaces, centred on +X at phase 0: a pinion tooth must face one
    return direction_deg - f * pr
