"""Reusable 2D/3D features shared by several parts (the KCL helper files)."""
from math import cos, radians, sin

from build123d import (
    Axis, Circle, CenterArc, Cylinder, Face, Location, Plane, Polyline, Pos,
    Rot, SlotCurve, Solid, Sketch, extrude, make_face, revolve, Align,
)


def _polar(r: float, deg: float) -> tuple[float, float]:
    return (r * cos(radians(deg)), r * sin(radians(deg)))


def lug_profile(lug_count, bottom_land_r, lug_height, arc_top_deg, arc_bottom_deg) -> Face:
    """Closed lug-ring outline, same construction as drive_lug_ring_2d in KCL:
    straight lines between polar points, bottom land joined by chords."""
    pitch = 360 / lug_count
    gap = pitch - arc_bottom_deg
    rise = (arc_bottom_deg - arc_top_deg) / 2
    assert gap >= 0, "lugs wider than their pitch"
    top_r = bottom_land_r + lug_height
    pts = []
    for i in range(lug_count):
        a = i * pitch
        pts += [
            _polar(bottom_land_r, a),
            _polar(top_r, a + rise),
            _polar(top_r, a + rise + arc_top_deg),
            _polar(bottom_land_r, a + 2 * rise + arc_top_deg),
        ]
    return make_face(Polyline(*pts, close=True))


def lug_solid(spline: dict, thickness: float, height_trim: float = 0.0) -> Solid:
    return extrude(
        lug_profile(
            spline["lug_count"], spline["bottom_land_r"], spline["lug_height"] - height_trim,
            spline["arc_top_deg"], spline["arc_bottom_deg"],
        ),
        amount=thickness,
    )


def disc(r: float, thickness: float, z: float = 0.0) -> Solid:
    return Pos(0, 0, z) * Cylinder(r, thickness, align=(Align.CENTER, Align.CENTER, Align.MIN))


def oil_slots(g: dict, thickness: float) -> Solid:
    """Kidney slots between inner_r and outer_r (clutch_plate_front_base.kcl)."""
    span = 360 / (g["count"] * 2) * g["trim"] * 2
    mid_r = (g["outer_r"] + g["inner_r"]) / 2
    width = g["outer_r"] - g["inner_r"]
    one = SlotCurve(CenterArc((0, 0), mid_r, g["start_deg"], span), width)
    slots = Sketch() + [Rot(0, 0, i * 360 / g["count"]) * one for i in range(g["count"])]
    return extrude(slots, amount=thickness)


def trapezoid_groove(radius, depth_factor, outer_width, inner_width, z_center) -> Solid:
    """Revolved groove whose profile is wider at the outside (lug_ring in ring.kcl)."""
    r_in, r_out = radius * (1 - depth_factor), radius * (1 + depth_factor)
    profile = make_face(Polyline(
        (r_in, 0, -inner_width / 2), (r_in, 0, inner_width / 2),
        (r_out, 0, outer_width / 2), (r_out, 0, -outer_width / 2), close=True,
    ))
    return Pos(0, 0, z_center) * revolve(profile, Axis.Z)
