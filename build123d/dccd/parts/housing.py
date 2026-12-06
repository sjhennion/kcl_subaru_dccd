"""Primary DCCD housing (housing.kcl). Axis is +Z, open end at z=0, floor at the top."""
from build123d import Axis, Box, Cylinder, LinearJoint, Location, Pos, Rot, Solid, Align

from dccd.features import disc, lug_solid, trapezoid_groove
from dccd.spec import interface, load


def housing(spec: dict | None = None) -> Solid:
    spec = spec or load()
    h = spec["parts"]["housing"]
    s = interface(spec, h)
    R = h["outer_r"]

    body = disc(R, h["height"])

    tools = []
    # Spline grooves the outer plates engage, then the plain entry bore.
    tools.append(lug_solid(s, h["spline_depth"]))
    tools.append(disc(h["inner_r"], h["smooth_bore_depth"]))

    # Planet carrier notches in the open end.
    n = h["planet_carrier_notches"]
    r_tip = R * 1.05
    notch = Pos(0, r_tip - n["depth"] / 2, n["z"]) * Box(
        n["width"], n["depth"], n["height"], align=(Align.CENTER, Align.CENTER, Align.MIN))
    tools += [Rot(0, 0, (i + 1) * 360 / n["count"]) * notch for i in range(n["count"])]

    # Radial oil ports through the wall.
    o = h["oil_ports"]
    port = Pos(0, R, o["z"]) * Rot(90, 0, 0) * Cylinder(o["radius"], 4 * h["wall_thickness"])
    tools += [Rot(0, 0, a) * port for a in o["angles_deg"]]

    # The two outside grooves.
    g = h["smooth_groove"]
    tools.append(disc(R * (1 + g["depth_factor"]), g["width"], z=g["z"])
                 - disc(R * (1 - g["depth_factor"]), g["width"], z=g["z"]))
    g = h["outer_groove"]
    tools.append(trapezoid_groove(R, g["depth_factor"], g["outer_width"],
                                  g["inner_width"], g["z_center"]))

    part = body - tools
    part = part.solids()[0] if len(part.solids()) == 1 else part
    part.label = "housing"

    # The clutch pack slides along the axis from the floor of the spline bore
    # towards the open end. Position 0 = a plate resting on the floor.
    LinearJoint(
        "clutch_pack_axis", part,
        axis=Axis((0, 0, h["spline_depth"]), (0, 0, -1)),
        linear_range=(0, h["spline_depth"]),
    )
    return part
