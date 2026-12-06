"""Build the clutch pack inside the housing using joints instead of hand-placed transforms."""
from build123d import Color, Compound, Location

from dccd.parts.clutch_plates import clutch_plate_front_inner, clutch_plate_front_outer
from dccd.parts.housing import housing
from dccd.spec import load

COLORS = {"housing": Color(0.55, 0.57, 0.6),
          "outer": Color(0.85, 0.55, 0.2),
          "inner": Color(0.3, 0.5, 0.8)}
BUILDERS = {"outer": clutch_plate_front_outer, "inner": clutch_plate_front_inner}


def dccd_assembly(explode: float = 0.0, spec: dict | None = None) -> Compound:
    """explode = extra spacing (mm) added between plates and housing, for viewers."""
    spec = spec or load()
    pack = spec["clutch_pack"]
    h = housing(spec)
    h.color = COLORS["housing"]

    plates = []
    for i, kind in enumerate(pack["sequence"]):
        plate = BUILDERS[kind](spec)
        plate.label = f"{plate.label}_{i + 1}"
        plate.color = COLORS[kind]
        position = i * pack["plate_pitch"]
        h.joints["clutch_pack_axis"].attach(plate.joints["pack_face"], position=position)
        if explode:
            # Exploded view: pull the plates out of the open end, spread apart.
            plate.move(Location((0, 0, -(explode * (i + 1) + spec["parts"]["housing"]["spline_depth"]))))
        plates.append(plate)

    pack_cmp = Compound(children=plates, label="clutch_pack")
    return Compound(children=[h, pack_cmp], label="dccd")

