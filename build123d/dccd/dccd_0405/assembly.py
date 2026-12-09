"""Assemble the 2004-2005 DCCD layout model."""
from build123d import Color, Compound, Location

from dccd.dccd_0405 import carrier as C
from dccd.dccd_0405 import details as D
from dccd.dccd_0405 import parts as P
from dccd.dccd_0405.layout import load

# Exploded view: axial offset per group, in multiples of `explode` (mm).
EXPLODE = {"case": -5.0, "lsd_clutch": -1.5, "planetary": 0.0,
           "ball_cam": 1.5, "pilot_clutch": 2.5, "electromagnet": 4.0,
           "front_output": 0.0, "rear_output": 5.5}

STEEL = Color(0.62, 0.64, 0.67)
COLORS = {
    "differential_case": Color(0.45, 0.47, 0.5),
    "top_cap": Color(0.4, 0.42, 0.45),
    "oil_pump_drive_gear": Color(0.72, 0.62, 0.4),
    "snap_ring": Color(0.2, 0.2, 0.22),
    "yoke_stopper": Color(0.7, 0.72, 0.7),
    "coil_lead": Color(0.1, 0.1, 0.1),
    "carrier_front": Color(0.80, 0.58, 0.26),
    "carrier_rear": Color(0.55, 0.36, 0.18),
    "sun_gear": Color(0.85, 0.35, 0.3),
    "pinion_pin": Color(0.7, 0.72, 0.75),
    "carrier_screw": Color(0.78, 0.66, 0.35),
    "pinion_inner": Color(0.97, 0.78, 0.25),        # meshes the sun
    "pinion_outer": Color(0.9, 0.5, 0.15),          # meshes the ring gear
    "lsd_clutch_outer": Color(0.25, 0.45, 0.85),    # steel plates, keyed to the carrier drum
    "lsd_clutch_inner": Color(0.55, 0.78, 0.95),    # friction plates, on the sun gear
    "pilot_clutch_outer": Color(0.18, 0.6, 0.48),   # keyed to the case
    "pilot_clutch_inner": Color(0.62, 0.88, 0.6),   # on the pilot hub
    "pilot_clutch_hub": Color(0.45, 0.5, 0.55),
    "armature": Color(0.55, 0.4, 0.7),
    "coil": Color(0.8, 0.45, 0.15),
    "electromagnet_yoke": Color(0.35, 0.35, 0.38),
    "front_drive_pinion_shaft": Color(0.30, 0.55, 0.85),   # front output (blue, as the front series)
    "transfer_drive_gear_thrust_washer": Color(0.70, 0.72, 0.74),
    "transfer_drive_gear": Color(0.95, 0.45, 0.18),        # rear output (orange, as the rear series)
}


def _color(shape):
    for k, c in COLORS.items():
        if shape.label.startswith(k):
            shape.color = c
            return shape
    shape.color = STEEL
    return shape


def group_builders(spec=None, with_shaft: bool = True) -> dict:
    """Each group as a function that builds its parts, so a build can make (or load from its
    cache, drivetrain/model.py) one group at a time. In assembly order; the two outputs last."""
    spec = spec or load()
    b = {
        "case": lambda: [P.differential_case(spec), D.oil_pump_drive_gear(spec), D.top_cap(spec), D.snap_ring(spec),
                         P.ring_part(spec, "lsd_washer")],
        "planetary": lambda: [*P.carrier(spec), P.sun_gear(spec), *P.pinions(spec),
                              *C.pinion_pins(spec), *C.carrier_screws(spec)],
        "lsd_clutch": lambda: P.clutch_pack(spec, "lsd"),
        "ball_cam": lambda: [*P.cam_balls(spec), P.pilot_clutch_hub(spec),
                             P.ring_part(spec, "thrust_needle_bearing")],
        "pilot_clutch": lambda: [D.armature(spec), *P.clutch_pack(spec, "pilot")],
        "electromagnet": lambda: [P.ring_part(spec, "electromagnet_yoke"), P.ring_part(spec, "coil"),
                                  P.ring_part(spec, "ball_bearing"), D.stopper(spec), D.coil_lead(spec)],
    }
    if with_shaft:   # the two outputs to the transmission
        b["front_output"] = lambda: [P.front_drive_pinion_shaft(spec)]
        b["rear_output"] = lambda: [D.transfer_drive_gear_thrust_washer(spec), D.transfer_drive_gear(spec)]
    return b


def colored(members: list) -> list:
    for m in members:
        _color(m)
    return members


def groups(spec=None) -> dict[str, list]:
    return {name: make() for name, make in group_builders(spec, with_shaft=False).items()}


def dccd_0405(spec=None, explode: float = 0.0, with_shaft: bool = True) -> Compound:
    children = []
    for name, make in group_builders(spec, with_shaft).items():
        members = colored(make())
        if explode:
            for m in members:
                m.move(Location((0, 0, explode * EXPLODE[name])))
        children.append(Compound(children=members, label=name))
    return Compound(children=children, label="dccd_2004_2005")
