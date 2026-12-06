"""Front clutch plates (clutch_plate_front_*_spline.kcl)."""
from build123d import Axis, Location, RigidJoint, Solid

from dccd.features import disc, lug_solid, oil_slots
from dccd.spec import interface, load


def _base(p: dict, hole_r: float | None) -> Solid:
    plate = disc(p["outer_r"], p["thickness"]) - oil_slots(p["oil_grooves"], p["thickness"])
    if hole_r:
        plate -= disc(hole_r, p["thickness"])
    return plate


def _add_joints(plate: Solid, p: dict) -> Solid:
    # One mating frame per plate: centre of the face that points at the housing
    # floor (+Z), so position 0 on the housing's pack axis = resting on the floor.
    RigidJoint("pack_face", plate, Location((0, 0, p["thickness"])))
    return plate


def clutch_plate_front_outer(spec: dict | None = None) -> Solid:
    spec = spec or load()
    p = spec["parts"]["clutch_plate_front_outer"]
    s = interface(spec, p)
    # Lug ring: lugs from the shared interface, trimmed by the radial clearance,
    # with its middle removed so it only overlaps the plate rim.
    lugs = lug_solid(s, p["thickness"], height_trim=s["radial_clearance"])
    lugs -= disc(s["bottom_land_r"] - p["lug_ring_buffer"], p["thickness"])
    plate = _base(p, hole_r=p["inner_r"]) + lugs
    plate = plate.solids()[0] if len(plate.solids()) == 1 else plate
    plate.label = "clutch_plate_front_outer"
    return _add_joints(plate, p)


def clutch_plate_front_inner(spec: dict | None = None) -> Solid:
    spec = spec or load()
    p = spec["parts"]["clutch_plate_front_inner"]
    s = interface(spec, p)
    plate = _base(p, hole_r=None) - lug_solid(s, p["thickness"])
    plate = plate.solids()[0] if len(plate.solids()) == 1 else plate
    plate.label = "clutch_plate_front_inner"
    return _add_joints(plate, p)
