"""Front differential (2004-2005 STi 6MT): the drive pinion shaft and the front hypoid pair (step 2 of
the transmission skeleton); the CAD parts and the simulation component.

specs/front_diff_2004_2005.yaml holds it, read off the 6MT's cross section MT-00981 (service manual
6MT-3). The drive pinion shaft continues the DCCD spec's front_drive_pinion_shaft (splined into the
sun gear) forward inside the gearbox's hollow driven shaft (transmission_case.py), widens to its seat
for a pair of taper bearings in the adapter plate, and ends in the hypoid pinion, pointing forward. The
crown gear is on the car's left of it, its axle 420 mm ahead of the DCCD and 26 mm below its axis.

The pair is built by hypoid.py exactly as the rear's, in that module's frame (the pinion ahead of the
axle), then mirrored front to back about the axle: the mirror keeps it a true meshing pair (of the
other hand) and makes the crown gear turn the way the rear one does for the same output (both axles
drive the wheels forward). The APTRAC internals, the case and its side bearings come in step 3.
"""
import json
from math import radians, tan
from pathlib import Path

import yaml
from build123d import Align, Box, Cone, Plane, Pos, Rot, Solid

from dccd.dccd_0405.details import annulus
from drivetrain import bearings, hypoid

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "front_diff_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "front_diff.json"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)

COLOURS = {                                  # sRGB; a key ending in "_" stands for numbered parts
    "front_diff_drive_pinion": (0.85, 0.60, 0.25),
    "front_diff_pinion_lock_nut": (0.35, 0.36, 0.38),
    "front_diff_pinion_bearing_": (0.16, 0.16, 0.17),
    "front_diff_pinion_bearing_front_rollers": (0.55, 0.56, 0.58),
    "front_diff_pinion_bearing_rear_rollers": (0.55, 0.56, 0.58),
    "front_diff_crown_gear": (0.85, 0.60, 0.25),
}
_FIG = "read off the 6MT cross section (service manual 6MT-3, MT-00981) at 1.893 mm/pt"
EVIDENCE = {                                 # the longest key a label starts with
    "front_diff_drive_pinion": ("figure", "Drive pinion shaft, the front output (service manual 6MT-3, MT-00981): from the centre "
                                     "differential's sun gear forward inside the hollow driven shaft, a blind centre bore, the "
                                     "seat for its two taper bearings, and the hypoid pinion (10 teeth, generated against the "
                                     "crown gear); " + _FIG + "; the tooth form estimated"),
    "front_diff_pinion_lock_nut": ("estimate", "Lock nut holding the pinion's bearings against its head (MT-00981 draws a ring "
                                                "behind them); a slotted ring nut, sizes estimated"),
    "front_diff_pinion_bearing_": ("figure", "Drive pinion shaft bearing, taper roller, one of a back-to-back pair in the adapter "
                                              "plate (MT-00981): cup, cone, rollers in their cage; " + _FIG + "; contact angle estimated"),
    "front_diff_crown_gear": ("documented", "Front differential's crown gear: hypoid 3.900 (the spec table), 39/10 estimated, "
                                            "about 178 mm across with 8 bolts (MT-00981), on the car's left of the pinion (the "
                                            "drawing shows its bolt heads from the left); tooth form estimated, as the rear's"),
}
# Simulation bodies (exact labels): the drive pinion shaft turns with the sun gear; the crown gear is
# the front differential's output until the APTRAC splits it (step 3).
BODIES = {
    "pinion": ["front_diff_drive_pinion", "front_diff_pinion_lock_nut",
               "front_diff_pinion_bearing_front_cone", "front_diff_pinion_bearing_rear_cone"],
    "case": ["front_diff_crown_gear"],
}
STATIC = [f"front_diff_pinion_bearing_{b}_{part}" for b in ("front", "rear") for part in ("cup", "rollers")]


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _to_front(shape: Solid, axle_z: float) -> Solid:
    """hypoid.py's frame (the axle along X at z = 0, the pinion ahead of it) -> the DCCD's: mirrored
    front to back about the axle, so the pinion is behind it and points forward."""
    return Pos(0, 0, axle_z) * shape.mirror(Plane.XY)


def _join_z() -> float:
    """Where the DCCD spec's piece of the shaft (front_drive_pinion_shaft) begins, at its front."""
    from dccd.dccd_0405.layout import Px
    from dccd.dccd_0405.layout import load as load_dccd
    dccd = load_dccd()
    return Px(dccd).z(min(r[0] for r in dccd["rings"]["front_drive_pinion_shaft"]["rings"]))


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    P, h, d = spec["placement"], spec["hypoid"], spec["drive_pinion_shaft"]
    az = P["axle_z_mm"]
    if abs(h["pinion_offset_mm"] - P["axle_y_mm"]) > 1e-6:
        raise ValueError("front diff spec: hypoid.pinion_offset_mm must be placement.axle_y_mm (the axle below the pinion)")
    # The pair in hypoid.py's frame, then mirrored into place.
    head = hypoid.pinion_head(h, -h["head_from_center_mm"], -h["pinion_blank"]["small_end_from_center_mm"])
    crown = Pos(0, h["pinion_offset_mm"], 0) * Rot(0, 90, 0) * hypoid.crown_gear(h)
    head, crown = _to_front(head, az), _to_front(crown, az)
    z_big = az + h["head_from_center_mm"]                      # the head's big end (its back face)
    # The shaft, front to back: seat (bearings and nut), stem inside the driven shaft, the step down to
    # the DCCD spec's piece; its blind centre bore from the back, ending in a drill point.
    b = d["bearings"]
    z_nut = b["z_mm"][1] + b["width_mm"]
    nut = d["lock_nut"]
    z_stem = z_nut + nut["length_mm"]
    r_seat = d["seat_d_mm"] / 2
    shaft = annulus(z_big - 0.05, z_stem, 0, r_seat)
    shaft += annulus(z_stem - 0.01, d["step_z_mm"], 0, d["stem_d_mm"] / 2)
    z_join = _join_z()
    shaft += annulus(d["step_z_mm"] - 0.01, z_join, 0, d["rear_d_mm"] / 2)
    rb = d["bore"]["d_mm"] / 2
    tip = rb * tan(radians(31))                                 # a 118 degree drill point
    shaft -= annulus(d["bore"]["to_z_mm"], z_join + 1, 0, rb)
    shaft -= Pos(0, 0, d["bore"]["to_z_mm"] - tip) * Cone(0, rb, tip + 0.01, align=MIN)
    pinion = head + shaft
    out = [(pinion, "front_diff_drive_pinion")]
    # Its bearings, back to back: the front one's cone back against the head, the rear one's toward the nut.
    for z0, name, flip in ((b["z_mm"][0], "front", False), (b["z_mm"][1], "rear", True)):
        got = bearings.taper(d["seat_d_mm"] + 0.1, b["od_mm"], b["width_mm"], b["contact_deg"])
        if flip:
            got = bearings.flipped(got, b["width_mm"])
        out += [(Pos(0, 0, z0) * part, f"front_diff_pinion_bearing_{name}_{k}") for k, part in got.items()]
    ring = annulus(z_nut + 0.02, z_stem, r_seat + 0.05, nut["od_mm"] / 2)
    for k in range(nut["slots"]):
        ring -= Rot(0, 0, 360 * k / nut["slots"]) * Pos(nut["od_mm"] / 2, 0, (z_nut + z_stem) / 2) * Box(6, 6, nut["length_mm"] + 2)
    out += [(ring, "front_diff_pinion_lock_nut"), (crown, "front_diff_crown_gear")]
    built = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        built.append(shape)
    return built


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The front differential as a drivetrain-component/1 document (SI units): the drive pinion shaft
    on the DCCD's axis, the crown gear on the front axle's (X), tied by the hypoid ratio."""
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    P, h = spec["placement"], spec["hypoid"]
    by = {p.label: p for p in built}
    bodies = []
    for bid, labels in BODIES.items():
        ps = [by[lab] for lab in labels]
        k = 2 if bid == "pinion" else 0
        body = {"id": bid, "inertia": sum(p.matrix_of_inertia[k][k] for p in ps) * rho * 1e-6,
                "mass": sum(p.volume for p in ps) * rho}
        if bid == "case":
            body["axis"] = [1, 0, 0]
            body["origin"] = [0, P["axle_y_mm"] / 1000, P["axle_z_mm"] / 1000]
        body["parts"] = labels
        bodies.append(body)
    bodies.append({"id": "ground", "fixed": True, "parts": list(STATIC)})
    # hypoid.py's pair: the crown gear turning +phi about +X turns the pinion -ratio*phi about +Z; the
    # mirror front to back flips the sign (a turn about X is reversed by it, one about Z is not).
    ratio = h["crown_teeth"] / h["pinion_teeth"]
    if h["ring_side"] != "left":
        raise ValueError("front diff spec: the model builds the crown gear on the pinion's left (ring_side: left)")
    return {
        "format": "drivetrain-component/1",
        "id": spec["simulation"]["component"],
        "name": "Front differential: drive pinion shaft and hypoid 3.900 (2004-2005 STi 6MT); the APTRAC to come",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the pinion turns about its axis, the crown gear about the front axle "
                          "(its `axis` through `origin`)"},
        "integration": dccd_component["integration"],
        "coordinates": ["pinion"],
        "bodies": bodies,
        "relations": [{"type": "ratio", "a": "pinion", "b": "case", "ratio": ratio}],
        "ports": [
            {"id": "in", "type": "rotational", "body": "pinion", "role": "the drive pinion shaft, splined into the sun gear",
             "via": {"kind": "spline", "part": "front_diff_drive_pinion", "outside": "DCCD sun gear"}},
            {"id": "out", "type": "rotational", "body": "case", "role": "the crown gear, to the front axles (the APTRAC: step 3)",
             "via": {"kind": "flange", "part": "front_diff_crown_gear", "outside": "front differential case (step 3): bolted"}},
        ],
        "elements": [],
        "provenance": {"spec": "specs/front_diff_2004_2005.yaml",
                       "documented": "hypoid 3.900 (the spec table); the drive pinion shaft and the front differential's "
                                     "layout (service manual 6MT-3, MT-00981)",
                       "estimate": "39/10, the tooth form; inertia from the CAD parts (steel)",
                       "relations": f"hypoid {h['crown_teeth']}/{h['pinion_teeth']}, positive: the pair mirrored from the "
                                    "rear's form, crown gear on the pinion's left, the pinion behind the axle; the front "
                                    "axle turns as the rear one does",
                       "axle_mm": [0, P["axle_y_mm"], round(P["axle_z_mm"], 2)]},
    }


def write_component(built: list[Solid] | None = None) -> Path:
    spec = load()
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    doc = component(spec, dccd_component, built or parts(spec))
    COMPONENT.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
    return COMPONENT


if __name__ == "__main__":
    for p in parts():
        bb = p.bounding_box()
        print(p.label, len(p.solids()), p.is_valid, round(p.volume), [round(v, 1) for v in (bb.min.Z, bb.max.Z)])
