"""Propeller shaft (2004-2005 STi): CAD parts and the simulation component.

specs/propshaft_2004_2005.yaml holds it. The shaft runs on the transfer driven gear's axis
(drivetrain/transfer.py), from the sleeve yoke on the driven gear's output spline back to the flange
yoke at the rear differential: two pieces, three cross joints, a centre bearing and a flange coupling
at the middle joint (fsm_2004 DS-4). Joint-to-joint lengths 574 and 706 mm are documented (DS-2).

Each part is built on its own axis (local +Z, rearward), then placed on the driven gear's axis.
"""
import json
from math import cos, radians, sin, sqrt
from pathlib import Path

import yaml
from build123d import Align, Box, Cylinder, Pos, RegularPolygon, Rot, Solid, extrude

from dccd.dccd_0405.details import annulus
from dccd.dccd_0405.layout import load as load_dccd
from drivetrain import transfer

MIN = (Align.CENTER, Align.CENTER, Align.MIN)

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "propshaft_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "propshaft.json"

STEEL = (0.62, 0.64, 0.68)
COLOURS = {                                  # sRGB
    "propshaft_sleeve_yoke": (0.70, 0.72, 0.75),
    "propshaft_front_cross": (0.85, 0.60, 0.25),
    "propshaft_front_shaft": (0.35, 0.37, 0.40),
    "propshaft_center_bearing": (0.16, 0.16, 0.17),
    "propshaft_coupling_yoke": (0.70, 0.72, 0.75),
    "propshaft_center_cross": (0.85, 0.60, 0.25),
    "propshaft_rear_shaft": (0.35, 0.37, 0.40),
    "propshaft_rear_cross": (0.85, 0.60, 0.25),
    "propshaft_flange_yoke": (0.70, 0.72, 0.75),
    "propshaft_coupling_bolt_": (0.30, 0.31, 0.33),
}
_SIZES = "sizes estimated (only the joint-to-joint lengths and tube diameters are published)"
EVIDENCE = {
    "propshaft_sleeve_yoke": ("estimate", "Sleeve yoke: slides on the transfer driven gear's 25-tooth output spline, through the propeller shaft oil seal (service manual 2004 DS-15); " + _SIZES),
    "propshaft_front_cross": ("documented", "Front cross joint (UJ). STi: two-piece shaft, three cross joints (service manual 2004 DS-2, DS-4); " + _SIZES),
    "propshaft_front_shaft": ("documented", "Front shaft: 574 mm joint to joint, 63.5 mm tube (service manual 2004 DS-2, STi MT); the tube wall and the yoke and flange sizes are estimates"),
    "propshaft_center_bearing": ("documented", "Centre bearing, bolted to the body at 52 N.m (service manual 2004 DS-4, DS-15); " + _SIZES),
    "propshaft_coupling_yoke": ("documented", "Intermediate joint, flange coupling type (service manual 2004 DS-4): the front shaft's flange bolts to this yoke; " + _SIZES),
    "propshaft_center_cross": ("documented", "Centre cross joint (UJ) (service manual 2004 DS-4); " + _SIZES),
    "propshaft_rear_shaft": ("documented", "Rear shaft: 706 mm joint to joint, 57.0 mm tube (service manual 2004 DS-2); the tube wall and yoke sizes are estimates"),
    "propshaft_rear_cross": ("documented", "Rear cross joint (UJ) (service manual 2004 DS-4); " + _SIZES),
    "propshaft_flange_yoke": ("estimate", "Flange yoke, bolted to the rear differential's companion flange at 38 N.m (service manual 2004 DS-15), four holes (the companion flange's, photo 05); the STi's flange is larger than other models' (DI-3), size not published"),
    "propshaft_coupling_bolt_": ("estimate", "Bolt and nut of the intermediate flange coupling (service manual 2004 DS-4 shows the coupling); four, M8 and the bolt circle estimated"),
}
STATIC = {"propshaft_center_bearing"}         # held by the body; everything else turns with the shaft


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def layout(spec: dict, tspec: dict | None = None, dccd: dict | None = None) -> dict:
    """Where everything sits along the shaft (mm, DCCD frame): the output spline, the joints."""
    tspec, dccd = tspec or transfer.load(), dccd or load_dccd()
    g, d = transfer.geometry(tspec, dccd), tspec["driven_gear"]
    spline0 = g["z1"] + d["rear_seat"]["length"] + d["rear_shaft"]["length"]
    spline1 = spline0 + d["output_spline"]["length"]
    j1 = spline1 + spec["joints"]["front_center_z_after_spline_mm"]
    j2 = j1 + spec["front_joint_to_joint_mm"]
    j3 = j2 + spec["rear_joint_to_joint_mm"]
    return {"axis": g["axis"], "spline": (spline0, spline1), "spline_major_d": d["output_spline"]["major_d"],
            "joints": (j1, j2, j3)}


def _cross(spec, zc):
    c = spec["joints"]["cross"]
    r, half, cup = c["journal_d_mm"] / 2, c["span_mm"] / 2, c["cup_od_mm"] / 2
    body = Pos(0, 0, zc) * Rot(0, 90, 0) * Cylinder(r, 2 * half)            # along X
    body += Pos(0, 0, zc) * Rot(90, 0, 0) * Cylinder(r, 2 * half)           # along Y
    for x, y, rot in ((1, 0, (0, 90, 0)), (-1, 0, (0, 90, 0)), (0, 1, (90, 0, 0)), (0, -1, (90, 0, 0))):
        at = half - c["cup_length_mm"] / 2
        body += Pos(x * at, y * at, zc) * Rot(*rot) * Cylinder(cup, c["cup_length_mm"])
    return body


def _ears(spec, zc, toward: int, quarter: bool):
    """A yoke's two ears holding the cross at zc. toward = +1: the hub is behind (larger z), the ears
    reach forward to the cross; -1: the hub is ahead. quarter: the ears on Y instead of X."""
    c, e = spec["joints"]["cross"], spec["joints"]["yoke_ear"]
    half, cup, reach = c["span_mm"] / 2, c["cup_od_mm"] / 2, e["reach_mm"]
    z_far = zc - toward * (cup + 4)          # past the cross, away from the hub
    z_hub = zc + toward * reach
    length, zm = abs(z_hub - z_far), (z_hub + z_far) / 2
    x_in = half - c["cup_length_mm"]
    ears = None
    for side in (1, -1):
        ear = Pos(side * (x_in + (half + 1 - x_in) / 2), 0, zm) * Box(half + 1 - x_in, e["width_mm"], length)
        ear -= Pos(0, 0, zc) * Rot(0, 90, 0) * Cylinder(cup + 0.1, 2 * half + 10)   # the cup's bore
        ears = ear if ears is None else ears + ear
    return Rot(0, 0, 90) * ears if quarter else ears


def parts(spec: dict | None = None, tspec: dict | None = None, dccd: dict | None = None) -> list[Solid]:
    spec = spec or load()
    L = layout(spec, tspec, dccd)
    (s0, s1), (j1, j2, j3) = L["spline"], L["joints"]
    sy, e, cb, cp, fy = spec["sleeve_yoke"], spec["joints"]["yoke_ear"], spec["center_bearing"], spec["coupling"], spec["rear_flange_yoke"]
    ft, rt = spec["front_tube"], spec["rear_tube"]
    hub_r, reach = sy["hub_od_mm"] / 2, e["reach_mm"]
    for name, gap in (("coupling.ahead_of_center_joint_mm", cp["ahead_of_center_joint_mm"] - cp["thickness_mm"]),
                      ("rear_flange_yoke.behind_rear_joint_mm", fy["behind_rear_joint_mm"] - fy["thickness_mm"])):
        if gap <= reach:
            raise ValueError(f"propshaft spec: {name} leaves no room for the yoke hub (ears reach {reach} mm)")
    tube = lambda z0, z1, t: annulus(z0, z1, t["od_mm"] / 2 - t["wall_mm"], t["od_mm"] / 2)

    # Sleeve yoke: a sleeve round the output spline (clear of its teeth), then the hub and the ears.
    zj = s1 + sy["journal_beyond_spline_mm"]
    sleeve = annulus(s0 + sy["start_gap_mm"], zj, L["spline_major_d"] / 2 + 0.3, sy["journal_od_mm"] / 2)
    sleeve += annulus(zj - 0.01, j1 - reach, 0, hub_r) + _ears(spec, j1, -1, False)

    # Front shaft: ears at the front joint, tube, the centre bearing's stub and the coupling flange.
    z_cb = j2 - cb["ahead_of_center_joint_mm"]
    z_cf = j2 - cp["ahead_of_center_joint_mm"]                # the coupling's joint face
    # (the yokes are welded into the tube ends: solid there, at the tube's diameter)
    front = _ears(spec, j1, 1, True) + annulus(j1 + reach - 0.01, j1 + reach + 12, 0, ft["od_mm"] / 2)
    front += tube(j1 + reach + 11.99, z_cb - cb["width_mm"] - 5.99, ft)
    front += annulus(z_cb - cb["width_mm"] - 6, z_cb - cb["width_mm"], 0, ft["od_mm"] / 2)
    front += annulus(z_cb - cb["width_mm"] - 0.01, z_cf, 0, cb["bore_mm"] / 2)
    front += annulus(z_cf - cp["thickness_mm"], z_cf, 0, cp["od_mm"] / 2)
    bearing = annulus(z_cb - cb["width_mm"] / 2, z_cb + cb["width_mm"] / 2, cb["bore_mm"] / 2 + 0.1, cb["od_mm"] / 2)
    bearing += annulus(z_cb - 15, z_cb + 15, cb["od_mm"] / 2 - 0.01, cb["mount_od_mm"] / 2)

    # Coupling yoke: the rear flange half, hub, ears at the centre joint.
    coupling = annulus(z_cf, z_cf + cp["thickness_mm"], 0, cp["od_mm"] / 2)
    coupling += annulus(z_cf + cp["thickness_mm"] - 0.01, j2 - reach, 0, hub_r) + _ears(spec, j2, -1, False)

    # Rear shaft: ears at the centre and rear joints (in phase), hubs, tube.
    rear = _ears(spec, j2, 1, True) + annulus(j2 + reach - 0.01, j2 + reach + 12, 0, rt["od_mm"] / 2)
    rear += tube(j2 + reach + 11.99, j3 - reach - 11.99, rt)
    rear += annulus(j3 - reach - 12, j3 - reach + 0.01, 0, rt["od_mm"] / 2) + _ears(spec, j3, -1, True)

    # Flange yoke: ears at the rear joint, hub, the flange to the differential.
    zf = j3 + fy["behind_rear_joint_mm"]
    flange = _ears(spec, j3, 1, False) + annulus(j3 + reach - 0.01, zf - fy["thickness_mm"], 0, hub_r)
    flange += annulus(zf - fy["thickness_mm"] - 0.01, zf, 0, fy["od_mm"] / 2)

    # Bolt holes: the coupling's two flanges and the flange yoke (its bolts are the differential's:
    # rear_diff.py); the coupling's bolts, heads on the front shaft's flange, nuts behind the yoke's.
    fb = spec["flange_bolt"]
    hole = lambda at, z0, z1: Pos(*at, z0 - 1) * Cylinder(fb["d_mm"] / 2 + 0.25, z1 - z0 + 2, align=MIN)
    bolts = []
    for k in range(cp["bolts"]):
        a = radians(45 + 360 * k / cp["bolts"])
        at = (cp["bolt_circle_d_mm"] / 2 * cos(a), cp["bolt_circle_d_mm"] / 2 * sin(a))
        front -= hole(at, z_cf - cp["thickness_mm"], z_cf)
        coupling -= hole(at, z_cf, z_cf + cp["thickness_mm"])
        z_head, z_nut = z_cf - cp["thickness_mm"] - 0.02, z_cf + cp["thickness_mm"] + 0.02
        bolt = Pos(*at, z_head) * Cylinder(fb["d_mm"] / 2 - 0.1, z_nut - z_head + fb["nut_h_mm"] + 1.5, align=MIN)
        bolt += Pos(*at, z_head - fb["head_h_mm"]) * extrude(RegularPolygon(fb["head_af_mm"] / sqrt(3), 6), fb["head_h_mm"] + 0.01)
        bolt += Pos(*at, z_nut) * extrude(RegularPolygon(fb["nut_af_mm"] / sqrt(3), 6), fb["nut_h_mm"])
        bolts.append(bolt)
    for k in range(fy["bolts"]):
        a = radians(45 + 360 * k / fy["bolts"])
        flange -= hole((fy["bolt_circle_d_mm"] / 2 * cos(a), fy["bolt_circle_d_mm"] / 2 * sin(a)), zf - fy["thickness_mm"], zf)

    x, y = L["axis"]
    out = []
    for shape, label in [(sleeve, "propshaft_sleeve_yoke"), (_cross(spec, j1), "propshaft_front_cross"),
                         (front, "propshaft_front_shaft"), (bearing, "propshaft_center_bearing"),
                         (coupling, "propshaft_coupling_yoke"), (_cross(spec, j2), "propshaft_center_cross"),
                         (rear, "propshaft_rear_shaft"), (_cross(spec, j3), "propshaft_rear_cross"),
                         (flange, "propshaft_flange_yoke")] + [(b, f"propshaft_coupling_bolt_{i}") for i, b in enumerate(bolts, start=1)]:
        shape = Pos(x, y, 0) * shape
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        out.append(shape)
    return out


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The propeller shaft as a drivetrain-component/1 document (SI units): one rigid body (the joints
    at 0 degrees turn every piece together), turning about the driven gear's axis."""
    L = layout(spec)
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    turning = [p for p in built if p.label not in STATIC]
    inertia = sum(p.matrix_of_inertia[2][2] for p in turning) * rho * 1e-6      # about the shaft's own axis
    mass = sum(p.volume for p in turning) * rho
    j1, j2, j3 = L["joints"]
    return {
        "format": "drivetrain-component/1",
        "id": spec["simulation"]["component"],
        "name": "Propeller shaft: two pieces, three cross joints, centre bearing (2004-2005 STi)",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the shaft turns about a parallel axis through its `orbits.pivot` (the transfer driven gear's axis)"},
        "integration": dccd_component["integration"],
        "coordinates": ["shaft"],
        "bodies": [
            {"id": "shaft", "inertia": inertia, "mass": mass,
             "orbits": {"carrier": "ground", "pivot": [L["axis"][0] / 1000, L["axis"][1] / 1000]},
             "parts": [p.label for p in turning]},
            {"id": "ground", "fixed": True, "parts": sorted(STATIC)},
        ],
        "relations": [],
        "ports": [
            {"id": "in", "type": "rotational", "body": "shaft", "role": "sleeve yoke on the transfer driven gear's output spline",
             "via": {"kind": "spline", "teeth": 25, "part": "propshaft_sleeve_yoke", "outside": "transfer driven gear output spline"}},
            {"id": "out", "type": "rotational", "body": "shaft", "role": "flange yoke to the rear differential's companion flange",
             "via": {"kind": "flange", "part": "propshaft_flange_yoke", "outside": "rear differential companion flange"}},
        ],
        "elements": [],
        "provenance": {"spec": "specs/propshaft_2004_2005.yaml",
                       "documented": "two pieces, three cross joints, centre bearing, flange-coupling intermediate joint; "
                                     "joint to joint 574 and 706 mm; tubes 63.5 and 57.0 mm (service manual 2004 DS-2, DS-4)",
                       "estimate": "tube walls, yokes, crosses, flanges; joints kept at 0 degrees (driveline angles not published); "
                                   "inertia from the CAD parts (steel)",
                       "joints_mm": [round(j1, 2), round(j2, 2), round(j3, 2)]},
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
        print(p.label, round(p.volume), [round(v, 1) for v in (bb.min.Z, bb.max.Z)])
