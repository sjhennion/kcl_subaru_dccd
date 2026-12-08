"""Transfer driven gear (2004-2005 STi 6MT): CAD parts and the simulation component.

specs/transfer_gears_2004_2005.yaml holds the pair and the driven gear; the drive gear is built
with the DCCD (specs/dccd_2004_2005.yaml rings.transfer_drive_gear), so the driven gear takes its
axial position and tooth phase from there. Everything is in the DCCD's CAD frame (case axis +Z);
the driven shaft's axis is parallel to it, one centre distance away at `pair.direction_deg`.
"""
import json
from math import cos, radians, sin
from pathlib import Path

import yaml
from build123d import Pos, Rot, Solid

from dccd.dccd_0405.details import annulus, helical_gear
from dccd.dccd_0405.layout import Px
from dccd.dccd_0405.layout import load as load_dccd
from dccd.gears import SPLINE, external, mesh_phase_external

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "transfer_gears_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "transfer_driven_gear.json"

COLOURS = {                                  # sRGB, as the DCCD parts
    "transfer_driven_gear": (0.98, 0.62, 0.30),   # rear series orange, lighter than the drive gear
    "transfer_driven_front_bearing": (0.62, 0.64, 0.68),
    "transfer_driven_rear_bearing": (0.62, 0.64, 0.68),
    "transfer_driven_thrust_washer": (0.70, 0.72, 0.74),
}
EVIDENCE = {
    "transfer_driven_gear": ("estimate", "Transfer driven gear and rear drive shaft, one piece (service manual 2004, MT-00945 item 2). 1.000 ratio and helical documented; ~22 teeth and right hand from the drawings; module, helix angle and shaft sizes estimated; 25-tooth output spline (vendor)"),
    "transfer_driven_front_bearing": ("estimate", "Taper roller bearing, transmission case side (service manual MT-00945 item 1); size estimated, smaller than the rear"),
    "transfer_driven_rear_bearing": ("documented", "Taper roller bearing, extension case side: cone 30 x 20 mm, cup 62 x 17 mm (Subaru 806322061/806322062, vendor)"),
    "transfer_driven_thrust_washer": ("documented", "Thrust washer 50 x 61 mm behind the rear bearing cup, selectable 0.50-1.40 mm (service manual 6MT-51)"),
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text())


def geometry(spec: dict, dccd: dict) -> dict:
    """Numbers shared by the CAD and the simulation (mm, rad)."""
    p, t = spec["pair"], dccd["rings"]["transfer_drive_gear"]
    for k in ("teeth", "normal_module_mm", "helix_deg"):
        if p[k] != t[k]:
            raise ValueError(f"transfer gears disagree on {k}: pair {p[k]}, DCCD drive gear {t[k]}")
    if (p["drive_hand"] != t["hand"]):
        raise ValueError("transfer gears disagree on the drive gear's hand")
    px = Px(dccd)
    mt = p["normal_module_mm"] / cos(radians(p["helix_deg"]))     # transverse module
    z_driven = round(p["teeth"] / p["ratio"])
    a = mt * (p["teeth"] + z_driven) / 2                          # centre distance
    d = radians(p["direction_deg"])
    return {"mt": mt, "teeth_drive": p["teeth"], "teeth_driven": z_driven, "centre_distance": a,
            "axis": (a * cos(d), a * sin(d)), "z0": px.z(t["x_px"][0]), "z1": px.z(t["x_px"][1]),
            "driven_hand": -1 if p["drive_hand"] == "right" else 1,
            # tooth phase so the driven gear meshes the drive gear (tooth 0 on +X) at angle 0
            "phase_deg": mesh_phase_external(p["teeth"], 0.0, z_driven, p["direction_deg"])}


def parts(spec: dict | None = None, dccd: dict | None = None) -> list[Solid]:
    spec, dccd = spec or load(), dccd or load_dccd()
    g, s, b = geometry(spec, dccd), spec["driven_gear"], spec["bearings"]
    z0, z1, mt, z = g["z0"], g["z1"], g["mt"], g["teeth_driven"]
    # Gear and shaft, one piece, on its own axis (the origin here), then placed.
    gear = helical_gear(z, mt, z0, z1, spec["pair"]["helix_deg"], hand=g["driven_hand"])
    root_r = mt * z / 2 - 1.25 * mt
    gear += annulus(z0, z1, 0, root_r + 0.05)
    fs, rs, rsh, sp = s["front_stub"], s["rear_seat"], s["rear_shaft"], s["output_spline"]
    shaft = annulus(z0 - fs["length"], z0 + 0.01, 0, fs["od"] / 2)
    za = z1 + rs["length"]
    shaft += annulus(z1 - 0.01, za, 0, rs["od"] / 2)
    zb = za + rsh["length"]
    shaft += annulus(za - 0.01, zb, 0, rsh["od"] / 2)
    ms = sp["major_d"] / (sp["teeth"] + 2 * SPLINE.addendum)
    zc = zb + sp["length"]
    shaft += external(sp["teeth"], ms, zb - 0.01, zc, SPLINE)
    shaft += annulus(zb - 0.01, zc, 0, ms * sp["teeth"] / 2 - SPLINE.dedendum * ms + 0.05)
    gear = Rot(0, 0, g["phase_deg"]) * gear
    body = gear + shaft
    fb, rb, w = b["front"], b["rear"], b["thrust_washer"]
    front = annulus(z0 - fs["length"], z0 - fs["length"] + fb["width"], fb["bore"] / 2, fb["cup_od"] / 2)
    rear = annulus(z1 + 0.5, z1 + 0.5 + rb["cone_width"], rb["bore"] / 2, rb["cup_od"] / 2)
    zw = z1 + 0.5 + rb["cone_width"]
    washer = annulus(zw, zw + w["thickness"], w["id"] / 2, w["od"] / 2)
    x, y = g["axis"]
    out = []
    for shape, label in [(body, "transfer_driven_gear"), (front, "transfer_driven_front_bearing"),
                         (rear, "transfer_driven_rear_bearing"), (washer, "transfer_driven_thrust_washer")]:
        shape = Pos(x, y, 0) * shape
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        out.append(shape)
    return out


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The driven shaft as a drivetrain-component/1 document (SI units)."""
    g = geometry(spec, load_dccd())
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    gear = next(p for p in built if p.label == "transfer_driven_gear")
    mass = gear.volume * rho
    c = gear.center()
    # Inertia about the shaft's own axis (the part's centre lies on it).
    izz = gear.matrix_of_inertia[2][2] * rho * 1e-6
    return {
        "format": "drivetrain-component/1",
        "id": spec["simulation"]["component"],
        "name": "Transfer driven gear and rear drive shaft (2004-2005 STi 6MT)",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the shaft turns about a parallel axis through `orbits.pivot`"},
        "integration": dccd_component["integration"],
        "coordinates": ["shaft"],
        "bodies": [
            {"id": "shaft", "inertia": izz, "mass": mass,
             "orbits": {"carrier": "ground", "pivot": [g["axis"][0] / 1000, g["axis"][1] / 1000]},
             "parts": ["transfer_driven_gear"]},
            {"id": "ground", "fixed": True,
             "parts": ["transfer_driven_front_bearing", "transfer_driven_rear_bearing", "transfer_driven_thrust_washer"]},
        ],
        "relations": [],
        "ports": [
            {"id": "gear", "type": "rotational", "body": "shaft",
             "role": "the driven gear's teeth, meshing the transfer drive gear on the DCCD carrier",
             "via": {"kind": "gear", "teeth": g["teeth_driven"], "part": "transfer_driven_gear", "outside": "transfer drive gear"}},
            {"id": "out", "type": "rotational", "body": "shaft", "role": "output spline to the propeller shaft",
             "via": {"kind": "spline", "teeth": spec["driven_gear"]["output_spline"]["teeth"], "part": "transfer_driven_gear",
                     "outside": "propeller shaft slip yoke"}},
        ],
        "elements": [],
        "provenance": {"spec": "specs/transfer_gears_2004_2005.yaml",
                       "documented": "ratio 1.000, helical (service manual 2004 6MT-6); rear bearing; thrust washer; 25-tooth output spline",
                       "figure": "~22 teeth, hands, the shaft above the DCCD axis",
                       "estimate": "module, helix angle, shaft sizes, front bearing; inertia from the CAD part (steel)",
                       "mesh": {"teeth": g["teeth_driven"], "centre_distance_m": g["centre_distance"] / 1000}},
    }


def write_component(built: list[Solid] | None = None) -> Path:
    spec = load()
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text())
    doc = component(spec, dccd_component, built or parts(spec))
    COMPONENT.write_text(json.dumps(doc, indent=1) + "\n")
    return COMPONENT


if __name__ == "__main__":
    ps = parts()
    for p in ps:
        bb = p.bounding_box()
        print(p.label, round(p.volume), [round(v, 1) for v in (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z)])
    print(write_component(ps))
