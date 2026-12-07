"""Build the files the web viewer loads into viewer/: models/*.glb and data/model.json.

    python build_viewer.py

The viewer (viewer/index.html) explodes and sections the model in the browser,
so only the assembled models are exported. Part metadata (group, volume, mass,
evidence level, source) is written to data/model.json from the specs.
"""
import base64
import json
import struct
import subprocess
from datetime import date
from pathlib import Path

from build123d import export_gltf

from build import add_extras
from dccd.assembly import dccd_assembly
from dccd.dccd_0405.assembly import EXPLODE, dccd_0405
from dccd.dccd_0405.layout import load as load_0405, mm_per_px, planetary
from dccd.spec import load as load_port

HERE = Path(__file__).parent
OUT = HERE / "viewer"
STEEL = 7.85  # g/cm3, used for every part until materials are known

# Evidence level per part prefix: documented > photo > drawing > estimate.
EVIDENCE_0405 = [
    ("differential_case", "drawing", "Factory section (TRB p85); 8-slot rim from teardown photos"),
    ("top_cap", "estimate", "Position from the factory section; shape from teardown photos"),
    ("lsd_washer", "estimate", "Seen in the blingstrom teardown; size estimated"),
    ("planetary_carrier", "photo", "Pin pairs measured on the carrier photo (TRB p82); plates from the section"),
    ("sun_gear", "photo", "23 teeth counted in a teardown photo; drawn at pitch diameter"),
    ("pinion_", "drawing", "16 teeth from the section, snapped to the module; drawn at pitch diameter"),
    ("lsd_clutch_", "documented", "12 plates, alternating case / sun gear (blingstrom teardown); sizes from the section"),
    ("cam_ball_", "documented", "3 balls (TRB p82, p85); size from the section"),
    ("pilot_clutch_hub", "drawing", "Factory section; ball ramps (cam 1) seen in the Jonny trans video"),
    ("thrust_needle_bearing", "drawing", "Factory section"),
    ("armature", "drawing", "Factory section"),
    ("pilot_clutch_", "estimate", "Plate count estimated from the section; still open"),
    ("electromagnet_yoke", "drawing", "Factory section"),
    ("coil", "drawing", "Factory section; 1.0-2.0 ohm, max 4 A (TRB p81, p94)"),
    ("ball_bearing", "drawing", "Factory section; a bearing number would make it exact"),
    ("front_drive_pinion_shaft", "drawing", "Transmission part, shown for context"),
]
GROUP_NAMES = {
    "case": "Case", "planetary": "Planetary gear set", "lsd_clutch": "LSD clutch (12 plates)",
    "ball_cam": "Ball cam", "pilot_clutch": "Pilot clutch", "electromagnet": "Electromagnet",
    "context": "Transmission (context)",
}


def evidence(label):
    for prefix, level, note in EVIDENCE_0405:
        if label.startswith(prefix):
            return level, note
    return "estimate", ""


def commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, text=True).strip()
    except Exception:
        return ""


def glb_to_gltf_json(glb: Path) -> Path:
    """Rewrite a .glb as glTF JSON with the binary buffer embedded as a data URI.

    Hosts that serve only common web types (no .glb) can serve this as .json;
    three.js GLTFLoader reads it directly.
    """
    data = glb.read_bytes()
    jlen = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + jlen])
    off = 20 + jlen
    blen = struct.unpack_from("<I", data, off)[0]
    binary = data[off + 8: off + 8 + blen]
    doc["buffers"][0]["uri"] = "data:application/octet-stream;base64," + base64.b64encode(binary).decode()
    out = glb.with_suffix(".gltf.json")
    out.write_text(json.dumps(doc, separators=(",", ":")))
    return out


def dims(p):
    bb = p.bounding_box()
    return {"diameter_mm": round(max(bb.size.X, bb.size.Y), 1), "length_mm": round(bb.size.Z, 1)}


def export(asm, name):
    """Export and tag every part node (extras.pid) and group node (extras.gid)."""
    path = OUT / "models" / f"{name}.glb"
    export_gltf(asm, path, binary=True, linear_deflection=0.02, angular_deflection=0.2)
    tags = {}
    for g in asm.children:
        if g.children:
            tags[g.label] = {"gid": g.label}
            for p in g.children:
                tags[p.label] = {"pid": p.label}
        else:
            tags[g.label] = {"gid": g.label, "pid": g.label}
    add_extras(path, tags)
    glb_to_gltf_json(path)
    return path


def main():
    (OUT / "models").mkdir(parents=True, exist_ok=True)
    (OUT / "data").mkdir(parents=True, exist_ok=True)

    spec = load_0405()
    pl = planetary(spec)
    s = mm_per_px(spec)
    asm = dccd_0405(spec)
    parts, groups = [], []
    for g in asm.children:
        groups.append({"id": g.label, "name": GROUP_NAMES.get(g.label, g.label),
                       "explode": EXPLODE.get(g.label, 5.5)})
        for p in g.children:
            level, note = evidence(p.label)
            parts.append({"id": p.label, "group": g.label, "volume_mm3": round(p.volume, 1),
                          "mass_g": round(p.volume / 1000 * STEEL, 1), "evidence": level, "note": note,
                          **dims(p)})
    export(asm, "dccd_2004_2005")

    port = dccd_assembly(spec=load_port())
    port_parts = []
    for c in port.children:
        members = c.children if c.children else [c]
        for p in members:
            port_parts.append({"id": p.label, "group": c.label, "volume_mm3": round(p.volume, 1),
                               "mass_g": round(p.volume / 1000 * STEEL, 1), "evidence": "estimate",
                               "note": "Ported from the original KCL; dimensions are the KCL estimates",
                               **dims(p)})
    export(port, "kcl_port")

    data = {
        "built": date.today().isoformat(),
        "commit": commit(),
        "models": [
            {"id": "dccd_2004_2005", "name": "2004-05 DCCD (layout model)", "file": "models/dccd_2004_2005.gltf.json",
             "groups": groups, "parts": parts,
             "facts": [
                 ["Planetary", "Double-pinion, 3 pairs"],
                 ["Teeth", f"sun {pl.sun_teeth}, pinion {pl.pinion_teeth}, ring {pl.ring_teeth}"],
                 ["Module", f"{spec['scale']['module_mm']} mm (other candidate 2.0)"],
                 ["Torque split", f"{pl.front_share * 100:.1f} : {100 - pl.front_share * 100:.1f} front:rear"],
                 ["LSD clutch", "12 plates, case / sun gear"],
                 ["Case OD", f"{596 * s:.0f} mm at this module"],
             ],
             "open": ["One real dimension (picks module 1.5 or 2.0)",
                      "Pilot clutch plate count",
                      "Clean ring gear tooth count",
                      "Plate thicknesses"]},
            {"id": "kcl_port", "name": "Original KCL parts (port)", "file": "models/kcl_port.gltf.json",
             "groups": [{"id": "housing", "name": "Housing", "explode": -2},
                        {"id": "clutch_pack", "name": "Clutch pack", "explode": 1}],
             "parts": port_parts,
             "facts": [["Source", "Original KCL, ported to build123d"],
                       ["Spline", "30 lugs, shared by plate and housing"]],
             "open": ["Superseded by the 2004-05 layout model"]},
        ],
    }
    (OUT / "data" / "model.json").write_text(json.dumps(data, indent=1))
    for f in sorted((OUT / "models").glob("*")):
        print(f.name, f.stat().st_size)
    print(len(parts), "parts;", len(port_parts), "port parts")


if __name__ == "__main__":
    main()
