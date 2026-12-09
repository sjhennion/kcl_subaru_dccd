"""Build every part and assembly into out/: STEP (exact), GLB (for Godot), catalog.json.

    python build.py

Each GLB node carries glTF `extras` (part id, material, mass, interfaces), which
Godot 4 imports as node metadata.
"""
import json
import struct
from pathlib import Path

from build123d import export_gltf, export_step

from dccd.assembly import dccd_assembly
from dccd.parts.clutch_plates import clutch_plate_front_inner, clutch_plate_front_outer
from dccd.parts.housing import housing
from dccd.spec import load

OUT = Path(__file__).parent / "out"
PARTS = {"clutch_plate_front_outer": clutch_plate_front_outer,
         "clutch_plate_front_inner": clutch_plate_front_inner,
         "housing": housing}
# Tessellation tolerances in mm. export_gltf writes metres with Y up, which is
# what Godot expects, so no scaling is needed (the KCL exports were scaled x10).
TOL, ANG_TOL = 0.02, 0.2


def part_record(pid, part, spec):
    p = spec["parts"][pid]
    density = spec["materials"][p["material"]]["density_g_cm3"]
    bb = part.bounding_box()
    return {
        "id": pid,
        "material": p["material"],
        "volume_mm3": round(part.volume, 2),
        "mass_g": round(part.volume / 1000 * density, 2),
        "bbox_mm": [round(v, 3) for v in (bb.size.X, bb.size.Y, bb.size.Z)],
        "interfaces": [p["spline"]] if "spline" in p else [],
        "joints": sorted(part.joints),
        "source": p.get("source", ""),
        "step": f"parts/{pid}.step",
        "glb": f"parts/{pid}.glb",
    }


def add_extras(glb_path: Path, extras_by_name: dict):
    """Write glTF `extras` onto nodes, matched by name. GLB = header + JSON chunk + BIN chunk."""
    data = glb_path.read_bytes()
    json_len = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + json_len])
    rest = data[20 + json_len:]
    for node in doc.get("nodes", []):
        base = node.get("name", "").rsplit("_", 1)
        key = node.get("name") if node.get("name") in extras_by_name else base[0]
        if key in extras_by_name:
            node["extras"] = extras_by_name[key]
    blob = json.dumps(doc, separators=(",", ":")).encode()
    blob += b" " * (-len(blob) % 4)
    out = struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(blob) + len(rest))
    out += struct.pack("<I4s", len(blob), b"JSON") + blob + rest
    glb_path.write_bytes(out)


def main():
    spec = load()
    (OUT / "parts").mkdir(parents=True, exist_ok=True)
    catalog = {"assembly": spec["meta"], "parts": []}
    extras = {}
    for pid, build in PARTS.items():
        part = build(spec)
        rec = part_record(pid, part, spec)
        export_step(part, OUT / rec["step"])
        export_gltf(part, OUT / rec["glb"], binary=True,
                    linear_deflection=TOL, angular_deflection=ANG_TOL)
        extras[pid] = {k: rec[k] for k in ("id", "material", "mass_g", "interfaces", "source")}
        add_extras(OUT / rec["glb"], extras)
        catalog["parts"].append(rec)
        print(f"{pid:28s} {rec['mass_g']:9.1f} g  {rec['bbox_mm']}")

    for name, explode in (("dccd_assembled", 0.0), ("dccd_exploded", 25.0)):
        asm = dccd_assembly(explode=explode, spec=spec)
        export_step(asm, OUT / f"{name}.step")
        export_gltf(asm, OUT / f"{name}.glb", binary=True,
                    linear_deflection=TOL, angular_deflection=ANG_TOL)
        add_extras(OUT / f"{name}.glb", extras)
        print(f"{name}.glb / .step")

    (OUT / "catalog.json").write_text(json.dumps(catalog, indent=2), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
