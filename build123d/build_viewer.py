"""Build the files the web viewer loads into viewer/: models/*.glb and data/model.json.

    python build_viewer.py

The viewer opens on a 2D page (viewer/index.html: sections of the parts drawn on a canvas,
no WebGL); viewer/3d.html explodes and sections the 3D model in the browser,
so only the assembled models are exported. Part metadata (group, volume, mass,
evidence level, source) is written to data/model.json from the specs.

The 3D model is split by drivetrain stage (STAGES): one glTF file per stage, all in the same
frame, so the page loads the stages it shows and fetches the others when they are switched on.
"""
import base64
import json
import shutil
import struct
import subprocess
from datetime import date
from pathlib import Path

from build123d import Compound, export_gltf

from dccd.gltf import add_extras
from dccd.dccd_0405.assembly import EXPLODE, dccd_0405
from dccd.dccd_0405.layout import load as load_0405, mm_per_px, planetary

HERE = Path(__file__).parent
OUT = HERE / "viewer"
STEEL = 7.85  # g/cm3, used for every part until materials are known

# Evidence level per part prefix: documented > photo > drawing > estimate.
EVIDENCE_0405 = [
    ("differential_case", "drawing", "Factory section (TRB p85); 8-slot rim from teardown photos; 65-tooth ring gear counted in a video; pilot splines estimated"),
    ("top_cap", "photo", "8 tabs, 4 holes and a 4-window centre ring from teardown photos and videos; sizes estimated"),
    ("oil_pump_drive_gear", "photo", "Separate part, left-hand helix, seen in two videos; 52 teeth, 25 deg and the dogs estimated"),
    ("snap_ring", "photo", "Seen holding the top cap (blingstrom photo 16); section estimated"),
    ("yoke_stopper", "photo", "Anti-rotation loop between the extension case guides (service manual 6MT-47); sizes estimated"),
    ("coil_lead", "photo", "Coil lead and connector from photos; routing and sizes estimated"),
    ("lsd_washer", "estimate", "Seen in the blingstrom teardown; size estimated"),
    ("carrier_front", "photo", "Front plate with the castellated drum, countersunk for the screws (teardown photos); sizes from the section"),
    ("carrier_rear", "photo", "Rear plate, webs, ball ramps and output spline (teardown photos); webs inferred; sizes from the section"),
    ("pinion_pin_", "photo", "Pressed flush through both plates; ring groove and stake mark from photos"),
    ("carrier_screw_", "estimate", "3 countersunk cross-recess screws (photo); M4 x 10 ISO 7046 is a guess"),
    ("sun_gear", "photo", "23 teeth counted in a teardown photo; involute, module from the scale estimate"),
    ("pinion_", "estimate", "19 teeth inferred from the pin layout in a teardown video (not counted); tips shortened 0.3 m for clearance; involute, phased to mesh"),
    ("lsd_clutch_inner", "documented", "6 inner plates on the sun gear's teeth, bow-tie bore (blingstrom teardown); sizes estimated"),
    ("lsd_clutch_", "documented", "12 plates (blingstrom, MooreSport); outer plate first on the carrier; pack 16.6 mm by a rule in a video"),
    ("cam_ball_", "documented", "3 balls (TRB p82, p85); size from the section"),
    ("pilot_clutch_hub", "drawing", "Factory section; ball ramps seen in the Jonny trans video; 50-tooth spline estimated"),
    ("thrust_needle_bearing", "drawing", "Factory section"),
    ("armature", "drawing", "Factory section; a plain thick ring on the pilot pack, as the videos show"),
    ("pilot_clutch_", "estimate", "Plate count and spline teeth (64 outer, 50 inner) estimated; waffle on both kinds and oil slots on the inner plates from videos"),
    ("electromagnet_yoke", "drawing", "Factory section"),
    ("coil", "drawing", "Factory section; 1.0-2.0 ohm, max 4 A (TRB p81, p94)"),
    ("ball_bearing", "drawing", "Factory section; a bearing number would make it exact"),
    ("front_drive_pinion_shaft", "drawing", "Front output: transmission shaft splined into the sun gear, to the front differential (section from the factory drawing)"),
    ("transfer_drive_gear_thrust_washer", "documented", "ID 36.3 / OD 52 mm, selectable thickness 0.65-1.40 mm (service manual 6MT-52); between the transfer drive gear and the centre differential"),
    ("transfer_drive_gear", "estimate", "Rear output: splined onto the carrier stub, drives the rear at 1:1 (service manual); size, teeth and helix estimated"),
]
GROUP_NAMES = {
    "case": "Case", "planetary": "Planetary gear set", "lsd_clutch": "LSD clutch (12 plates)",
    "ball_cam": "Ball cam", "pilot_clutch": "Pilot clutch", "electromagnet": "Electromagnet",
    "front_output": "Front output shaft",
    "rear_output": "Rear output (transfer drive gear)",
    "transfer_driven": "Transfer driven gear (to the propshaft)",
    "extension": "Extension case",
}
DRIVETRAIN_EXPLODE = {"transfer_driven": 5.5, "extension": 9.0}
# Drivetrain stages, each its own model file (ids as in specs/drivetrain_2004_2005.yaml where the
# stage is one). Every group belongs to exactly one stage. `load`: fetched when the 3D page opens;
# otherwise only when the stage is switched on (for stages most visitors do not need).
STAGES = [
    {"id": "dccd", "name": "DCCD", "load": True,
     "groups": ["case", "planetary", "lsd_clutch", "ball_cam", "pilot_clutch", "electromagnet", "front_output"]},
    {"id": "transfer_gears", "name": "Transfer gears", "load": True, "groups": ["rear_output", "transfer_driven"]},
    {"id": "extension_case", "name": "Extension case", "load": True, "groups": ["extension"]},
]


def with_drivetrain(asm):
    """The DCCD assembly plus the drivetrain stages built so far (sim/README: one stage at a time)."""
    from build123d import Color, Compound
    members = transfer.parts()
    for m in members:
        m.color = Color(*transfer.COLOURS[m.label])
    case = extension_case.parts()
    for m in case:
        m.color = Color(*next(v for k, v in sorted(extension_case.COLOURS.items(), key=lambda kv: -len(kv[0]))
                              if m.label.startswith(k)))
    asm.children = list(asm.children) + [Compound(children=members, label="transfer_driven"),
                                         Compound(children=case, label="extension")]   # not "extension_case": that is a part
    return asm


def part_numbers(label: str) -> list:
    """OEM part numbers for a part (specs/part_numbers.yaml): a key is a part label, or a label prefix
    ending in "_" (for numbered parts); the longest match wins."""
    import yaml
    reg = yaml.safe_load((HERE / "specs" / "part_numbers.yaml").read_text(encoding="utf-8"))["parts"]
    keys = [k for k in reg if label == k or (k.endswith("_") and label.startswith(k))]
    return reg[max(keys, key=len)] if keys else []


def evidence(label):
    if label in transfer.EVIDENCE:
        return transfer.EVIDENCE[label]
    for prefix in sorted(extension_case.EVIDENCE, key=len, reverse=True):
        if label.startswith(prefix):
            return extension_case.EVIDENCE[prefix]
    for prefix, level, note in EVIDENCE_0405:
        if label.startswith(prefix):
            return level, note
    return "estimate", ""


def commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=HERE, text=True).strip()
    except Exception:
        return ""


def merge_primitives(glb: Path) -> None:
    """Merge each mesh's primitives (one per CAD face) into one, and drop texture coordinates.

    build123d writes a primitive per face; with real gear teeth that is ~17,000 primitives
    whose JSON bookkeeping outweighs the geometry. Faces keep their own vertices, so hard
    edges still shade crisply.
    """
    import numpy as np
    data = glb.read_bytes()
    jlen = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + jlen])
    off = 20 + jlen
    blen = struct.unpack_from("<I", data, off)[0]
    binary = data[off + 8: off + 8 + blen]
    comp = {5126: np.float32, 5125: np.uint32, 5123: np.uint16, 5121: np.uint8}
    width = {"SCALAR": 1, "VEC2": 2, "VEC3": 3}

    def read(ai):
        a = doc["accessors"][ai]
        bv = doc["bufferViews"][a["bufferView"]]
        start = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
        n = a["count"] * width[a["type"]]
        return np.frombuffer(binary, comp[a["componentType"]], n, start).reshape(a["count"], width[a["type"]])

    out, views, accs = bytearray(), [], []

    def add(arr, target, kind, minmax=False):
        arr = np.ascontiguousarray(arr)
        while len(out) % 4:
            out.append(0)
        views.append({"buffer": 0, "byteOffset": len(out), "byteLength": arr.nbytes, "target": target})
        out.extend(arr.tobytes())
        acc = {"bufferView": len(views) - 1, "componentType": 5126 if arr.dtype == np.float32 else 5125,
               "count": len(arr), "type": kind}
        if minmax:
            acc["min"], acc["max"] = arr.min(0).tolist(), arr.max(0).tolist()
        accs.append(acc)
        return len(accs) - 1

    for mesh in doc["meshes"]:
        pos, nor, idx, base, mat = [], [], [], 0, mesh["primitives"][0].get("material")
        for p in mesh["primitives"]:
            v = read(p["attributes"]["POSITION"])
            pos.append(v)
            nor.append(read(p["attributes"]["NORMAL"]))
            idx.append(read(p["indices"]).astype(np.uint32).reshape(-1) + base)
            base += len(v)
        prim = {"attributes": {"POSITION": add(np.vstack(pos).astype(np.float32), 34962, "VEC3", True),
                               "NORMAL": add(np.vstack(nor).astype(np.float32), 34962, "VEC3")},
                "indices": add(np.concatenate(idx).reshape(-1, 1), 34963, "SCALAR")}
        if mat is not None:
            prim["material"] = mat
        mesh["primitives"] = [prim]
    while len(out) % 4:
        out.append(0)
    doc["accessors"], doc["bufferViews"] = accs, views
    # The viewer uses plain colours: drop textures (the fastener library adds one) along with
    # the texture coordinates removed above.
    for k in ("images", "textures", "samplers"):
        doc.pop(k, None)
    for mat in doc.get("materials", []):
        pbr = mat.get("pbrMetallicRoughness", {})
        for k in ("baseColorTexture", "metallicRoughnessTexture"):
            pbr.pop(k, None)
        for k in ("normalTexture", "occlusionTexture", "emissiveTexture"):
            mat.pop(k, None)
    doc["buffers"] = [{"byteLength": len(out)}]
    js = json.dumps(doc, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    total = 12 + 8 + len(js) + 8 + len(out)
    glb.write_bytes(struct.pack("<4sII", b"glTF", 2, total) + struct.pack("<I4s", len(js), b"JSON") + js
                    + struct.pack("<I4s", len(out), b"BIN\x00") + bytes(out))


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
    out.write_text(json.dumps(doc, separators=(",", ":")), encoding="utf-8", newline="\n")
    return out


from dccd.dccd_0405.explode import EXPLODE_ANCHOR, EXPLODE_CHAIN, chain_of, part_motion  # noqa: E402
from dccd.dccd_0405.sections import sections  # noqa: E402
from dccd.dccd_0405.sim_data import body_of, component  # noqa: E402
from drivetrain.system import write as write_system  # noqa: E402
from drivetrain import transfer  # noqa: E402
from drivetrain import extension_case  # noqa: E402

SIM_COMPONENT = HERE / "sim" / "components" / "dccd_2004_2005.json"
SIM_FILES = ["engine.js", "dccd_sim.js"]          # served next to the page


def dims(p):
    bb = p.bounding_box()
    return {"diameter_mm": round(max(bb.size.X, bb.size.Y), 1), "length_mm": round(bb.size.Z, 1)}


def export(asm, name, linear_deflection=0.02, angular_deflection=0.2):
    """Export and tag every part node (extras.pid) and group node (extras.gid)."""
    path = OUT / "models" / f"{name}.glb"
    path.parent.mkdir(parents=True, exist_ok=True)
    export_gltf(asm, path, binary=True, linear_deflection=linear_deflection, angular_deflection=angular_deflection)
    merge_primitives(path)
    tags = {}
    labels = {p.label for g in asm.children for p in g.children}
    clash = sorted(g.label for g in asm.children if g.children and g.label in labels)
    if clash:   # tags are keyed by label: a group named like a part would lose its group tag
        raise ValueError(f"group labels equal to part labels: {clash}")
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


def export_stages(asm, model_id, **tessellation) -> list[dict]:
    """One model file per drivetrain stage (STAGES), at models/<model_id>/<stage>.gltf.json.
    The groups keep their places, so the stage files line up when the page loads them together."""
    groups = list(asm.children)
    by_id = {g.label: g for g in groups}
    staged = [g for s in STAGES for g in s["groups"]]
    unknown, missing = sorted(set(by_id) - set(staged)), sorted(set(staged) - set(by_id))
    if unknown or missing or len(staged) != len(set(staged)):
        raise ValueError(f"STAGES must list every group once: not in a stage {unknown}, not built {missing}")
    out = []
    try:
        for s in STAGES:
            sub = Compound(children=[by_id[g] for g in s["groups"]], label=f"{model_id}_{s['id']}")
            glb = export(sub, f"{model_id}/{s['id']}", **tessellation)
            js = glb.with_suffix(".gltf.json")
            out.append({"id": s["id"], "name": s["name"], "load": s["load"], "groups": s["groups"],
                        "file": js.relative_to(OUT).as_posix(), "bytes": js.stat().st_size})
    finally:
        asm.children = groups          # the groups moved into each stage's compound: put them back
    return out


def bodies_by_part(system: dict) -> dict:
    """Part label -> body id in the merged system (components other than the root are prefixed)."""
    out = {}
    for c in system["components"]:
        pre = c.get("prefix", c["id"] + ".")
        doc = json.loads((HERE / "sim" / c["file"]).read_text(encoding="utf-8"))
        for b in doc["bodies"]:
            for label in b.get("parts", []):
                out[label] = pre + b["id"]
    return out


def write_component(doc: dict) -> None:
    SIM_COMPONENT.parent.mkdir(parents=True, exist_ok=True)
    SIM_COMPONENT.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")


def main():
    shutil.rmtree(OUT / "models", ignore_errors=True)       # generated: no stale model files left behind
    (OUT / "models").mkdir(parents=True, exist_ok=True)
    (OUT / "data").mkdir(parents=True, exist_ok=True)

    spec = load_0405()
    pl = planetary(spec)
    s = mm_per_px(spec)
    asm = with_drivetrain(dccd_0405(spec))
    parts, groups = [], []
    driven = {p.label: p for p in next(g for g in asm.children if g.label == "transfer_driven").children}
    static = {p.label for p in next(g for g in asm.children if g.label == "extension").children}
    for g in asm.children:
        grp = {"id": g.label, "name": GROUP_NAMES.get(g.label, g.label),
               "explode": EXPLODE.get(g.label, DRIVETRAIN_EXPLODE.get(g.label, 5.5)),
               "stage": next((s["id"] for s in STAGES if g.label in s["groups"]), None)}
        groups.append(grp)
        for p in g.children:
            level, note = evidence(p.label)
            rec = {"id": p.label, "group": g.label, "volume_mm3": round(p.volume, 1),
                   "mass_g": round(p.volume / 1000 * STEEL, 1), "evidence": level, "note": note, **dims(p)}
            rec.update(part_motion(p.label, p))
            oem = part_numbers(p.label)
            if oem:
                rec["oem"] = oem
            ch = chain_of(p.label, g.label)
            if ch:
                rec["chain"] = ch
            rec["body"] = None if p.label in driven or p.label in static else body_of(p.label, spec)   # the simulation body it turns with
            parts.append(rec)
    stages = export_stages(asm, "dccd_2004_2005")
    # A light copy for the single-file phone viewer (it inlines these; they are not served):
    # flat pilot plates (the waffle facing is half the model's triangles) and a coarser mesh.
    import copy
    light = copy.deepcopy(spec)
    light["clutches"]["pilot"].pop("plate_waffle", None)
    export_stages(with_drivetrain(dccd_0405(light)), "dccd_2004_2005_light", linear_deflection=0.1, angular_deflection=0.6)
    solids = [p for g in asm.children for p in g.children]
    # 2D sections for the default (no WebGL) page.
    (OUT / "data" / "sections.json").write_text(json.dumps(sections(spec, solids), separators=(",", ":")), encoding="utf-8", newline="\n")
    sim = component(spec, [p for p in solids if p.label not in driven and p.label not in static])
    write_component(sim)
    transfer.write_component(list(driven.values()), next(p for p in solids if p.label == "transfer_drive_gear"))
    system_file = write_system()        # the drivetrain around it: sim/systems/ (stubs until built)
    system = json.loads(system_file.read_text(encoding="utf-8"))
    # The viewer runs the whole system (engine.js mergeSystem); it ships the component files with it.
    sim_components = {c["id"]: json.loads((HERE / "sim" / c["file"]).read_text(encoding="utf-8")) for c in system["components"]}
    by_part = bodies_by_part(system)
    for rec in parts:
        if rec["body"] is None and rec["id"] in by_part:      # drivetrain parts (exact labels in their components)
            rec["body"] = by_part[rec["id"]]
    (OUT / "sim").mkdir(exist_ok=True)                       # the page loads the same simulation code
    for f in SIM_FILES:
        (OUT / "sim" / f).write_text((HERE / "sim" / f).read_text(encoding="utf-8"), encoding="utf-8", newline="\n")

    chain_info = {"order": EXPLODE_CHAIN, "anchor": EXPLODE_ANCHOR}
    data = {
        "built": date.today().isoformat(),
        "commit": commit(),
        "models": [
            {"id": "dccd_2004_2005", "name": "2004-05 DCCD (layout model)", "stages": stages,
             "groups": groups, "parts": parts, "chain": chain_info, "sim": system, "sim_components": sim_components,
             "facts": [
                 ["Planetary", "Double-pinion, 3 pairs"],
                 ["Teeth", f"sun {pl.sun_teeth}, pinion {pl.pinion_teeth}, ring {pl.ring_teeth} (involute)"],
                 ["Module", f"{spec['scale']['module_mm']} mm (2.0 less likely: LSD pack measured)"],
                 ["Torque split", f"{pl.front_share * 100:.1f} : {100 - pl.front_share * 100:.1f} front:rear"],
                 ["LSD clutch", "12 plates, case / sun gear"],
                 ["Case OD", f"{596 * s:.0f} mm at this module"],
             ],
             "open": ["Pinion tooth count (19 inferred, not counted)",
                      "A dimension on the case or a gear (module 1.5 favoured)",
                      "Pilot clutch plate count and spline teeth",
                      "Top cap helical gear teeth",
                      "Pressure angle (20 degrees assumed)",
                      "Transfer gears: tooth count (~27 from video), module, helix angle and centre distance (85 mm used; photos read ~57 or ~97)",
                      "Extension case size: fitted round its parts (221 x 230 mm face); the manual's MT-00973 reads ~175 mm across"]},
        ],
    }
    (OUT / "data" / "model.json").write_text(json.dumps(data, indent=1), encoding="utf-8", newline="\n")
    print(bundle_standalone())
    for f in sorted((OUT / "models").rglob("*.gltf.json")):
        print(f.relative_to(OUT / "models").as_posix(), f.stat().st_size)
    print(len(parts), "parts in", len(stages), "stages")


def bundle_standalone():
    """The single-file pages (viewer/standalone.html, viewer/standalone_3d.html with the light
    model), served next to the full viewer; they link to its pages by relative path."""
    import importlib.util
    spec_ = importlib.util.spec_from_file_location("bundle_2d", OUT / "tools" / "bundle_2d.py")
    mod = importlib.util.module_from_spec(spec_)
    spec_.loader.exec_module(mod)
    return [mod.main(), mod.main_3d()]


if __name__ == "__main__":
    main()
