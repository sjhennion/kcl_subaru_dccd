"""Build the files the web viewer loads into viewer/: models/*.glb and data/model.json.

    python build_viewer.py [--jobs N]

The heavy steps (each group's parts, each stage's model files, the 2D sections) are cached in
out/cache/ (dccd/cache.py) and run N processes at a time: a stopped build resumes where it was,
and a re-run rebuilds only what its inputs changed.

The viewer opens on a 2D page (viewer/index.html: sections of the parts drawn on a canvas,
no WebGL); viewer/3d.html explodes and sections the 3D model in the browser,
so only the assembled models are exported. Part metadata (group, volume, mass,
evidence level, source) is written to data/model.json from the specs.

The 3D model is split by drivetrain stage (STAGES): one glTF file per stage, all in the same
frame, so the page loads the stages it shows and fetches the others when they are switched on.
"""
import argparse
import base64
import inspect
import json
import os
import shutil
import struct
import subprocess
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from datetime import date
from pathlib import Path

from build123d import Compound, export_gltf

from dccd import cache
from dccd.gltf import add_extras
from dccd.dccd_0405.assembly import EXPLODE
from drivetrain import axle_explode, model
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
    "propshaft": "Propeller shaft",
    "rear_diff": "Rear differential (internals)",
    "rear_diff_housing": "Rear differential carrier and cover",
    "transmission": "Transmission case and oil pump",
    "front_housing": "Clutch housing, adapter plate, side retainers, oil pan",
    "gearbox": "Gearbox: shafts, gears and synchronisers",
    "front_diff": "Front differential (APTRAC) and drive pinion shaft",
    "front_drive_shafts": "Front drive shafts (DOJ87 + BJ92)",
    "rear_drive_shafts": "Rear drive shafts (DOJ87 + BJ87)",
    "front_wheels": "Front hubs, discs, wheels and tyres",
    "rear_wheels": "Rear hubs, discs, wheels and tyres",
    "front_suspension": "Front struts and transverse links",
    "rear_suspension": "Rear struts, lateral and trailing links",
    "clutch": "Clutch and flywheel (pull type, 240 mm)",
    "shifter": "Shift and select mechanism (forks, rods, interlock, reverse check)",
    "gear_lever": "Gear lever, rod, joint, stay and reverse check cable",
}
DRIVETRAIN_EXPLODE = {"transfer_driven": 5.5, "extension": 9.0, "propshaft": 14.0, "rear_diff": 18.0,
                     "rear_diff_housing": 24.0, "transmission": -8.0, "gearbox": -12.0, "front_housing": -22.0, "front_diff": -16.0,
                     "front_drive_shafts": -16.0, "rear_drive_shafts": 18.0, "front_wheels": -16.0, "rear_wheels": 18.0,
                     "front_suspension": -16.0, "rear_suspension": 18.0, "clutch": -30.0,
                     "shifter": -10.0, "gear_lever": 10.0}
# Drivetrain stages, each its own model file (ids as in specs/drivetrain_2004_2005.yaml where the
# stage is one). Every group belongs to exactly one stage. `load`: fetched when the 3D page opens;
# otherwise only when the stage is switched on (for stages most visitors do not need). `sections`:
# False keeps a stage out of the 2D page's sections (the propeller shaft would shrink the DCCD to a line).
STAGES = [
    {"id": "dccd", "name": "DCCD", "load": True,
     "groups": ["case", "planetary", "lsd_clutch", "ball_cam", "pilot_clutch", "electromagnet", "front_output"]},
    {"id": "transmission", "name": "Transmission housings", "load": False, "sections": False, "groups": ["transmission", "front_housing"]},
    {"id": "gearbox", "name": "Gearbox", "load": True, "sections": False, "groups": ["gearbox", "shifter", "gear_lever"],
     "tessellation": {"linear_deflection": 0.08, "angular_deflection": 0.5}},
    {"id": "transfer_gears", "name": "Transfer gears", "load": True, "groups": ["rear_output", "transfer_driven"]},
    {"id": "extension_case", "name": "Extension case", "load": True, "groups": ["extension"]},
    {"id": "propshaft", "name": "Propeller shaft", "load": False, "sections": False, "groups": ["propshaft"]},
    {"id": "rear_diff", "name": "Rear differential", "load": False, "sections": False,
     "groups": ["rear_diff", "rear_diff_housing"]},
    {"id": "front_diff", "name": "Front differential", "load": False, "sections": False, "groups": ["front_diff"]},
    {"id": "drive_shafts", "name": "Drive shafts", "load": False, "sections": False,
     "groups": ["front_drive_shafts", "rear_drive_shafts"],
     "tessellation": {"linear_deflection": 0.08, "angular_deflection": 0.5}},
    {"id": "wheels", "name": "Hubs, wheels and tyres", "load": False, "sections": False,
     "groups": ["front_wheels", "rear_wheels"],
     "tessellation": {"linear_deflection": 0.15, "angular_deflection": 0.5}},
    {"id": "clutch", "name": "Clutch and flywheel", "load": False, "sections": False, "groups": ["clutch"]},
    {"id": "suspension", "name": "Suspension", "load": False, "sections": False,
     "groups": ["front_suspension", "rear_suspension"],
     "tessellation": {"linear_deflection": 0.15, "angular_deflection": 0.5}},
]
# The DCCD's own groups: their parts take their simulation bodies from the DCCD component; the
# drivetrain's from their stage's component (transfer gears, propeller shaft).
DCCD_GROUPS = ["case", "planetary", "lsd_clutch", "ball_cam", "pilot_clutch", "electromagnet", "front_output", "rear_output"]


def part_numbers(label: str) -> list:
    """OEM part numbers for a part (specs/part_numbers.yaml): a key is a part label, or a label prefix
    ending in "_" (for numbered parts); the longest match wins."""
    import yaml
    reg = yaml.safe_load((HERE / "specs" / "part_numbers.yaml").read_text(encoding="utf-8"))["parts"]
    keys = [k for k in reg if label == k or (k.endswith("_") and label.startswith(k))]
    return reg[max(keys, key=len)] if keys else []


def evidence(label):
    for mod in (transfer, propshaft, rear_diff, rear_diff_housing, front_diff, gearbox, clutch_housing, transmission_case, extension_case, drive_shafts, wheels, suspension, clutch, shifter):     # exact labels, or the longest prefix
        for prefix in sorted(mod.EVIDENCE, key=len, reverse=True):
            if label.startswith(prefix):
                return mod.EVIDENCE[prefix]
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
from drivetrain import propshaft  # noqa: E402
from drivetrain import rear_diff  # noqa: E402
from drivetrain import rear_diff_housing  # noqa: E402
from drivetrain import transmission_case  # noqa: E402
from drivetrain import clutch, clutch_housing, drive_shafts, front_diff, gearbox, shifter, suspension, wheels  # noqa: E402

SIM_COMPONENT = HERE / "sim" / "components" / "dccd_2004_2005.json"
SIM_FILES = ["engine.js", "dccd_sim.js", "dccd_ecu.js", "flow.js"]   # served next to the page


def dims(p):
    bb = p.bounding_box()
    return {"diameter_mm": round(max(bb.size.X, bb.size.Y), 1), "length_mm": round(bb.size.Z, 1)}


def export(asm, path: Path, linear_deflection=0.02, angular_deflection=0.2):
    """Export and tag every part node (extras.pid) and group node (extras.gid)."""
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


def stage_compound(groups: dict, stage: dict, label: str) -> Compound:
    """One stage's groups as an assembly (the groups keep their places, so the stage files line up
    when the page loads them together)."""
    return Compound(children=[Compound(children=groups[g], label=g) for g in stage["groups"]], label=label)


def check_stages(names: list[str]) -> None:
    staged = [g for s in STAGES for g in s["groups"]]
    unknown, missing = sorted(set(names) - set(staged)), sorted(set(staged) - set(names))
    if unknown or missing or len(staged) != len(set(staged)):
        raise ValueError(f"STAGES must list every group once: not in a stage {unknown}, not built {missing}")


# The heavy steps after the parts (exports, sections, simulation data), each cached under a key
# from the parts it uses (their group keys), its settings, and the source of the code it runs.
def _code(*funcs) -> str:
    return cache.digest(*[inspect.getsource(f) for f in funcs])


TESSELLATION = {"full": {"linear_deflection": 0.02, "angular_deflection": 0.2},
                "light": {"linear_deflection": 0.1, "angular_deflection": 0.6}}


def tessellation(stage: dict, variant: str) -> dict:
    """How finely a stage is meshed: the full model's setting suits the DCCD's small parts; a stage of large
    toothed parts gives its own (`tessellation`), or its file would be tens of megabytes."""
    return stage.get("tessellation", TESSELLATION["full"]) if variant == "full" else TESSELLATION[variant]

MODEL_ID = "dccd_2004_2005"


def export_key(stage: dict, variant: str, fp: dict) -> str:
    return cache.digest("export", [model.key(g, variant, fp) for g in stage["groups"]], tessellation(stage, variant),
                        _code(export, merge_primitives, glb_to_gltf_json, add_extras, stage_compound), stage["id"])


def export_job(stage_id: str, variant: str, fp: dict) -> Path:
    """In a worker: one stage's model files (.glb and .gltf.json) in the cache, built if missing."""
    stage = next(s for s in STAGES if s["id"] == stage_id)
    target = cache.path("models", f"{MODEL_ID}.{variant}.{stage_id}", export_key(stage, variant, fp), ".glb")
    if not target.with_suffix(".gltf.json").exists():
        groups = model.load(stage["groups"], variant, log=lambda *_: None)
        tmp = target.with_name(target.stem + f".{os.getpid()}.tmp.glb")
        export(stage_compound(groups, stage, f"{MODEL_ID}_{stage_id}"), tmp, **tessellation(stage, variant))
        os.replace(tmp, target)
        os.replace(tmp.with_suffix(".gltf.json"), target.with_suffix(".gltf.json"))   # last: marks the step done
    return target


def section_groups() -> list[str]:
    """The groups the 2D sections cut: every stage's, less those marked sections: False."""
    off = {g for st in STAGES if st.get("sections") is False for g in st["groups"]}
    return [g for g in model.names() if g not in off]


def sections_key(fp: dict) -> str:
    return cache.digest("sections", [model.key(g, "full", fp) for g in section_groups()],
                        cache.files_digest([HERE / "dccd" / "dccd_0405" / "sections.py"]))


def sections_job(fp: dict):
    """In a worker: the 2D sections of every part (the 2D page's data), cached."""
    def make():
        groups = model.load(section_groups(), variant="full", log=lambda *_: None)
        return sections(load_0405(), [p for ps in groups.values() for p in ps])
    return cache.json_result("sections", sections_key(fp), make)


def main(jobs: int = 4):
    t0 = time.time()
    log = lambda msg: print(f"[{time.time() - t0:6.1f}s] {msg}", flush=True)
    (OUT / "data").mkdir(parents=True, exist_ok=True)
    spec = load_0405()
    pl = planetary(spec)
    s = mm_per_px(spec)
    names = model.names()
    check_stages(names)
    fp = model.fingerprints()               # per group: the code and specs its parts come from

    # 1. Parts: every group the cache lacks, in parallel (the light model rebuilds only its pilot plates).
    model.ensure(names, "full", jobs, log)
    model.ensure(names, "light", jobs, log)
    log("parts ready")

    # 2. Model files per stage (full and light) and the 2D sections, in parallel, each cached.
    todo = [(sid, v) for v in ("full", "light") for sid in (st["id"] for st in STAGES)]
    with ProcessPoolExecutor(max_workers=max(1, min(jobs, len(todo) + 1))) as ex:
        futs = {ex.submit(export_job, sid, v, fp): f"model {v}/{sid}" for sid, v in todo}
        futs[ex.submit(sections_job, fp)] = "2D sections"
        results = {}
        for f in as_completed(futs):
            results[futs[f]] = f.result()
            log(f"{futs[f]} ready")
    shutil.rmtree(OUT / "models", ignore_errors=True)       # generated: no stale model files left behind
    stages = []
    for v, folder in (("full", MODEL_ID), ("light", MODEL_ID + "_light")):
        for st in STAGES:
            src = results[f"model {v}/{st['id']}"]
            dst = OUT / "models" / folder / f"{st['id']}.glb"
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dst)
            shutil.copyfile(src.with_suffix(".gltf.json"), dst.with_suffix(".gltf.json"))
            if v == "full":
                js = dst.with_suffix(".gltf.json")
                stages.append({"id": st["id"], "name": st["name"], "load": st["load"], "groups": st["groups"],
                               "file": js.relative_to(OUT).as_posix(), "bytes": js.stat().st_size})
    (OUT / "data" / "sections.json").write_text(json.dumps(results["2D sections"], separators=(",", ":")), encoding="utf-8", newline="\n")

    # 3. Part data, simulation files and model.json (quick; from the cached parts).
    groups_parts = model.load(variant="full", log=log)
    parts, groups = [], []
    axle = {}                               # part -> [differential, its shift along the axle fully exploded, mm]
    for d in axle_explode.ORDER:           # the differential's stage, and its drive shafts (the outermost steps)
        on = [p for g in next(st["groups"] for st in STAGES if st["id"] == d) + axle_explode.SHAFTS[d] for p in groups_parts[g]]
        axle.update({lab: [d, x] + (["z"] if axle_explode.AXIS[d] == "Z" else []) for lab, x in axle_explode.offsets(d, on).items()})
    driven = {p.label: p for p in groups_parts["transfer_driven"]}
    for name, members in groups_parts.items():
        grp = {"id": name, "name": GROUP_NAMES.get(name, name),
               "explode": EXPLODE.get(name, DRIVETRAIN_EXPLODE.get(name, 5.5)),
               "stage": next((st["id"] for st in STAGES if name in st["groups"]), None)}
        groups.append(grp)
        for p in members:
            level, note = evidence(p.label)
            rec = {"id": p.label, "group": name, "volume_mm3": round(p.volume, 1),
                   "mass_g": round(p.volume / 1000 * STEEL, 1), "evidence": level, "note": note, **dims(p)}
            rec.update(part_motion(p.label, p))
            if p.label in axle:
                rec["axle"] = axle[p.label]
            oem = part_numbers(p.label)
            if oem:
                rec["oem"] = oem
            ch = chain_of(p.label, name)
            if ch:
                rec["chain"] = ch
            # the simulation body it turns with: the DCCD's from its spec, the others' from their components (below)
            rec["body"] = body_of(p.label, spec) if name in DCCD_GROUPS else None
            parts.append(rec)
    solids = [p for ps in groups_parts.values() for p in ps]
    sim = component(spec, [p for n in DCCD_GROUPS for p in groups_parts[n]])
    write_component(sim)
    transfer.write_component(list(driven.values()), next(p for p in solids if p.label == "transfer_drive_gear"))
    propshaft.write_component(groups_parts["propshaft"])
    rear_diff.write_component(groups_parts["rear_diff"])
    front_diff.write_component(groups_parts["front_diff"])
    gearbox.write_component(groups_parts["gearbox"])
    drive_shafts.write_components(groups_parts["front_drive_shafts"] + groups_parts["rear_drive_shafts"])
    wheels.write_components(groups_parts["front_wheels"] + groups_parts["rear_wheels"])
    clutch.write_component(groups_parts["clutch"])
    log("simulation components written")
    system_file = write_system()        # the drivetrain around it: sim/systems/ (stubs until built)
    system = json.loads(system_file.read_text(encoding="utf-8"))
    # The viewer runs the whole system (engine.js mergeSystem); it ships the component files with it.
    sim_components = {c["id"]: json.loads((HERE / "sim" / c["file"]).read_text(encoding="utf-8")) for c in system["components"]}
    sim_controllers = {c["id"]: json.loads((HERE / "sim" / c["file"]).read_text(encoding="utf-8")) for c in system.get("controllers", [])}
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
             "groups": groups, "parts": parts, "chain": chain_info, "axles": axle_explode.NAMES, "shifts": shifter.shifts(), "sim": system, "sim_components": sim_components, "sim_controllers": sim_controllers,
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
                      "Extension case: joint face 232 x 238 mm from a square-on video frame and the cross section; the manual's MT-00973 reads ~175 mm across",
                      "Rear differential: hypoid offset, LSD cam angle, plate counts and initial torque; the housing's scale (from photos, about 15%)",
                      "Transmission housings: heights and lengths from the 6MT's cross section; widths estimated (one measured width, or a photo from above, would set them)"]},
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
    ap = argparse.ArgumentParser(description="Build the viewer's models and data (cached in out/cache/).")
    ap.add_argument("-j", "--jobs", type=int, default=4,
                    help="parallel processes for the heavy steps (default 4; up to the CPU count)")
    main(jobs=ap.parse_args().jobs)
