"""The drivetrain around the DCCD (specs/drivetrain_2004_2005.yaml): stages out to the tyres."""
import json

from drivetrain.system import ROOT, load, system

DCCD = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))


def test_system_file_matches_the_spec():
    built = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    assert built == system(load(), DCCD), "run python -m drivetrain.system"


def test_controller_file_matches_the_spec_and_both_schemas():
    import pytest
    from drivetrain import ecu
    jsonschema = pytest.importorskip("jsonschema")
    sysdoc = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    entry = next(c for c in sysdoc["controllers"] if c["id"] == "dccd_ecu")
    doc = json.loads((ROOT / "sim" / entry["file"]).read_text(encoding="utf-8"))
    assert doc == ecu.controller(load()), "run python -m drivetrain.system (it writes the controller too)"
    schema = lambda name: json.loads((ROOT / "sim" / "schema" / name).read_text(encoding="utf-8"))
    jsonschema.validate(doc, schema("drivetrain-controller.schema.json"))
    jsonschema.validate(sysdoc, schema("drivetrain-system.schema.json"))
    assert entry["drives"] == doc["drives"]["port"] and any(p["id"] == entry["drives"] for p in sysdoc["ports"])


def test_controller_levels_documented_lock_ratios_and_full_lock_duty():
    # The lock ratios are documented (6MT-8, 6MT-9); the duties are the 2008MY table (an estimate),
    # whose full lock must stay the coil's full_lock_duty in the DCCD spec.
    import yaml
    from drivetrain import ecu
    levels = ecu.controller(load())["manual"]["levels"]
    assert [lv["lock_pct"] for lv in levels] == [0, 15, 35, 65, 85, 100]
    dccd = yaml.safe_load((ROOT / "specs" / "dccd_2004_2005.yaml").read_text(encoding="utf-8"))
    assert levels[-1]["duty"] == dccd["simulation"]["coil"]["full_lock_duty"]
    assert levels[0]["duty"] == 0


def test_every_stage_connects_to_one_that_exists():
    spec = load()
    stages = spec["stages"]
    for sid, st in stages.items():
        if "connects" in st:
            assert st["connects"]["to"].split(".")[0] in stages, sid


def test_stages_reach_the_tyres_on_both_axles():
    spec, sysdoc = load(), system(load(), DCCD)
    ports = {p["id"]: p["from"] for p in sysdoc["ports"]}
    assert ports["front"].startswith("front_wheels.") and ports["rear"].startswith("rear_wheels.")
    # walk back from each wheel stage to the DCCD
    for end in ("front_wheels", "rear_wheels"):
        s, seen = end, []
        while s != "dccd":
            seen.append(s)
            s = spec["stages"][s]["connects"]["to"].split(".")[0]
            assert s not in seen
    assert spec["stages"]["dccd"]["status"] == "modelled"


def test_stubs_carry_no_numbers_from_recall():
    # A stub is 1:1 and massless: nothing recalled (unverified) may reach the model.
    sysdoc = system(load(), DCCD)
    stubs = {c["id"] for c in sysdoc["components"] if c["status"] == "stub"}
    for c in sysdoc["connections"]:
        if c["a"].split(".")[0] in stubs:
            assert c["type"] == "ratio" and c["ratio"] == 1
        else:                                       # a built stage: the transfer gears, splined to the carrier
            assert c["type"] == "ratio" and c["ratio"] == 1 and c["a"] == "transfer_gears.drive_gear" and c["b"] == "carrier"
    stub = json.loads((ROOT / "sim" / "components" / "stub_shaft.json").read_text(encoding="utf-8"))
    assert [b["inertia"] for b in stub["bodies"]] == [0]


# ---- transfer driven gear (specs/transfer_gears_2004_2005.yaml) -----------------------------
import pytest  # noqa: E402

from drivetrain import transfer  # noqa: E402
from dccd.dccd_0405.layout import load as load_dccd  # noqa: E402


@pytest.fixture(scope="module")
def built():
    from conftest import dccd_build, drivetrain_group     # the same build as test_dccd_0405 (cached)
    _, groups, outputs = dccd_build()
    dccd = [p for g in groups.values() for p in g] + [p for v in outputs.values() for p in v]
    return {"dccd": dccd, "driven": drivetrain_group("transfer_driven")}


def test_transfer_specs_agree_and_mesh_at_their_pitch_circles():
    spec, dccd = transfer.load(), load_dccd()
    g = transfer.geometry(spec, dccd)              # raises if the two specs disagree
    z = spec["pair"]["teeth"]
    assert g["teeth_drive"] == g["teeth_driven"] == z and spec["pair"]["ratio"] == 1.0
    assert abs(g["centre_distance"] - g["mt"] * z) < 1e-9           # 1:1: centre distance = pitch diameter
    x, y = g["axis"]
    assert abs(x) < 1e-6 and y > 0                                    # straight above the DCCD axis


def test_driven_gear_meshes_the_drive_gear_without_overlap(built):
    drive = next(p for p in built["dccd"] if p.label == "transfer_drive_gear")
    driven = next(p for p in built["driven"] if p.label == "transfer_driven_gear")
    common = drive & driven
    vol = sum(s.volume for s in common.solids()) if common else 0.0
    assert vol < 1.0, f"gear teeth overlap by {vol:.2f} mm^3"
    # and they do mesh: the tip circles overlap by about two addenda
    g = transfer.geometry(transfer.load(), load_dccd())
    tip = g["mt"] * (g["teeth_driven"] / 2 + 1)
    assert 2 * tip - g["centre_distance"] > 1.5 * g["mt"]


def test_driven_parts_clear_the_dccd(built):
    for d in built["driven"]:
        bd = d.bounding_box()
        for p in built["dccd"]:
            if p.label == "transfer_drive_gear" and d.label == "transfer_driven_gear":
                continue
            bp = p.bounding_box()
            if (bd.max.X < bp.min.X or bp.max.X < bd.min.X or bd.max.Y < bp.min.Y or bp.max.Y < bd.min.Y
                    or bd.max.Z < bp.min.Z or bp.max.Z < bd.min.Z):
                continue
            common = d & p
            vol = sum(s.volume for s in common.solids()) if common else 0.0
            assert vol < 0.5, f"{d.label} overlaps {p.label} by {vol:.2f} mm^3"


def test_transfer_component_matches_the_parts(built):
    doc = json.loads(transfer.COMPONENT.read_text(encoding="utf-8"))
    drive = next(p for p in built["dccd"] if p.label == "transfer_drive_gear")
    want = json.loads(json.dumps(transfer.component(transfer.load(), DCCD, built["driven"], drive)))
    from conftest import assert_same
    assert_same(want, doc)  # if this fails: run python -m drivetrain.transfer (or build_viewer.py)
    b = {x["id"]: x for x in doc["bodies"]}
    assert b["driven_gear"]["orbits"]["carrier"] == "ground" and 0.5 < b["driven_gear"]["mass"] < 3
    z = transfer.load()["pair"]["teeth"]
    assert doc["relations"] == [{"type": "gear_mesh", "a": "drive_gear", "b": "driven_gear", "teeth_a": z, "teeth_b": z}]


# ---- extension case (specs/extension_case_2004_2005.yaml) -----------------------------------
from drivetrain import extension_case  # noqa: E402


def _overlap(a, b) -> float:
    ba, bb = a.bounding_box(), b.bounding_box()
    if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
            or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
        return 0.0
    common = a & b
    return sum(s.volume for s in common.solids()) if common else 0.0


@pytest.fixture(scope="module")
def case_parts():
    return extension_case.parts()


def test_extension_case_parts_clear_everything(built, case_parts):
    others = built["dccd"] + built["driven"]
    for c in case_parts:
        for p in others:
            v = _overlap(c, p)
            assert v < 0.5, f"{c.label} overlaps {p.label} by {v:.2f} mm^3"
    for i, a in enumerate(case_parts):
        for b in case_parts[i + 1:]:
            v = _overlap(a, b)
            assert v < 0.5, f"{a.label} overlaps {b.label} by {v:.2f} mm^3"


def test_extension_case_holds_its_bearings():
    spec, ts = extension_case.load(), transfer.load()
    g = transfer.geometry(ts, load_dccd())
    # the documented sizes are the ones built
    assert (spec["drive_gear_bearing"]["bore"], spec["drive_gear_bearing"]["od"]) == (45, 85)
    assert load_dccd()["rings"]["transfer_drive_gear"]["hub"]["od_mm"] == spec["drive_gear_bearing"]["bore"]
    assert (ts["bearings"]["front"]["bore"], ts["bearings"]["front"]["cup_od"]) == (22, 50)
    assert (ts["bearings"]["rear"]["bore"], ts["bearings"]["rear"]["cup_od"]) == (30, 62)
    assert ts["driven_gear"]["front_stub"]["od"] == ts["bearings"]["front"]["bore"]
    # the driven shaft's front bearing sits just ahead of the joint, in the transmission case
    zf = g["z0"] - ts["driven_gear"]["front_stub"]["length"]
    assert zf + ts["bearings"]["front"]["cone_width"] <= spec["joint_z_mm"] + 1.0
    # ten flange bolts, as the liquid-gasket drawing has
    assert spec["case"]["flange"]["bolts"] == 10


# ---- OEM part numbers (specs/part_numbers.yaml) -----------------------------------------------
def test_part_numbers_name_real_parts_and_cite_sources(built, case_parts):
    import yaml
    from drivetrain.system import ROOT as R
    reg = yaml.safe_load((R / "specs" / "part_numbers.yaml").read_text(encoding="utf-8"))["parts"]
    refs = yaml.safe_load((R / "specs" / "references.yaml").read_text(encoding="utf-8"))["sources"]
    labels = {p.label for p in built["dccd"] + built["driven"] + case_parts}
    for key, entries in reg.items():
        hits = [l for l in labels if l == key or (key.endswith("_") and l.startswith(key))]
        assert hits, f"{key} names no part"
        for e in entries:
            nums = e["number"] if isinstance(e["number"], list) else [e["number"]]
            assert all(str(n).strip() for n in nums), key
            src = str(e["source"]).split()[0]
            assert src.startswith("http") or src in refs, f"{key}: source {src} is not in references.yaml"


def test_every_viewer_group_is_in_one_stage():
    # build_viewer.py exports one model file per drivetrain stage (STAGES); a group in no stage
    # would drop out of the 3D model, and one in two stages would be drawn twice.
    from build_viewer import STAGES
    from conftest import dccd_build
    _, groups, outputs = dccd_build()
    built = [*groups, *outputs, "transfer_driven", "extension"]   # drivetrain.model adds the last two
    staged = [g for s in STAGES for g in s["groups"]]
    assert len(staged) == len(set(staged)), "a group is in two stages"
    assert set(staged) == set(built)
    assert len({s["id"] for s in STAGES}) == len(STAGES)
