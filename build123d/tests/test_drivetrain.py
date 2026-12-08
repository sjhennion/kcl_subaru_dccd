"""The drivetrain around the DCCD (specs/drivetrain_2004_2005.yaml): stages out to the tyres."""
import json

from drivetrain.system import ROOT, load, system

DCCD = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text())


def test_system_file_matches_the_spec():
    built = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text())
    assert built == system(load(), DCCD), "run python -m drivetrain.system"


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
        else:                                       # a built stage: the transfer gears, from their spec
            assert c["type"] == "gear_mesh" and c["a"] == "carrier" and c["b"] == "transfer_driven_gear.shaft"
    stub = json.loads((ROOT / "sim" / "components" / "stub_shaft.json").read_text())
    assert [b["inertia"] for b in stub["bodies"]] == [0]


# ---- transfer driven gear (specs/transfer_gears_2004_2005.yaml) -----------------------------
import pytest  # noqa: E402

from drivetrain import transfer  # noqa: E402
from dccd.dccd_0405.layout import load as load_dccd  # noqa: E402


@pytest.fixture(scope="module")
def built():
    from dccd.dccd_0405.assembly import dccd_0405
    asm = dccd_0405(load_dccd())
    return {"dccd": [p for g in asm.children for p in g.children], "driven": transfer.parts()}


def test_transfer_specs_agree_and_mesh_at_their_pitch_circles():
    spec, dccd = transfer.load(), load_dccd()
    g = transfer.geometry(spec, dccd)              # raises if the two specs disagree
    assert g["teeth_drive"] == g["teeth_driven"] == 22 and spec["pair"]["ratio"] == 1.0
    assert abs(g["centre_distance"] - g["mt"] * 22) < 1e-9          # 1:1: centre distance = pitch diameter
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
    tip = g["mt"] * (22 / 2 + 1)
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
    doc = json.loads(transfer.COMPONENT.read_text())
    want = transfer.component(transfer.load(), DCCD, built["driven"])
    assert doc == want, "run python -m drivetrain.transfer (or build_viewer.py)"
    shaft = doc["bodies"][0]
    assert shaft["orbits"]["carrier"] == "ground" and 0.5 < shaft["mass"] < 3
