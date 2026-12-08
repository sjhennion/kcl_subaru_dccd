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
    for c in system(load(), DCCD)["connections"]:
        assert c["ratio"] == 1
    stub = json.loads((ROOT / "sim" / "components" / "stub_shaft.json").read_text())
    assert [b["inertia"] for b in stub["bodies"]] == [0]
