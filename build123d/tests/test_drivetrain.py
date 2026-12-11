"""The drivetrain around the DCCD (specs/drivetrain_2004_2005.yaml): stages out to the tyres."""
import json
import math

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
    # both differentials are built: each axle splits into a wheel each side
    assert ports["front_left"].startswith("front_wheel_left.") and ports["front_right"].startswith("front_wheel_right.")
    assert ports["rear_left"].startswith("rear_wheel_left.") and ports["rear_right"].startswith("rear_wheel_right.")
    # walk back from each wheel stage to the DCCD
    for end in ("front_wheel_left", "front_wheel_right", "rear_wheel_left", "rear_wheel_right"):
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
        else:                                       # a built stage, splined or bolted 1:1 to the stage before it
            assert c["type"] == "ratio" and c["ratio"] == 1
            assert (c["a"], c["b"]) in {("transmission.driven", "ring"), ("clutch.disc", "transmission.main"),
                                        ("transfer_gears.drive_gear", "carrier"),
                                        ("propshaft.shaft", "transfer_gears.driven_gear"),
                                        ("rear_diff.pinion", "propshaft.shaft"),
                                        ("front_diff.pinion", "sun")} | {
                (f"{ax}_axle_{sd}.doj", f"{ax}_diff.{sd}") for ax in ("front", "rear") for sd in ("left", "right")} | {
                (f"{ax}_wheel_{sd}.hub", f"{ax}_axle_{sd}.bj") for ax in ("front", "rear") for sd in ("left", "right")}, c
    stub = json.loads((ROOT / "sim" / "components" / "stub_shaft.json").read_text(encoding="utf-8"))
    assert [b["inertia"] for b in stub["bodies"]] == [0]


# ---- transfer driven gear (specs/transfer_gears_2004_2005.yaml) -----------------------------
import pytest  # noqa: E402

from conftest import remembers  # noqa: E402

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
    from drivetrain.model import STAGE_MODULES
    built = [*groups, *outputs, *STAGE_MODULES]   # drivetrain.model adds the stages' groups
    staged = [g for s in STAGES for g in s["groups"]]
    assert len(staged) == len(set(staged)), "a group is in two stages"
    assert set(staged) == set(built)
    assert len({s["id"] for s in STAGES}) == len(STAGES)


# --- Propeller shaft (specs/propshaft_2004_2005.yaml) ------------------------------------------
from drivetrain import propshaft  # noqa: E402


def test_propshaft_joint_to_joint_lengths_are_the_documented_ones():
    spec = propshaft.load()
    j1, j2, j3 = propshaft.layout(spec)["joints"]
    assert (spec["front_joint_to_joint_mm"], spec["rear_joint_to_joint_mm"]) == (574, 706)   # DS-2, STi MT
    assert abs((j2 - j1) - 574) < 1e-9 and abs((j3 - j2) - 706) < 1e-9
    assert spec["construction"] == {"pieces": 2, "joints": 3, "joint_type": "cross", "intermediate_joint": "flange coupling",
                                     "center_bearing": True, "status": "documented"}


def test_propshaft_sleeve_yoke_covers_the_output_spline_and_sits_in_the_seal():
    from conftest import drivetrain_group
    spec, ps = propshaft.load(), {p.label: p for p in drivetrain_group("propshaft")}
    s0, s1 = propshaft.layout(spec)["spline"]
    bb = ps["propshaft_sleeve_yoke"].bounding_box()
    assert bb.min.Z <= s0 + spec["sleeve_yoke"]["start_gap_mm"] + 1e-6 and bb.max.Z > s1, "engages the whole spline"
    neck = extension_case.load()["case"]["neck"]
    seal = extension_case.load()["propshaft_oil_seal"]
    assert spec["sleeve_yoke"]["journal_od_mm"] < seal["id_mm"] <= neck["bore_mm"]


def test_propshaft_parts_are_valid_and_clear_of_each_other_and_the_case():
    from itertools import combinations
    from conftest import drivetrain_group
    ps = drivetrain_group("propshaft")
    keys = list(propshaft.COLOURS)                       # a key ending in "_" stands for numbered parts
    labels = [p.label for p in ps]
    assert all(any(lab == k or (k.endswith("_") and lab.startswith(k)) for k in keys) for lab in labels)
    assert all(any(lab == k or (k.endswith("_") and lab.startswith(k)) for lab in labels) for k in keys)
    assert all(p.is_valid and len(p.solids()) == 1 for p in ps)
    near = drivetrain_group("extension") + drivetrain_group("transfer_driven")
    for a, b in list(combinations(ps, 2)) + [(a, b) for a in ps for b in near]:
        ba, bb = a.bounding_box(), b.bounding_box()
        if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
                or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
            continue
        common = a & b
        vol = sum(s.volume for s in common.solids()) if common else 0.0
        assert vol < 0.5, f"{a.label} overlaps {b.label} by {vol:.2f} mm^3"


def test_propshaft_component_matches_the_parts():
    from conftest import assert_same, drivetrain_group
    doc = json.loads(propshaft.COMPONENT.read_text(encoding="utf-8"))
    want = json.loads(json.dumps(propshaft.component(propshaft.load(), DCCD, drivetrain_group("propshaft"))))
    assert_same(want, doc)   # if this fails: run build_viewer.py
    shaft = next(b for b in doc["bodies"] if b["id"] == "shaft")
    assert 5 < shaft["mass"] < 15 and shaft["orbits"]["carrier"] == "ground"
    driven = next(b for b in json.loads(transfer.COMPONENT.read_text(encoding="utf-8"))["bodies"] if b["id"] == "driven_gear")
    assert shaft["orbits"]["pivot"] == driven["orbits"]["pivot"], "the shaft turns on the driven gear's axis"



def test_system_coordinates_add_each_built_stage_s_own_freedoms():
    # The DCCD's three, the gearbox's main shaft (its driven shaft is splined to the case), the clutch's flywheel (its
    # disc is splined to the main shaft), then each differential's two: the front's followers and the rear's cross (each
    # cam lets it lag its case) and one output (the other follows from the differential); the stages
    # joined 1:1 add none.
    sysdoc = system(load(), DCCD)
    assert sysdoc["coordinates"] == ["sun", "carrier", "pilot_hub", "transmission.main", "clutch.flywheel", "front_diff.followers", "front_diff.left",
                                     "rear_diff.cross", "rear_diff.left"]


# --- Rear differential (specs/rear_diff_2004_2005.yaml) -----------------------------------------
from drivetrain import rear_diff  # noqa: E402


def test_rear_diff_documented_facts_are_the_ones_built():
    spec = rear_diff.load()
    h = spec["hypoid"]
    assert (h["crown_teeth"], h["pinion_teeth"], h["crown_nominal_d_mm"]) == (39, 10, 180)     # DI-2, DI-3
    assert spec["type"]["lsd"] == "mechanical" and spec["type"]["identification"] == "HK"
    assert spec["side_bearings"]["width_mm"] == 20.0                                         # DI-3
    p = spec["pinion"]
    assert 52.2 <= p["preload_spacer_mm"] <= 53.2 and 2.31 <= p["preload_washer_mm"] <= 2.59   # DI-4, DI-5
    assert 3.09 <= p["height_shim_mm"] <= 3.66 and p["nut"]["torque_nm"] == 181
    for x0, x1 in spec["side_bearings"]["x_mm"]:
        assert abs((x1 - x0) - spec["side_bearings"]["width_mm"]) < 1e-9


def test_rear_diff_flange_meets_the_propshaft_and_the_axle_sits_above_and_behind():
    spec, ps = rear_diff.load(), propshaft.load()
    L, P = rear_diff.layout(spec), propshaft.layout(ps)
    zf = P["joints"][2] + ps["rear_flange_yoke"]["behind_rear_joint_mm"]
    assert abs(L["z"]["flange"] - zf) < 1e-9 and L["pinion_axis"] == P["axis"]
    ya, za = L["axle"]
    assert abs(ya - P["axis"][1] - spec["hypoid"]["pinion_offset_mm"]) < 1e-9 and za > zf
    assert spec["pinion"]["flange"]["od_mm"] == ps["rear_flange_yoke"]["od_mm"]


@remembers("rear_diff")
def test_rear_diff_parts_are_valid_single_solids_and_clear_of_each_other():
    from itertools import combinations
    from conftest import drivetrain_group
    rd = drivetrain_group("rear_diff")
    labels = [p.label for p in rd]
    assert len(labels) == len(set(labels)) and all(p.is_valid and len(p.solids()) == 1 for p in rd)
    near = drivetrain_group("propshaft")
    for a, b in list(combinations(rd, 2)) + [(a, b) for a in rd for b in near]:
        vol = _overlap(a, b)
        assert vol < 0.5, f"{a.label} overlaps {b.label} by {vol:.2f} mm^3"
    by = {p.label: p for p in rd}
    # the crown gear on the car's left of the pinion, 180 mm across, its axis along X
    crown = by["rear_diff_crown_gear"].bounding_box()
    assert crown.max.X < 0 and abs(crown.size.Y - 180) < 0.5 and abs(crown.size.Z - 180) < 0.5 and crown.size.X < 40


def test_rear_diff_hypoid_gears_mesh_as_they_turn():
    """The pinion is generated from the crown gear (drivetrain/hypoid.py): turned together at 39:10 about
    their own axes, at several angles over a tooth or two, they stay clear (the backlash) yet in contact
    (the teeth within a fraction of a millimetre)."""
    from build123d import Axis, Box, Pos
    from conftest import drivetrain_group
    spec = rear_diff.load()
    L = rear_diff.layout(spec)
    by = {p.label: p for p in drivetrain_group("rear_diff")}
    pin = by["rear_diff_drive_pinion"]
    (xp, yp), (ya, za) = L["pinion_axis"], L["axle"]
    head = pin.bounding_box()
    zone = Pos(xp, yp, (L["z"]["head"] + za) / 2) * Box(90, 90, za - L["z"]["head"] + 10)   # round the head
    crown = by["rear_diff_crown_gear"] & zone
    ratio = spec["hypoid"]["crown_teeth"] / spec["hypoid"]["pinion_teeth"]
    for phi in (0.29, 3.3, 5.1):
        g = crown.rotate(Axis((0, ya, za), (1, 0, 0)), phi)
        q = pin.rotate(Axis((xp, yp, 0), (0, 0, 1)), -ratio * phi)
        assert (g & q).volume < 1.0, f"the gears interfere at {phi} deg"
        assert g.distance_to(q) < 0.6, f"the gears are not in mesh at {phi} deg"


@remembers("rear_diff")
def test_rear_diff_bevel_gears_mesh_as_the_sides_turn_apart():
    """The four differential pinions on the cross (DI-11) and the two side gears are straight bevel
    gears of exact form (drivetrain/bevel.py): with the case held, one side gear turned forward and the
    other back, each pinion turns on its arm at 14:10 and its teeth stay clear of both side gears by
    the backlash, in contact (a fraction of a millimetre) at every angle."""
    from build123d import Axis, Vector
    from conftest import drivetrain_group
    spec = rear_diff.load()
    L = rear_diff.layout(spec)
    by = {p.label: p for p in drivetrain_group("rear_diff")}
    mates = [by[f"rear_diff_pinion_mate_{i}"] for i in range(1, spec["lsd"]["pinion_mates"] + 1)]
    assert len(mates) == 4
    ya, za = L["axle"]
    c = Vector(L["case_x"], ya, za)
    axle = Axis(c, (1, 0, 0))
    ratio = spec["lsd"]["side_gear"]["teeth"] / spec["lsd"]["pinion_mate"]["teeth"]
    for a in (0.0, 7.7):
        right = by["rear_diff_side_gear_right"].rotate(axle, a)
        left = by["rear_diff_side_gear_left"].rotate(axle, -a)
        for p in (mates[0], mates[2]):                           # one on an upright arm, one on a level arm
            q = p.rotate(Axis(c, (p.center() - c).normalized()), -ratio * a)
            for g in (right, left):
                assert (g & q).volume < 0.01, f"a pinion and a side gear interfere at {a} deg"
                assert g.distance_to(q) < 0.2, f"a pinion is out of mesh at {a} deg"


def test_rear_diff_lsd_is_built_as_the_manual_draws_it():
    """DI-10 to DI-12: the case in two halves; pressure rings, friction plates and spring plates with
    four lugs in the case; the cross's arm ends in the rings' V-notches (the cam, close but clear);
    the pack in DI-11's order, so four faces slip a side (plate against disk) and the simulation
    counts those; the cam faces at the simulation's angle."""
    from build123d import Pos, Rot
    from conftest import drivetrain_group
    from dccd.dccd_0405.details import annulus
    spec = rear_diff.load()
    lsd = spec["lsd"]
    L = rear_diff.layout(spec)
    ya, za = L["axle"]
    by = {p.label: p for p in drivetrain_group("rear_diff")}
    assert {"rear_diff_case_rh", "rear_diff_case_lh"} <= set(by) and "rear_diff_case" not in by
    assert lsd["pack"] == ["friction_plate", "friction_disk", "friction_plate", "friction_disk", "spring_disk", "spring_plate"]
    assert rear_diff.slipping_faces(lsd) == 4 and lsd["lugs"]["count"] == 4
    doc = json.loads(rear_diff.COMPONENT.read_text(encoding="utf-8"))
    clutch = next(e for e in doc["elements"] if e["id"] == "lsd_left")
    assert clutch["faces"] == 4
    cam = next(e for e in doc["elements"] if e["id"] == "cam")
    assert cam["ramp_angle"] == pytest.approx(math.radians(spec["simulation"]["cam_angle_deg"]))
    cross = by["rear_diff_pinion_shaft"]
    for side in ("left", "right"):
        ring = by[f"rear_diff_pressure_ring_{side}"]
        assert (cross & ring).volume < 0.01
        assert cross.distance_to(ring) < 0.3                       # the arm ends sit in the notches
        # the four lugs reach past the drum's bore into the case's grooves, clear of the case
        ri = spec["case"]["drum_id_mm"] / 2
        shell = Pos(L["case_x"], ya, za) * Rot(0, 90, 0) * annulus(-20, 20, ri + 0.5, ri + 1.5)
        assert (ring & shell).volume > 4 * 0.9 * lsd["lugs"]["width_mm"] * lsd["pressure_ring"]["thickness_mm"]
        assert (ring & by["rear_diff_case_rh"]).volume < 0.01


def test_rear_diff_bearings_are_drawn_as_their_parts():
    """Every bearing is a ring, a ring and its rollers in a cage (drivetrain/bearings.py): the pilot a
    cylindrical roller bearing (DI-00330), the rest taper; the pinion's two taper bearings back to back
    (the cones' backs, the rollers' large ends, toward the flange and toward the head), the side
    bearings' cones against the case. The rollers run just clear of both races; the inner rings turn
    with their shaft in the simulation, the outer rings and rollers are held."""
    from conftest import drivetrain_group
    spec = rear_diff.load()
    by = {p.label: p for p in drivetrain_group("rear_diff")}
    sets = {"pilot_bearing": ("outer", "inner"), "front_bearing": ("cup", "cone"), "rear_bearing": ("cup", "cone"),
            "side_bearing_left": ("cup", "cone"), "side_bearing_right": ("cup", "cone")}
    for b, (outer, inner) in sets.items():
        o, i, r = (by[f"rear_diff_{b}_{k}"] for k in (outer, inner, "rollers"))
        for ring in (o, i):
            assert (ring & r).volume < 0.01, b
            assert ring.distance_to(r) < 0.1, b
    # back to back: each taper cone's back rib (its widest part) faces away from the other bearing
    z = lambda lab: by[lab].bounding_box()
    front, rear = z("rear_diff_front_bearing_cone"), z("rear_diff_rear_bearing_cone")
    assert front.min.Z < z("rear_diff_front_bearing_cup").min.Z and rear.max.Z > z("rear_diff_rear_bearing_cup").max.Z
    left, right = z("rear_diff_side_bearing_left_cone"), z("rear_diff_side_bearing_right_cone")
    assert left.max.X > z("rear_diff_side_bearing_left_cup").max.X and right.min.X < z("rear_diff_side_bearing_right_cup").min.X
    groups = rear_diff.body_parts(spec)
    assert "rear_diff_rear_bearing_cone" in groups["pinion"] and "rear_diff_side_bearing_left_cone" in groups["case"]
    assert "rear_diff_rear_bearing_cup" in rear_diff.STATIC and "rear_diff_rear_bearing_rollers" in rear_diff.STATIC


def test_rear_diff_every_part_has_a_body_colour_and_evidence():
    from conftest import drivetrain_group
    spec = rear_diff.load()
    labels = {p.label for p in drivetrain_group("rear_diff")}
    owned = [lab for parts in rear_diff.body_parts(spec).values() for lab in parts] + list(rear_diff.STATIC)
    assert sorted(owned) == sorted(labels), "each part in exactly one body"
    for lab in labels:
        assert any(lab.startswith(k) for k in rear_diff.COLOURS) and any(lab.startswith(k) for k in rear_diff.EVIDENCE), lab


def test_rear_diff_component_matches_the_parts_and_the_schema():
    from conftest import assert_same, drivetrain_group
    jsonschema = pytest.importorskip("jsonschema")
    doc = json.loads(rear_diff.COMPONENT.read_text(encoding="utf-8"))
    want = json.loads(json.dumps(rear_diff.component(rear_diff.load(), DCCD, drivetrain_group("rear_diff"))))
    assert_same(want, doc)   # if this fails: run build_viewer.py
    schema = json.loads((ROOT / "sim" / "schema" / "drivetrain-component.schema.json").read_text(encoding="utf-8"))
    jsonschema.validate(doc, schema)
    b = {x["id"]: x for x in doc["bodies"]}
    assert doc["relations"][0] == {"type": "ratio", "a": "pinion", "b": "case", "ratio": -3.9}
    assert doc["relations"][1] == {"type": "rolling", "a": "cross", "races": ["left", "right"]}
    assert b["pinion"]["orbits"]["pivot"] == json.loads(propshaft.COMPONENT.read_text(encoding="utf-8"))["bodies"][0]["orbits"]["pivot"]
    for k in ("case", "cross", "left", "right"):
        assert b[k]["axis"] == [1, 0, 0] and b[k]["origin"] == b["case"]["origin"]
    assert 5 < b["case"]["mass"] < 15 and 1 < b["pinion"]["mass"] < 8      # the pinion: a long shaft and collar in the nose
    # the bias the estimates give: about 3 on drive, as the spec intends
    assert 2.5 < doc["provenance"]["torque_bias_ratio"] < 3.5


def test_rear_diff_axle_and_pinion_stations_follow_the_section_view():
    spec = rear_diff.load()
    z = rear_diff.layout(spec)["z"]
    assert abs(z["center"] - z["flange"] - spec["placement"]["axle_from_flange_mm"]) < 1e-9
    assert list(z) == sorted(z, key=z.get), "the stations run front to rear"
    # DI-00330 (1.255 mm/pt from the flange face at x 147.5 pt): the front roller bearing at 52 mm, the collar
    # about 133 mm long, the small taper bearing at 201, the large one ending at 306
    mm = lambda x_pt: (x_pt - 147.5) * 1.255
    assert abs(z["pilot"] - z["flange"] - mm(189)) < 3
    assert 110 < z["front"] - z["collar"] < 150
    assert abs(z["front"] - z["flange"] - mm(308)) < 8 and abs(z["shim"] - z["flange"] - mm(391)) < 5


# --- Rear differential housing (specs/rear_diff_2004_2005.yaml, housing) ---------------------------
from drivetrain import rear_diff_housing  # noqa: E402


@remembers("rear_diff", "rear_diff_housing")
def test_rear_diff_housing_parts_are_valid_and_clear_of_the_internals_and_each_other():
    from itertools import combinations
    from conftest import drivetrain_group
    hs = drivetrain_group("rear_diff_housing")
    labels = [p.label for p in hs]
    assert len(labels) == len(set(labels)) and all(p.is_valid and len(p.solids()) == 1 for p in hs)
    others = drivetrain_group("rear_diff") + drivetrain_group("propshaft")

    def near(a, b):
        A, B = a.bounding_box(), b.bounding_box()
        return all(tuple(A.min)[i] <= tuple(B.max)[i] + 0.1 and tuple(B.min)[i] <= tuple(A.max)[i] + 0.1 for i in range(3))
    for a, b in list(combinations(hs, 2)) + [(a, b) for a in hs for b in others]:
        if near(a, b):
            vol = _overlap(a, b)
            assert vol < 0.5, f"{a.label} overlaps {b.label} by {vol:.2f} mm^3"


def test_rear_diff_housing_holds_the_internals():
    from conftest import drivetrain_group
    by = {p.label: p for p in drivetrain_group("rear_diff_housing") + drivetrain_group("rear_diff")}
    box = lambda lab: by[lab].bounding_box()
    inside = lambda inner, outer: all(tuple(outer.min)[i] - 0.1 <= tuple(inner.min)[i] and tuple(inner.max)[i] <= tuple(outer.max)[i] + 0.1
                                      for i in range(3))
    carrier = box("rear_diff_carrier")
    for lab in ("rear_diff_pilot_bearing_outer", "rear_diff_front_bearing_cup", "rear_diff_rear_bearing_cup", "rear_diff_collar"):
        assert inside(box(lab), carrier), lab
    closed = carrier
    for lab in ("rear_diff_rear_cover", "rear_diff_side_retainer_left", "rear_diff_side_retainer_right"):
        closed = closed.add(box(lab))
    for lab in ("rear_diff_crown_gear", "rear_diff_case_rh", "rear_diff_case_lh"):   # the crown's rear edge in the cover, the case's journals in the retainers
        assert inside(box(lab), closed), lab
    for side in ("left", "right"):
        assert inside(box(f"rear_diff_side_bearing_{side}_cup"), box(f"rear_diff_side_retainer_{side}")), side
    # the cover closes the box behind the crown gear; the flange sits just ahead of the nose
    assert box("rear_diff_rear_cover").max.Z > box("rear_diff_crown_gear").max.Z + 10
    back = box("rear_diff_companion_flange").min.Z + rear_diff.load()["pinion"]["flange"]["thickness_mm"]   # its hub runs on, inside
    gap = carrier.min.Z - back
    assert 0 < gap < 20


def test_rear_diff_housing_fixings_and_labels():
    from conftest import drivetrain_group
    spec = rear_diff.load()
    labels = [p.label for p in drivetrain_group("rear_diff_housing")]
    assert sum(lab.startswith("rear_diff_cover_bolt_") for lab in labels) == len(spec["housing"]["rear_cover"]["bolts"]) == 8
    for side in ("left", "right"):
        assert sum(lab.startswith(f"rear_diff_retainer_bolt_{side}_") for lab in labels) == spec["housing"]["side_retainer"]["bolts"] == 5
    for lab in labels:
        assert any(lab.startswith(k) for k in rear_diff_housing.COLOURS), lab
        assert any(lab.startswith(k) for k in rear_diff_housing.EVIDENCE), lab
        # the viewer looks evidence up module by module: no internals' key may claim a housing part
        assert not any(lab.startswith(k) for k in rear_diff.EVIDENCE), lab


# --- Transmission case, step 1: the rear end (specs/transmission_case_2004_2005.yaml) --------------
from math import hypot  # noqa: E402

from drivetrain import transmission_case  # noqa: E402


def test_transmission_case_parts_are_valid_and_clear_of_the_dccd_and_its_neighbours():
    from itertools import combinations
    from conftest import drivetrain_group
    from drivetrain import model
    tc = drivetrain_group("transmission")
    labels = [p.label for p in tc]
    assert len(labels) == len(set(labels)) and all(p.is_valid and len(p.solids()) == 1 for p in tc)
    g = model.load(log=lambda *_: None)
    others = [p for n, ps in g.items() if n in ("case", "planetary", "lsd_clutch", "ball_cam", "pilot_clutch", "electromagnet",
                                                "front_output", "rear_output", "transfer_driven", "extension") for p in ps]

    def near(a, b):
        A, B = a.bounding_box(), b.bounding_box()
        return all(tuple(A.min)[i] <= tuple(B.max)[i] + 0.1 and tuple(B.min)[i] <= tuple(A.max)[i] + 0.1 for i in range(3))
    for a, b in list(combinations(tc, 2)) + [(a, b) for a in tc for b in others]:
        if near(a, b):
            vol = _overlap(a, b)
            assert vol < 0.5, f"{a.label} overlaps {b.label} by {vol:.2f} mm^3"


def test_transmission_case_meets_the_extension_case_and_holds_the_pump_and_bearing():
    from conftest import drivetrain_group
    spec = transmission_case.load()
    by = {p.label: p for p in drivetrain_group("transmission") + drivetrain_group("extension") + drivetrain_group("transfer_driven")}
    tc, ext = by["transmission_case"].bounding_box(), by["extension_case"].bounding_box()
    assert spec["case"]["joint_z_mm"] == extension_case.load()["joint_z_mm"]
    assert tc.max.Z == pytest.approx(spec["case"]["joint_z_mm"], abs=1e-3) == ext.min.Z
    pts = extension_case.outline_points(extension_case.load())   # the same joint outline (the extension case has bosses outside it)
    for i in (0, 1):
        lo, hi = min(p[i] for p in pts), max(p[i] for p in pts)
        assert tuple(tc.min)[i] <= lo + 0.5 and tuple(tc.max)[i] >= hi - 0.5       # (its front flange is larger)
    # the pump's gear meshes with the DCCD's oil pump drive gear: centre distance = the pitch radii
    G = transmission_case.geometry(spec)
    assert abs(hypot(*G["pump"]) - (G["r_drive"] + G["r_driven"])) < 1e-9
    gear = by["oil_pump_driven_gear"].bounding_box()
    assert abs((gear.min.X + gear.max.X) / 2 - G["pump"][0]) < 0.5 and abs((gear.min.Y + gear.max.Y) / 2 - G["pump"][1]) < 0.5
    # the cover's cup holds the transfer driven gear's front bearing
    cup, brg = by["oil_pump_cover"].bounding_box(), by["transfer_driven_front_bearing"].bounding_box()
    assert cup.max.Z >= brg.max.Z - 0.01 and cup.max.Y > brg.max.Y
    counts = {k: sum(lab.startswith(k) for lab in by) for k in ("oil_pump_cover_bolt_", "oil_pump_plate_bolt_")}
    assert counts == {"oil_pump_cover_bolt_": spec["oil_pump"]["cover"]["bolts"], "oil_pump_plate_bolt_": spec["oil_pump"]["plate"]["bolts"]}


def test_transmission_case_labels_have_colours_and_evidence():
    from conftest import drivetrain_group
    for p in drivetrain_group("transmission"):
        assert any(p.label.startswith(k) for k in transmission_case.COLOURS), p.label
        assert any(p.label.startswith(k) for k in transmission_case.EVIDENCE), p.label


def test_every_component_file_meets_the_schema():
    jsonschema = pytest.importorskip("jsonschema")
    schema = json.loads((ROOT / "sim" / "schema" / "drivetrain-component.schema.json").read_text(encoding="utf-8"))
    files = sorted((ROOT / "sim" / "components").glob("*.json"))
    assert len(files) >= 5
    for f in files:
        jsonschema.validate(json.loads(f.read_text(encoding="utf-8")), schema)


# ---- front differential, step 2: the drive pinion shaft and the front hypoid pair ----------------------

def test_front_diff_placement_follows_the_cross_section():
    """MT-00981 (service manual 6MT-3) read at 1.893 mm/pt: the front axle 420 mm ahead of the DCCD's front
    face and 26 mm below its axis, the pinion's head just ahead of its bearings, the crown gear about
    178 mm across on the car's left."""
    from drivetrain import front_diff
    spec = front_diff.load()
    P, h = spec["placement"], spec["hypoid"]
    assert P["axle_z_mm"] == pytest.approx((186.4 - 408.3) * 85 / 44.9, abs=0.5)
    assert P["axle_y_mm"] == pytest.approx(-(535.0 - 521.2) * 85 / 44.9, abs=0.3)
    assert P["axle_z_mm"] + h["head_from_center_mm"] == pytest.approx(spec["drive_pinion_shaft"]["bearings"]["z_mm"][0], abs=0.2)
    by = {p.label: p for p in front_diff.parts(spec)}
    crown = by["front_diff_crown_gear"].bounding_box()
    assert crown.max.X < 0 and 170 < crown.size.Z < 185 and crown.center().Z == pytest.approx(P["axle_z_mm"], abs=1)


def test_front_diff_parts_are_valid_and_clear_of_their_neighbours():
    """The drive pinion shaft meets the DCCD spec's piece of it; the hollow driven shaft (transmission) runs
    round it and splines into the DCCD's case; nothing overlaps."""
    from conftest import drivetrain_group, overlaps
    near = ["front_output", "case", "transmission"]
    assert all(p.is_valid and len(p.solids()) == 1 for p in drivetrain_group("front_diff"))
    assert overlaps(["front_diff"], near) == []


@remembers("front_diff")
def test_front_hypoid_gears_mesh_as_they_turn():
    """The front pair is the rear's form mirrored front to back (drivetrain/front_diff.py): turning the
    crown gear about the front axle and the pinion about the DCCD's axis at +3.9, they stay in mesh
    without interfering."""
    from build123d import Axis
    from conftest import drivetrain_group
    from drivetrain import front_diff
    spec = front_diff.load()
    P = spec["placement"]
    by = {p.label: p for p in drivetrain_group("front_diff")}
    head = by["front_diff_drive_pinion"]
    crown = by["front_diff_crown_gear"]
    ratio = spec["hypoid"]["crown_teeth"] / spec["hypoid"]["pinion_teeth"]
    for phi in (0.29, 3.3, 5.1):
        g = crown.rotate(Axis((0, P["axle_y_mm"], P["axle_z_mm"]), (1, 0, 0)), phi)
        q = head.rotate(Axis.Z, ratio * phi)
        assert (g & q).volume < 1.0, f"the gears interfere at {phi} deg"
        assert g.distance_to(q) < 0.6, f"the gears are not in mesh at {phi} deg"


@remembers("front_diff")
def test_aptrac_followers_ride_the_cams():
    """The APTRAC (drivetrain/aptrac.py): with the face cams turned apart relative to the cage (left +psi,
    right -psi, the wheels at different speeds), each follower slides along its slot as the slopes
    push it and stays between the cams, touching them, without interfering with them, its neighbours or
    the cage. Turned the same way, the cams would squeeze the followers: the cage drives them."""
    from build123d import Axis, Location
    from conftest import drivetrain_group
    from drivetrain import aptrac, front_diff
    spec = front_diff.load()
    G = front_diff.cam_geometry(spec)
    by = {p.label: p for p in drivetrain_group("front_diff")}
    P = spec["placement"]
    ax = Axis((0, P["axle_y_mm"], P["axle_z_mm"]), (1, 0, 0))
    left, right, cage = by["front_diff_face_cam_left"], by["front_diff_face_cam_right"], by["front_diff_cage"]
    fs = [by[f"front_diff_cam_follower_{i + 1}"] for i in range(G["n"])]
    assert G["n"] == 16 and G["lobes"] == 8
    for deg in (4.0, 13.5):                         # at rest: the overlap test above
        psi = math.radians(deg)
        L, R = left.rotate(ax, deg), right.rotate(ax, -deg)
        moved = [f.moved(Location((aptrac.follower_shift(G, i, psi) - aptrac.follower_shift(G, i, 0), 0, 0)))
                 for i, f in enumerate(fs)]
        for i, f in enumerate(moved):
            for other in (L, R, cage, moved[(i + 1) % G["n"]]):
                assert (f & other).volume < 0.01, f"follower {i + 1} overlaps at {deg} deg"
            assert f.distance_to(L) < 0.15 and f.distance_to(R) < 0.15, f"follower {i + 1} lost the cams at {deg} deg"
        assert (L & R).volume < 0.01
    # the same way, a third of a pitch: the followers are squeezed
    deg = math.degrees(G["d"]) / 3
    L, R = left.rotate(ax, deg), right.rotate(ax, deg)
    assert sum((f & L).volume + (f & R).volume for f in fs[:4]) > 10


def test_front_and_rear_axles_turn_the_same_way():
    """With the centre differential locked (sun = carrier), the front crown gear and the rear one turn the
    same way about the car's X axis at the same speed: the transfer gears reverse the rear path, the rear
    pinion points rearward with its crown gear on its left (-3.9), the front pinion forward (+3.9)."""
    comp = lambda n: json.loads((ROOT / "sim" / "components" / f"{n}.json").read_text(encoding="utf-8"))
    tg, rd, fd = comp("transfer_gears"), comp("rear_diff"), comp("front_diff")
    mesh = tg["relations"][0]
    w_carrier = 1.0
    w_prop = -w_carrier * mesh["teeth_a"] / mesh["teeth_b"]          # external mesh: driven turns the other way
    w_rear = w_prop / rd["relations"][0]["ratio"]
    w_front = w_carrier / fd["relations"][0]["ratio"]                 # the drive pinion shaft turns with the sun
    assert w_rear == pytest.approx(w_front) and w_front > 0
    system = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    assert any(c["id"] == "front_diff" and c["status"] == "modelled" for c in system["components"])
    assert {"type": "ratio", "a": "front_diff.pinion", "b": "sun", "ratio": 1} == {k: v for k, v in next(
        c for c in system["connections"] if c["a"] == "front_diff.pinion").items() if k != "note"}


@pytest.mark.parametrize("diff", ["front_diff", "rear_diff", "clutch"])
def test_differentials_explode_along_their_axles(diff):
    """The viewer's Front diff, Rear diff and Clutch sliders (drivetrain/axle_explode.py): every part on the axle has
    its place in the order, neighbours only ever move apart, and fully exploded they stand clear of each
    other; the crown gear stays with its pinion, the flywheel on the crankshaft."""
    from conftest import drivetrain_group
    from drivetrain import axle_explode as ax
    parts = drivetrain_group(diff) + (drivetrain_group("rear_diff_housing") if diff == "rear_diff" else [])
    for g in ax.SHAFTS[diff]:                                            # the wheel ends and drive shafts come off first
        parts += drivetrain_group(g)
    off, steps = ax.offsets(diff, parts), ax.steps(diff, parts)
    if diff == "clutch":                                                 # every part of it, all on the main shaft
        on_axle = {p.label for p in parts}
    else:
        comp = json.loads((ROOT / "sim" / "components" / f"{diff}.json").read_text(encoding="utf-8"))
        on_axle = {lab for b in comp["bodies"] if b.get("axis") for lab in b["parts"]}
        on_axle |= {p.label for p in parts if "side_bearing" in p.label}
    assert on_axle <= set(off), on_axle - set(off)
    assert len(off) == sum(len(s) for s in steps)                      # no part in two steps
    assert off[f"{diff}_{ax.ANCHORS[diff]}"] == 0
    a = ax.AXIS[diff]
    span = []
    for s in steps:
        bb = [p.bounding_box() for p in s]
        x = off[s[0].label]
        span.append((x, min(getattr(b.min, a) for b in bb) + x, max(getattr(b.max, a) for b in bb) + x))
    for (x0, _, hi), (x1, lo, _) in zip(span, span[1:]):
        assert x1 >= x0 and lo - hi > ax.GAP - 0.1



# ---- drive shafts (specs/drive_shafts_2004_2005.yaml) ---------------------------------------------------------

def test_drive_shafts_keep_the_documented_sizes_with_each_doj_inside_its_travel():
    """Service manual 2004 DS-3, DS-4: the shafts' diameters and their bare lengths between the boots' bands,
    measured on the parts; each DOJ's centre (where the shaft's length puts it, between the hub and the
    differential's seal) inside its travel with room either way, and the same both sides (DS-4: one shaft)."""
    import numpy as np
    from build123d import Box, Plane
    from conftest import drivetrain_group
    from drivetrain import drive_shafts as ds
    spec = ds.load()
    lo, hi = spec["doj"]["travel_mm"]
    for axle, (d, bare) in {"front": (28, 250), "rear": (25, 295.2)}.items():
        by = {p.label: p for p in drivetrain_group(f"{axle}_drive_shafts")}
        plunges = []
        for side in ds.SIDES:
            L, pre = ds.layout(spec, axle, side), f"{axle}_drive_shaft_{side}_"
            plunges.append(L["plunge"])
            assert lo + 5 < L["plunge"] < hi - 5 and L["angle_deg"] < 10
            c = [np.array(tuple(by[pre + f"boot_band_{j}_small"].center())) for j in ("doj", "bj")]
            assert np.linalg.norm(c[1] - c[0]) == pytest.approx(bare, abs=0.05)
            mid = (c[0] + c[1]) / 2
            cut = by[pre + "shaft"] & (Plane(origin=tuple(mid), z_dir=tuple(L["b"])).location * Box(200, 200, 0.001))
            assert math.sqrt(cut.volume / 0.001 / math.pi) * 2 == pytest.approx(d, abs=0.05)
            assert by[pre + "doj_outer_race"].bounding_box().size.Y == pytest.approx(spec["doj"]["od_mm"], abs=0.2)
        assert plunges[0] == pytest.approx(plunges[1], abs=0.05)


def test_drive_shafts_are_valid_and_clear_of_the_differentials():
    """Every part a valid solid (the balls six); nothing overlaps within a shaft, nor the differentials, their
    housings and seals the stems pass through."""
    from conftest import drivetrain_group, overlaps
    for g in ("front_drive_shafts", "rear_drive_shafts"):
        for p in drivetrain_group(g):
            assert p.is_valid and len(p.solids()) == (6 if p.label.endswith("_balls") else 1), p.label
    assert overlaps(["front_drive_shafts"], ["front_diff", "front_housing"]) == []
    assert overlaps(["rear_drive_shafts"], ["rear_diff", "rear_diff_housing"]) == []


@remembers("front_drive_shafts", "rear_drive_shafts")
def test_drive_shaft_balls_ride_in_both_races_tracks():
    """Constant-velocity joints at the shafts' angle: every ball sits in the plane halving the angle between
    its race and the shaft, in a groove of each race (a ball 0.15 mm larger meets both) and in its cage's
    window, without touching anything at its own size (the overlap test)."""
    import numpy as np
    from conftest import drivetrain_group
    from drivetrain import drive_shafts as ds
    spec = ds.load()
    for axle in ds.AXLES:
        by = {p.label: p for p in drivetrain_group(f"{axle}_drive_shafts")}
        for side in ds.SIDES:
            L, pre = ds.layout(spec, axle, side), f"{axle}_drive_shaft_{side}_"
            for j, centre, rb, race_axis in (("doj", L["j_doj"], spec["doj"]["ball_d_mm"] / 2, L["a"]),
                                             ("bj", L["j_bj"], spec["bj"][axle]["ball_d_mm"] / 2, L["h"])):
                n = (race_axis + L["b"]) / np.linalg.norm(race_axis + L["b"])     # the BJ's race on the hub's axis
                for ball in by[pre + f"{j}_balls"].solids():
                    c = np.array(tuple(ball.center()))
                    assert float(np.dot(c - centre, n)) == pytest.approx(0, abs=1e-6)
                    big = ds._sphere(c, rb + 0.15, (0.3, 0.5, 0.81))     # its poles off every part's axis (OCC's seams)
                    for race in ("outer_race", "inner_race", "cage"):
                        assert (big & by[pre + f"{j}_{race}"]).volume > 0.01, (pre, j, race)


def test_drive_shaft_components_match_the_parts():
    """sim/components/<axle>_axle_<side>.json: every part on a body; the races turn about the differential's
    axle (along X) and the hub's (tilted by the camber), the shaft about its own line, the cages about the
    line halving the angle; all at the DOJ's speed (1:1). The boots stay still."""
    import numpy as np
    from conftest import assert_same, drivetrain_group
    from drivetrain import drive_shafts as ds
    built = drivetrain_group("front_drive_shafts") + drivetrain_group("rear_drive_shafts")
    spec = ds.load()
    for axle in ds.AXLES:
        for side in ds.SIDES:
            doc = json.loads(ds.component_path(axle, side).read_text(encoding="utf-8"))
            assert_same(json.loads(json.dumps(ds.component(spec, axle, side, built, DCCD))), doc)   # if this fails: run build_viewer.py
            bodies = {b["id"]: b for b in doc["bodies"]}
            mine = sorted(p.label for p in built if p.label.startswith(f"{axle}_drive_shaft_{side}_"))
            assert sorted(lab for b in doc["bodies"] for lab in b["parts"]) == mine
            h = ds.layout(spec, axle, side)["h"]
            assert bodies["doj"]["axis"] == [1, 0, 0] and bodies["bj"]["axis"] == pytest.approx(list(h * np.sign(h[0])), abs=1e-6)
            assert bodies["ground"]["fixed"] and all("boot_" in lab and "band" not in lab for lab in bodies["ground"]["parts"])
            assert {(r["a"], r["b"], r["ratio"]) for r in doc["relations"]} == {("doj", k, 1) for k in ("doj_cage", "shaft", "bj_cage", "bj")}
            assert 5 < sum(b.get("mass", 0) for b in doc["bodies"]) < 12
    system = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    for axle in ds.AXLES:
        for side in ds.SIDES:
            assert any(c["id"] == f"{axle}_axle_{side}" and c["status"] == "modelled" for c in system["components"])
            assert any(c["a"] == f"{axle}_wheel_{side}.hub" and c["b"] == f"{axle}_axle_{side}.bj" for c in system["connections"])

# ---- hubs, bearings, housings, discs, wheels and tyres (specs/wheels_2004_2005.yaml) ---------------------------

def _hub_frame_of(part, C):
    """[s, r] of every vertex of a part in its corner's frame (s along the hub's axis from the mounting face)."""
    import numpy as np
    V = np.array([tuple(v) for v in part.vertices()]) - C["M"]
    s = V @ C["h"]
    return s, np.linalg.norm(V - np.outer(s, C["h"]), axis=1)


def test_wheels_keep_the_documented_sizes():
    """Service manual 2004 WT-3: 17 x 7 1/2JJ, rim (bead seat) diameter 436.6, rim width 190.5 between the
    flanges, offset 53, P.C.D. 100 with 5 holes, centre hole 56; WT-2: 225/45R17 (634.3 across, 225 wide at
    most); BR-2: discs 326 x 30 front, 316 x 20 rear, the rear's drum 170 inside; FS-2 / RS-2: the hub's axis
    tilted by the camber (-0 30' front, -1 40' rear), the top of the wheel inward."""
    import numpy as np
    from conftest import drivetrain_group
    from drivetrain import wheels as w
    spec = w.load()
    for axle, (od, th) in {"front": (326, 30), "rear": (316, 20)}.items():
        by = {p.label: p for p in drivetrain_group(f"{axle}_wheels")}
        for side in ("left", "right"):
            C, pre = w.corner(axle, side, spec), f"{axle}_wheel_{side}_"
            camber = np.degrees(np.arcsin(np.dot(C["h"], C["up"])))
            assert -camber == pytest.approx(spec["alignment"]["camber_deg"][axle], abs=1e-6)
            s, r = _hub_frame_of(by[pre + "wheel"], C)
            assert r.max() == pytest.approx(436.6 / 2 + 17.5, abs=0.3)              # the flanges' tips
            assert r[(s < -53 - 60) & (s > -53 - 95.3)].min() > 436.6 / 2 - 6.5     # the barrel under the seat
            assert (s.max() + s.min()) / 2 == pytest.approx(-53, abs=0.5)            # the rim's centre plane, 53 inboard of the face
            assert s.max() - s.min() == pytest.approx(190.5 + 2 * spec["wheel"]["flange_mm"], abs=0.5)
            assert min(r) == pytest.approx(28, abs=0.05)                              # the centre hole, 56
            holes = [C["at"](0, 50, 72.0 * k) for k in range(5)]
            for P in holes:                                                           # P.C.D. 100, five holes
                plug = w._tube(-1, 2, 0, 6.6, P, C["h"])
                assert (plug & by[pre + "wheel"]).volume < 0.01
            s, r = _hub_frame_of(by[pre + "tyre"], C)
            assert 2 * r.max() == pytest.approx(25.4 * 17 + 2 * 225 * 0.45, abs=0.1)
            assert s.max() - s.min() <= 225.0 and s.max() - s.min() > 215
            s, r = _hub_frame_of(by[pre + "disc"], C)
            assert 2 * r.max() == pytest.approx(od, abs=0.1)
            ring = [x for x, y in zip(s, r) if y > od / 2 - 5]
            assert max(ring) - min(ring) == pytest.approx(th, abs=0.05)
            if axle == "rear":                                                        # the parking brake's drum
                drum = [y for x, y in zip(s, r) if -47 < x < -5 and y > 60]      # the hat's wall, inside
                assert min(drum) == pytest.approx(85, abs=0.05)


def test_wheel_parts_are_valid_and_clear():
    """Every part a valid solid (bolts, nuts, balls and cages one per piece); nothing overlaps in a corner,
    nor the drive shafts whose stubs run through the hubs."""
    from conftest import drivetrain_group, overlaps
    counts = {"hub_bolts": 5, "lug_nuts": 5, "bearing_inner_rings": 2, "bearing_cages": 2}
    for g in ("front_wheels", "rear_wheels"):
        for p in drivetrain_group(g):
            kind = p.label.split("_", 3)[3]
            n = counts.get(kind, 24 if g == "front_wheels" else 30) if kind == "bearing_balls" else counts.get(kind, 1)
            assert p.is_valid and len(p.solids()) == n, p.label
    assert overlaps(["front_wheels"], ["front_drive_shafts"]) == []
    assert overlaps(["rear_wheels"], ["rear_drive_shafts"]) == []


@remembers("front_wheels", "rear_wheels")
def test_wheel_bearing_balls_ride_in_both_rings_grooves():
    """Each ball of the wheel bearings' two rows sits in a groove of the inner ring and of the outer ring (a
    ball 0.15 mm larger meets both) and in its cage's pocket, touching none at its own size."""
    import numpy as np
    from conftest import drivetrain_group
    from drivetrain import wheels as w
    spec = w.load()
    for axle in ("front", "rear"):
        by = {p.label: p for p in drivetrain_group(f"{axle}_wheels")}
        rb = spec["bearing"][axle]["ball_d_mm"] / 2
        for side in ("left", "right"):
            pre = f"{axle}_wheel_{side}_"
            for ball in by[pre + "bearing_balls"].solids()[::5]:
                big = w._sphere(np.array(tuple(ball.center())), rb + 0.15, (0.3, 0.5, 0.81))   # poles off the rings' axis
                for ring in ("bearing_inner_rings", "bearing_outer_ring", "bearing_cages"):
                    assert (big & by[pre + ring]).volume > 0.01, (pre, ring)


def test_wheel_components_match_the_parts():
    """sim/components/<axle>_wheel_<side>.json: every part on a body; the hub (with the disc, wheel and tyre)
    turns about the hub's axis, the balls and cages at (1 - d/D)/2 of its speed, the housing still; the hub
    splined to the drive shaft's BJ in the system, the tyre its road port."""
    from conftest import assert_same, drivetrain_group
    from drivetrain import wheels as w
    built = drivetrain_group("front_wheels") + drivetrain_group("rear_wheels")
    spec = w.load()
    system = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    for axle in ("front", "rear"):
        for side in ("left", "right"):
            doc = json.loads(w.component_path(axle, side).read_text(encoding="utf-8"))
            assert_same(json.loads(json.dumps(w.component(spec, axle, side, built, DCCD))), doc)   # if this fails: run build_viewer.py
            bodies = {b["id"]: b for b in doc["bodies"]}
            mine = sorted(p.label for p in built if p.label.startswith(f"{axle}_wheel_{side}_"))
            assert sorted(lab for b in doc["bodies"] for lab in b["parts"]) == mine
            assert bodies["ground"]["fixed"] and f"{axle}_wheel_{side}_housing" in bodies["ground"]["parts"]
            assert 25 < bodies["hub"]["mass"] < 45 and 0.8 < bodies["hub"]["inertia"] < 1.8     # kg, kg m^2
            assert doc["relations"][0]["ratio"] == pytest.approx(w.cage_ratio(spec, axle), abs=1e-6) and 0.3 < doc["relations"][0]["ratio"] < 0.5
            assert any(c["a"] == f"{axle}_wheel_{side}.hub" and c["b"] == f"{axle}_axle_{side}.bj" for c in system["connections"])
            assert next(p for p in system["ports"] if p["id"] == f"{axle}_{side}")["from"] == f"{axle}_wheel_{side}.out"
    assert not [c for c in system["components"] if c["status"] == "stub"]


# ---- suspension, first step (specs/suspension_2004_2005.yaml) ------------------------------------------------

def test_suspension_parts_are_valid_and_clear():
    """Struts, springs, mounts and links: valid solids; nothing overlaps among them, nor the wheel ends they hold
    (the strut's bolts through the housing's tongue, the ball joint's stud in its boss, the links on its bosses),
    nor the drive shafts and differentials they pass."""
    from conftest import drivetrain_group, overlaps
    for g in ("front_suspension", "rear_suspension"):
        for p in drivetrain_group(g):
            assert p.is_valid, p.label
    assert overlaps(["front_suspension"], ["front_wheels", "front_drive_shafts", "front_diff", "front_housing", "transmission", "gearbox"]) == []
    assert overlaps(["rear_suspension"], ["rear_wheels", "rear_drive_shafts", "rear_diff", "rear_diff_housing", "propshaft"]) == []


def test_front_struts_stand_on_the_steering_axis():
    """FS-2: kingpin angle 14 50', caster 4 50': the line from the ball joint to the strut's top mount leans in
    and back by them; the mount part is centred on the strut's axis there."""
    import numpy as np
    from conftest import drivetrain_group
    from drivetrain import wheels as w
    spec = w.load()
    by = {p.label: p for p in drivetrain_group("front_suspension")}
    for side in ("left", "right"):
        C = w.corner("front", side, spec)
        K, T, a, fb = w.strut_axis(C, spec)
        d = T - C["pt"](*spec["housing"]["front"]["ball_joint"]["at"])
        assert np.degrees(np.arctan2(-d @ C["h"], d @ C["u"])) == pytest.approx(spec["alignment"]["kingpin_deg"], abs=1e-6)
        assert np.degrees(np.arctan2(-d @ C["f"], d @ C["u"])) == pytest.approx(spec["alignment"]["caster_deg"], abs=1e-6)
        c = np.array(tuple(by[f"front_suspension_{side}_strut_mount"].center())) - T
        assert np.linalg.norm(c - (c @ a) * a) < 0.5


# ---- clutch and flywheel (specs/clutch_2004_2005.yaml) --------------------------------------------------------

def test_clutch_keeps_the_documented_sizes_and_meshes_the_main_shaft():
    """CL-2: facings 240 x 160, 3.2 (flywheel side) and 3.5 (cover side) thick; the disc's spline 24 teeth, 25.2
    across, on the main shaft's (the hub's teeth reach between the shaft's: the hub's minor radius under the
    shaft's tips, its root over them); every part valid and clear of the others, the gearbox and the housings."""
    import numpy as np
    from conftest import drivetrain_group, overlaps
    from drivetrain import clutch as cl, gearbox
    spec, G = cl.load(), gearbox.geometry(gearbox.load())
    by = {p.label: p for p in drivetrain_group("clutch")}
    def radii(part, z0, z1):
        V = np.array([tuple(v) for v in part.vertices()])
        V = V[(V[:, 2] > z0) & (V[:, 2] < z1)]
        return np.hypot(V[:, 0] - G["main"][0], V[:, 1] - G["main"][1]), V[:, 2]
    for side, th in (("flywheel", 3.2), ("cover", 3.5)):
        r, z = radii(by[f"clutch_facing_{side}"], -700, 0)
        assert 2 * r.max() == pytest.approx(240, abs=0.1) and 2 * r.min() == pytest.approx(160, abs=0.1)
        assert z.max() - z.min() == pytest.approx(th, abs=1e-6)
    hub = spec["disc"]["hub"]["z"]
    shaft = next(p for p in drivetrain_group("gearbox") if p.label == "gearbox_main_shaft")
    rs, _ = radii(shaft, hub[0] - 0.5, hub[0] + 0.5)             # at the spline's front face (the shaft's step is
    rh, _ = radii(by["clutch_disc_hub"], hub[0] - 0.5, hub[0] + 0.5)   # smaller; its next section starts at the back)
    assert 2 * rs.max() == pytest.approx(25.2, abs=0.05)
    rh = rh[rh < 14]
    assert rh.min() < rs.max() - 0.5 and rh.max() > rs.max()
    for p in drivetrain_group("clutch"):
        assert p.is_valid, p.label
    assert overlaps(["clutch"], ["gearbox", "front_housing", "transmission", "front_diff"]) == []


def test_clutch_component_matches_the_parts_and_holds_the_engine():
    """sim/components/clutch.json: the flywheel's and the disc's parts, a friction clutch between them clamped by the
    diaphragm's set load (930 kgf, CL-2) less the pedal's share; at that load it holds more than the engine's
    407 N*m (SPC). In the system the engine drives the flywheel (the `input` port) and the disc is splined to the
    main shaft."""
    from conftest import assert_same, drivetrain_group
    from drivetrain import clutch as cl
    built = drivetrain_group("clutch")
    doc = json.loads(cl.component_path().read_text(encoding="utf-8"))
    assert_same(json.loads(json.dumps(cl.component(cl.load(), DCCD, built))), doc)   # if this fails: run build_viewer.py
    assert sorted(lab for b in doc["bodies"] for lab in b["parts"]) == sorted(p.label for p in built)
    el = doc["elements"][0]
    assert el["normal_force"] == {"source": "input", "input": "pedal", "full": pytest.approx(930 * 9.80665, abs=0.1), "release": True}
    assert el["mu"] * el["faces"] * el["r_eff"] * el["normal_force"]["full"] > 407
    bodies = {b["id"]: b for b in doc["bodies"]}
    assert 9 < bodies["flywheel"]["mass"] < 20 and bodies["disc"]["inertia"] < bodies["flywheel"]["inertia"] / 5
    system = json.loads((ROOT / "sim" / "systems" / "drivetrain_2004_2005.json").read_text(encoding="utf-8"))
    assert next(p for p in system["ports"] if p["id"] == "input")["from"] == "clutch.in"
    assert any(c["a"] == "clutch.disc" and c["b"] == "transmission.main" for c in system["connections"])


# ---- gearbox: main shaft, gear pairs, reverse idler, synchronisers (specs/gearbox_2004_2005.yaml) ------

GEAR_PAIRS = [(f"main_{n}", f"driven_{n}") for n in "123456"] + [("main_1", "idler_a"), ("idler_b", "reverse_driven")]


def test_gearbox_ratios_are_the_documented_ones():
    from drivetrain import gearbox, transfer
    spec = gearbox.load()
    doc = {"1": 3.636, "2": 2.375, "3": 1.761, "4": 1.346, "5": 0.971, "6": 0.756}      # service manual 6MT-2
    for n, want in doc.items():
        s = spec["gears"][n]
        assert s["ratio"] == want and s["teeth"][1] / s["teeth"][0] == pytest.approx(want, abs=1e-3)
    assert spec["reverse"]["driven_teeth"] / spec["gears"]["1"]["teeth"][0] == pytest.approx(3.545, abs=1e-3)
    G = gearbox.geometry(spec)
    ts = transfer.load()
    assert G["main"] == pytest.approx(transfer.geometry(ts, DCCD_SPEC())["axis"], abs=1e-6)   # one axis with the transfer driven gear
    assert math.dist(G["main"], G["idler"]) == pytest.approx(60.0, abs=0.3)      # as MT-00981 draws the idler shaft


def DCCD_SPEC():
    from dccd.dccd_0405.layout import load as load_dccd
    return load_dccd()


@pytest.mark.parametrize("a,b", GEAR_PAIRS)
def test_gearbox_gears_mesh_as_they_turn(a, b):
    """In section at both ends and the middle of the faces, turned by three angles: no overlap, and in mesh."""
    from build123d import Polyline, Pos, make_face
    from drivetrain import gearbox
    spec = gearbox.load()
    g = gearbox.geometry(spec)["gears"]
    A, B = g[a], g[b]
    assert A["hand"] == -B["hand"] and A["m"] == B["m"] and A["x"] == -B["x"]
    z0, z1 = max(A["face"][0], B["face"][0]), min(A["face"][1], B["face"][1])
    for z, t in ((z0 + 0.1, 0.0), ((z0 + z1) / 2, 3.1), (z1 - 0.1, 7.7)):
        fa, fb = (Pos(*k["at"]) * make_face(Polyline(*gearbox.section(spec, k, z, turn), close=True))
                  for k, turn in ((A, t), (B, -t * A["z"] / B["z"])))
        r = fa & fb
        assert not r or sum(f.area for f in r.faces()) < 1e-3
        assert fa.distance_to(fb) < 0.2


def test_gearbox_parts_are_valid_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import gearbox
    parts = drivetrain_group("gearbox")
    assert all(p.is_valid and len(p.solids()) == 1 for p in parts)
    for p in parts:
        assert any(p.label.startswith(k) for k in gearbox.COLOURS) and any(p.label.startswith(k) for k in gearbox.EVIDENCE), p.label
    mesh = [("main_shaft$", "driven_gear_[12]$"), ("drive_gear_[34]$", "gears_3_4$"), ("drive_gear_[56]$", "gears_5_6$"),
            ("main_shaft$", "idler_a$"), ("idler_b$", "reverse_driven_gear$")]
    assert overlaps(["gearbox"], ["transmission", "front_diff", "front_output", "case", "transfer_driven", "extension", "front_housing"], skip=mesh, limit=0.05) == []


def test_every_gearbox_part_turns_with_a_body():
    from conftest import drivetrain_group
    from drivetrain import gearbox
    spec = gearbox.load()
    named = [lab for labs in gearbox.body_parts(spec).values() for lab in labs] + gearbox.STATIC
    assert len(named) == len(set(named)) and {p.label for p in drivetrain_group("gearbox")} <= set(named)
    assert {v[0] for v in gearbox.shifts(spec).values()} <= set(named) and set(gearbox.shifts(spec)) == set("123456R")


# ---- housings (specs/clutch_housing_2004_2005.yaml, transmission_case, extension_case) --------------------

def test_housings_are_valid_coloured_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import clutch_housing
    parts = drivetrain_group("front_housing")
    assert all(p.is_valid and len(p.solids()) == 1 for p in parts)
    for p in parts:
        assert any(p.label.startswith(k) for k in clutch_housing.COLOURS) and any(p.label.startswith(k) for k in clutch_housing.EVIDENCE), p.label
    assert overlaps(["front_housing"], ["transmission", "gearbox", "front_diff", "front_output"]) == []


def test_housings_follow_the_cross_section():
    """MT-00981 at 1.893 mm/pt: each casting's ends along the car, and its height where the drawing is clearest."""
    from conftest import drivetrain_group
    from drivetrain import clutch_housing, extension_case, transmission_case
    z, y = (lambda x: (x - 408.3) * 1.893), (lambda v: (521.2 - v) * 1.893)
    by = {p.label: p.bounding_box() for g in ("front_housing", "transmission", "extension") for p in drivetrain_group(g)}
    assert by["adapter_plate"].min.Z == pytest.approx(z(236.4), abs=1) and by["adapter_plate"].max.Z == pytest.approx(z(252.8), abs=1)
    assert by["clutch_housing"].min.Z == pytest.approx(z(98.5), abs=2)
    assert by["clutch_housing"].max.Z == pytest.approx(by["adapter_plate"].min.Z, abs=0.1)
    assert by["transmission_case"].min.Z == pytest.approx(by["adapter_plate"].max.Z, abs=0.1)
    assert by["oil_pan"].min.Y == pytest.approx(y(595.9), abs=2)
    ext = extension_case.load()
    ys = [p[1] for p in extension_case.outline_points(ext)]
    assert min(ys) == pytest.approx(y(559.3), abs=4) and max(ys) == pytest.approx(y(434.9), abs=2)
    shell = {r[0]: r for r in transmission_case.load()["case"]["shell_mm"]}
    assert shell[-157][4] == pytest.approx(y(425.7), abs=2) and shell[-157][3] == pytest.approx(y(554.5), abs=4)


def test_housings_can_be_assembled_round_their_parts():
    """Each part gets past the castings it goes in through. The front differential goes into the clutch housing from
    behind, raised to clear the joint's lower edge, then lowered into its drum; its side bearings' cups come in with the
    retainers from the sides; the gear shafts go into the transmission case from its front."""
    from conftest import drivetrain_group
    from drivetrain import casting, clutch_housing, extension_case, front_diff, gearbox, transmission_case
    spec, tc, fd = clutch_housing.load(), transmission_case.load(), front_diff.load()
    ext = extension_case.load()
    fits = lambda pts, x, y, r, gap=1.0: casting.inside(pts, x, y) and casting.clearance(pts, x, y) >= r + gap
    h = spec["clutch_housing"]
    opening = casting.inset(clutch_housing.stations(spec)["rear"][0][1], h["wall_mm"])
    ya = fd["placement"]["axle_y_mm"]
    diff = [p.bounding_box() for p in drivetrain_group("front_diff") if "pinion" not in p.label and "cup" not in p.label]
    # Some height must carry it in: through the opening, then forward over the housing's floor to the axle, then down.
    # In side view the crown gear (the largest part) is a disc; the floor is the chamber's, or the drum's where lower.
    crown, r_drum, za = fd["hypoid"]["gear"]["heel_r_mm"], h["differential"]["r_mm"], fd["placement"]["axle_z_mm"]
    rear = clutch_housing.stations(spec)["rear"]
    z_joint = rear[0][0]

    def floor(z):
        low = min(q[1] for q in casting.at(rear, z)) + h["wall_mm"]
        return min(low, ya - math.sqrt(max(0.0, r_drum ** 2 - (z - za) ** 2)) if abs(z - za) < r_drum else low)

    def clears(z_axle, up, gap=1.0):
        for k in range(181):                                          # the disc's lower half
            z, y = z_axle + crown * math.cos(math.radians(k)), ya + up - crown * math.sin(math.radians(k))
            if rear[-1][0] < z < z_joint and y < floor(z) + gap:
                return False
        return True

    through = lambda up: all(casting.inside(opening, x, yy + up) for b in diff for x in (b.min.X, b.max.X) for yy in (b.min.Y, b.max.Y))
    ways = [up for up in range(0, 100, 2) if through(up) and all(clears(za + d, up) for d in range(0, 200, 4))]
    assert ways, "no height carries the differential into the clutch housing"
    assert all(clears(za, up) for up in range(0, ways[0] + 1, 2))        # and lowered onto the axle from there
    for side, b in fd["differential"]["side_bearings"].items():
        assert b["od_mm"] < spec["side_retainers"]["body_d_mm"] < h["retainer_bosses"]["bore_d_mm"]
    # the gear shafts, with every gear on them, through the case's front opening and along its whole bore
    gb = gearbox.load()
    G = gearbox.geometry(gb)
    shell = extension_case.stretched(ext, tc["case"]["shell_mm"])
    front = casting.inset(shell[0][1], tc["case"]["wall_mm"])
    for g in G["gears"].values():
        tip = g["m"] * (g["z"] / 2 + 1 + g["x"])
        assert fits(front, *g["at"], tip)
        for zz in g["face"]:
            if zz > shell[0][0]:
                assert fits(casting.inset(casting.at(shell, zz), tc["case"]["wall_mm"]), *g["at"], tip)
    # the main shaft's rear bearings enter their bore from the front: nothing ahead of the bulkhead is narrower
    assert gb["main_shaft"]["rear_bearings"]["od"] <= tc["shaft_bores"]["main"]["od_mm"]



# ---- shift and select mechanism (specs/shifter_2004_2005.yaml) -----------------------------------------------------------

def test_shifter_parts_are_valid_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import shifter
    parts = drivetrain_group("shifter")
    assert all(p.is_valid and len(p.solids()) == 1 for p in parts)
    for p in parts:
        assert any(p.label.startswith(k) for k in shifter.COLOURS) and any(p.label.startswith(k) for k in shifter.EVIDENCE), p.label
    assert overlaps(["shifter"], ["gearbox", "transmission", "front_housing", "extension", "transfer_driven", "front_diff", "case",
                                  "front_output", "rear_output"]) == []


def test_shift_forks_sit_in_their_sleeves_grooves():
    """Each fork's inner edge is in its synchroniser sleeve's groove (the sleeve's own groove, gearbox._synchro)."""
    from conftest import drivetrain_group
    from build123d import Pos
    from dccd.dccd_0405.details import annulus
    from drivetrain import shifter
    g = shifter.geometry()
    by = {p.label: p for p in drivetrain_group("shifter")}
    for key, sl in g["sleeves"].items():
        (x, y), ro, c = sl["at"], sl["ro"], sl["c"]
        groove = Pos(x, y, 0) * annulus(c - 3.2, c + 3.2, ro - 3.5, ro)
        assert (by[f"shifter_fork_{key.lower()}"] & groove).volume > 300, key


def test_interlock_lets_one_rod_move_at_a_time():
    """In every gate the finger is in that rod's shifter arm's notch, and the interlock blocks are in every other arm's."""
    from conftest import drivetrain_group
    from build123d import Pos, Rot
    from drivetrain import shifter
    spec, g = shifter.load(), shifter.geometry()
    I, (sx, sy) = spec["interlock"], g["S"]
    by = {p.label: p for p in drivetrain_group("shifter")}
    gates = {"12": "1", "34": "3", "56": "5", "R": "R"}
    for key, gear in gates.items():
        turn = g["turn"][key]
        about = lambda s: Pos(sx, sy, 0) * Rot(0, 0, turn) * Pos(-sx, -sy, 0) * s
        finger, rfinger = about(by["shifter_interlock_arm"]), about(by["shifter_reverse_interlock_arm"])
        blocks = about(by["shifter_interlock_block"]) + about(by["shifter_reverse_interlock_block"])
        for other in shifter.KEYS:
            zc = g["z_rev"] if other == "R" else g["zi"]
            r = I["finger_r"]
            # the notch's middle, as a small box: what sits in it?
            a = g["notch"][other]
            probe = shifter._block(g["S"], a, r - 1, r + 2, 2, zc - 1, zc + 1)
            in_finger = ((finger if other != "R" else rfinger) & probe).volume > 1
            in_block = (blocks & probe).volume > 1
            assert in_finger == (other == key) and in_block == (other != key), (key, other, in_finger, in_block)
    moves = shifter.shifts()
    assert set(moves) == set("123456R")
    named = set(by) | {p.label for p in drivetrain_group("gear_lever")}
    for gear, m in moves.items():
        k = shifter.GEAR_KEY[gear].lower()
        slide = next(it for it in m["engage"] if it["id"] == "slide")
        assert {f"shifter_fork_rod_{k}", f"shifter_fork_{k}", f"shifter_arm_{k}", f"gearbox_synchro_sleeve_{k}"} <= set(slide["parts"])
        assert not set(slide["parts"]) & set(shifter.BLOCKS)
        assert all(set(it["parts"]) <= named | {f"gearbox_synchro_sleeve_{k}"} for it in m["gate"] + m["engage"])


def test_shift_detents_hold_each_rod_in_three_places():
    """The ball sits in the middle groove in neutral; the rod's travel to each gear brings the next groove to it."""
    from conftest import drivetrain_group
    from build123d import Pos
    from drivetrain import shifter
    by = {p.label: p for p in drivetrain_group("shifter")}
    g = shifter.geometry()
    for key in ("12", "34", "56"):
        k = key.lower()
        rod, ball = by[f"shifter_fork_rod_{k}"], by[f"shifter_plunger_ball_{k}"]
        t = g["travel"][key]
        assert (rod & ball).volume == 0
        for dz in (-t, t):                       # moved by a whole travel, a groove is under the ball again
            assert (Pos(0, 0, dz) * rod & ball).volume == 0
        assert (Pos(0, 0, t / 2) * rod & ball).volume > 1      # halfway, the ball rides on the land


def test_shift_mechanism_moves_clear_in_every_gear():
    """Each gear's motion (shifter.shifts), checked by calculation where the shapes are simple (rod and shaft ends in
    their bores, forks against the gears beside their sleeves) and exactly only for the small parts that move close
    together (the selected arm's tip through the interlock block, the selector arms against each other)."""
    from conftest import drivetrain_group
    from build123d import Pos, Rot
    from drivetrain import clutch_housing, gearbox, shifter, transmission_case
    spec, g, gb = shifter.load(), shifter.geometry(), gearbox.load()
    L, G = spec["layout"], gearbox.geometry(gb)
    t_max = max(g["travel"].values())
    plate_front = clutch_housing.load()["adapter_plate"]["z_mm"][0]
    zb0, zb1 = transmission_case.load()["case"]["bulkhead"]["z_mm"]
    for k, r in L["fork_rods"].items():                    # rods: through the plate, into the bulkhead's blind bores
        z0, z1 = r["z"]
        assert z0 - g["travel"][k] > plate_front + 0.5 and (k == "R" or (zb0 < z1 + g["travel"][k] < -23 - 0.5))
    assert L["striking_rod"]["z"][0] - t_max > -314 + 0.5                         # its blind bore in the plate
    assert L["shifter_arm_shaft"]["z"][0] - t_max > L["shifter_arm_shaft"]["z"][0] - 8 + 0.5 and L["shifter_arm_shaft"]["z"][0] + t_max < zb1
    C = spec["selector"]                                   # the selector arms slide past the spring's support
    assert C["no2_z"][0] - t_max > C["support"]["z"][1] + 0.5 and C["slot_block"]["z"][0] > L["striking_rod"]["z"][1]
    F = spec["forks"]
    for k, sl in g["sleeves"].items():                     # a fork's yoke, slid, against the gears on its sleeve's shaft
        lo, hi = sl["c"] - F["yoke_thickness"] / 2 - g["travel"][k], sl["c"] + F["yoke_thickness"] / 2 + g["travel"][k]
        for gear in G["gears"].values():
            tip = gear["m"] * (gear["z"] / 2 + 1 + gear["x"])
            if math.dist(gear["at"], sl["at"]) < 1 and tip > sl["ro"] + 0.5:
                assert gear["face"][1] < lo or gear["face"][0] > hi, (k, gear["face"])
    by = {p.label: p for g_ in ("shifter", "gear_lever") for p in drivetrain_group(g_)}
    for gear in shifter.shifts():
        posed = {**by, **shifter.posed(by, gear)}
        k = shifter.GEAR_KEY[gear].lower()
        block = "shifter_reverse_interlock_block" if k == "r" else "shifter_interlock_block"
        pairs = [(f"shifter_arm_{k}", block), ("shifter_selector_arm_1", "shifter_selector_arm_2"),
                 ("shifter_selector_arm_1", "shifter_reverse_check_plunger"), ("shift_lever_joint", "shift_lever_rod"),
                 ("shift_lever", "shift_lever_stay"), ("shift_lever", "shift_lever_boss"), ("shift_lever_rod", "shift_lever_stay"),
                 ("shift_lever_rod", "shift_lever_reverse_check_cable"), ("shift_lever_knob", "shift_lever_slider"),
                 ("shifter_reverse_check_shaft", "shifter_reverse_check_interlock_plunger"),
                 ("shifter_reverse_check_interlock_plunger", "shifter_reverse_check_plunger")]
        for a_, b_ in pairs:
            assert (posed[a_] & posed[b_]).volume < 0.05, (gear, a_, b_)


def test_shift_lever_parts_are_valid_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import shifter
    parts = drivetrain_group("gear_lever")
    assert all(p.is_valid and len(p.solids()) == 1 for p in parts)
    for p in parts:
        assert any(p.label.startswith(k) for k in shifter.COLOURS) and any(p.label.startswith(k) for k in shifter.EVIDENCE), p.label
    assert overlaps(["gear_lever"], ["shifter", "extension", "transfer_driven", "propshaft"]) == []


def test_reverse_check_lets_reverse_in_only_with_the_cable_pulled():
    """At the 5th-6th gate No. 1's leg meets the plunger; going on to reverse pushes it up, which the interlock plunger
    (in the plunger's groove, held by the cam) stops unless the shaft has turned (the cable): then the interlock plunger
    backs off out of the groove (6MT-15, 6MT-16)."""
    from conftest import drivetrain_group
    from build123d import Pos
    from drivetrain import shifter
    spec, rc = shifter.load(), shifter.reverse_check_geometry()
    by = {p.label: p for p in drivetrain_group("shifter")}
    P = spec["reverse_check"]["plunger"]
    assert rc["push"] > P["groove_r"] + 0.3 and rc["retreat"] > P["groove_r"] + 0.3    # the plunger must leave, and can
    ip, plunger = by["shifter_reverse_check_interlock_plunger"], by["shifter_reverse_check_plunger"]
    assert (Pos(0, rc["push"], 0) * plunger & ip).volume > 1                          # pushed without the cable: blocked
    assert (Pos(0, rc["push"], 0) * plunger & Pos(0, 0, rc["retreat"]) * ip).volume < 0.05
    leg_56 = shifter.posed(by, "5")["shifter_selector_arm_1"]
    assert (leg_56 & plunger).volume < 0.05 and (Pos(0, -2 * P["clear"], 0) * plunger & leg_56).volume > 0   # touching, about
    extension = {p.label: p for p in drivetrain_group("extension")}["extension_case"]
    for gear in "R5":                                       # posed, the leg and plunger stay clear of the case
        posed = shifter.posed(by, gear)
        for lab in ("shifter_selector_arm_1", "shifter_reverse_check_plunger", "shifter_reverse_check_shaft"):
            assert (posed.get(lab, by[lab]) & extension).volume < 0.5, (gear, lab)


# ---- chassis, first pass (specs/chassis_2004_2005.yaml) ------------------------------------------------------------------

def test_chassis_datum_points_reproduce_the_documented_diagonals():
    """BS-13: the points solved from their spacing across, heights and spacing along give every documented diagonal."""
    import numpy as np
    from drivetrain import chassis
    spec = chassis.load()
    D = chassis.datum(spec)
    for a, sa, b, sb, d in spec["datum"]["diagonals"]:
        assert float(np.linalg.norm(chassis.point(D, a, sa) - chassis.point(D, b, sb))) == pytest.approx(d, abs=3), (a, b)


def test_chassis_parts_are_valid_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import chassis
    for g in ("body", "chassis_mounts"):
        for p in drivetrain_group(g):
            assert p.is_valid and (len(p.solids()) == 1 or any(k in p.label for k in ("bolt", "nuts"))), p.label
            assert any(p.label.startswith(k) for k in chassis.COLOURS) and any(p.label.startswith(k) for k in chassis.EVIDENCE), p.label
    near = ["gearbox", "shifter", "gear_lever", "transmission", "front_housing", "extension", "transfer_driven", "propshaft", "rear_diff",
            "rear_diff_housing", "front_diff", "front_drive_shafts", "rear_drive_shafts", "front_wheels", "rear_wheels",
            "front_suspension", "rear_suspension", "clutch", "case", "front_output", "rear_output", "body_shell"]
    assert overlaps(["body", "chassis_mounts"], near) == []


def test_chassis_sits_where_the_suspension_and_the_documented_heights_put_it():
    """By calculation: the struts' tops (now the towers' plates) at the documented tower heights; (83) and (88) over the
    links' mounts along the car; the front arch lip (FS-7, 386 above the wheel's centre) under the documented tower."""
    from drivetrain import chassis, suspension, wheels
    spec, sus, wsp = chassis.load(), suspension.load(), wheels.load()
    F, D = chassis.frame(spec), chassis.datum(spec)
    for axle, k in (("front", "90"), ("rear", "91")):
        m = sus["strut"][axle]["mount"]
        for side in ("left", "right"):
            C = wheels.corner(axle, side, wsp)
            K, T, a, fb = wheels.strut_axis(C, wsp)
            top = chassis.to_body(F, T + (m["height_mm"] / 2 + 0.2 + spec["body"]["towers"][axle]["plate"]) * a)
            assert top[1] == pytest.approx(D[k]["h"], abs=25), (axle, side, top[1])
    rp = sus["front_link"]["rear_pivot"]
    for side in ("left", "right"):
        Rp = chassis.to_body(F, wheels.corner("front", side, wsp)["pt"](*rp["at"]))
        assert Rp[2] == pytest.approx(D["83"]["l"], abs=20)
    lt = sus["rear_links"]["lateral"]
    C = wheels.corner("rear", "left", wsp)
    eyes = [chassis.to_body(F, C["pt"](lt["inner_t_mm"], lt["inner_u_mm"], f)) for f in (lt["front_f_mm"][1], lt["rear_f_mm"][1])]
    assert (eyes[0][2] + eyes[1][2]) / 2 == pytest.approx(D["88"]["l"], abs=20)
    W = chassis.to_body(F, wheels.corner("front", "left", wsp)["pt"](0, 0, 0))
    assert W[1] + 386 < D["90"]["h"] - 50              # the arch lip well under the tower's top


def test_body_shell_datum_points_reproduce_the_documented_distances():
    """BS-14 to BS-20: the upper body's points, solved from their distances (anchored on BS-13's), give every one."""
    from drivetrain import body_shell
    for a, b, d, got in body_shell.distance_errors():
        assert got == pytest.approx(d, abs=1.0), (a, b, d, got)


def test_body_shell_parts_are_valid_and_clear():
    from conftest import drivetrain_group, overlaps
    from drivetrain import body_shell, chassis
    for p in drivetrain_group("body_shell"):
        assert p.is_valid and len(p.solids()) == 1, p.label
        assert any(p.label.startswith(k) for k in body_shell.COLOURS) and any(p.label.startswith(k) for k in body_shell.EVIDENCE), p.label
    near = ["gearbox", "shifter", "gear_lever", "transmission", "front_housing", "extension", "transfer_driven", "propshaft", "rear_diff",
            "rear_diff_housing", "front_diff", "front_drive_shafts", "rear_drive_shafts", "front_wheels", "rear_wheels",
            "front_suspension", "rear_suspension", "clutch", "case", "front_output", "rear_output", "body", "chassis_mounts"]
    assert overlaps(["body_shell"], near) == []
    well, hole = body_shell.load()["spare_well"], chassis.load()["body"]["rear_floor"]["spare_hole"]
    assert (well["l"], well["r"]) == (hole["l"], hole["r"])         # the rear floor's hole is the well's


def test_body_shell_panels_carry_their_datum_points():
    """By calculation (point to part): each documented hole on the panel that carries it (the hole's own place from
    the distances; the panels' sheet and section estimated round it)."""
    from build123d import Vector
    from conftest import drivetrain_group
    from drivetrain import body_shell, chassis
    F, P = chassis.frame(), body_shell.solve()
    parts = {p.label: p for p in drivetrain_group("body_shell")}
    on = {"1": "radiator_panel", "2": "fender_rail_right", "3": "fender_rail_right", "4": "fender_rail_right", "10": "cowl",
          "12": "front_pillar_right", "20": "side_right", "21": "side_right", "24": "roof", "50": "roof", "51": "rear_pillar_right",
          "60": "parcel_shelf", "62": "centre_pillar_right", "63": "rear_pillar_inner_right", "66": "bulkhead", "69": "rear_panel",
          "70": "roof_rail_right", "73": "rear_wheelhouse_right", "74": "front_pillar_inner_right", "76": "rear_panel"}
    for k, lab in on.items():
        for s, side in ((1, "right"), (-1, "left")):
            q = chassis.to_model(F, body_shell.point(P, k, s))
            name = "shell_" + lab.replace("right", side)
            assert parts[name].distance_to(Vector(*map(float, q))) <= 10, (k, name)
