"""2004-2005 DCCD layout model: documented facts and physical consistency."""
from math import cos, hypot, radians, sin

import pytest

from dccd.dccd_0405 import parts as P
from dccd.dccd_0405.assembly import groups
from dccd.dccd_0405.layout import load, planetary

from conftest import dccd_build                                # noqa: E402
from dccd.dccd_0405 import details as D                       # noqa: E402

SPEC, GROUPS, OUTPUTS = dccd_build()   # built once per test process (placing copies them, so sharing is safe)
PL = planetary(SPEC)
ALL = [p for g in GROUPS.values() for p in g] + [p for v in OUTPUTS.values() for p in v]
# The slow pairwise checks are split into chunks so pytest-xdist can spread them over cores
# (python -m pytest -n auto tests); without xdist they simply run one after another.
CHUNKS = 8


def _boxes_touch(a, b):
    ba, bb = a.bounding_box(), b.bounding_box()
    return not (ba.min.X > bb.max.X or bb.min.X > ba.max.X or ba.min.Y > bb.max.Y or bb.min.Y > ba.max.Y
                or ba.min.Z > bb.max.Z or bb.min.Z > ba.max.Z)


def _threaded(a, b):
    """Screw threads cut into their tapped hole by design; checked separately."""
    labels = {a.label, b.label}
    return "carrier_rear" in labels and any(l.startswith("carrier_screw") for l in labels)


def test_documented_counts():
    # sm_6mt 6MT-2: 6 pinions, 1 sun, 1 internal gear. trb_203 p85: 3 balls.
    # blingstrom teardown: 12 LSD plates on a 2004-2005 USDM DCCD.
    assert len([p for p in ALL if p.label.startswith(("pinion_inner", "pinion_outer"))]) == 6
    assert len([p for p in ALL if p.label.startswith("pinion_pin_")]) == 6
    assert len([p for p in ALL if p.label.startswith("cam_ball_")]) == 3
    assert len([p for p in ALL if p.label.startswith("lsd_clutch_")]) == 12


def test_tooth_counts_give_the_documented_split():
    # Double-pinion, ring input: front (sun) share = Zs/Zr; documented 35:65.
    assert PL.front_share == pytest.approx(SPEC["planetary"]["front_share_documented"], abs=0.006)


def test_double_pinion_assembly_condition():
    # Equally spaced pinion pairs need (Zr - Zs) divisible by the number of pairs.
    assert (PL.ring_teeth - PL.sun_teeth) % PL.pairs == 0


def test_gears_share_one_module():
    m = PL.module_px
    assert PL.sun_pitch_r == pytest.approx(PL.sun_teeth * m / 2)
    assert PL.ring_pitch_r == pytest.approx(PL.ring_teeth * m / 2)
    assert PL.pinion_pitch_r == pytest.approx(PL.pinion_teeth * m / 2)


def test_pinion_pairs_mesh():
    pins = P._pin_positions(SPEC)
    for k in range(0, len(pins), 2):
        (a1, r1, _), (a2, r2, _) = pins[k], pins[k + 1]
        d = hypot(r1 * cos(radians(a1)) - r2 * cos(radians(a2)),
                  r1 * sin(radians(a1)) - r2 * sin(radians(a2)))
        assert d == pytest.approx(2 * PL.pinion_pitch_r, rel=1e-6)


def test_each_pinion_meshes_only_its_partner_gear():
    # Inner pinions reach the sun but not the ring; outer pinions the reverse.
    assert PL.inner_center_r - PL.pinion_pitch_r == pytest.approx(PL.sun_pitch_r)
    assert PL.inner_center_r + PL.pinion_pitch_r < PL.ring_pitch_r
    assert PL.outer_center_r + PL.pinion_pitch_r == pytest.approx(PL.ring_pitch_r)
    assert PL.outer_center_r - PL.pinion_pitch_r > PL.sun_pitch_r


def test_neighbouring_pairs_do_not_clash():
    pins = P._pin_positions(SPEC)
    xy = [(r * cos(radians(a)), r * sin(radians(a))) for a, r, _ in pins]
    for i in range(len(xy)):
        for j in range(i + 1, len(xy)):
            if j == i + 1 and i % 2 == 0:
                continue  # meshing partners
            d = hypot(xy[i][0] - xy[j][0], xy[i][1] - xy[j][1])
            assert d > 2 * PL.pinion_pitch_r


@pytest.mark.parametrize("k", range(CHUNKS))
def test_all_parts_valid(k):
    bad = [p.label for p in ALL[k::CHUNKS] if not p.is_valid]
    assert bad == []


@pytest.mark.parametrize("k", range(CHUNKS))
def test_no_two_parts_overlap(k):
    for i, a in enumerate(ALL):
        if i % CHUNKS != k:
            continue
        for b in ALL[i + 1:]:
            if not _boxes_touch(a, b) or _threaded(a, b):
                continue
            x = a & b
            v = x.volume if x else 0.0
            assert v < 0.01, f"{a.label} overlaps {b.label} by {v:.2f} mm^3"


# --- involute gear meshing -----------------------------------------------------------------

def test_all_pairs_call_for_the_same_ring_phase():
    # With equally spaced pairs the ring can only be assembled if every outer pinion
    # wants the ring in the same rotational phase.
    from dccd.dccd_0405.parts import gear_data
    from dccd.gears import mesh_phase_internal
    g = gear_data(SPEC)
    pitch = 360 / PL.ring_teeth
    phases = [mesh_phase_internal(PL.ring_teeth, PL.pinion_teeth, ph, __import__("math").degrees(
        __import__("math").atan2(c[1], c[0]))) % pitch for c, ph, kind, _ in g["pins"] if kind == "outer"]
    assert max(phases) - min(phases) == pytest.approx(0, abs=1e-6)


def test_the_overlap_check_would_catch_a_mis_phased_pinion():
    # Turn one pinion half a tooth: its teeth must now collide with the sun.
    from build123d import Pos
    from dccd.dccd_0405.parts import gear_data, sun_gear
    from dccd.gears import external
    g = gear_data(SPEC)
    (cx, cy), phase, kind, _ = g["pins"][0]
    bad = Pos(cx, cy, 0) * external(PL.pinion_teeth, g["m"], 30, 40, g["form"], g["backlash"],
                                    phase + 180 / PL.pinion_teeth)
    assert (sun_gear(SPEC) & bad).volume > 1.0


# --- carrier detail --------------------------------------------------------------------------

def test_screws_only_engage_their_threads():
    # The overlap between a screw and the carrier must lie in the web (none at the head or in
    # the plate's clearance hole) and be no larger than the thread band between minor and major
    # diameter over the engaged length.
    from math import pi
    from build123d import Align, Box, Pos
    from dccd.dccd_0405.layout import Px
    px, c = Px(SPEC), SPEC["carrier"]
    zf0, zf1 = px.z(c["front_plate"][0]), px.z(c["front_plate"][1])
    carrier = next(p for p in ALL if p.label == "carrier_rear")
    for s in (p for p in ALL if p.label.startswith("carrier_screw")):
        x = carrier & s
        plate_zone = Pos(0, 0, zf0 - 5) * Box(300, 300, zf1 - zf0 + 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
        assert (x & plate_zone).volume < 1e-3, f"{s.label}: head or shank hits the front plate"
        engaged = s.bounding_box().max.Z - zf1
        major, minor = 4.0 / 2, 3.141 / 2                    # M4-0.7: major and basic minor diameters
        assert 0 < x.volume <= pi * (major ** 2 - minor ** 2) * engaged * 1.05


def test_tapped_holes_have_web_material_around_them():
    from dccd.dccd_0405.carrier import screw_positions
    from dccd.dccd_0405.carrier import annulus
    from build123d import Pos
    from dccd.dccd_0405.layout import Px
    px, c = Px(SPEC), SPEC["carrier"]
    z0, z1 = px.z(c["front_plate"][1]), px.z(c["front_plate"][1]) + 5
    carrier = next(p for p in ALL if p.label == "carrier_rear")
    for x, y, _ in screw_positions(SPEC):
        wall = Pos(x, y, 0) * annulus(z0, z1, 3.3 / 2 + 0.01, 3.3 / 2 + 1.5)   # 1.5 mm of wall
        assert (carrier & wall).volume == pytest.approx(wall.volume, rel=0.02)


def test_lsd_outer_plates_sit_in_the_carrier_drum_slots():
    # Tabs reach past the drum's inner radius, so without slots they would collide;
    # the overlap test passing proves they sit in slots.
    from dccd.dccd_0405.layout import Px
    px = Px(SPEC)
    tab_r = px.r(SPEC["clutches"]["lsd"]["outer_plate_tab_r_px"])
    assert tab_r > px.r(SPEC["carrier"]["drum"]["r_px"][0])


# --- case, cap and electromagnet detail ---------------------------------------------------------

def test_new_detail_parts_exist():
    labels = {p.label for p in ALL}
    for name in ("top_cap", "snap_ring", "yoke_stopper", "coil_lead", "armature"):
        assert name in labels


def test_snap_ring_sits_in_its_groove():
    # The ring reaches past the case bore, so it only clears the case if the groove is there
    # (the overlap test checks the clearance).
    from dccd.dccd_0405.layout import Px
    px = Px(SPEC)
    ring_r = SPEC["rings"]["snap_ring"]["r_px"][1]
    bore_r = SPEC["rings"]["differential_case"]["rings"][0][2]
    assert ring_r > bore_r


def test_top_cap_tabs_sit_in_the_case_rim_slots():
    tab_r = SPEC["rings"]["top_cap"]["tabs"]["r_px"]
    bore_r = SPEC["rings"]["differential_case"]["rings"][0][2]
    assert tab_r > bore_r                                       # tabs reach into the rim
    assert SPEC["rings"]["top_cap"]["tabs"]["count"] == SPEC["rings"]["differential_case"]["rim_slots"]


def test_carrier_is_two_pieces_joined_by_the_screws():
    labels = {p.label for p in ALL}
    assert {"carrier_front", "carrier_rear"} <= labels
    assert "planetary_carrier" not in labels


# --- facts from the teardown videos (docs/video_evidence) ----------------------------------------

def test_pin_layout_matches_the_video_measurement():
    # LoJvThX5nyk 04:22.5: 49.6 deg within a pair, inner/outer pin radius 0.922.
    assert PL.pair_angle_deg == pytest.approx(49.6, abs=2.0)
    assert PL.inner_center_r / PL.outer_center_r == pytest.approx(0.922, abs=0.02)


def test_pinion_tips_clear_the_gears_they_do_not_mesh():
    # Outer pinions pass the sun without meshing; inner pinions pass the ring.
    from dccd.dccd_0405.parts import gear_data, pinion_form
    g = gear_data(SPEC)
    m, add = PL.module_px, pinion_form(SPEC, g).addendum
    tip = PL.pinion_pitch_r + add * m
    assert PL.outer_center_r - tip > PL.sun_pitch_r + m + 0.1 * m
    assert PL.inner_center_r + tip < PL.ring_pitch_r - m - 0.1 * m


def test_lsd_plate_on_the_carrier_is_an_outer_plate():
    lsd = sorted((p for p in ALL if p.label.startswith("lsd_clutch_")), key=lambda p: p.bounding_box().max.Z)
    assert "outer" in lsd[-1].label                 # highest z = against the carrier front plate


def test_lsd_pack_agrees_with_the_rule_measurement():
    # bohp6JDQqv0 03:06: 12 plates = 16.6 +-0.3 mm. A check on the scale estimate, not an input.
    from dccd.dccd_0405.layout import mm_per_px
    c = SPEC["clutches"]["lsd"]
    pack = (c["outer_plates"] + c["inner_plates"]) * c["plate_thickness_px"] * mm_per_px(SPEC)
    assert pack == pytest.approx(16.6, abs=1.0)


def test_top_cap_and_its_gear_are_separate_parts():
    labels = {p.label for p in ALL}
    assert {"top_cap", "oil_pump_drive_gear"} <= labels
    assert SPEC["rings"]["top_cap"]["holes"]["count"] == 4
    assert SPEC["rings"]["oil_pump_drive_gear"]["gear"]["hand"] == "left"


# --- viewer explode sliders ----------------------------------------------------------------------

@pytest.mark.parametrize("k", range(CHUNKS))
def test_explode_parts_never_adds_overlaps(k):
    # "Explode parts" at a large setting, with the first Explode at zero (the worst case):
    # the parts are placed exactly as the viewer places them, and no two may collide
    # (screw threads in their tapped holes excepted, as in the assembled check).
    from dccd.dccd_0405.explode import place
    moved = place({**GROUPS, **OUTPUTS}, explode=0.0, detail=4.0, spread=0.0)
    for i, a in enumerate(moved):
        if i % CHUNKS != k:
            continue
        for b in moved[i + 1:]:
            if not _boxes_touch(a, b) or _threaded(a, b):
                continue
            if {a.label, b.label} == {"snap_ring", "differential_case"}:
                continue   # a snap ring is squeezed to come out of its groove; the viewer slides it rigidly
            x = a & b
            v = x.volume if x else 0.0
            assert v < 0.01, f"{a.label} overlaps {b.label} by {v:.2f} mm^3 when exploded"


def test_explode_chain_preserves_gaps_between_assemblies():
    # The part of each link nearest its neighbour moves exactly as far as the neighbour's
    # nearest part, so the gap between them stays the same.
    from dccd.dccd_0405.explode import EXPLODE_CHAIN, chain_of, chain_shifts, part_motion
    d = {}
    for g, parts in GROUPS.items():
        for p in parts:
            m, c = part_motion(p.label, p), chain_of(p.label, g)
            if c and "detail" in m:
                d.setdefault(c, []).append(m["detail"])
    sh = chain_shifts(d)
    lo = {k: sh[k] + min([0.0, *d.get(k, [])]) for k in EXPLODE_CHAIN}
    hi = {k: sh[k] + max([0.0, *d.get(k, [])]) for k in EXPLODE_CHAIN}
    for front, back in zip(EXPLODE_CHAIN, EXPLODE_CHAIN[1:]):
        assert hi[front] == pytest.approx(lo[back])


# --- mechanism simulation (sim/) ---------------------------------------------------------------

def _claimed_elsewhere():
    """Part labels that another drivetrain component's bodies list (the transfer drive gear, built with
    the DCCD but a body of sim/components/transfer_gears.json)."""
    import json
    from pathlib import Path
    doc = json.loads((Path(__file__).parents[1] / "sim" / "components" / "transfer_gears.json").read_text())
    return {e for b in doc["bodies"] for e in b.get("parts", [])}


def test_every_part_belongs_to_a_simulation_body():
    from dccd.dccd_0405.sim_data import body_of
    other = _claimed_elsewhere()
    assert [p.label for p in ALL if body_of(p.label, SPEC) is None and p.label not in other] == []
    assert "transfer_drive_gear" in other


def _component_file():
    import json
    from pathlib import Path
    return json.loads((Path(__file__).parents[1] / "sim" / "components" / "dccd_2004_2005.json").read_text())


def test_committed_component_matches_the_model():
    # sim/components/dccd_2004_2005.json is what every engine runs; build_viewer.py rewrites it.
    # If this fails after a model change: rebuild, then review and regenerate the conformance
    # vectors (node sim/tools/make_conformance.js), since engines are held to them.
    import json
    from dccd.dccd_0405.sim_data import component
    want = json.loads(json.dumps(component(SPEC, ALL)))
    have = _component_file()

    def same(a, b, where=""):
        if isinstance(a, dict):
            assert a.keys() == b.keys(), where
            for k in a:
                same(a[k], b[k], f"{where}.{k}")
        elif isinstance(a, list):
            assert len(a) == len(b), where
            for i, (x, y) in enumerate(zip(a, b)):
                same(x, y, f"{where}[{i}]")
        elif isinstance(a, float):
            assert b == pytest.approx(a, rel=1e-6, abs=1e-12), where
        else:
            assert a == b, where
    same(want, have)


def test_component_follows_the_schema():
    import json
    from pathlib import Path
    jsonschema = pytest.importorskip("jsonschema")
    schema = json.loads((Path(__file__).parents[1] / "sim" / "schema" / "drivetrain-component.schema.json").read_text())
    jsonschema.validate(_component_file(), schema)


def test_simulated_motion_keeps_the_gears_meshed():
    # The simulation turns each member by its angle (pinions also about their own pins, as the
    # viewer does). Posed at arbitrary angles, no two gears may interfere.
    from math import degrees
    from build123d import Pos, Rot
    k, e = PL.sun_teeth / PL.ring_teeth, PL.sun_teeth / PL.pinion_teeth
    a, b = -1.3, 2.2                                       # sun and carrier angles, rad
    th = {"pinion_inner": -e * (a - b), "pinion_outer": e * (a - b)}
    by = {p.label: p for p in ALL}
    sun = Rot(0, 0, degrees(a)) * by["sun_gear"]
    case = Rot(0, 0, degrees(k * a + (1 - k) * b)) * by["differential_case"]
    posed = []
    for p in ALL:
        if p.label.startswith(("pinion_inner", "pinion_outer")):
            c = p.center()
            spin = th["pinion_inner" if p.label.startswith("pinion_inner") else "pinion_outer"]
            posed.append(Rot(0, 0, degrees(b)) * (Pos(c.X, c.Y, 0) * (Rot(0, 0, degrees(spin)) * (Pos(-c.X, -c.Y, 0) * p))))
    for i, q in enumerate(posed):
        for other in [sun, case] + posed[i + 1:]:
            x = q & other
            assert (x.volume if x else 0) < 0.01


def test_simulation_physics():
    # The simulation's own tests (node): the generic engine, the DCCD's physics (35:65 split,
    # capacity chain, power balance) and the conformance vectors every engine must reproduce.
    import shutil
    import subprocess
    from pathlib import Path
    node = shutil.which("node") or ("/opt/node22/bin/node" if Path("/opt/node22/bin/node").exists() else None)
    if not node:
        pytest.skip("node is not installed")
    tests = sorted(str(f) for f in (Path(__file__).parents[1] / "sim" / "test").glob("*.test.js"))
    r = subprocess.run([node, "--test", *tests], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-2000:]


def test_part_to_body_rule_matches_the_spec():
    # SPEC.md section 8: a label belongs to the body with the longest matching entry.
    from dccd.dccd_0405.sim_data import body_of
    doc, other = _component_file(), _claimed_elsewhere()
    for p in ALL:
        if p.label in other:
            continue
        hits = [(len(e), b["id"]) for b in doc["bodies"] for e in b.get("parts", []) if p.label.startswith(e)]
        assert hits, p.label
        assert max(hits)[1] == body_of(p.label, SPEC), p.label


def test_2d_sections_show_the_planetary_and_the_clutch_packs():
    # The 2D page draws these: the end view must cut every gear of the planetary (with teeth),
    # the side view both clutch packs and the coil.
    from dccd.dccd_0405.sections import section
    end = {p["id"]: p for p in section(ALL, "end", SPEC_END_Z())}
    for gear in ["sun_gear", *[f"pinion_{k}_{i}" for k in ("inner", "outer") for i in (1, 2, 3)], "differential_case"]:
        assert gear in end, gear
    # Teeth: a toothed outline has many more points than a plain circle of the same size would need.
    assert max(len(r) for r in end["sun_gear"]["rings"]) > 20 * PL.sun_teeth / 2
    side = {p["id"] for p in section(ALL, "side")}
    assert {"coil", "armature", "pilot_clutch_hub"} <= side
    assert sum(i.startswith("lsd_clutch_") for i in side) == 12


def SPEC_END_Z():
    from dccd.dccd_0405.layout import Px
    px = Px(SPEC)
    x0, x1 = SPEC["planetary"]["pinion_x_px"]
    return (px.z(x0) + px.z(x1)) / 2
