"""Checks that turn the spec into a 'mathematical record': if a number changes
and two parts stop fitting, a test fails."""
import pytest

from dccd.assembly import dccd_assembly
from dccd.parts.clutch_plates import clutch_plate_front_inner, clutch_plate_front_outer
from dccd.parts.housing import housing
from dccd.spec import load

SPEC = load()
PARTS = [clutch_plate_front_outer, clutch_plate_front_inner, housing]


@pytest.mark.parametrize("build", PARTS, ids=lambda f: f.__name__)
def test_part_is_one_valid_solid(build):
    part = build()
    assert part.is_valid
    assert len(part.solids()) == 1


@pytest.mark.parametrize("name", list(SPEC["interfaces"]))
def test_spline_lugs_fit_their_pitch(name):
    # The KCL assert(360, isEqualTo = arc_deg_single * lug_count).
    s = SPEC["interfaces"][name]
    assert s["arc_bottom_deg"] * s["lug_count"] < 360
    assert s["arc_top_deg"] <= s["arc_bottom_deg"]


def test_outer_plates_slide_in_through_the_smooth_bore():
    h = SPEC["parts"]["housing"]
    plate = clutch_plate_front_outer()
    plate_max_r = max(plate.bounding_box().max.X, plate.bounding_box().max.Y)
    assert plate_max_r < h["inner_r"]


def test_pack_fits_inside_the_spline_depth():
    pack = SPEC["clutch_pack"]
    length = len(pack["sequence"]) * pack["plate_pitch"]
    smooth = SPEC["parts"]["housing"]["smooth_bore_depth"]
    assert length <= SPEC["parts"]["housing"]["spline_depth"] - smooth


def test_no_plate_intersects_the_housing():
    asm = dccd_assembly()
    h, pack = asm.children
    for plate in pack.children:
        overlap = h & plate
        vol = overlap.volume if overlap else 0.0
        assert vol < 1e-3, f"{plate.label} overlaps housing by {vol:.3f} mm^3"


def test_plates_do_not_touch_each_other():
    plates = dccd_assembly().children[1].children
    for a, b in zip(plates, plates[1:]):
        assert a.bounding_box().max.Z <= b.bounding_box().min.Z or \
               b.bounding_box().max.Z <= a.bounding_box().min.Z
