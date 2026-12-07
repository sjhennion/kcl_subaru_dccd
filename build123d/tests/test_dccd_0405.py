"""2004-2005 DCCD layout model: documented facts and physical consistency."""
from math import cos, hypot, radians, sin

import pytest

from dccd.dccd_0405 import parts as P
from dccd.dccd_0405.assembly import groups
from dccd.dccd_0405.layout import load, planetary

SPEC = load()
PL = planetary(SPEC)
ALL = [p for g in groups(SPEC).values() for p in g]


def test_documented_counts():
    # sm_6mt 6MT-2: 6 pinions, 1 sun, 1 internal gear. trb_203 p85: 3 balls.
    # blingstrom teardown: 12 LSD plates on a 2004-2005 USDM DCCD.
    assert len([p for p in ALL if p.label.startswith("pinion_")]) == 6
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


def test_pilot_plates_carry_the_user_lug_counts():
    # Outer pilot plates: 30 external lugs; inner: 50 internal grooves.
    # Each lug/groove adds side faces, so face counts grow with lug count.
    plates = [p for p in ALL if p.label.startswith("pilot_clutch_")]
    outer = [p for p in plates if "_outer_" in p.label]
    inner = [p for p in plates if "_inner_" in p.label]
    assert outer and inner
    assert all(len(p.solids()) == 1 for p in plates)
    assert len(outer[0].faces()) >= 30 * 3
    assert len(inner[0].faces()) >= 50 * 3


def test_all_parts_valid():
    assert all(p.is_valid for p in ALL)


def test_no_two_parts_overlap():
    for i, a in enumerate(ALL):
        for b in ALL[i + 1:]:
            x = a & b
            v = x.volume if x else 0.0
            assert v < 0.01, f"{a.label} overlaps {b.label} by {v:.2f} mm^3"
