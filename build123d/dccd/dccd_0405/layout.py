"""Pixel-to-mm conversion and the planetary geometry derived from the spec."""
from dataclasses import dataclass
from functools import lru_cache
from math import acos, degrees
from pathlib import Path

import yaml

SPEC = Path(__file__).resolve().parents[2] / "specs" / "dccd_2004_2005.yaml"


@lru_cache
def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


class Px:
    """Converts drawing pixels to model millimetres. Axis = +Z, front of the case at z=0."""

    def __init__(self, spec: dict):
        self.s = mm_per_px(spec)
        self.x0 = spec["scale"]["axial_origin_px"]

    def z(self, x_px: float) -> float:
        return (x_px - self.x0) * self.s

    def r(self, r_px: float) -> float:
        return r_px * self.s

    def ring(self, x0, x1, r0, r1):
        return self.z(x0), self.z(x1), self.r(r0), self.r(r1)


def mm_per_px(spec: dict) -> float:
    sc = spec["scale"]
    if "mm_per_px" in sc:
        return sc["mm_per_px"]
    return sc["module_mm"] / planetary(spec).module_px


@dataclass
class Planetary:
    """Double-pinion set. Radii in px. front_share = Zs/Zr for a ring-input double-pinion set."""
    sun_teeth: int
    ring_teeth: int
    pinion_teeth: int
    module_px: float
    pinion_pitch_r: float
    outer_center_r: float
    inner_center_r: float
    ring_pitch_r: float
    sun_pitch_r: float
    pair_angle_deg: float      # angle between the two pins of a pair, seen from the axis
    pairs: int

    @property
    def front_share(self) -> float:
        return self.sun_teeth / self.ring_teeth


def planetary(spec: dict) -> Planetary:
    """Ring size from the drawing; everything else from the tooth counts.

    ring pitch r = outer pin radius + pinion pitch r (drawing), module = ring
    pitch d / Zr. Pinion teeth: the spec's `pinion_teeth` if given, else the
    drawing's pinion size snapped to an integer.
    """
    p = spec["planetary"]
    zs, zr = p["sun_teeth"], p["ring_teeth"]
    rp_drawing = p["pinion_tip_d_px"] * p["pinion_pitch_over_tip"] / 2
    ring = p["outer_pinion_center_r_px"] + rp_drawing
    m = 2 * ring / zr
    zp = p.get("pinion_teeth") or round(2 * rp_drawing / m)
    rp = zp * m / 2
    sun = zs * m / 2
    ro, ri = ring - rp, sun + rp
    # The two pinions of a pair mesh: centre distance = 2 * pitch radius.
    c = (ro**2 + ri**2 - (2 * rp) ** 2) / (2 * ro * ri)
    return Planetary(zs, zr, zp, m, rp, ro, ri, ring, sun, degrees(acos(c)), p["pairs"])
