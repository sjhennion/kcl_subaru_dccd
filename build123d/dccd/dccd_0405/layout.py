"""Pixel-to-mm conversion and the planetary geometry derived from the spec."""
from dataclasses import dataclass
from functools import lru_cache
from math import acos, degrees
from pathlib import Path

import yaml

SPEC = Path(__file__).resolve().parents[2] / "specs" / "dccd_2004_2005.yaml"


@lru_cache
def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text())


class Px:
    """Converts drawing pixels to model millimetres. Axis = +Z, front of the case at z=0."""

    def __init__(self, spec: dict):
        self.s = spec["scale"]["mm_per_px"]
        self.x0 = spec["scale"]["axial_origin_px"]

    def z(self, x_px: float) -> float:
        return (x_px - self.x0) * self.s

    def r(self, r_px: float) -> float:
        return r_px * self.s

    def ring(self, x0, x1, r0, r1):
        return self.z(x0), self.z(x1), self.r(r0), self.r(r1)


@dataclass
class Planetary:
    """Double-pinion set. Radii in px. front_share = Zs/Zr for a ring-input double-pinion set."""
    pinion_pitch_r: float
    outer_center_r: float
    inner_center_r: float
    ring_pitch_r: float
    sun_pitch_r: float
    pair_angle_deg: float      # angle between the two pins of a pair, seen from the axis
    pairs: int

    @property
    def front_share(self) -> float:
        return self.sun_pitch_r / self.ring_pitch_r


def planetary(spec: dict) -> Planetary:
    p = spec["planetary"]
    rp = p["pinion_tip_d_px"] * p["pinion_pitch_over_tip"] / 2
    ro = p["outer_pinion_center_r_px"]
    ring = ro + rp                       # outer pinion meshes the ring
    sun = p["front_share"] * ring        # documented split fixes the sun
    ri = sun + rp                        # inner pinion meshes the sun
    # The two pinions of a pair mesh: centre distance = 2 * pitch radius.
    c = (ro**2 + ri**2 - (2 * rp) ** 2) / (2 * ro * ri)
    return Planetary(rp, ro, ri, ring, sun, degrees(acos(c)), p["pairs"])
