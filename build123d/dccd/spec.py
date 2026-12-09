"""Load the YAML spec and derive values that depend on several entries."""
from functools import lru_cache
from pathlib import Path

import yaml

SPEC_PATH = Path(__file__).resolve().parent.parent / "specs" / "dccd.yaml"


@lru_cache
def load(path: Path = SPEC_PATH) -> dict:
    spec = yaml.safe_load(path.read_text(encoding="utf-8"))
    _derive(spec)
    return spec


def interface(spec: dict, part: dict) -> dict:
    return spec["interfaces"][part["spline"]]


def _derive(spec: dict) -> None:
    """Values that the KCL computed in constants.kcl, now computed from interfaces."""
    h = spec["parts"]["housing"]
    s = spec["interfaces"][h["spline"]]
    groove_tip_r = s["bottom_land_r"] + s["lug_height"]
    h["inner_r"] = groove_tip_r + h["smooth_bore_clearance"]
    h["outer_r"] = h["inner_r"] + h["wall_thickness"]
