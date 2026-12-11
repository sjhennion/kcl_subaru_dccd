"""Where the shift and select mechanism (shifter.py) runs in the castings: the holes the adapter plate, the transmission
case's bulkhead and the extension case need for it. From specs/shifter_2004_2005.yaml alone, so the castings do not
depend on how the mechanism's parts are drawn."""
from pathlib import Path

import yaml
from build123d import Align, Cylinder, Pos, Rot, Solid

SPEC = Path(__file__).resolve().parent.parent / "specs" / "shifter_2004_2005.yaml"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _cyl(x, y, z0, z1, r):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=MIN)


def plate_cuts(spec: dict | None = None) -> list[Solid]:
    """Holes in the adapter plate: the fork rods through it, the striking rod's front end, the detent plungers."""
    L, D = (spec or load())["layout"], (spec or load())["detent"]
    r = L["rod_d"] / 2 + 0.1
    out = [_cyl(*v["at"], -340, -280, r) for v in L["fork_rods"].values()]
    out.append(_cyl(*L["striking_rod"]["at"], -314, -280, L["striking_rod"]["d"] / 2 + 0.1))
    for k in ("12", "34", "56"):
        x, y = L["fork_rods"][k]["at"]
        out.append(Pos(x, y, D["z"]) * Rot(0, 90, 0) * Cylinder(D["plug"]["d"] / 2 + 0.05, 80, align=MIN))
    return out


def bulkhead_cuts(spec: dict | None = None) -> list[Solid]:
    """Bores in the transmission case's bulkhead: the forward fork rods' rear ends, the striking rod through it, the
    shifter arm shaft's front end (from behind)."""
    L = (spec or load())["layout"]
    r = L["rod_d"] / 2 + 0.1
    out = [_cyl(*L["fork_rods"][k]["at"], -60, -23, r) for k in ("12", "34", "56")]
    out.append(_cyl(*L["striking_rod"]["at"], -60, 0, L["striking_rod"]["d"] / 2 + 0.1))
    sh = L["shifter_arm_shaft"]
    out.append(_cyl(*sh["at"], sh["z"][0] - 8, 0, sh["d"] / 2 + 0.1))       # room to slide forward a whole travel
    return out


def arm_shaft_xy(spec: dict | None = None) -> tuple:
    return tuple((spec or load())["layout"]["shifter_arm_shaft"]["at"])
