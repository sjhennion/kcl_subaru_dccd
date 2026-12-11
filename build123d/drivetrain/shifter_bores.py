"""Where the shift and select mechanism (shifter.py) runs in the castings: the holes the adapter plate, the transmission
case's bulkhead and the extension case need for it. From specs/shifter_layout_2004_2005.yaml alone, so the castings
do not depend on how the mechanism's parts are drawn (the shifter's own spec)."""
from pathlib import Path

import yaml
from build123d import Align, Box, Cylinder, Pos, Rot, Solid

SPEC = Path(__file__).resolve().parent.parent / "specs" / "shifter_layout_2004_2005.yaml"   # this file only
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


def reverse_check_axes(spec: dict | None = None) -> dict:
    """The reverse check's axes: the plunger's (x, z), the groove's height, the interlock plunger's ends along Z, the
    shaft's (y, z) where its cam meets the interlock plunger."""
    R = (spec or load())["reverse_check"]
    P, I, Sh = R["plunger"], R["interlock_plunger"], R["shaft"]
    z_tip = P["z"] + P["d"] / 2 + I["d"] / 2 - P["groove_r"]       # the interlock plunger's rounded tip, in the groove
    z_back = z_tip + I["length"]
    return {"x": P["x"], "z": P["z"], "gy": P["groove_y"], "ip_z": (z_tip, z_back), "shaft_yz": (P["groove_y"], z_back + Sh["cam_r"])}


def reverse_check_housing(spec: dict | None = None):
    """The extension case's boss for the reverse check, and the holes in it: (solid to add, solids to cut)."""
    spec = spec or load()
    R, ax = spec["reverse_check"], reverse_check_axes(spec)
    H, P, I, Sh, Pl = R["housing"], R["plunger"], R["interlock_plunger"], R["shaft"], R["plug"]
    (x0, x1), (y0, y1), (z0, z1) = H["x"], H["y"], H["z"]
    x, z, gy = ax["x"], ax["z"], ax["gy"]
    sy, sz = ax["shaft_yz"]
    along_y = lambda ya, yb, r: Pos(x, ya, z) * Rot(-90, 0, 0) * Cylinder(r, yb - ya, align=MIN)
    body = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0) + along_y(y0, H["plug_to_y"], Pl["d"] / 2 + 3)
    yb = H["plug_to_y"] - 4
    cuts = [along_y(y0 - 20, yb, P["d"] / 2 + 0.1), along_y(yb, H["plug_to_y"] + 1, Pl["d"] / 2 + 0.05),
            _cyl(x, gy, z, sz, I["d"] / 2 + 0.1),
            Pos(x0 - 1, sy, sz) * Rot(0, 90, 0) * Cylinder(Sh["cam_r"] + 1.4, x1 - 1.5 - x0, align=MIN)]   # blind; room for the cam's corners
    return body, cuts


def extension_cuts(spec: dict | None = None) -> list[Solid]:
    """Holes in the extension case's rear wall for the gear lever's bracket bolts."""
    B = (spec or load())["lever"]["bracket"]
    (fx0, fx1), (fy0, fy1) = B["foot"]["x"], B["foot"]["y"]
    return [_cyl((fx0 + fx1) / 2 - 3, yb, 148, 164, 4.05) for yb in (fy0 + 6, fy1 - 6)]
