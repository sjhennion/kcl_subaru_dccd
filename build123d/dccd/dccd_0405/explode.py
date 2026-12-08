"""How the viewer's explode sliders move parts, shared by build_viewer.py and the tests.

Sliders: Explode (assemblies apart, factor x mm), Explode parts (parts apart within each
assembly, chained so assemblies never run into each other), Spread (planetary gears outward).
The viewer (viewer/index.html, applyAll) implements the same arithmetic in JavaScript.
"""
from build123d import Location

from dccd.dccd_0405.assembly import EXPLODE

# Order of the assemblies along the axis, front to back, for the compounding part-explode.
EXPLODE_CHAIN = ["front_cover", "lsd_clutch", "planetary", "ball_cam", "pilot_clutch", "electromagnet", "rear_output",
                 "transfer_driven"]   # the transfer driven gear (drivetrain/transfer.py) moves with the drive gear
# The case shell encloses the packs and the planetary, so it cannot move as a block: it stays
# with the anchor, and the front cover (snap ring, top cap, washer) leads the chain instead.
FRONT_COVER = ("oil_pump_drive_gear", "snap_ring", "top_cap", "lsd_washer")


def chain_of(label, group):
    if label in FRONT_COVER:
        return "front_cover"
    if label == "differential_case" or group not in EXPLODE_CHAIN:
        return None
    return group
EXPLODE_ANCHOR = "planetary"


def part_motion(label, part):
    """How a part moves under the viewer's second and third sliders.

    detail: axial offset (mm per mm of "Explode parts"): plates fan out within each clutch pack,
            the planetary comes apart (front plate and screws forward, rear housing back, pins out
            the front). The viewer shifts neighbouring assemblies by each one's growth, so this
            never adds overlaps between assemblies.
    radial: unit vector for "Spread": the pinions and their pins move away from the centre.
    """
    import re
    from math import hypot
    out = {}
    m = re.match(r"(lsd|pilot)_clutch_(?:inner|outer)_(\d+)$", label)
    if m:
        k, mid = int(m.group(2)), (12 + 1) / 2 if m.group(1) == "lsd" else (7 + 1) / 2
        out["detail"] = round(k - mid, 3)
    elif label == "carrier_front":
        out["detail"] = -4
    elif label == "carrier_rear":
        out["detail"] = 4
    elif label.startswith("carrier_screw"):
        out["detail"] = -8
    elif label == "sun_gear":
        out["detail"] = -1.5
    elif label.startswith("pinion_pin_"):
        out["detail"] = -7
    elif label == "armature":
        out["detail"] = -4                # ahead of the first pilot plate (-3)
    elif label.startswith("transfer_drive_gear"):
        out["detail"] = 0                 # its own link, behind the electromagnet
    elif label in FRONT_COVER:
        out["detail"] = {"oil_pump_drive_gear": -3, "snap_ring": -2, "top_cap": -1, "lsd_washer": 0}[label]
    if label.startswith(("pinion_inner", "pinion_outer", "pinion_pin_")):
        c = part.bounding_box().center()
        r = hypot(c.X, c.Y) or 1.0
        out["radial"] = [round(c.X / r, 5), round(c.Y / r, 5)]
    return out



def chain_shifts(details_by_group: dict[str, list[float]]) -> dict[str, float]:
    """Axial shift (mm per mm of "Explode parts") of each assembly in the chain.

    Each assembly grows by its parts' spread (max detail - min detail); every assembly
    further from the anchor shifts by the growth between it and the anchor.
    """
    mn = {g: min([0.0, *details_by_group.get(g, [])]) for g in EXPLODE_CHAIN}
    mx = {g: max([0.0, *details_by_group.get(g, [])]) for g in EXPLODE_CHAIN}
    a = EXPLODE_CHAIN.index(EXPLODE_ANCHOR)
    out = {}
    for k, g in enumerate(EXPLODE_CHAIN):
        if k > a:
            sh = mx[EXPLODE_ANCHOR] + sum(mx[j] - mn[j] for j in EXPLODE_CHAIN[a + 1:k]) - mn[g]
        elif k < a:
            sh = -(-mn[EXPLODE_ANCHOR] + sum(mx[j] - mn[j] for j in EXPLODE_CHAIN[k + 1:a]) + mx[g])
        else:
            sh = 0.0
        out[g] = sh
    return out


def place(groups: dict, explode=0.0, detail=0.0, spread=0.0) -> list:
    """Moved copies of every part, as the viewer would show them."""
    rows = []
    for g, parts in groups.items():
        for p in parts:
            rows.append((g, p, part_motion(p.label, p), chain_of(p.label, g)))
    by_chain = {}
    for g, p, m, c in rows:
        if c and "detail" in m:
            by_chain.setdefault(c, []).append(m["detail"])
    shifts = chain_shifts(by_chain)
    out = []
    for g, p, m, c in rows:
        z = EXPLODE.get(g, 5.5) * explode + (shifts.get(c, 0.0) + m.get("detail", 0)) * detail
        r = m.get("radial", [0, 0])
        moved = Location((r[0] * spread, r[1] * spread, z)) * p
        moved.label = p.label
        out.append(moved)
    return out
