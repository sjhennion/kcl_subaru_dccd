"""How the differentials come apart along their axles, and the clutch along the main shaft: the viewer's "Front diff",
"Rear diff" and "Clutch" sliders.

ORDER lists each differential's parts from the car's left to its right in the order they come off, so
that every part moves away from its neighbours the way it is taken off (nothing is drawn through
anything else on the axle). The crown gear is the anchor: it stays in mesh with its pinion, and the rest
moves out to either side of it. Parts not listed (the pinion and its bearings, the rear carrier and its
cover) are not on the axle and stay put. The drive shafts come off first, each whole: their stems reach
into the side gears (rear) and face cams (front); before them the wheel ends (hub, bearing, housing, disc,
wheel and tyre, with the strut and links on the housing), each whole, as they come off the BJs' stubs. A step starting "/" matches the whole label.

The clutch comes apart along Z (+ rearward), from the flywheel, which stays on the crankshaft: ahead of it its ring
gear and pilot bearing; behind it, in reverse of the order they come off with the gearbox away, the crankshaft
bolts, the disc, the cover with its pressure plate and diaphragm (riveted: one), the cover bolts, the release
bearing's collar, the bearing and its guide sleeve (which stays on the gearbox).

A part's offset is its shift along the slider's axis (AXIS; mm, + to the car's right or rearward) at the slider's far
end, where each step of the order stands clear of the next by GAP; the viewer scales it (viewer/3d.html, placeParts).
"""
import re

GAP = 10.0                                         # mm between neighbours at the slider's far end
ANCHOR = "crown_gear"
ANCHORS = {"front_diff": ANCHOR, "rear_diff": ANCHOR, "clutch": "flywheel"}   # the step that stays put
AXIS = {"front_diff": "X", "rear_diff": "X", "clutch": "Z"}

# Each step: a regular expression for the labels (after the prefix) that move together.
ORDER = {
    "front_diff": [
        "/front_(wheel|suspension)_left_.*", "/front_drive_shaft_left_.*",
        # the left hub unscrews from the cage with its bearing; the left stack, cam and the followers after it
        "side_bearing_left_cup", "side_bearing_left_(cone|rollers)", "hub_left", "shim", "belleville_spring",
        "thrust_washer_left", "thrust_bearing_left", r"cam_bearing_left_\w+", "face_cam_left", r"cam_follower_\d+",
        # the cage out of the crown gear's bore to the left, its bolts first
        r"crown_gear_bolt_\d+", "cage", ANCHOR,
        "centre_spacer", "face_cam_right", r"cam_bearing_right_\w+", "thrust_bearing_right", "thrust_washer_right",
        "hub_right", "side_bearing_right_(cone|rollers)", "side_bearing_right_cup",
        "/front_drive_shaft_right_.*", "/front_(wheel|suspension)_right_.*",
    ],
    "rear_diff": [
        "/rear_(wheel|suspension)_left_.*", "/rear_drive_shaft_left_.*",
        r"retainer_bolt_left_\d+", "side_oil_seal_left", "side_retainer_left", "side_bearing_left_cup",
        "side_bearing_left_(cone|rollers)", r"crown_gear_bolt_\d+", "case_lh", "thrust_washer_left",
        # the RH case is open to the left: everything inside comes out that way, outermost first
        "spring_plate_left_1", "spring_disk_left_1", "friction_disk_left_2", "friction_plate_left_2",
        "friction_disk_left_1", "friction_plate_left_1", "pressure_ring_left", "side_gear_left",
        r"pinion_shaft|pinion_mate_\d+", "side_gear_right", "pressure_ring_right", "friction_plate_right_1",
        "friction_disk_right_1", "friction_plate_right_2", "friction_disk_right_2", "spring_disk_right_1",
        "spring_plate_right_1", "thrust_washer_right", "case_rh", r"case_screw_\d+", ANCHOR,
        "side_bearing_right_(cone|rollers)", "side_bearing_right_cup", "side_retainer_right", "side_oil_seal_right",
        r"retainer_bolt_right_\d+",
        "/rear_drive_shaft_right_.*", "/rear_(wheel|suspension)_right_.*",
    ],
    "clutch": [
        r"pilot_bearing_\w+", "ring_gear", "flywheel", "crank_bolts",
        "facing_flywheel|disc_plate|facing_cover|disc_side_plates|damper_springs|disc_hub",
        "pressure_plate|diaphragm|cover", "cover_bolts", "release_collar", r"release_bearing_\w+", "release_sleeve",
    ],
}
NAMES = {"front_diff": "Front diff", "rear_diff": "Rear diff", "clutch": "Clutch"}
SHAFTS = {"front_diff": ["front_drive_shafts", "front_wheels", "front_suspension"],
          "rear_diff": ["rear_drive_shafts", "rear_wheels", "rear_suspension"], "clutch": []}   # the groups out on each axle


def steps(diff: str, parts: list) -> list[list]:
    """The differential's parts by step of its order; every step must find its parts."""
    out = []
    for pattern in ORDER[diff]:
        full = pattern[1:] if pattern.startswith("/") else f"{diff}_(?:{pattern})"
        got = [p for p in parts if re.fullmatch(full, p.label)]
        if not got:
            raise ValueError(f"axle explode: no part of {diff} matches {pattern}")
        out.append(got)
    return out


def offsets(diff: str, parts: list) -> dict[str, float]:
    """Part label -> its shift along the slider's axis (mm) at the slider's far end."""
    st = steps(diff, parts)
    ax = AXIS[diff]
    ext = []
    for ps in st:
        bb = [p.bounding_box() for p in ps]
        ext.append((min(getattr(b.min, ax) for b in bb), max(getattr(b.max, ax) for b in bb)))
    a = ORDER[diff].index(ANCHORS[diff])
    shift = [0.0] * len(st)
    for k in range(a + 1, len(st)):                # never less than its inner neighbour's: they only part
        shift[k] = max(shift[k - 1], ext[k - 1][1] + shift[k - 1] + GAP - ext[k][0])
    for k in range(a - 1, -1, -1):
        shift[k] = min(shift[k + 1], ext[k + 1][0] + shift[k + 1] - GAP - ext[k][1])
    return {p.label: round(s, 2) for ps, s in zip(st, shift) for p in ps}
