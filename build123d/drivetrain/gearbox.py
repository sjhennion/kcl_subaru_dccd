"""Gearbox (2004-2005 STi 6MT): main shaft, gear pairs, reverse idler, synchronisers; CAD and simulation.

specs/gearbox_2004_2005.yaml (positions off MT-00981, tooth counts from the documented ratios). Every pair is
always in mesh. One gear of each pair turns free on its shaft; a synchroniser's sleeve locks it to select
that gear. Forward, the one mesh turns the driven shaft against the main shaft: the engine turns +Z (clockwise
seen from the front), the driven shaft and the DCCD -Z, and the wheels roll forward. Reverse adds the idler's
mesh, so the driven shaft turns with the main shaft and the wheels roll back.

The driven shaft and its rear ball bearing are transmission_case.driven_shaft's, shown with the gears they carry.
"""
import json
from math import atan2, ceil, cos, degrees, pi, radians, sin, sqrt, tan
from pathlib import Path

import yaml
from build123d import Align, Cone, Polyline, Pos, Solid, extrude, loft, make_face

from dccd.dccd_0405.details import annulus
from dccd.dccd_0405.layout import load as load_dccd
from dccd.gears import SPLINE, ToothForm, mesh_phase_external, outline
from drivetrain import bearings, transfer, transmission_case

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "gearbox_2004_2005.yaml"
COMPONENT = ROOT / "sim" / "components" / "transmission.json"
MIN = (Align.CENTER, Align.CENTER, Align.MIN)
FORWARD = ["1", "2", "3", "4", "5", "6"]

COLOURS = {
    "gearbox_main_shaft": (0.85, 0.60, 0.25),
    "gearbox_main_shaft_": (0.16, 0.16, 0.17),
    "gearbox_main_shaft_nut": (0.35, 0.36, 0.38),
    "gearbox_main_shaft_front_bearing_rollers": (0.55, 0.56, 0.58),
    "gearbox_main_shaft_rear_bearing_1_rollers": (0.55, 0.56, 0.58),
    "gearbox_main_shaft_rear_bearing_2_rollers": (0.55, 0.56, 0.58),
    "gearbox_drive_gear_": (0.88, 0.70, 0.35),
    "gearbox_driven_gear": (0.62, 0.66, 0.72),
    "gearbox_reverse_": (0.45, 0.60, 0.50),
    "gearbox_synchro_hub_": (0.50, 0.51, 0.53),
    "gearbox_synchro_sleeve_": (0.35, 0.50, 0.72),
    "gearbox_synchro_ring_": (0.80, 0.62, 0.25),
    **{k: v for k, v in transmission_case.COLOURS.items() if "driven_shaft" in k},
}
_FIG = "read off MT-00981 (service manual 6MT-3) at 1.893 mm/pt"
_TEETH = "teeth from the documented ratio and the 85 mm between the shafts; helix angle and tooth form estimated"
EVIDENCE = {
    "gearbox_main_shaft": ("figure", f"Main shaft (1), from the clutch, with 1st's and 2nd's drive gears (3, 4) cut on it: 11 and 16 teeth; {_FIG}; "
                                     f"{_TEETH}; its clutch spline comes with the clutch"),
    "gearbox_main_shaft_nut": ("figure", f"Nut on the main shaft's rear end ({_FIG}); size estimated"),
    "gearbox_main_shaft_front_bearing_": ("figure", f"Main shaft's roller bearing in the adapter plate ({_FIG}); outside diameter estimated"),
    "gearbox_main_shaft_rear_bearing_": ("figure", f"Main shaft's rear taper bearing, one of a pair ({_FIG}); drawn 2 mm narrower to fit the case's present bulkhead"),
    "gearbox_drive_gear_": ("documented", f"Drive gear, free on the main shaft until its synchroniser locks it; ratio documented (6MT-2); {_TEETH}; needle bearing not drawn"),
    "gearbox_driven_gear": ("documented", f"Driven gear; ratio documented (6MT-2); {_TEETH}; 1st and 2nd turn free on the driven shaft (needle bearings not drawn), 3rd to 6th are fixed to it"),
    "gearbox_reverse_": ("figure", f"Reverse train: idler gears on their own shaft and the reverse driven gear (2, 23) ({_FIG}); ratio 3.545 documented; "
                                   "25-tooth idlers put the shaft where the drawing has it; on the left, away from the fork rods (the adapter plate, sWKKvqmp4TA 05:34)"),
    "gearbox_synchro_": ("figure", f"Synchroniser: hub, sleeve and blocker rings ({_FIG}); spline teeth and cones estimated; keys and springs not drawn"),
    **{k: v for k, v in transmission_case.EVIDENCE.items() if "driven_shaft" in k},
}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def shaft_d_at(ms: dict, z0: float, z1: float) -> float:
    """The main shaft's largest diameter between z0 and z1 (its sections)."""
    return max(d for a, b, d in ms["sections"] if a < z1 and b > z0)


def geometry(spec: dict) -> dict:
    """Axes, and each gear: teeth, transverse module, shift, axis, hand, face and phase (deg, at z_ref)."""
    t = transfer.load()["pair"]                             # the main shaft is on the transfer driven gear's axis
    a, hand = t["teeth"] * t["normal_module_mm"] / cos(radians(t["helix_deg"])), spec["main_hand"]
    g, main, driven = {}, (0.0, a), (0.0, 0.0)
    for n in FORWARD:
        s = spec["gears"][n]
        (zm, zd), m, zr = s["teeth"], 2 * a / sum(s["teeth"]), sum(s["z_driven"]) / 2
        fixed_main = s["loose"] == "driven"
        # the gear fixed to its shaft has a tooth on +X; its mate is phased into it (the line of centres is Y)
        pm, pd = (0.0, mesh_phase_external(zm, 0.0, zd, -90)) if fixed_main else (mesh_phase_external(zd, 0.0, zm, 90), 0.0)
        g[f"main_{n}"] = dict(z=zm, m=m, x=s["shift"], at=main, hand=hand, face=s["z_main"], phase=pm, ref=zr)
        g[f"driven_{n}"] = dict(z=zd, m=m, x=-s["shift"], at=driven, hand=-hand, face=s["z_driven"], phase=pd, ref=zr)
    r, one = spec["reverse"], g["main_1"]
    m, zi = one["m"], r["idler_teeth"]
    da, db = m * (one["z"] + zi) / 2, m * (r["driven_teeth"] + zi) / 2     # idler to main, idler to driven
    y = (db ** 2 - da ** 2 + a ** 2) / (2 * a)
    idler = (r["side"] * sqrt(db ** 2 - y ** 2), y)
    to = lambda p, q: degrees(atan2(q[1] - p[1], q[0] - p[0]))
    za, zb = sum(r["z_a"]) / 2, sum(r["z_driven"]) / 2
    tw = degrees(hand * (za - one["ref"]) * tan(radians(spec["helix_deg"])) / (m * one["z"] / 2))   # 1st's teeth at A's middle
    g["idler_a"] = dict(z=zi, m=m, x=-one["x"], at=idler, hand=-hand, face=r["z_a"], ref=za,
                        phase=mesh_phase_external(one["z"], one["phase"] + tw, zi, to(main, idler)))
    g["reverse_driven"] = dict(z=r["driven_teeth"], m=m, x=0.0, at=driven, hand=-hand, face=r["z_driven"], ref=zb, phase=0.0)
    g["idler_b"] = dict(z=zi, m=m, x=0.0, at=idler, hand=hand, face=r["z_b"], ref=zb,
                        phase=mesh_phase_external(r["driven_teeth"], 0.0, zi, to(driven, idler)))
    return {"gears": g, "main": main, "driven": driven, "idler": idler}


def section(spec: dict, g: dict, z: float, turn_deg: float = 0.0) -> list[tuple[float, float]]:
    """A gear's outline in the plane at z, about its own axis, turned by turn_deg."""
    form = ToothForm(spec["pressure_deg"])
    rp = g["m"] * g["z"] / 2
    half = (pi * g["m"] / 2 + 2 * g["x"] * g["m"] * tan(radians(form.pressure_deg)) - spec["backlash_mm"]) / 2 / rp
    pts = outline(g["z"], g["m"], form, half, (1 + g["x"]) * g["m"], (1.25 - g["x"]) * g["m"], n_flank=4, n_arc=1)
    a = radians(g["phase"] + turn_deg) + g["hand"] * (z - g["ref"]) * tan(radians(spec["helix_deg"])) / rp
    return [(x * cos(a) - y * sin(a), x * sin(a) + y * cos(a)) for x, y in pts]


def _teeth(spec, g):
    (z0, z1), n = g["face"], max(2, ceil((g["face"][1] - g["face"][0]) / 9))
    zs = [z0 + (z1 - z0) * i / n for i in range(n + 1)]
    return loft([make_face(Polyline(*[(x, y, z) for x, y in section(spec, g, z)], close=True)) for z in zs], ruled=True)


def external(z, m, z0, z1, form=SPLINE, backlash=0.0):
    """A spline's external teeth (dccd.gears.external, with few facets: there are hundreds of these teeth)."""
    half = (pi * m / 2 - backlash) / (m * z)
    return Pos(0, 0, z0) * extrude(make_face(Polyline(*outline(z, m, form, half, form.addendum * m, form.dedendum * m, 2, 1), close=True)), amount=z1 - z0)


def internal_space(z, m, z0, z1, form=SPLINE, backlash=0.0):
    """The cutting tool for a spline's internal teeth (dccd.gears.internal_space, with few facets)."""
    half = (pi * m / 2 + backlash) / (m * z)
    return Pos(0, 0, z0) * extrude(make_face(Polyline(*outline(z, m, form, half, form.dedendum * m, form.addendum * m, 2, 1), close=True)), amount=z1 - z0)


def root_r(g):
    return g["m"] * g["z"] / 2 - (1.25 - g["x"]) * g["m"]


def _synchro(spec, key, bore):
    """A synchroniser about its own axis: {'hub', 'sleeve', 'ring_0', 'ring_1'}, each side's clutch teeth
    (to join to its gear) as (z from, z to, teeth solid, neck radius), and the sleeve's travel to lock."""
    s, m = spec["synchros"][key], spec["synchro_module"]
    (h0, h1), z = s["hub_z"], s["teeth"]
    c, half = (h0 + h1) / 2, s["sleeve"] / 2
    rp = m * z / 2
    ext = lambda a, b: external(z, m, a, b, SPLINE, backlash=0.15 * m)
    r_root = rp - SPLINE.dedendum * m
    hub = ext(h0, h1) - annulus(h0 - 1, h1 + 1, 0, bore)
    web = 0.28 * (h1 - h0)                              # recessed each side, where the rings' cones sit
    r_c = r_root - 3.5
    for a, b in ((h0 - 1, h0 + web), (h1 - web, h1 + 1)):
        hub -= annulus(a, b, bore + 5, r_c)
    ro = s["sleeve_od"] / 2
    sleeve = annulus(c - half, c + half, 0, ro) - internal_space(z, m, c - half - 1, c + half + 1, SPLINE, backlash=0.15 * m)
    sleeve -= annulus(c - 3.2, c + 3.2, ro - 3.5, ro + 1)   # the fork's groove
    sides, rings = [], {}
    for i, sgn in ((0, -1), (1, 1)):
        face = h0 if sgn < 0 else h1
        span = lambda a, b: (min(face + sgn * a, face + sgn * b), max(face + sgn * a, face + sgn * b))
        a, b = span(0.3, 4.2)
        rings[f"ring_{i}"] = ext(a, b) - annulus(a - 1, b + 1, 0, r_c - 1.5)
        a, b = span(4.5, 7.3)
        sides.append({"teeth": ext(a, b), "z": (a, b), "neck": r_root - 2.5, "cone": span(0.6, 4.5), "cone_r": r_c - 1.8})
    travel = (h1 - h0) / 2 + 7.0 - half
    return {"hub": hub, "sleeve": sleeve, **rings}, sides, travel


def _loose(teeth, g, side, bore):
    """A free gear: its teeth, its neck out to the clutch teeth and the ring's cone, bored for its shaft."""
    (f0, f1), (c0, c1) = g["face"], side["z"]
    z0, z1 = min(f0, c0), max(f1, c1)
    body = teeth + side["teeth"]
    neck = (f1 - 0.5, c0 + 0.5) if c0 > f1 else (c1 - 0.5, f0 + 0.5)
    body += annulus(*neck, 0, min(side["neck"], root_r(g) - 0.5))
    k = side["cone"]
    body += annulus(*k, 0, side["cone_r"])
    return body - annulus(min(z0, k[0]) - 1, max(z1, k[1]) + 1, 0, bore)


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    G = geometry(spec)
    g, r, ms = G["gears"], spec["reverse"], spec["main_shaft"]
    at = {k: (lambda s, p=G[k]: Pos(p[0], p[1], 0) * s) for k in ("main", "driven", "idler")}
    r_main, r_drv, r_idl = ms["sections"][-1][2] / 2, spec["driven_shaft_r"], r["shaft"]["d"] / 2
    out = []

    # the main shaft: its sections, 1st's and 2nd's teeth, the hubs' splines cut into it, the oil bore
    shaft = None
    for z0, z1, d in ms["sections"]:
        s = annulus(z0, z1, 0, d / 2)
        shaft = s if shaft is None else shaft + s
    shaft = shaft + _teeth(spec, g["main_1"]) + _teeth(spec, g["main_2"])
    cs = ms["clutch_spline"]                                # the clutch disc's spline (specs/clutch_2004_2005.yaml)
    shaft = shaft + external(cs["teeth"], cs["od"] / (cs["teeth"] + 1), cs["z"][0], cs["z"][1], SPLINE, 0.1)
    sp = spec["shaft_splines"]["main"]
    for key in ("34", "56"):
        z0, z1 = spec["synchros"][key]["hub_z"]
        shaft = shaft - annulus(z0, z1, sp["module"] * sp["teeth"] / 2 - 2, r_main + 1) + external(sp["teeth"], sp["module"], z0 - 0.01, z1 + 0.01, SPLINE, 0.1)
    b = ms["bore"]
    shaft -= annulus(b["z"][0], b["z"][1] + 1, 0, b["d"] / 2)
    shaft -= Pos(0, 0, b["z"][0] - 2.8) * Cone(0, b["d"] / 2, 2.81, align=MIN)
    out.append((at["main"](shaft), "gearbox_main_shaft"))
    fb, rb, nut = ms["front_bearing"], ms["rear_bearings"], ms["nut"]
    for k, v in bearings.cylindrical(shaft_d_at(ms, *fb["z"]) + 0.1, fb["od"], fb["z"][1] - fb["z"][0]).items():
        out.append((at["main"](Pos(0, 0, fb["z"][0]) * v), f"gearbox_main_shaft_front_bearing_{k}"))
    for i, (z0, flip) in enumerate(zip(rb["z"], (False, True)), 1):
        got = bearings.taper(2 * r_main + 0.1, rb["od"], rb["width"] - 0.02, rb["contact_deg"])
        for k, v in (bearings.flipped(got, rb["width"] - 0.02) if flip else got).items():
            out.append((at["main"](Pos(0, 0, z0) * v), f"gearbox_main_shaft_rear_bearing_{i}_{k}"))
    out.append((at["main"](annulus(*nut["z"], r_main + 0.05, nut["od"] / 2)), "gearbox_main_shaft_nut"))

    # synchronisers, and the gears they lock
    sides = {}
    for key, s in spec["synchros"].items():
        bore = {"main": r_main, "driven": r_drv, "idler": r_idl}[s["shaft"]] + 0.05
        made, sd, _ = _synchro(spec, key, bore)
        if s["shaft"] in spec["shaft_splines"]:
            t = spec["shaft_splines"][s["shaft"]]
            z0, z1 = s["hub_z"]
            made["hub"] += annulus(z0, z1, t["module"] * t["teeth"] / 2 - 2, bore + 0.5)
            made["hub"] -= internal_space(t["teeth"], t["module"], z0 - 1, z1 + 1, SPLINE, 0.1)
        sides.update(zip(s["gears"], sd))
        if key == "R":                                  # this hub is one piece with idler gear B
            hub_r = made.pop("hub")
        low = key.lower()
        out += [(at[s["shaft"]](v), f"gearbox_synchro_{k.split('_')[0]}_{low}" + (f"_{k[-1]}" if k.startswith("ring") else "")) for k, v in made.items()]
    for n in ("1", "2"):
        out.append((at["driven"](_loose(_teeth(spec, g[f"driven_{n}"]), g[f"driven_{n}"], sides[n], r_drv + 0.05)), f"gearbox_driven_gear_{n}"))
    for n in ("3", "4", "5", "6"):
        out.append((at["main"](_loose(_teeth(spec, g[f"main_{n}"]), g[f"main_{n}"], sides[n], r_main + 0.05)), f"gearbox_drive_gear_{n}"))
    # 3rd with 4th and 5th with 6th on the driven shaft: two pieces, fixed to it
    for a, c in (("3", "4"), ("5", "6")):
        ga, gc = g[f"driven_{a}"], g[f"driven_{c}"]
        block = _teeth(spec, ga) + _teeth(spec, gc) + annulus(ga["face"][0], gc["face"][1], 0, spec["driven_hub_r"] - (0 if a == "3" else 1))
        out.append((at["driven"](block - annulus(ga["face"][0] - 1, gc["face"][1] + 1, 0, r_drv + 0.03)), f"gearbox_driven_gears_{a}_{c}"))

    # reverse: the driven gear, the idler gears and their fixed shaft
    d, (w0, w1) = g["reverse_driven"], r["driven_web_z"]
    rev = _teeth(spec, d) - annulus(d["face"][0] - 1, w0, 0, r["driven_rim_r"]) - annulus(w0 - 1, w1 + 1, 0, r_drv + 0.03)
    out.append((at["driven"](rev), "gearbox_reverse_driven_gear"))
    A, B = g["idler_a"], g["idler_b"]
    out.append((at["idler"](_loose(_teeth(spec, A), A, sides["A"], r_idl + 0.05)), "gearbox_reverse_idler_a"))
    h0 = spec["synchros"]["R"]["hub_z"][0]
    b_gear = _teeth(spec, B) + annulus(B["face"][1] - 0.5, h0 + 0.5, 0, r_idl + 4.5) + hub_r
    out.append((at["idler"](b_gear - annulus(B["face"][0] - 1, -240, 0, r_idl + 0.05)), "gearbox_reverse_idler_b"))
    out.append((at["idler"](annulus(*r["shaft"]["z"], 0, r_idl)), "gearbox_reverse_idler_shaft"))
    out += transmission_case.driven_shaft(transmission_case.load(), load_dccd(), spec, external)
    res = []
    for shape, label in out:
        shape = shape.solids()[0] if len(shape.solids()) == 1 else shape
        shape.label = label
        res.append(shape)
    return res


def body_parts(spec: dict) -> dict:
    """Simulation body -> its part labels."""
    sync = lambda k: [f"gearbox_synchro_hub_{k}", f"gearbox_synchro_sleeve_{k}", f"gearbox_synchro_ring_{k}_0", f"gearbox_synchro_ring_{k}_1"]
    return {
        "driven": ["transmission_driven_shaft", "transmission_driven_shaft_bearing_inner", "gearbox_driven_gears_3_4",
                   "gearbox_driven_gears_5_6", "gearbox_reverse_driven_gear"] + sync("12"),
        "main": ["gearbox_main_shaft", "gearbox_main_shaft_nut", "gearbox_main_shaft_front_bearing_inner",
                 "gearbox_main_shaft_rear_bearing_1_cone", "gearbox_main_shaft_rear_bearing_2_cone"] + sync("34") + sync("56"),
        "gear_1": ["gearbox_driven_gear_1"], "gear_2": ["gearbox_driven_gear_2"],
        **{f"gear_{n}": [f"gearbox_drive_gear_{n}"] for n in ("3", "4", "5", "6")},
        "idler_a": ["gearbox_reverse_idler_a"],
        "idler_b": ["gearbox_reverse_idler_b"] + sync("r")[1:],
    }


STATIC = ["gearbox_reverse_idler_shaft", "gearbox_main_shaft_front_bearing_outer", "gearbox_main_shaft_front_bearing_rollers"] + [
    f"gearbox_main_shaft_rear_bearing_{i}_{k}" for i in (1, 2) for k in ("cup", "rollers")] + [
    "transmission_driven_shaft_bearing_outer", "transmission_driven_shaft_bearing_balls"]


def shifts(spec: dict) -> dict:
    """Gear -> the sleeve that selects it and how far it slides (mm, + rearward), for the viewer."""
    out = {}
    for key, s in spec["synchros"].items():
        (h0, h1), half = s["hub_z"], s["sleeve"] / 2
        t = round((h1 - h0) / 2 + 7.0 - half, 2)
        for n, sgn in zip(s["gears"], (-1, 1)):
            if n != "B":
                out["R" if n == "A" else n] = [f"gearbox_synchro_sleeve_{key.lower()}", sgn * t]
    return out


def component(spec: dict, dccd_component: dict, built: list[Solid]) -> dict:
    """The gearbox as a drivetrain-component/1 document: every pair a gear mesh, every synchroniser a clutch
    between a free gear and its shaft, closed through its input (gear_1 ... gear_6, gear_r)."""
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    G, by = geometry(spec), {p.label: p for p in built}
    pivot = lambda k: {"carrier": "ground", "pivot": [G[k][0] / 1000, G[k][1] / 1000]}
    on = {"main": "main", "idler_a": "idler", "idler_b": "idler", **{f"gear_{n}": "main" for n in "3456"}}
    bodies = []
    for bid, labels in body_parts(spec).items():
        ps = [by[lab] for lab in labels]
        body = {"id": bid, "inertia": sum(p.matrix_of_inertia[2][2] for p in ps) * rho * 1e-6, "mass": sum(p.volume for p in ps) * rho}
        if bid in on:
            body["orbits"] = pivot(on[bid])
        bodies.append({**body, "parts": labels})
    bodies.append({"id": "ground", "fixed": True, "parts": list(STATIC)})
    mesh = lambda a, za, b, zb: {"type": "gear_mesh", "a": a, "b": b, "teeth_a": za, "teeth_b": zb}
    rel, els, dog, r = [], [], spec["simulation"]["dog"], spec["reverse"]
    for n in FORWARD:
        s = spec["gears"][n]
        free = f"gear_{n}"
        rel.append(mesh("main", s["teeth"][0], free, s["teeth"][1]) if s["loose"] == "driven" else mesh(free, s["teeth"][0], "driven", s["teeth"][1]))
    z1 = spec["gears"]["1"]["teeth"][0]
    rel += [mesh("main", z1, "idler_a", r["idler_teeth"]), mesh("idler_b", r["idler_teeth"], "driven", r["driven_teeth"])]
    which = {n: (f"gear_{n}", spec["gears"][n]["loose"], next(s for s in spec["synchros"].values() if n in s["gears"])) for n in FORWARD}
    which["r"] = ("idler_a", "idler_b", spec["synchros"]["R"])
    for n, (free, shaft, s) in which.items():
        els.append({"id": f"dog_{n}", "type": "friction_clutch", "between": [free, shaft], "mu": dog["mu"], "faces": 1,
                    "r_eff": spec["synchro_module"] * s["teeth"] / 2000, "normal_force": {"source": "input", "input": f"gear_{n}"}})
    for shaft, T in spec["simulation"]["spin_loss_nm"].items():      # drag: a friction to the case (named drag_*)
        els.append({"id": f"drag_{shaft}", "type": "friction_clutch", "between": [shaft, "ground"], "mu": 1.0, "faces": 1,
                    "r_eff": 0.01, "normal_force": {"source": "constant", "force": T / 0.01}})
    return {
        "format": "drivetrain-component/1", "id": spec["simulation"]["component"],
        "name": "Gearbox: main shaft, six forward gears, reverse (2004-2005 STi 6MT)",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the driven shaft on its axis, the main and idler shafts on their own (`orbits.pivot`)"},
        "integration": dccd_component["integration"],
        "coordinates": ["driven", "main"], "bodies": bodies, "relations": rel,
        "ports": [
            {"id": "in", "type": "rotational", "body": "main", "role": "the main shaft, from the clutch",
             "via": {"kind": "spline", "part": "gearbox_main_shaft", "outside": "clutch disc"}},
            {"id": "out", "type": "rotational", "body": "driven", "role": "the driven shaft, splined into the DCCD's case",
             "via": {"kind": "spline", "part": "transmission_driven_shaft", "outside": "DCCD case (oil pump drive gear)"}}],
        "elements": els,
        "provenance": {"spec": "specs/gearbox_2004_2005.yaml",
                       "documented": "ratios (service manual 6MT-2): " + ", ".join(f"{n} {spec['gears'][n]['ratio']}" for n in FORWARD) + f", reverse {r['ratio']}",
                       "estimate": "tooth counts (the ones that give those ratios at the drawn sizes), tooth form; inertia from the CAD parts (steel)",
                       "direction": "the engine and main shaft turn +Z; one external mesh turns the driven shaft -Z (the wheels roll forward), "
                                    "the reverse idler's two turn it +Z",
                       "dog": f"a selected gear is held by a clutch of {dog['engaged_torque_nm']} N.m: it does not slip in use",
                       "drag": "drag_main, drag_driven: the gearbox's own drag on each shaft, a steady friction to the case (estimate)"},
    }


def write_component(built: list[Solid]) -> Path:
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    COMPONENT.write_text(json.dumps(component(load(), dccd_component, built), indent=1) + "\n", encoding="utf-8", newline="\n")
    return COMPONENT
