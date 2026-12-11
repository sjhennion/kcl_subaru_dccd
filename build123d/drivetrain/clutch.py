"""Clutch and flywheel (2004-2005 STi, EJ257): CAD parts and the simulation component.

specs/clutch_2004_2005.yaml. On the main shaft's axis (drivetrain/gearbox.py), front to back: the flywheel
(conventional, bolted to the crankshaft, CL-8) with its ring gear and the pilot ball bearing in its centre that
carries the main shaft's nose; the clutch disc (two facings on a cushion plate, the damper's side plates and six
springs round the hub's flange, the hub splined on the main shaft); the pressure plate; the cover bolted to the
flywheel's rim; the diaphragm spring between the cover and the pressure plate (pull type: the release bearing
pulls its fingers' tips back to free the plate, CL-5); the release bearing on its guide sleeve.

Simulation (component `clutch`): the flywheel with everything that turns with the engine, the disc with the main
shaft; a dry friction clutch between them (two faces at the facings' mean radius), clamped by the diaphragm's set
load (930 kgf, CL-2) less what the pedal takes off: its input `pedal`, 0 (up, engaged) to 1 (down, free).
"""
import json
from math import cos, pi, radians, sin
from pathlib import Path

import yaml
from build123d import Axis, Box, Compound, Polyline, Pos, RegularPolygon, Rot, Solid, extrude, make_face, revolve

from dccd.dccd_0405.details import annulus
from dccd.gears import GEAR, SPLINE, ToothForm
from drivetrain import bearings, gearbox

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "clutch_2004_2005.yaml"

_KIND = {   # part label (or prefix) -> (colour, evidence level, note)
    "clutch_flywheel": ((0.55, 0.56, 0.58), "documented", "Flywheel, conventional (STi: bolted straight to the crankshaft, CL-8), its friction face, the crank bolts' recess and the cover's rim; profile from CL-00237 at 0.941 mm/pt"),
    "clutch_ring_gear": ((0.70, 0.66, 0.55), "estimate", "Ring gear on the flywheel's rim (the starter's); its teeth estimated"),
    "clutch_crank_bolts": ((0.70, 0.70, 0.66), "documented", "Flywheel bolts into the crankshaft (75 N*m, CL-4); their count and circle estimated"),
    "clutch_pilot_bearing_": ((0.78, 0.79, 0.82), "documented", "Pilot ball bearing in the flywheel's centre, carrying the main shaft's nose (CL-00237 (9)); 15 x 35 x 11 from the drawing"),
    "clutch_facing_flywheel": ((0.55, 0.42, 0.30), "documented", "Clutch facing, flywheel side: woven, 240 x 160 x 3.2 (CL-2)"),
    "clutch_facing_cover": ((0.55, 0.42, 0.30), "documented", "Clutch facing, cover side: woven, 240 x 160 x 3.5 (CL-2)"),
    "clutch_disc_plate": ((0.62, 0.63, 0.66), "estimate", "Clutch disc's cushion plate, carrying the facings; size estimated"),
    "clutch_disc_hub": ((0.66, 0.67, 0.70), "documented", "Clutch disc hub: internal spline, 24 teeth, 25.2 across (CL-2), on the main shaft; its flange between the damper's side plates (CL-00237)"),
    "clutch_disc_side_plates": ((0.62, 0.63, 0.66), "estimate", "Damper side plates, either side of the hub's flange, with the springs' windows"),
    "clutch_damper_springs": ((0.78, 0.12, 0.12), "figure", "Damper springs, six, round the hub (CL-00237 draws one end on); sizes estimated"),
    "clutch_pressure_plate": ((0.50, 0.50, 0.52), "figure", "Pressure plate with its fulcrum ring (CL-00237); the straps to the cover not drawn"),
    "clutch_cover": ((0.30, 0.31, 0.34), "figure", "Clutch cover, pressed steel, bolted to the flywheel's rim (CL-00237 (6)); windows estimated"),
    "clutch_cover_bolts": ((0.70, 0.70, 0.66), "documented", "Clutch cover bolts (16 N*m, CL-4); count estimated"),
    "clutch_diaphragm": ((0.20, 0.20, 0.22), "documented", "Diaphragm spring, pull type, set load 930 kgf (CL-2): its tip on the cover, the pressure plate's fulcrum inward, 18 fingers to the release bearing; shape from CL-00237"),
    "clutch_release_collar": ((0.60, 0.61, 0.64), "estimate", "The release bearing's collar, hooked to the fingers' tips (pull type)"),
    "clutch_release_bearing_": ((0.78, 0.79, 0.82), "documented", "Release bearing, grease-packed self-aligning (CL-2, CL-00237 (10)); sizes from the drawing"),
    "clutch_release_sleeve": ((0.45, 0.46, 0.48), "figure", "Release bearing's guide sleeve, on the case's front wall round the main shaft (CL-00237)"),
}
COLOURS = {k: c for k, (c, _, _) in _KIND.items()}
EVIDENCE = {k: (lvl, note) for k, (_, lvl, note) in _KIND.items()}

# The simulation bodies: everything turning with the crankshaft, everything turning with the main shaft, and
# what stands still (the release bearing's inner ring and its sleeve: the lever holds them).
BODY_OF = {"flywheel": ["clutch_flywheel", "clutch_ring_gear", "clutch_crank_bolts", "clutch_pilot_bearing_outer",
                        "clutch_pilot_bearing_balls", "clutch_pressure_plate", "clutch_cover", "clutch_cover_bolts",
                        "clutch_diaphragm", "clutch_release_collar", "clutch_release_bearing_outer",
                        "clutch_release_bearing_balls"],
           "disc": ["clutch_pilot_bearing_inner", "clutch_facing_flywheel", "clutch_facing_cover", "clutch_disc_plate",
                    "clutch_disc_hub", "clutch_disc_side_plates", "clutch_damper_springs"],
           "ground": ["clutch_release_bearing_inner", "clutch_release_sleeve"]}


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _rev(pts) -> Solid:
    """A solid of revolution about Z from a closed [z, r] outline."""
    clean = []
    for z, r in pts:
        if not clean or abs(z - clean[-1][0]) + abs(r - clean[-1][1]) > 1e-6:
            clean.append((float(z), float(r)))
    return revolve(make_face(Polyline(*[(r, 0, z) for z, r in clean], close=True)), Axis.Z, 360)


def _hex(z0, length, af, x=0.0, y=0.0) -> Solid:
    return Pos(x, y, z0) * extrude(RegularPolygon(af / 3 ** 0.5, 6), length)


def _at(r, th_deg):
    return r * cos(radians(th_deg)), r * sin(radians(th_deg))


def _coil(r_mean, wire, length, coils) -> Solid:
    """A damper spring along X, centred on the origin: round wire on a helix."""
    from build123d import Circle, Helix, Plane, sweep
    pitch = length / coils
    path = Helix(pitch, length - wire, r_mean)
    prof = Plane(origin=path.position_at(0), z_dir=path.tangent_at(0)) * Circle(wire / 2)
    coil = sweep(prof, path=path, is_frenet=True)
    return Rot(0, 90, 0) * Pos(0, 0, -(length - wire) / 2) * coil


def spline_module(spec) -> float:
    """The disc's spline: stub involute (SPLINE: addendum 0.5 m), so its O.D. is m (z + 1)."""
    sp = spec["disc"]["spline"]
    return sp["od"] / (sp["teeth"] + 1)


def parts(spec: dict | None = None) -> list[Solid]:
    spec = spec or load()
    G = gearbox.geometry(gearbox.load())
    on_axis = lambda s: Pos(G["main"][0], G["main"][1], 0) * s
    out = []
    add = lambda shape, label: out.append((on_axis(shape), label))

    # The flywheel and its ring gear, crank bolts, pilot bearing.
    fw = spec["flywheel"]
    prof = fw["back"] + list(reversed(fw["front"]))
    fly = _rev(prof)
    cb, vb = fw["crank_bolts"], fw["cover_bolts"]
    for k in range(cb["count"]):
        fly -= Pos(*_at(cb["pcd_mm"] / 2, 360.0 * k / cb["count"] + 22.5), -640) * annulus(0, 40, 0, cb["d_mm"] / 2 + 0.3)
    for k in range(vb["count"]):
        fly -= Pos(*_at(vb["pcd_mm"] / 2, 360.0 * k / vb["count"]), -600) * annulus(0, 20, 0, vb["d_mm"] / 2)
    add(fly, "clutch_flywheel")
    rg = spec["ring_gear"]
    form = ToothForm(rg["pressure_deg"], 1.0, 1.25)
    ring = gearbox.external(rg["teeth"], rg["module"], rg["z"][0], rg["z"][1], form) - annulus(rg["z"][0] - 1, rg["z"][1] + 1, 0, rg["rim_r_mm"] + 0.02)
    add(ring, "clutch_ring_gear")
    bolts = []
    for k in range(cb["count"]):
        x, y = _at(cb["pcd_mm"] / 2, 360.0 * k / cb["count"] + 22.5)
        z_face = fw["front"][0][0]                          # the recess's floor
        bolts.append(_hex(z_face + 0.02, cb["head_mm"], cb["head_af_mm"], x, y) +
                     Pos(x, y, 0) * annulus(fw["back"][0][0] - 22, z_face + 0.03, 0, cb["d_mm"] / 2))
    add(Compound(bolts), "clutch_crank_bolts")
    pb = spec["pilot_bearing"]
    for k, v in bearings.ball(pb["bore"], pb["od"] - 0.04, pb["width"]).items():
        add(Pos(0, 0, pb["z0"]) * v, f"clutch_pilot_bearing_{k}")

    # The disc: facings on the cushion plate, the damper's side plates and springs round the hub's flange.
    d = spec["disc"]
    f = d["facings"]
    z0 = d["z_face"]
    z1 = z0 + f["flywheel_mm"]
    z2 = z1 + d["cushion_mm"]
    z3 = z2 + f["cover_mm"]
    add(annulus(z0, z1, f["id"] / 2, f["od"] / 2), "clutch_facing_flywheel")
    add(annulus(z2, z3, f["id"] / 2, f["od"] / 2), "clutch_facing_cover")
    sp, hub = d["side_plates"], d["hub"]
    plate = annulus(z1 + 0.01, z2 - 0.01, sp["r_out_mm"] - 2, d["plate"]["r_out_mm"])
    add(plate, "clutch_disc_plate")
    hz0, hz1 = hub["flange"]["z"]
    t, g = sp["thickness_mm"], sp["gap_mm"]
    side = annulus(hz0 - g - t, hz0 - g, sp["r_in_mm"], sp["r_out_mm"]) + annulus(hz1 + g, hz1 + g + t, sp["r_in_mm"], sp["r_out_mm"])
    m = spline_module(spec)
    hub_s = annulus(hub["z"][0], hub["z"][1], 0, hub["r_out_mm"]) + annulus(hz0, hz1, hub["r_out_mm"] - 1, hub["flange"]["r_mm"])
    hub_s -= gearbox.internal_space(d["spline"]["teeth"], m, hub["z"][0] - 0.01, hub["z"][1] + 0.01, SPLINE, 0.1)
    hub_s -= annulus(hub["z"][0] - 1, hub["z"][1] + 1, 0, m * d["spline"]["teeth"] / 2 - SPLINE.addendum * m + 0.05)
    s_ = d["springs"]
    springs = []
    for k in range(s_["count"]):
        th = 360.0 * k / s_["count"]
        win = Rot(0, 0, th) * Pos(s_["r_mm"], 0, (hz0 + hz1) / 2) * Box(s_["coil_d_mm"] + 1.0, s_["length_mm"] + 1.0, 40)
        side -= win
        hub_s -= win
        springs.append(Rot(0, 0, th) * Pos(s_["r_mm"], 0, (hz0 + hz1) / 2) * Rot(0, 0, 90) *
                       _coil(s_["coil_d_mm"] / 2 - s_["wire_mm"] / 2, s_["wire_mm"], s_["length_mm"], s_["coils"]))
    add(side, "clutch_disc_side_plates")
    add(hub_s, "clutch_disc_hub")
    add(Compound(springs), "clutch_damper_springs")

    # The pressure plate with its fulcrum ring; the cover; the diaphragm.
    pp = spec["pressure_plate"]
    fr = pp["fulcrum"]
    pres = annulus(pp["z"][0], pp["z"][1], pp["r_in_mm"], pp["r_out_mm"]) + annulus(pp["z"][1] - 0.01, fr["z_mm"], fr["r_mm"][0], fr["r_mm"][1])
    add(pres, "clutch_pressure_plate")
    cv = spec["cover"]
    fl, (dr0, dr1), bk = cv["flange"], cv["drum_r_mm"], cv["back"]
    cover = _rev([(fl["z"][0], dr0), (fl["z"][0], fl["r_out_mm"]), (fl["z"][1], fl["r_out_mm"]), (fl["z"][1], dr1),
                  (bk["z"][1], dr1), (bk["z"][1], bk["r_in_mm"]), (bk["z"][0], bk["r_in_mm"]), (bk["z"][0], dr0)])
    for k in range(cv["windows"]):                       # windows in the drum, between the bolts
        cover -= Rot(0, 0, 360.0 * k / cv["windows"] + 30) * Pos(dr0, 0, (fl["z"][1] + bk["z"][0]) / 2) * Box(12, 46, 10)
    for k in range(vb["count"]):
        cover -= Pos(*_at(vb["pcd_mm"] / 2, 360.0 * k / vb["count"]), fl["z"][0] - 1) * annulus(0, 6, 0, vb["d_mm"] / 2 + 0.3)
    add(cover, "clutch_cover")
    cbolts = [_hex(fl["z"][1] + 0.02, vb["head_mm"], vb["head_af_mm"], *_at(vb["pcd_mm"] / 2, 360.0 * k / vb["count"])) +
              Pos(*_at(vb["pcd_mm"] / 2, 360.0 * k / vb["count"]), 0) * annulus(fl["z"][0] - 16, fl["z"][1] + 0.03, 0, vb["d_mm"] / 2 - 0.05)
              for k in range(vb["count"])]
    add(Compound(cbolts), "clutch_cover_bolts")
    dg = spec["diaphragm"]
    a0, a1 = dg["ring_z"]
    th = dg["thickness_mm"]
    tz = dg["tips_z"]
    dia = _rev([(a0, dg["r_fingers_mm"]), (a0, dg["r_outer_mm"]), (a1, dg["r_outer_mm"]), (a1, dg["r_fingers_mm"] + 1),
                (tz, dg["r_tips_mm"]), (tz - th, dg["r_tips_mm"])])
    for k in range(dg["fingers"]):                       # the slots between the fingers
        dia -= Rot(0, 0, 360.0 * k / dg["fingers"]) * Pos((dg["r_tips_mm"] + dg["r_fingers_mm"]) / 2 + 2, 0, (a0 + tz) / 2) * \
            Box(dg["r_fingers_mm"] - dg["r_tips_mm"] + 8, dg["slot_mm"], 30)
    add(dia, "clutch_diaphragm")

    # The release bearing, its collar on the fingers' tips, its guide sleeve.
    rb = spec["release_bearing"]
    col = rb["collar"]
    collar = annulus(col["z"][0], col["z"][1], col["r_mm"][0], col["r_mm"][1]) + \
        annulus(col["z"][0], col["z"][0] + col["hook_mm"], col["r_mm"][0], col["hook_r_mm"])
    add(collar, "clutch_release_collar")
    for k, v in bearings.ball(rb["bore"], rb["od"], rb["width"]).items():
        add(Pos(0, 0, rb["z0"]) * v, f"clutch_release_bearing_{k}")
    sl = rb["sleeve"]
    sleeve = annulus(sl["z"][0], sl["z"][1], sl["r_mm"][0], sl["r_mm"][1]) + annulus(*sl["flange"]["z"], sl["r_mm"][0], sl["flange"]["r_mm"])
    add(sleeve, "clutch_release_sleeve")

    for shape, label in out:
        shape.label = label
    return [s for s, _ in out]


# ---- simulation ---------------------------------------------------------------------------------------------

def body_parts(built: list) -> dict:
    labels = {p.label for p in built}
    return {b: sorted(l for l in labels if l in names) for b, names in BODY_OF.items()}


def component(spec: dict, dccd_component: dict, built: list) -> dict:
    """The clutch as a drivetrain-component/1 document (SI units)."""
    G = gearbox.geometry(gearbox.load())
    rho = spec["simulation"]["density_kg_m3"] * 1e-9
    density = {"clutch_facing_flywheel": 2000e-9, "clutch_facing_cover": 2000e-9}
    by = {p.label: p for p in built}
    bodies = []
    for bid, names in body_parts(built).items():
        b = {"id": bid}
        if bid == "ground":
            b["fixed"] = True
        else:
            I = m = 0.0
            for lab in names:
                for s in by[lab].solids():
                    M = s.matrix_of_inertia
                    c = s.center()
                    r2 = (c.X - G["main"][0]) ** 2 + (c.Y - G["main"][1]) ** 2
                    rh = density.get(lab, rho)
                    I += (M[2][2] + s.volume * r2) * rh
                    m += s.volume * rh
            b.update({"inertia": I * 1e-6, "mass": m, "axis": [0, 0, 1],
                      "origin": [G["main"][0] / 1000, G["main"][1] / 1000, 0]})
        b["parts"] = names
        bodies.append(b)
    S = spec["simulation"]
    load_n = spec["diaphragm"]["set_load_kgf"] * 9.80665
    return {
        "format": "drivetrain-component/1",
        "id": S["component"],
        "name": "Clutch and flywheel (2004-2005 STi): pull type, 240 mm disc",
        "frame": {"axis": [0, 0, 1], "model": "viewer/models/dccd_2004_2005.gltf.json",
                  "note": "the DCCD's CAD frame; the bodies turn about the main shaft's axis"},
        "integration": dccd_component["integration"],
        "coordinates": ["flywheel", "disc"],
        "bodies": bodies,
        "relations": [],
        "ports": [
            {"id": "in", "type": "rotational", "body": "flywheel", "role": "the crankshaft, bolted to the flywheel",
             "via": {"kind": "flange", "part": "clutch_flywheel", "outside": "crankshaft"}},
            {"id": "out", "type": "rotational", "body": "disc", "role": "the disc's hub, splined on the main shaft",
             "via": {"kind": "spline", "teeth": spec["disc"]["spline"]["teeth"], "part": "clutch_disc_hub", "outside": "gearbox main shaft"}},
        ],
        "elements": [
            {"id": "facings", "type": "friction_clutch", "between": ["flywheel", "disc"], "mu": S["mu"], "faces": S["faces"],
             "r_eff": S["r_eff_mm"] / 1000, "r_in": spec["disc"]["facings"]["id"] / 2000, "r_out": spec["disc"]["facings"]["od"] / 2000,
             "normal_force": {"source": "input", "input": "pedal", "full": round(load_n, 1), "release": True}},
        ],
        "provenance": {"spec": "specs/clutch_2004_2005.yaml",
                       "documented": "pull type, diaphragm set load 930 kgf, facings 240 x 160, spline 24 teeth 25.2 (CL-2); conventional flywheel (CL-8)",
                       "estimate": "friction coefficient 0.30; inertia from the CAD parts (steel 7850, facings 2000 kg/m^3); the pedal "
                                   "takes the clamp off in proportion (the diaphragm's curve not modelled)",
                       "capacity_nm": round(S["mu"] * S["faces"] * S["r_eff_mm"] / 1000 * load_n, 1)},
    }


def component_path() -> Path:
    return ROOT / "sim" / "components" / "clutch.json"


def write_component(built: list) -> Path:
    spec = load()
    dccd_component = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    p = component_path()
    p.write_text(json.dumps(component(spec, dccd_component, built), indent=1) + "\n", encoding="utf-8", newline="\n")
    return p
