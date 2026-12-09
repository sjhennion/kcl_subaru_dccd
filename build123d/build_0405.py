"""Build the 2004-2005 DCCD layout model into out/dccd_2004_2005/.

    python build_0405.py
"""
import json
from pathlib import Path

from build123d import Box, Compound, Pos, export_gltf, export_step, Align

from dccd.gltf import add_extras
from dccd.dccd_0405.assembly import dccd_0405
from dccd.dccd_0405.layout import load, mm_per_px, planetary

OUT = Path(__file__).parent / "out" / "dccd_2004_2005"


def cutaway(asm: Compound) -> Compound:
    """Remove the +Y half so the inside is visible, like the factory section."""
    cutter = Pos(0, 500, 0) * Box(1000, 1000, 1000)
    groups = []
    for g in asm.children:
        kept = []
        for p in g.children:
            c = p - cutter
            if c.solids():
                c.label, c.color = p.label, p.color
                kept.append(c)
        groups.append(Compound(children=kept, label=g.label))
    return Compound(children=groups, label=asm.label + "_cutaway")


def main():
    spec = load()
    OUT.mkdir(parents=True, exist_ok=True)
    pl = planetary(spec)
    s = mm_per_px(spec)
    extras = {}
    rows = []
    for g in dccd_0405(spec).children:
        for p in g.children:
            base = p.label
            extras[base] = {"id": base, "group": g.label, "model": "dccd_2004_2005",
                            "fidelity": "layout (proportions from trb_203 fig 224)"}
            rows.append({"id": base, "group": g.label, "volume_mm3": round(p.volume, 1)})
    for name, explode in (("assembled", 0), ("exploded", 30)):
        asm = dccd_0405(spec, explode=explode)
        export_step(asm, OUT / f"dccd_2004_2005_{name}.step")
        export_gltf(asm, OUT / f"dccd_2004_2005_{name}.glb", binary=True,
                    linear_deflection=0.02, angular_deflection=0.2)
        add_extras(OUT / f"dccd_2004_2005_{name}.glb", extras)
    cut = cutaway(dccd_0405(spec, with_shaft=False))
    export_gltf(cut, OUT / "dccd_2004_2005_cutaway.glb", binary=True,
                linear_deflection=0.02, angular_deflection=0.2)
    add_extras(OUT / "dccd_2004_2005_cutaway.glb", extras)
    summary = {
        "scale_mm_per_px": s,
        "planetary_mm": {k: round(v * s, 2) for k, v in pl.__dict__.items()
                         if k.endswith("_r")},
        "teeth": {"sun": pl.sun_teeth, "ring": pl.ring_teeth, "pinion": pl.pinion_teeth},
        "module_mm": round(pl.module_px * s, 3),
        "pair_angle_deg": round(pl.pair_angle_deg, 1),
        "front_share": round(pl.front_share, 3),
        "parts": rows,
    }
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8", newline="\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "parts"}, indent=2), len(rows), "parts")


if __name__ == "__main__":
    main()
