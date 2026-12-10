"""Overlay the model's section on a service manual section drawing, at the drawing's own scale.

    python tools/section_overlay.py aptrac [--out FILE] [--dpi N] [--clip x0 y0 x1 y1]

The manual's section views carry no dimensions, but their proportions are drawn true. Cutting the
model in the drawing's plane and drawing its outline (red) over the drawing (faded) shows every part's
size, shape and place against it at once: where the red leaves the grey, the model is off.

The drawings are copyrighted and stay out of the repository (refs/ is gitignored); this tool reads
them locally and writes its image outside the repository (default: out/overlays/, also ignored).
It needs PyMuPDF (`pip install pymupdf`; AGPL, used only by this local tool, so not in
requirements.txt).

Each drawing's entry says where its PDF is, which part of the page to show, and how a point in the
model's frame lands on the page (from the anchors in the spec: the scale, and a point in the drawing
that the spec ties to the model).
"""
import argparse
import sys
from math import degrees
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))


def _aptrac():
    """MT-00928 (6MT-37): the APTRAC differential, cut through its axle at a follower's centre."""
    from build123d import Rot
    from drivetrain import aptrac, front_diff
    spec = front_diff.load()
    D = spec["differential"]
    dr, S = D["drawing"], D["scale_mm_per_pt"]
    back = spec["hypoid"]["gear"]["back_z_mm"]
    G = front_diff.cam_geometry(spec)
    turn = Rot(0, 0, -degrees(aptrac.follower_angle(G, 0)))          # that follower's centre onto the cut
    parts = [(turn * s, label) for s, label in front_diff._differential(spec)]
    # the differential's frame: z along the axle (the drawing's x, + to its right), the cut in the
    # plane y = 0, its radius x up from the axle (both halves drawn)
    to_pt = lambda z, r: (dr["flange_x_pt"] + (z - back) / S, dr["axle_y_pt"] - r / S)
    return {"pdf": ROOT / dr["pdf"], "page": dr["page"], "clip": dr["clip_pt"], "parts": parts,
            "plane": "XZ", "to_pt": lambda p: [to_pt(p.Z, p.X), to_pt(p.Z, -p.X)]}


def _gearbox():
    """MT-00981 (6MT-3): the whole 6MT from the car's left, cut through the main and driven shafts (x = 0). The
    reverse idler shaft is folded up above them in the drawing, so it is not in this cut."""
    import json
    from drivetrain import model
    dr = json.loads((ROOT / "tools" / "mt_00981.json").read_text(encoding="utf-8"))
    groups = model.load(["gearbox", "transmission", "front_diff", "front_output", "case", "transfer_driven", "extension", "rear_output", "front_housing"],
                        log=lambda *_: None)
    parts = [(p, p.label) for ps in groups.values() for p in ps if "follower" not in p.label and "bolt" not in p.label]
    S = dr["scale_mm_per_pt"]
    return {"pdf": ROOT / dr["pdf"], "page": dr["page"], "clip": dr["clip_pt"], "parts": parts, "plane": "YZ",
            "to_pt": lambda p: [(dr["dccd_face_x_pt"] + p.Z / S, dr["dccd_axis_y_pt"] - p.Y / S)]}


DRAWINGS = {"aptrac": _aptrac, "gearbox": _gearbox}


def section_edges(parts, plane: str):
    """Each part's outline in the plane (XZ: y = 0; YZ: x = 0): the edges of its section, as point lists."""
    from build123d import Box
    slab = Box(2000, 0.05, 2000) if plane == "XZ" else Box(0.05, 2000, 2000)
    k = 1 if plane == "XZ" else 0
    out = []
    for s, label in parts:
        sec = s & slab
        for f in sec.faces():
            n = f.normal_at()
            if abs((n.X, n.Y, n.Z)[k]) < 0.9:                         # the slab's cut faces only
                continue
            for e in f.edges():
                m = max(2, int(e.length / 0.5))
                out.append((label, [e.position_at(t / m) for t in range(m + 1)]))
    return out


def overlay(name: str, out: Path, dpi: int = 300, clip=None) -> Path:
    import pymupdf
    from PIL import Image, ImageDraw
    d = DRAWINGS[name]()
    x0, y0, x1, y1 = clip or d["clip"]
    pix = pymupdf.open(d["pdf"])[d["page"]].get_pixmap(dpi=dpi, clip=pymupdf.Rect(x0, y0, x1, y1))
    img = Image.frombytes("RGB", (pix.width, pix.height), pix.samples).convert("L")
    img = Image.eval(img, lambda v: 150 + v * 105 // 255).convert("RGB")
    draw = ImageDraw.Draw(img)
    k = dpi / 72
    for _, pts in section_edges(d["parts"], d["plane"]):
        for line in zip(*[d["to_pt"](p) for p in pts]):
            draw.line([((x - x0) * k, (y - y0) * k) for x, y in line], fill=(220, 0, 0), width=max(1, dpi // 150))
    out.parent.mkdir(parents=True, exist_ok=True)
    img.save(out)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("drawing", choices=sorted(DRAWINGS))
    ap.add_argument("--out", type=Path)
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--clip", type=float, nargs=4, help="the page's region in PDF points")
    a = ap.parse_args()
    print(overlay(a.drawing, a.out or ROOT / "out" / "overlays" / f"{a.drawing}.png", a.dpi, a.clip))
