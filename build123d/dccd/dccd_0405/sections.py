"""2D sections of the CAD parts, for the viewer's 2D (no WebGL) page.

Each part is cut by a plane; every cut face becomes an outer ring plus hole rings, as
polylines in the plane's (u, v) coordinates (mm). Straight edges keep only their end
points; curves are sampled every `step` mm, so gear teeth keep their involute shape.

Views:
  end  - plane normal to the case axis through the middle of the planetary gears; (u, v) = (x, y).
         Parts here turn in the plane, so the page animates them with the simulation.
  side - plane through the axis and the transfer driven gear (YZ); (u, v) = (z, y): axial position across, up.
  output - like end, through the transfer drive gear (the rear output).
"""
from build123d import Face, GeomType, Plane, Pos, Rectangle

from dccd.dccd_0405.layout import Px


def _ring_points(wire, step: float) -> list[tuple[float, float, float]]:
    """Points around a closed wire, in order, without repeating the start."""
    edges = list(wire.order_edges()) if hasattr(wire, "order_edges") else list(wire.edges())
    pts: list = []
    for e in edges:
        if e.geom_type == GeomType.LINE:
            seg = [e.position_at(0), e.position_at(1)]
        else:
            n = max(2, int(e.length / step) + 1)
            seg = [e.position_at(i / (n - 1)) for i in range(n)]
        if pts:
            # Follow the ring: reverse an edge that runs the other way.
            last = pts[-1]
            if (seg[0] - last).length > (seg[-1] - last).length:
                seg.reverse()
            seg = seg[1:]
        pts += seg
    if len(pts) > 2 and (pts[0] - pts[-1]).length < 1e-6:
        pts.pop()
    return [(p.X, p.Y, p.Z) for p in pts]


def _srgb_hex(color) -> str | None:
    """Assembly colours are linear-light (glTF); the 2D canvas wants sRGB."""
    if color is None:
        return None
    def enc(c):
        c = min(max(c, 0.0), 1.0)
        return 12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055
    r, g, b = tuple(color)[:3]
    return "#" + "".join(f"{round(enc(c) * 255):02x}" for c in (r, g, b))


def _cut_faces(part, plane_face: Face) -> list[Face]:
    x = part & plane_face
    if x is None:
        return []
    return [f for f in x.faces() if f.area > 1e-4]


def section(parts, view: str, z_mm: float | None = None, step: float = 0.2) -> list[dict]:
    """[{id, rings: [[[u, v], ...], ...]}] for every part the plane cuts (first ring of a face = outer)."""
    if view == "end":
        face = Pos(0, 0, z_mm) * Rectangle(1000, 1000)
        uv = lambda p: (p[0], p[1])
        hit = lambda bb: bb.min.Z <= z_mm <= bb.max.Z
    elif view == "side":
        # The YZ plane: through the case axis and the transfer driven gear's axis (+Y), so the side
        # section shows both shafts, the transfer gears and the extension case's output neck.
        face = Plane.YZ * Rectangle(2000, 2000)
        uv = lambda p: (p[2], p[1])
        hit = lambda bb: bb.min.X <= 0 <= bb.max.X
    else:
        raise ValueError(view)
    out = []
    for p in parts:
        if not hit(p.bounding_box()):
            continue
        rings = []
        for f in _cut_faces(p, face):
            for w in [f.outer_wire(), *f.inner_wires()]:
                pts = _ring_points(w, step)
                if len(pts) >= 3:
                    rings.append([[round(a, 3), round(b, 3)] for a, b in map(uv, pts)])
        if rings:
            out.append({"id": p.label, "color": _srgb_hex(getattr(p, "color", None)), "rings": rings})
    return out


def sections(spec, parts) -> dict:
    """Both views, plus where the end plane sits."""
    px = Px(spec)
    x0, x1 = spec["planetary"]["pinion_x_px"]
    z_mid = (px.z(x0) + px.z(x1)) / 2
    t0, t1 = spec["rings"]["transfer_drive_gear"]["x_px"]
    z_out = (px.z(t0) + px.z(t1)) / 2
    return {
        "units": "mm",
        "end": {"plane_z_mm": round(z_mid, 3), "note": "cut through the middle of the pinions, seen from the front",
                "parts": section(parts, "end", z_mid)},
        "side": {"note": "cut through the axis; u = axial position (front at 0), v = radius",
                 "parts": section(parts, "side")},
        # The rear output: through the middle of the transfer drive gear (where the front output
        # shaft runs inside the carrier's hub).
        # (the coil lead and the stopper loop are wires the plane crosses obliquely: left out here)
        "output": {"plane_z_mm": round(z_out, 3), "note": "cut through the transfer drive gear, seen from the front",
                   "parts": section([p for p in parts if not p.label.startswith(("coil_lead", "yoke_stopper"))], "end", z_out)},
    }
