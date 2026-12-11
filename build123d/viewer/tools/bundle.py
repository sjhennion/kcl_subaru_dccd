"""Single-file build of the viewer.

standalone_3d.html: the 3D page as one file, with the light model (flat pilot plates, coarser
mesh) and only the 2004-05 model; each stage is a gzipped GLB, unzipped by the page.


They began for the Claude iOS app, which opened an artifact's page but not the other files it
loads; on the hosted site (Cloudflare) they are the one-request pages for phones and the
standalone_3d page avoids the 16 MB model. This inlines all of the files:
viewer.css, the three.js libraries, the simulation's scripts, sim_panel.js, data/model.json and the light model.

Run after build_viewer.py (which runs it):  python viewer/tools/bundle.py
"""
import base64
import gzip
import json
import re
import struct
import sys
from pathlib import Path

VIEWER = Path(__file__).resolve().parents[1]


def script_safe(text: str) -> str:
    # Inside <script>, only "</script" (any case) and "<!--" can end or confuse the element.
    return re.sub(r"</(script)", r"<\\/\1", text, flags=re.I).replace("<!--", "<\\!--")


def glb(gltf_json: str) -> bytes:
    """The glTF JSON (its buffer a base64 data: URI) as a GLB: the same as the page's gltfJsonToGlb."""
    doc = json.loads(gltf_json)
    uri = doc["buffers"][0].pop("uri")
    binary = base64.b64decode(uri[uri.index(",") + 1:])
    doc["buffers"][0]["byteLength"] = len(binary)
    js = json.dumps(doc, separators=(",", ":")).encode()
    js += b" " * (-len(js) % 4)
    binary += b"\0" * (-len(binary) % 4)
    total = 12 + 8 + len(js) + 8 + len(binary)
    return (struct.pack("<III", 0x46546C67, 2, total) + struct.pack("<II", len(js), 0x4E4F534A) + js
            + struct.pack("<II", len(binary), 0x004E4942) + binary)


def main_3d(out: Path = VIEWER / "standalone_3d.html", model_id: str = "dccd_2004_2005") -> Path:
    page = (VIEWER / "3d.html").read_text(encoding="utf-8")
    page = page.replace('<link rel="stylesheet" href="viewer.css">', "<style>\n" + (VIEWER / "viewer.css").read_text(encoding="utf-8") + "\n</style>", 1)
    for src in ["lib/three.min.js", "lib/GLTFLoader.js", "lib/OrbitControls.js", "sim/engine.js", "sim/dccd_sim.js", "sim/dccd_ecu.js", "sim/flow.js", "flow_chart.js", "sim_panel.js"]:
        tag = f'<script src="{src}"></script>'
        assert tag in page, tag
        page = page.replace(tag, "<script>\n" + script_safe((VIEWER / src).read_text(encoding="utf-8")) + "\n</script>", 1)
    data = json.loads((VIEWER / "data" / "model.json").read_text(encoding="utf-8"))
    data["models"] = [m for m in data["models"] if m["id"] == model_id]
    for m in data["models"]:
        m.pop("frames", None)           # no pre-rendered fallback: this build needs WebGL
        m["name"] += " (light)"
        m["facts"] = m["facts"] + [["This build", "Single file for phones: flat pilot plates, coarser mesh"]]
    blocks = f'<script type="application/json" id="data-model">{script_safe(json.dumps(data, separators=(",", ":")))}</script>\n'
    # Every stage's light model, inlined (the page asks for gltf-<model>-<stage>) as a gzipped GLB in
    # base64: a quarter of the glTF JSON, so the page stays well under the host's 25 MiB a file. The
    # page unzips it with the browser's DecompressionStream.
    for m in data["models"]:
        for s in m["stages"]:
            gltf = (VIEWER / "models" / f"{model_id}_light" / f"{s['id']}.gltf.json").read_text(encoding="utf-8")
            packed = base64.b64encode(gzip.compress(glb(gltf), 9, mtime=0)).decode()
            blocks += f'<script type="application/octet-stream" data-enc="glb.gz.b64" id="gltf-{model_id}-{s["id"]}">{packed}</script>\n'
    assert page.count("<body>") == 1
    page = page.replace("<body>", "<body>\n" + blocks, 1)
    rest = re.sub(r"<script type=\"application/(json|octet-stream)\".*?</script>", "", page, flags=re.S)
    assert 'src="' not in rest and 'href="viewer.css"' not in rest, "a file reference is left"
    out.write_text(page, encoding="utf-8", newline="\n")
    return out


if __name__ == "__main__":
    o = main_3d(*(Path(a) if i == 0 else a for i, a in enumerate(sys.argv[1:])))
    print(o, o.stat().st_size, "bytes")
