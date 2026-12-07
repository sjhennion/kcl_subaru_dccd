"""Build viewer/standalone.html: the 2D page as ONE self-contained file.

Some viewers (the Claude iOS app, as of Dec 2026) open an artifact's page but not the other
files it loads, so the stylesheet, scripts and data never arrive. This inlines all of them:
viewer.css, sim/engine.js, sim/dccd_sim.js, sim_panel.js, data/model.json, data/sections.json.

Run after build_viewer.py:  python viewer/tools/bundle_2d.py
The 3D page (3d.html, 16 MB model) is not bundled; the standalone page links to it.
"""
import json
import re
import sys
from pathlib import Path

VIEWER = Path(__file__).resolve().parents[1]


def script_safe(text: str) -> str:
    # Inside <script>, only "</script" (any case) and "<!--" can end or confuse the element.
    return re.sub(r"</(script)", r"<\\/\1", text, flags=re.I).replace("<!--", "<\\!--")


def main(out: Path = VIEWER / "standalone.html", link_3d: str = "3d.html") -> Path:
    page = (VIEWER / "index.html").read_text()
    css = (VIEWER / "viewer.css").read_text()
    page = page.replace('<link rel="stylesheet" href="viewer.css">', "<style>\n" + css + "\n</style>", 1)
    for src in ["sim/engine.js", "sim/dccd_sim.js", "sim_panel.js"]:
        tag = f'<script src="{src}"></script>'
        assert tag in page, tag
        page = page.replace(tag, "<script>\n" + script_safe((VIEWER / src).read_text()) + "\n</script>", 1)
    data = ""
    for el_id, path in [("data-model", "data/model.json"), ("data-sections", "data/sections.json")]:
        compact = json.dumps(json.loads((VIEWER / path).read_text()), separators=(",", ":"))
        data += f'<script type="application/json" id="{el_id}">{script_safe(compact)}</script>\n'
    # Before every script: the page's script runs while the document is still being parsed.
    assert page.count("<body>") == 1
    page = page.replace("<body>", "<body>\n" + data, 1)
    page = page.replace('href="3d.html"', f'href="{link_3d}"', 1)
    assert 'src="' not in re.sub(r"<script type=\"application/json\".*?</script>", "", page, flags=re.S), "a file reference is left"
    assert "fetch(" in page          # the fallback stays, unused when the data is inline
    out.write_text(page)
    return out


if __name__ == "__main__":
    o = main(*(Path(a) if i == 0 else a for i, a in enumerate(sys.argv[1:])))
    print(o, o.stat().st_size, "bytes")
