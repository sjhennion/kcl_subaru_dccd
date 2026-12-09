"""The video evidence tools (video/tools/): every script parses, finds ffmpeg through _paths.py, and
the data folder they use is never committed."""
import ast
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLS = ROOT / "video" / "tools"


def test_every_tool_parses_and_none_hard_codes_ffmpeg():
    files = sorted(TOOLS.glob("*.py"))
    assert len(files) >= 25
    for f in files:
        src = f.read_text(encoding="utf-8")
        ast.parse(src, filename=str(f))
        assert "'bin', 'ffmpeg" not in src, f"{f.name}: use _paths.FFMPEG"


def test_the_data_folder_is_ignored_by_git():
    for p in ("video/data/videos/x.mp4", "video/data/work/x/raw/t_00001.jpg", "video/data/meta/x.vtt"):
        r = subprocess.run(["git", "check-ignore", "-q", p], cwd=ROOT)
        assert r.returncode == 0, f"{p} is not ignored"
