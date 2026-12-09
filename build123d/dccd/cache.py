"""Disk cache for the heavy build steps (out/cache/, not committed; safe to delete at any time).

Each step's result is stored under a key made from everything it depends on: the specs, the
source files of the code that makes it, the CAD library versions, and its own parameters. A
change to any of them gives a new key, so a stale result is never used; an unchanged step is
loaded instead of rebuilt. Every result is written atomically (to a temporary file, then
renamed), so stopping a build at any moment loses only the steps still running.
"""
import hashlib
import importlib.metadata
import json
import os
import pickle
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT / "out" / "cache"
FORMAT = 1                      # bump when the stored layout changes

# Code that does not shape any part: editing it must not throw the part cache away.
NOT_CAD = {"dccd/cache.py", "dccd/dccd_0405/sections.py", "dccd/dccd_0405/sim_data.py",
           "dccd/dccd_0405/explode.py", "drivetrain/system.py", "drivetrain/ecu.py"}


def digest(*items) -> str:
    h = hashlib.sha256()
    for it in items:
        h.update(it if isinstance(it, bytes) else json.dumps(it, sort_keys=True, default=str).encode())
        h.update(b"\0")
    return h.hexdigest()


def files_digest(paths) -> str:
    """Contents of files (line endings ignored, so a CRLF checkout keys the same)."""
    return digest(*[(p.relative_to(ROOT).as_posix(), p.read_bytes().replace(b"\r\n", b"\n").hex())
                    for p in sorted(paths)])


def cad_fingerprint() -> str:
    """Everything every part depends on: the CAD code, the spec files it reads (those whose file
    name appears in that code: the drivetrain spec, part numbers and references shape no part),
    and the CAD library versions."""
    code = [p for d in ("dccd", "drivetrain") for p in (ROOT / d).rglob("*.py")
            if p.relative_to(ROOT).as_posix() not in NOT_CAD]
    text = "".join(p.read_text(encoding="utf-8") for p in code)
    specs = [p for p in (ROOT / "specs").glob("*.yaml") if p.name in text]
    versions = {}
    for pkg in ("build123d", "bd_warehouse", "cadquery-ocp-novtk", "cadquery-ocp"):
        try:
            versions[pkg] = importlib.metadata.version(pkg)
        except importlib.metadata.PackageNotFoundError:
            pass
    return digest(FORMAT, files_digest(specs + code), versions)


def path(kind: str, name: str, key: str, suffix: str) -> Path:
    return CACHE / kind / f"{name}-{key[:20]}{suffix}"


def write_atomic(target: Path, data: bytes) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.with_name(target.name + f".{os.getpid()}.tmp")
    tmp.write_bytes(data)
    os.replace(tmp, target)


# Parts: build123d shapes pickle exactly (geometry, placement, label); the colour does not
# pickle, so it is stored beside each shape and put back on load.
def save_parts(target: Path, parts: list) -> None:
    from build123d import Shape
    recs = []
    for p in parts:
        plain = Shape.cast(p.wrapped)              # just the shape: no builder state or parent links
        plain.label = p.label
        rgba = tuple(p.color) if p.color is not None else None
        recs.append({"shape": plain, "rgba": rgba})
    write_atomic(target, pickle.dumps(recs, protocol=pickle.HIGHEST_PROTOCOL))


def load_parts(source: Path) -> list:
    from build123d import Color
    out = []
    for r in pickle.loads(source.read_bytes()):
        s = r["shape"]
        if r["rgba"] is not None:
            s.color = Color(*r["rgba"])
        out.append(s)
    return out


def parts(name: str, key: str, make) -> list:
    """The parts `make()` builds, from the cache when this key was built before."""
    target = path("parts", name, key, ".pkl")
    if target.exists():
        return load_parts(target)
    built = make()
    save_parts(target, built)
    return built


def json_result(name: str, key: str, make):
    target = path("json", name, key, ".json")
    if target.exists():
        return json.loads(target.read_text(encoding="utf-8"))
    value = make()
    write_atomic(target, json.dumps(value, separators=(",", ":")).encode())
    return value
