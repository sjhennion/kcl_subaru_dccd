"""The drivetrain model's groups (the DCCD's, then the stages built around it), built one group
at a time through the build cache (dccd/cache.py), in parallel processes when asked.

    groups = load(jobs=8)                  # name -> parts, building only what the cache lacks
    light = load(variant="light")          # the phone model: only the pilot plates differ

A stopped build keeps every group it finished; the next run builds only the rest.
"""
import copy
from concurrent.futures import ProcessPoolExecutor, as_completed

from dccd import cache

# Variants of the model: how each changes the DCCD spec, and the only groups that change.
VARIANTS = {
    "full": (lambda spec: spec, set()),
    "light": (lambda spec: _without_waffle(spec), {"pilot_clutch"}),   # flat pilot plates
}


def _without_waffle(spec):
    s = copy.deepcopy(spec)
    s["clutches"]["pilot"].pop("plate_waffle", None)
    return s


def builders(dccd_spec=None) -> dict:
    """Every group: name -> a function building its parts, coloured. The DCCD's groups in
    assembly order, then the drivetrain's (group labels differ from part labels: the glTF
    export keys on both)."""
    from build123d import Color

    from dccd.dccd_0405.assembly import colored, group_builders
    from drivetrain import extension_case, propshaft, transfer

    def driven():
        members = transfer.parts()
        for m in members:
            m.color = Color(*transfer.COLOURS[m.label])
        return members

    def extension():
        members = extension_case.parts()
        by_len = sorted(extension_case.COLOURS.items(), key=lambda kv: -len(kv[0]))
        for m in members:
            m.color = Color(*next(v for k, v in by_len if m.label.startswith(k)))
        return members

    def shaft():
        members = propshaft.parts()
        for m in members:
            m.color = Color(*propshaft.COLOURS[m.label])
        return members

    b = {name: (lambda make=make: colored(make())) for name, make in group_builders(dccd_spec).items()}
    b["transfer_driven"] = driven
    b["extension"] = extension            # not "extension_case": that is a part
    b["propshaft"] = shaft
    return b


def names() -> list[str]:
    return list(builders())


def _spec(variant, name):
    from dccd.dccd_0405.layout import load as load_dccd
    change, groups = VARIANTS[variant]
    return change(load_dccd()) if name in groups else load_dccd()


def key(name: str, variant: str = "full", fingerprint: str | None = None) -> str:
    """A group's cache key. Groups a variant does not change share the full model's key."""
    v = variant if name in VARIANTS[variant][1] else "full"
    return cache.digest(fingerprint or cache.cad_fingerprint(), name, v)


def cache_name(name: str, variant: str) -> str:
    return f"{name}.{variant if name in VARIANTS[variant][1] else 'full'}"


def build_one(name: str, variant: str = "full", fingerprint: str | None = None) -> list:
    """One group's parts, from the cache or built (and cached)."""
    k = key(name, variant, fingerprint)
    return cache.parts(cache_name(name, variant), k, lambda: builders(_spec(variant, name))[name]())


def _build_in_worker(name, variant, fingerprint):
    build_one(name, variant, fingerprint)
    return name


def ensure(groups: list[str], variant: str = "full", jobs: int = 1, log=print) -> None:
    """Build every listed group the cache lacks, `jobs` at a time (each in its own process)."""
    fp = cache.cad_fingerprint()
    missing = [n for n in groups if not cache.path("parts", cache_name(n, variant), key(n, variant, fp), ".pkl").exists()]
    if not missing:
        return
    log(f"building {len(missing)} group(s) [{variant}]: {', '.join(missing)}")
    if jobs <= 1:
        for n in missing:
            build_one(n, variant, fp)
            log(f"  built {n}")
        return
    with ProcessPoolExecutor(max_workers=min(jobs, len(missing))) as ex:
        futs = [ex.submit(_build_in_worker, n, variant, fp) for n in missing]
        for f in as_completed(futs):
            log(f"  built {f.result()}")


def load(groups: list[str] | None = None, variant: str = "full", jobs: int = 1, log=print) -> dict:
    """name -> parts for the listed groups (default: all), fresh objects each call."""
    groups = groups or names()
    ensure(groups, variant, jobs, log)
    fp = cache.cad_fingerprint()
    return {n: build_one(n, variant, fp) for n in groups}
