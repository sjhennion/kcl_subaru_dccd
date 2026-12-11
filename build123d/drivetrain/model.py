"""The drivetrain model's groups (the DCCD's, then the stages built around it), built one group
at a time through the build cache (dccd/cache.py), in parallel processes when asked.

    groups = load(jobs=8)                  # name -> parts, building only what the cache lacks
    light = load(variant="light")          # the phone model: only the pilot plates differ

A stopped build keeps every group it finished; the next run builds only the rest.
"""
import copy
import importlib
import inspect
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


# The drivetrain's groups after the DCCD's: group name -> its module in drivetrain/ (each has parts()
# and COLOURS). Group names differ from part labels: the glTF export keys on both.
STAGE_MODULES = {"transfer_driven": "transfer", "extension": "extension_case", "propshaft": "propshaft",
                 "rear_diff": "rear_diff", "rear_diff_housing": "rear_diff_housing",
                 "transmission": "transmission_case", "gearbox": "gearbox", "front_housing": "clutch_housing", "front_diff": "front_diff",
                 "front_drive_shafts": "drive_shafts:front", "rear_drive_shafts": "drive_shafts:rear",
                 "front_wheels": "wheels:front", "rear_wheels": "wheels:rear",
                 "front_suspension": "suspension:front", "rear_suspension": "suspension:rear", "clutch": "clutch",
                 "shifter": "shifter", "gear_lever": "shifter:lever", "body": "chassis:body", "chassis_mounts": "chassis:mounts",
                 "body_shell": "body_shell"}
# A value "module:arg" builds the group with module.parts(arg) (one module, several groups).
DCCD_MODULE = "dccd.dccd_0405.assembly"


def _paint(members, colours):
    """Colour each part by the longest COLOURS key its label starts with (an exact label included)."""
    from build123d import Color
    by_len = sorted(colours.items(), key=lambda kv: -len(kv[0]))
    for m in members:
        m.color = Color(*next(v for k, v in by_len if m.label.startswith(k)))
    return members


def _stage(module):
    module, _, arg = module.partition(":")
    m = importlib.import_module(f"drivetrain.{module}")
    return _paint(m.parts(arg) if arg else m.parts(), m.COLOURS)


def builders(dccd_spec=None) -> dict:
    """Every group: name -> a function building its parts, coloured. The DCCD's groups in
    assembly order, then the drivetrain's."""
    from dccd.dccd_0405.assembly import colored, group_builders

    b = {name: (lambda make=make: colored(make())) for name, make in group_builders(dccd_spec).items()}
    for name, module in STAGE_MODULES.items():
        b[name] = lambda module=module: _stage(module)
    return b


def names() -> list[str]:
    return list(builders())


def _spec(variant, name):
    from dccd.dccd_0405.layout import load as load_dccd
    change, groups = VARIANTS[variant]
    return change(load_dccd()) if name in groups else load_dccd()


def fingerprints() -> dict:
    """Group name -> what its parts depend on: the code its module imports (and the specs that code
    reads), so editing one stage rebuilds only that stage (and the stages that import it)."""
    dccd = cache.fingerprint([DCCD_MODULE])
    paint = cache.digest(inspect.getsource(_paint), inspect.getsource(_stage))
    out = {}
    for name in names():
        module = STAGE_MODULES.get(name)
        out[name] = dccd if module is None else cache.digest(cache.fingerprint([f"drivetrain.{module.partition(':')[0]}"]), paint)
    return out


def key(name: str, variant: str = "full", fps: dict | None = None) -> str:
    """A group's cache key. Groups a variant does not change share the full model's key."""
    v = variant if name in VARIANTS[variant][1] else "full"
    return cache.digest((fps or fingerprints())[name], name, v)


def cache_name(name: str, variant: str) -> str:
    return f"{name}.{variant if name in VARIANTS[variant][1] else 'full'}"


def build_one(name: str, variant: str = "full", fps: dict | None = None) -> list:
    """One group's parts, from the cache or built (and cached)."""
    k = key(name, variant, fps)
    return cache.parts(cache_name(name, variant), k, lambda: builders(_spec(variant, name))[name]())


def _build_in_worker(name, variant, fps):
    build_one(name, variant, fps)
    return name


def ensure(groups: list[str], variant: str = "full", jobs: int = 1, log=print) -> None:
    """Build every listed group the cache lacks, `jobs` at a time (each in its own process)."""
    fp = fingerprints()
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
    fp = fingerprints()
    return {n: build_one(n, variant, fp) for n in groups}
