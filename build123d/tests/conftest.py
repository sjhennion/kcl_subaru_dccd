"""Shared, built-once model for the tests (one build per test process, also under pytest-xdist)."""
from functools import lru_cache

import pytest


def assert_same(a, b, where=""):
    """Equal JSON-like documents, floats to 1e-6 relative: masses and inertias come from the CAD
    kernel, whose last digits differ between platforms (Windows vs Linux)."""
    if isinstance(a, dict):
        assert isinstance(b, dict) and a.keys() == b.keys(), where
        for k in a:
            assert_same(a[k], b[k], f"{where}.{k}")
    elif isinstance(a, list):
        assert isinstance(b, list) and len(a) == len(b), where
        for i, (x, y) in enumerate(zip(a, b)):
            assert_same(x, y, f"{where}[{i}]")
    elif isinstance(a, float):
        assert b == pytest.approx(a, rel=1e-6, abs=1e-12), where
    else:
        assert a == b, where


OUTPUTS = ("front_output", "rear_output")


@lru_cache(maxsize=None)
def dccd_build():
    """(spec, groups, outputs) of the 2004-2005 DCCD: the parts as the viewer builds them, through
    the build cache (out/cache/, keyed on the specs, CAD code and library versions): after
    `python build_viewer.py` nothing is rebuilt; otherwise each test process builds what is missing."""
    from dccd.dccd_0405.assembly import group_builders
    from dccd.dccd_0405.layout import load
    from drivetrain import model
    spec = load()
    names = list(group_builders(spec))
    built = model.load(names, log=lambda *_: None)
    return spec, {n: built[n] for n in names if n not in OUTPUTS}, {n: built[n] for n in OUTPUTS}


@lru_cache(maxsize=None)
def drivetrain_group(name: str) -> list:
    """A drivetrain group's parts (e.g. transfer_driven), through the build cache."""
    from drivetrain import model
    return model.load([name], log=lambda *_: None)[name]


def overlaps(groups: list[str], near: list[str] = (), only=None, skip=(), limit: float = 0.5) -> list:
    """Pairs of parts that overlap by more than `limit` mm^3: within `groups`, and between them and `near`.

    Numbered copies (..._1 to ..._16) are the same part turned about its axis, so each family is checked
    through its first two members. `skip`: pairs of label patterns not to intersect (gears in mesh, checked in
    section instead). `only`: a pattern the first part must match. The result is kept in the build cache under
    the parts' own keys, so it is worked out again only when a part changes."""
    import inspect
    import re
    from itertools import combinations
    from dccd import cache
    from drivetrain import model

    def run():
        pick = lambda names: [p for n in names for p in drivetrain_group(n)
                              if not re.search(r"(follower|bolt\w*|screw)_([3-9]|\d\d)$", p.label)]
        mine = [p for p in pick(groups) if only is None or re.search(only, p.label)]
        meshes = lambda a, b: any((re.search(x, a) and re.search(y, b)) or (re.search(x, b) and re.search(y, a)) for x, y in skip)
        box = {}
        for p in mine + pick(near):
            b = p.bounding_box()
            box[p.label] = (tuple(b.min), tuple(b.max))
        mine_labels, out = {p.label for p in mine}, []
        for a, b in list(combinations(mine, 2)) + [(a, b) for a in mine for b in pick(near) if b.label not in mine_labels]:
            (a0, a1), (b0, b1) = box[a.label], box[b.label]
            if any(a0[i] > b1[i] or b0[i] > a1[i] for i in range(3)) or meshes(a.label, b.label):
                continue
            r = a & b
            v = r.volume if r else 0.0
            if v > limit:
                out.append([a.label, b.label, round(v, 3)])
        return out

    fps = model.fingerprints()
    key = cache.digest("overlaps", [model.key(n, "full", fps) for n in [*groups, *near]], str((list(groups), list(near), only, list(skip), limit)),
                       inspect.getsource(overlaps))
    return cache.json_result("overlaps", key, run)


def remembers(*groups: str):
    """For slow checks of finished parts: a pass is kept in the build cache under the parts' keys and the test's own
    code, and the test is not run again until one of them changes. RECHECK=1 runs them all."""
    import functools
    import inspect
    import os

    def wrap(test):
        @functools.wraps(test)
        def run(*args, **kw):
            from dccd import cache
            from drivetrain import model
            fps = model.fingerprints()
            key = cache.digest("passed", [model.key(g, "full", fps) for g in groups], inspect.getsource(test), str((args, sorted(kw.items()))))
            mark = cache.path("json", test.__name__, key, ".json")
            if mark.exists() and not os.environ.get("RECHECK"):
                return
            test(*args, **kw)
            cache.json_result(test.__name__, key, lambda: {"passed": True})
        return run
    return wrap
