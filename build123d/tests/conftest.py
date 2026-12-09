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
