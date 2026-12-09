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


@lru_cache(maxsize=None)
def dccd_build():
    """(spec, groups, outputs) of the 2004-2005 DCCD: the parts as the viewer builds them."""
    from dccd.dccd_0405 import details as D
    from dccd.dccd_0405 import parts as P
    from dccd.dccd_0405.assembly import groups
    from dccd.dccd_0405.layout import load
    spec = load()
    outputs = {"front_output": [P.front_drive_pinion_shaft(spec)],
               "rear_output": [D.transfer_drive_gear_thrust_washer(spec), D.transfer_drive_gear(spec)]}
    return spec, groups(spec), outputs
