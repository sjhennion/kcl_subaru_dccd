"""Shared, built-once model for the tests (one build per test process, also under pytest-xdist)."""
from functools import lru_cache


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
