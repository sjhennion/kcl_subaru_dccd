"""specs/drivetrain_2004_2005.yaml (dccd_ecu) -> sim/controllers/dccd_ecu_2004_2005.json
(drivetrain-controller/1, sim/SPEC.md section 12).

The DCCD control module as data: what it reads (mode, dial, parking brake) and what it sets (the
coil port's PWM duty, the indicator's lock ratio, the AUTO light). Manual mode is a table, one row
per dial position; auto mode is not documented and is a placeholder that leaves the differential free.
"""
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "drivetrain_2004_2005.yaml"


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def controller(spec: dict) -> dict:
    e = spec["dccd_ecu"]
    m = e["manual"]
    lock, duty = m["lock_pct"], m["duty_pct"]
    if len(lock) != len(duty):
        raise ValueError("dccd_ecu.manual: lock_pct and duty_pct need one value per dial position")
    if lock != sorted(lock) or duty != sorted(duty) or lock[0] != 0 or duty[0] != 0:
        raise ValueError("dccd_ecu.manual: the levels rise from 0 (free) with the dial")
    for d in duty:
        if not 0 <= d <= 100:
            raise ValueError(f"dccd_ecu.manual: duty {d} % is outside 0-100")
    if e["parking_brake"] != "free" or e["auto"]["placeholder"] != "free":
        raise ValueError("dccd_ecu: only 'free' is defined for the parking brake and the auto placeholder")
    n = len(lock)
    return {
        "format": "drivetrain-controller/1",
        "id": e["controller"],
        "name": "DCCD control module, 2004-2005 WRX STi (US): manual mode",
        "drives": {"port": e["drives"], "quantity": "duty"},
        "inputs": [
            {"id": "mode", "type": "enum", "values": ["manual", "auto"], "default": "manual",
             "role": "manual mode switch"},
            {"id": "dial", "type": "integer", "min": 0, "max": n - 1, "default": 0,
             "role": "centre differential control dial, lowest position first"},
            {"id": "parking_brake", "type": "boolean", "default": False, "role": "parking brake switch"},
        ],
        "manual": {"levels": [{"dial": i, "lock_pct": lock[i], "duty": round(duty[i] / 100, 6)} for i in range(n)]},
        "parking_brake": "free",
        "auto": {"placeholder": "free"},
        "outputs": [
            {"id": "duty", "role": "PWM duty to the coil port (0-1)"},
            {"id": "lock_pct", "role": "the lock the module commands: the indicator's lock ratio, 0 when freed"},
            {"id": "selected_lock_pct", "role": "the dial's lock ratio in manual mode (null in auto)"},
            {"id": "auto_light", "role": "the AUTO light"},
            {"id": "freed_by", "role": "why the differential is free despite the dial: parking_brake, auto_placeholder or null"},
            {"id": "placeholder", "role": "true while the output comes from the undocumented auto mode's placeholder"},
        ],
        "provenance": {
            "spec": "specs/drivetrain_2004_2005.yaml (dccd_ecu)",
            "documented": "lock ratios 0/15/35/65/85/100 % and AUTO; the parking brake frees the differential "
                          "(output under 0.5 V); 6.0-7.0 V output at lock, engine off (user_manuals_2026_12 6MT-8, 6MT-9)",
            "estimate": {"duty": " ".join(m["duty_status"].split()), "dial": " ".join(m["dial_status"].split())},
            "not_documented": "auto mode: " + e["auto"]["status"],
            "inputs_not_used": [x for x in e["inputs"] if x not in ("parking brake switch", "manual mode switch",
                                                                    "centre differential control dial")],
        },
    }


def write(out: Path | None = None) -> Path:
    doc = controller(load())
    out = out or ROOT / "sim" / "controllers" / f"{doc['id']}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
    return out


if __name__ == "__main__":
    print(write())
