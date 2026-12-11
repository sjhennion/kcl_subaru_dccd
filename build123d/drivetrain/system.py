"""specs/drivetrain_2004_2005.yaml -> sim/systems/drivetrain_2004_2005.json (drivetrain-system/1).

Each stage is a component. A built stage is joined to its neighbour 1:1 (a spline or a bolted
flange) and adds its own coordinates less the joined body (the rear differential: its cross and
one side gear). A stage that is not built yet is the stub component
(sim/components/stub_shaft.json): a massless shaft joined 1:1 to its neighbours, so the system
gives exactly the DCCD's results until real parts replace the stubs (sim/SPEC.md section 9).
"""
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SPEC = ROOT / "specs" / "drivetrain_2004_2005.yaml"
STUB = "components/stub_shaft.json"


def load(path: Path = SPEC) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _body(ref: str, root: str) -> str:
    """'dccd.carrier' -> 'carrier' for the root component, whose ids keep no prefix."""
    return ref.split(".", 1)[1] if ref.startswith(root + ".") else ref


def system(spec: dict, dccd_component: dict, root: str = "dccd", docs: dict | None = None) -> dict:
    """docs: built stage id -> its component document (read from its file when not given)."""
    stages = spec["stages"]
    components, connections, ports = [], [], []
    coordinates = list(dccd_component["coordinates"])
    for sid, st in stages.items():
        if st["status"] == "stub":
            components.append({"id": sid, "file": STUB, "status": "stub", "stands_for": st["stands_for"]})
            to = _body(st["connects"]["to"], root)
            connections.append({"type": "ratio", "a": f"{sid}.shaft", "b": to, "ratio": 1,
                                "note": f"stub: {st['connects']['kind']} to {to}, 1:1 until {sid} is built"})
        else:
            entry = {"id": sid, "file": st["component"].removeprefix("sim/"), "status": st["status"]}
            if sid == root:
                entry["prefix"] = ""
            components.append(entry)
            c = st.get("connects")
            if c and c["kind"] in ("spline", "flange"):   # joined to its neighbour by a spline or a bolted flange: 1:1
                connections.append({"type": "ratio", "a": f"{sid}.{c['body']}", "b": _body(c["to"], root), "ratio": 1,
                                    "note": c["via"]})
            elif c:
                raise ValueError(f"{sid}: no connection rule for {c['kind']}")
            if sid != root:                       # its own freedoms: its coordinates less the joined body
                doc = (docs or {}).get(sid) or json.loads((ROOT / st["component"]).read_text(encoding="utf-8"))
                coordinates += [f"{sid}.{q}" for q in doc["coordinates"] if not (c and q == c["body"])]
        if "port" in st:
            p = st["port"]
            ports.append({"id": p["id"], "from": f"{sid}.in" if p["id"] == "input" else f"{sid}.out", "role": p["role"],
                          **({"engine": p["engine"]} if "engine" in p else {})})
    cp = spec["coil_port"]
    ports.append({"id": cp["id"], "from": cp["from"], "role": cp["role"]})
    e = spec["dccd_ecu"]                     # the controller that sets the coil port (drivetrain/ecu.py)
    controllers = [{"id": "dccd_ecu", "file": f"controllers/{e['controller']}.json", "drives": e["drives"]}]
    return {
        "format": "drivetrain-system/1",
        "id": spec["system"],
        "name": spec["applies_to"],
        "integration": dccd_component["integration"],
        "coordinates": coordinates,
        "components": components,
        "connections": connections,
        "ports": ports,
        "controllers": controllers,
        "provenance": {"spec": "specs/drivetrain_2004_2005.yaml", "root": root,
                       "stubs": [c["id"] for c in components if c["status"] == "stub"]},
    }


def write(out: Path | None = None) -> Path:
    from drivetrain import ecu
    ecu.write()                              # the controller file the system names
    dccd = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text(encoding="utf-8"))
    doc = system(load(), dccd)
    out = out or ROOT / "sim" / "systems" / f"{doc['id']}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8", newline="\n")
    return out


if __name__ == "__main__":
    print(write())
