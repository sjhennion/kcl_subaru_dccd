"""specs/drivetrain_2004_2005.yaml -> sim/systems/drivetrain_2004_2005.json (drivetrain-system/1).

Each stage is a component. A stage that is not built yet is the stub component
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
    return yaml.safe_load(path.read_text())


def _body(ref: str, root: str) -> str:
    """'dccd.carrier' -> 'carrier' for the root component, whose ids keep no prefix."""
    return ref.split(".", 1)[1] if ref.startswith(root + ".") else ref


def system(spec: dict, dccd_component: dict, root: str = "dccd") -> dict:
    stages = spec["stages"]
    components, connections, ports = [], [], []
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
            if c and c["kind"] == "gear_mesh":
                pair = yaml.safe_load((ROOT / st["spec"]).read_text())["pair"]
                connections.append({"type": "gear_mesh", "a": _body(c["to"], root), "b": f"{sid}.shaft",
                                    "teeth_a": pair["teeth"], "teeth_b": round(pair["teeth"] / pair["ratio"]),
                                    "note": f"{c['via']}; external mesh, ratio {pair['ratio']:.3f}"})
            elif c:
                raise ValueError(f"{sid}: no connection rule for {c['kind']}")
        if "port" in st:
            p = st["port"]
            ports.append({"id": p["id"], "from": f"{sid}.in" if p["id"] == "input" else f"{sid}.out", "role": p["role"]})
    cp = spec["coil_port"]
    ports.append({"id": cp["id"], "from": cp["from"], "role": cp["role"]})
    return {
        "format": "drivetrain-system/1",
        "id": spec["system"],
        "name": spec["applies_to"],
        "integration": dccd_component["integration"],
        "coordinates": list(dccd_component["coordinates"]),
        "components": components,
        "connections": connections,
        "ports": ports,
        "provenance": {"spec": "specs/drivetrain_2004_2005.yaml", "root": root,
                       "stubs": [c["id"] for c in components if c["status"] == "stub"]},
    }


def write(out: Path | None = None) -> Path:
    dccd = json.loads((ROOT / "sim" / "components" / "dccd_2004_2005.json").read_text())
    doc = system(load(), dccd)
    out = out or ROOT / "sim" / "systems" / f"{doc['id']}.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(doc, indent=1) + "\n")
    return out


if __name__ == "__main__":
    print(write())
