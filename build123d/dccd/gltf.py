"""glTF helpers shared by the build scripts."""
import json
import struct
from pathlib import Path


def add_extras(glb_path: Path, extras_by_name: dict):
    """Write glTF `extras` onto nodes, matched by name. GLB = header + JSON chunk + BIN chunk."""
    data = glb_path.read_bytes()
    json_len = struct.unpack_from("<I", data, 12)[0]
    doc = json.loads(data[20:20 + json_len])
    rest = data[20 + json_len:]
    for node in doc.get("nodes", []):
        base = node.get("name", "").rsplit("_", 1)
        key = node.get("name") if node.get("name") in extras_by_name else base[0]
        if key in extras_by_name:
            node["extras"] = extras_by_name[key]
    blob = json.dumps(doc, separators=(",", ":")).encode()
    blob += b" " * (-len(blob) % 4)
    out = struct.pack("<4sII", b"glTF", 2, 12 + 8 + len(blob) + len(rest))
    out += struct.pack("<I4s", len(blob), b"JSON") + blob + rest
    glb_path.write_bytes(out)
