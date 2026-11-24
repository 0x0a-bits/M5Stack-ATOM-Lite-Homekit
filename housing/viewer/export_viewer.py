"""Export housing A v3 parts in assembled (world) position for the web viewer. Lid parts at 0 deg."""
import json
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import a_print as A  # noqa: E402

OUT = Path(__file__).resolve().parent
(OUT / "parts").mkdir(parents=True, exist_ok=True)


def stl(m, path):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    f = np.asarray(mesh.tri_verts)
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as fh:
        fh.write(b"housing A v3".ljust(80, b" "))
        fh.write(struct.pack("<I", len(f)))
        fh.write(rec.tobytes())
    return len(f)


g = A.build()
parts = {
    # name: (manifold, group, label, print part?)
    "base": (g["base"], "fixed", "Base", True),
    "tray": (g["tray"], "fixed", "Cable tray", True),
    "left_cover": (g["left_cover"], "fixed", "Left side cover", True),
    "bay_cover": (g["bay_cover"], "fixed", "Bay cover", True),
    "washer_f": (g["washer_f"], "fixed", "Tooth washer, knob side", True),
    "bolt": (g["bolt"], "fixed", "Thumb bolt", True),
    "lid": (g["lid"], "moving", "Lid", True),
    "hood_cap": (g["hood_cap"], "moving", "Hood cap", True),
    "pins": (g["pins"], "moving", "IR pins", True),
    "washer_m": (g["washer_m"], "moving", "Tooth washer, lid side", True),
    "nut": (g["nut"], "moving", "Nut", True),
    "atom": (g["atom"] + g["atom_grove_plug"], "fixed", "ATOM Lite (+ Grove plug)", False),
    "usb": (g["usb_plug"], "fixed", "USB-C cable", False),
    "ir": (g["ir"] + g["ir_grove_plug"], "moving", "Unit IR (+ Grove plug)", False),
    "cable_fixed": (A.ribbon(A.ribbon_wires(A.lay(**A.FIXED_OPS), A.FIXED_KEYS, 5.0, 1.25)[0], 1.25), "fixed", "Grove cable", False),
    "cable_moving": (A.ribbon(A.ribbon_wires(A.lay(**A.MOVING_OPS), A.MOVING_KEYS, 5.0, 1.25)[0], 1.25), "moving", "Grove cable", False),
}
meta = {}
for k, (m, grp, label, printed) in parts.items():
    n = stl(m, OUT / "parts" / f"{k}.stl")
    meta[k] = dict(group=grp, label=label, printed=printed, tris=n)
# pack for the web page: {name: base64 float32 triangle positions}
import base64
packed = {}
for k, (m, *_rest) in parts.items():
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    packed[k] = base64.b64encode(v[np.asarray(mesh.tri_verts)].reshape(-1).tobytes()).decode()
(OUT / "parts.json").write_text(json.dumps(packed))
print(json.dumps({k: v["tris"] for k, v in meta.items() if not k.startswith("_")}))
print(sum(p.stat().st_size for p in (OUT / "parts").glob("*.stl")) / 1e6, "MB")
