"""Export Ridge (fixed 40) STLs in print orientation, plus the assembled parts for the 3D viewer."""
import json
import sys
from pathlib import Path

sys.argv = ["x"]
import numpy as np
import a40_print as A
import fixed_concepts as F

OUT = Path(sys.argv[1] if len(sys.argv) > 1 else "a40_out")
r1, P, D = A.run("run 1 (nominal)", "nominal", 0.0)
r2, _, _ = A.run("run 2 (worst case)", "worst", 0.15)
fails = [k for R in (r1, r2) for k, v in R.items() if not v]
if fails:
    sys.exit(f"not exported, failing: {fails}")
OUT.mkdir(exist_ok=True)
stl = OUT / "stl"
stl.mkdir(exist_ok=True)


def to_bed(m):
    m = m.rotate([90, 0, 0])                       # model y (up) -> print z
    bb = m.bounding_box()
    return m.translate([-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]])


bez = A.bezel_local().rotate([-90, 0, 0])          # face down: local y -> -z
bb = bez.bounding_box()
bez = bez.translate([-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]])
files = {"R40_body.stl": to_bed(P["body"]), "R40_base_plate.stl": to_bed(P["plate"]), "R40_bezel.stl": bez}
for name, m in files.items():
    A.stl(m, stl / name, f"Ridge fixed 40 - {name}")
    b = m.bounding_box()
    print(f"{name}: {b[3]-b[0]:.1f} x {b[4]-b[1]:.1f} x {b[5]-b[2]:.1f} mm, {m.volume()/1000:.1f} cm3")
# viewer data: assembled positions
L = A.L
rib = L.ribbon("nominal")
W, d = F.RIB["nominal"]
wires = [np.vstack(w) for w in rib.wires(W, d)]
dv = A.devices(0.0)
data = {"parts": [{"name": "Body", "mesh": F.pack(P["body"]), "dir": [0, 14, 0]},
                  {"name": "Base plate", "mesh": F.pack(P["plate"]), "dir": [0, -14, 0]},
                  {"name": "Bezel", "mesh": F.pack(P["bezel"]), "dir": (F.N * 22).round(3).tolist()}],
        "devices": {"atom": F.pack(F.U([dv["atom"], dv["atom_plug"]])), "usb": F.pack(dv["usb"]),
                    "ir": F.pack(F.U([dv["ir"], dv["ir_plug"]])),
                    "led": F.pack(L.ir(F.cyly(2.5, 7.9, 8.6, -8, -5))), "rx": F.pack(L.ir(F.cyly(2.5, 7.9, 8.6, -8, 5)))},
        "wires": [F.pack(F.tube(w[::2], 0.6)) for w in wires],
        "led_pt": [round(float(c), 2) for c in L.led_point()], "aim": [round(float(c), 4) for c in F.N],
        "checks": {"run 1 (nominal)": {k: bool(v) for k, v in r1.items()}, "run 2 (worst case)": {k: bool(v) for k, v in r2.items()}}}
(OUT / "ridge40.json").write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
print("exported to", OUT)
