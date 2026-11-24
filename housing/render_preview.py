"""Render a preview sheet of the exported STLs (print orientation) plus the assembled housing."""
import struct
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))


def load(p):
    b = p.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    return np.frombuffer(b[84:], dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")], count=n)["v"]


def draw(ax, tris, color, title=None, elev=28, azim=-55):
    light = np.array([0.4, -0.5, 0.75]) / np.linalg.norm([0.4, -0.5, 0.75])
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
    shade = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
    base = np.array(matplotlib.colors.to_rgb(color))
    pc = Poly3DCollection(tris, facecolors=np.clip(base[None] * shade[:, None], 0, 1), edgecolor="none")
    ax.add_collection3d(pc)
    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    c, r = (lo + hi) / 2, (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1)); ax.view_init(elev, azim); ax.set_axis_off()
    if title:
        ax.set_title(title, fontsize=9)


parts = [("A_base", "base (upright, tree supports\nunder the rear knuckles)"), ("A_lid", "lid (upside down)"),
         ("A_left_side_cover", "left side cover"), ("A_bay_cover", "bay cover"), ("A_hood_cap", "hood cap"),
         ("A_cable_tray", "cable tray (upright)"),
         ("A_tooth_washer_lid_side", "tooth washer, lid side"), ("A_tooth_washer_knob_side", "tooth washer, knob side"),
         ("A_thumb_bolt", "thumb bolt (head down)"), ("A_nut", "nut"), ("A_ir_pins_x2", "IR pins x2")]
fig = plt.figure(figsize=(16, 13))
for i, (name, title) in enumerate(parts):
    ax = fig.add_subplot(4, 4, i + 1, projection="3d")
    draw(ax, load(HERE / "stl" / f"{name}.stl"), "#2f8f86", title)

# assembled (world coordinates, lid at 30 deg) from the model itself
import a_print as A  # noqa: E402
g = A.build()
asm = [(A.U([g[k] for k in g["fixed_names"]]), "#2f8f86"), (A.rot_lid(A.U([g[k] for k in g["moving_names"]]), 30), "#4fb5aa"),
       (g["atom"], "#9a9ea4"), (A.rot_lid(g["ir"], 30), "#e6e0d2"), (A.tube(A.lay(**A.FIXED_OPS), 1.0) + A.rot_lid(A.tube(A.lay(**A.MOVING_OPS), 1.0), 30), "#d4a72c"), (g["usb_plug"], "#4d525a")]
for j, (azim, title) in enumerate(((-60, "assembled, lid at 30 deg"), (130, "from behind (hinge, knob, stop ridges)"))):
    ax = fig.add_subplot(4, 4, 13 + j * 2, projection="3d")
    for m, col in asm:
        mesh = m.to_mesh()
        v = np.asarray(mesh.vert_properties)[:, :3]
        t = v[np.asarray(mesh.tri_verts)]
        t = t[:, :, [0, 2, 1]] * np.array([1, -1, 1])          # Y-up -> Z-up for display
        draw(ax, t, col, None, elev=22, azim=azim)
    ax.set_title(title, fontsize=9)
    lo = np.array([-25, -40, -5]); hi = np.array([25, 30, 40])
    c, r = (lo + hi) / 2, 35
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)
fig.suptitle("Housing A v3 - printable parts (as they sit on the A1 bed) and assembly", fontsize=13)
plt.tight_layout()
out = HERE / "A_parts_preview.png"
fig.savefig(out, dpi=80)
print(out)

