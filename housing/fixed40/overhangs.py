"""Every downward-facing surface of the body as printed (flat bottom on the bed), grouped into patches."""
import sys
sys.argv = ["x"]
import math
import numpy as np
import a40_print as A
from fixed_concepts import FLOOR


def patches(m, crit=45.0):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    t = v[f]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    ny = n[:, 1]
    bed = (ny < -0.999) & (np.abs(t[:, :, 1].max(1) - FLOOR) < 0.02)
    sel = np.where((ny < -math.cos(math.radians(crit))) & ~bed & (area > 1e-6))[0]
    # union-find over shared vertices
    parent = {i: i for i in sel}
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    by_vert = {}
    for i in sel:
        for vv in f[i]:
            by_vert.setdefault(int(vv), []).append(i)
    for tris in by_vert.values():
        for j in tris[1:]:
            a, b = find(tris[0]), find(j)
            if a != b:
                parent[a] = b
    groups = {}
    for i in sel:
        groups.setdefault(find(i), []).append(i)
    out = []
    for g in groups.values():
        g = np.array(g)
        flat = ny[g] < -0.996
        pts = t[g].reshape(-1, 3)
        out.append(dict(area=float(area[g].sum()), flat_area=float(area[g][flat].sum()),
                        bb=np.round(np.r_[pts.min(0), pts.max(0)], 1).tolist(),
                        worst_deg=round(float(np.degrees(np.arccos(np.clip(-ny[g].min(), -1, 1)))), 0)))
    return sorted(out, key=lambda d: -d["area"])


if __name__ == "__main__":
    P = A.build()
    tot_flat = tot_slope = 0
    for d in patches(P["body"]):
        slope = d["area"] - d["flat_area"]
        tot_flat += d["flat_area"]; tot_slope += slope
        if d["area"] > 2:
            kind = "flat (bridge)" if slope < 0.5 else ("SLOPED/CURVED" if d["flat_area"] < 0.5 else "mixed")
            print(f"{kind:14s} {d['area']:7.1f} mm2 (sloped part {slope:6.1f})  x {d['bb'][0]}..{d['bb'][3]}  y {d['bb'][1]}..{d['bb'][4]}  z {d['bb'][2]}..{d['bb'][5]}")
    print(f"\ntotal flat ceilings {tot_flat:.0f} mm2, sloped/curved overhangs flatter than 45 deg {tot_slope:.0f} mm2")
