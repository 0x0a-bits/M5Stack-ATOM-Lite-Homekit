"""A flat ribbon laid along a route, the way a real Grove ribbon behaves.

The Grove cable is 4 wires side by side: 5.0 mm wide and 1.25 mm thick (worst case 5.4 x 1.4), 200 mm
long of which about 12 mm sits inside the two plugs. A flat ribbon can only
  * bend across its flat side (the bend axis lies along its width),
  * twist on a straight run (kept under 20 deg per mm),
  * change direction in its own plane with a flat 45-degree fold (a crease), which doubles it locally.
Routes are written as ops; the builder refuses any bend that would need the ribbon to bend on its edge.
"""
import math

import numpy as np
from manifold3d import Manifold

RIB = {"nominal": (5.0, 1.25), "worst": (5.4, 1.4)}
CABLE_TOTAL, IN_PLUGS = 200.0, 12.0


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def _rot(v, k, a):
    k = _unit(k)
    return v * math.cos(a) + np.cross(k, v) * math.sin(a) + k * np.dot(k, v) * (1 - math.cos(a))


class Ribbon:
    def __init__(self, start, heading, width_dir, thickness=1.4):
        self.T = thickness
        self.p, self.h, self.w = np.array(start, float), _unit(heading), _unit(width_dir)
        self.pieces = [[(self.p.copy(), self.h.copy(), self.w.copy())]]
        self.creases, self.length, self.min_r, self.max_twist = [], 0.0, math.inf, 0.0

    def _push(self):
        self.pieces[-1].append((self.p.copy(), self.h.copy(), self.w.copy()))

    def S(self, L, twist_to=None, step=1.0):
        if L <= 1e-9:
            return self
        w0 = self.w.copy()
        w1 = w0 if twist_to is None else _unit(twist_to)
        w1 = w1 - np.dot(w1, self.h) * self.h
        w1 = _unit(w1)
        if np.dot(w1, w0) < 0:
            w1 = -w1
        ang = math.degrees(math.acos(max(-1, min(1, float(np.dot(w0, w1))))))
        self.max_twist = max(self.max_twist, ang / L)
        n = max(1, math.ceil(L / step))
        for i in range(1, n + 1):
            t = i / n
            self.p = self.p + self.h * (L / n)
            w = _unit((1 - t) * w0 + t * w1) if ang < 179 else w0
            self.w = _unit(w - np.dot(w, self.h) * self.h)
            self._push()
        self.length += L
        return self

    def A(self, r, deg, toward, step_deg=6.0):
        k = np.cross(self.h, _unit(toward))
        if np.linalg.norm(k) < 1e-6:
            raise ValueError("arc toward the current heading")
        k = _unit(k)
        if abs(np.dot(k, self.w)) < 0.995:
            raise ValueError(f"edgewise bend at {np.round(self.p, 1)}: width {np.round(self.w, 2)} vs axis {np.round(k, 2)}")
        self.w = k * np.sign(np.dot(k, self.w))
        n = max(2, math.ceil(deg / step_deg))
        da = math.radians(deg) / n
        for _ in range(n):
            self.p = self.p + r * (math.sin(da) * self.h + (1 - math.cos(da)) * np.cross(k, self.h))
            self.h = _unit(_rot(self.h, k, da))
            self._push()
        self.length += r * math.radians(deg)
        self.min_r = min(self.min_r, r)
        return self

    def C(self, toward, up=(0, 1, 0)):
        """Flat 45-degree fold: turn 90 deg in the ribbon's own plane, ribbon flips and sits one layer higher."""
        t = _unit(toward)
        if abs(np.dot(t, self.w)) < 0.995:
            raise ValueError("a crease can only turn toward the ribbon's width direction")
        nrm = np.cross(self.h, self.w)
        nrm = nrm if np.dot(nrm, up) >= 0 else -nrm
        self.creases.append((self.p.copy(), self.h.copy(), self.w.copy(), nrm.copy()))
        self.p = self.p + nrm * self.T
        self.h, self.w = t, self.h.copy()
        self.pieces.append([(self.p.copy(), self.h.copy(), self.w.copy())])
        return self

    # ---------- geometry
    def samples(self):
        return [np.array([s[0] for s in pc]) for pc in self.pieces]

    def solid(self, W, T, grow=0.0):
        """The ribbon as a solid (plus `grow` all round), creases included."""
        W2, T2 = W / 2 + grow, T / 2 + grow
        hulls = []
        for pc in self.pieces:
            for (p0, h0, w0), (p1, h1, w1) in zip(pc[:-1], pc[1:]):
                pts = []
                for p, h, w in ((p0, h0, w0), (p1, h1, w1)):
                    n = _unit(np.cross(h, w))
                    for a in (-W2, W2):
                        for b in (-T2, T2):
                            pts.append(p + w * a + n * b)
                hulls.append(Manifold.hull_points([tuple(q) for q in pts]))
        for p, h, w, n in self.creases:
            pts = [p + h * a + w * b + n * c for a in (-W2, W2) for b in (-W2, W2) for c in (-T2, T / 2 + self.T + grow)]
            hulls.append(Manifold.hull_points([tuple(q) for q in pts]))
        return Manifold.batch_boolean(hulls, __import__("manifold3d").OpType.Add)

    def wires(self, W, d):
        """Centrelines of the 4 wires (for drawing)."""
        out = [[] for _ in range(4)]
        pitch = (W - d) / 3
        for pc in self.pieces:
            for k in range(4):
                out[k].append(np.array([p + w * (k - 1.5) * pitch for p, h, w in pc]))
        return out

    def edge_points(self, W, T, every=3):
        pts = []
        for pc in self.pieces:
            for p, h, w in pc[::every]:
                n = _unit(np.cross(h, w))
                pts += [p + w * a + n * b for a in (-W / 2, W / 2) for b in (-T / 2, T / 2)]
        return np.array(pts)
