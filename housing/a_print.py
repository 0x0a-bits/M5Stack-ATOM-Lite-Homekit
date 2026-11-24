"""Housing A (Flip-Lid Stack), version 3 - printable parts, full simulation, and STL export.

Changes after the first real print (2026-11-22 photos): the USB-C plug did not fit the round hole, the
Grove plug had to be forced/cut through the hinge, and the spare cable had nowhere to go.
  * CABLE TRAY: a 7 mm tray presses on under the base. The Grove cable drops from the front bay through a
    big slot in the floor, the spare is coiled in the tray, and it rises up a groove in the left-rear
    corner (open to the left side, closed by the left side cover). No narrow channels or strips any more.
  * USB-C: a rectangular 13 x 9 mm opening for a rectangular plug moulding (about 12 x 7.5 mm, estimated
    from the photos).
  * HINGE: Ø21 knuckles, Ø13 hollow centre (a 10.5 x 5.5 x 10 mm plug, about 1 mm bigger than the photo
    estimate, fits with room). Inside the lid the bore opens into an open-top chamber, so the plug can
    come along the hinge head first, tilt up and lift out. The threading check now sweeps the plug's
    whole swing, not just straight moves.
  * lock (24-tooth washers, printed bolt + nut), stops (lid on base at 0 deg, knuckle ridges at ~78 deg),
    ATOM under a rear lip and Unit IR on two pins are unchanged in principle.

Usage: python housing/a_print.py  -> run 1 (nominal) + run 2 (worst case); exports STLs only if both pass.
Outputs: housing/stl/*.stl, housing/a_print_results.json
"""
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

sys.path.insert(0, str(Path(__file__).parent))
from sim_a import (U, box, centroid, cylx, cylz, escaping_rays, lay, length,  # noqa: E402
                   min_bend_radius, report, tube, vol)

HERE = Path(__file__).parent
SEG = 72
# Grove plug and USB-C moulding. Ruler photos (2026-11-22): USB-C moulding about 12 wide x 6.5-7 thick,
# Grove plug about 10 wide, Grove cable a flat 4-wire ribbon about 5 wide. Modelled with margin:
PLUG_L, PLUG_W, PLUG_T = 10.0, 10.5, 5.5
USB_W, USB_H = 12.0, 7.5
AY, AZ = 17.0, -27.0            # hinge axis
RK, CLR = 10.5, 0.3             # knuckle radius (Ø21), moving clearance
HW = 18.5                       # half width (37 mm)
ZF, ZB = 23.0, -27.0            # front / back of base and lid (50 mm)
HB = 15.5                       # base top
TRAY = 8.0                      # cable tray height (under the base)
LY0, LT = 15.7, AY + RK         # lid bottom, lid top (flat, prints upside down)
FL = 17.7                       # lid floor top = Unit IR bottom
CAPB = LT - 2.0                 # underside of the hood cap
IZ = 5.0                        # Unit IR centre z
BORE = 6.5                      # Ø13 hollow centre
TRUN, BEAR = 7.7, 8.0           # trunnion outer radius, bearing radius
LOOSE = 1.1
LOCKS = list(range(0, 76, 15))
TRAVEL = 75
NOTCH = AZ + RK + 0.4
W = dict(DEV_GROW=0.0, RIB_W=5.0, WIRE=1.25)        # Grove ribbon: 4 wires side by side, 5.0 wide

XL0, XL1 = -HW, -9.0            # left fixed knuckle
XC0, XC1 = -7.6, 9.0            # lid centre knuckle (longer, room for the plug chamber)
XW0, XWT, XW1 = 9.0, 11.0, 11.8 # moving washer base / teeth / tips; fixed washer 11.0..13.8
XR0, XR1 = 13.8, HW             # right fixed knuckle
XK1 = HW + 5.0
CH_X0, CH_X1 = -7.0, 4.6        # lid chamber (plug tilts up here)


# ---------- helpers ----------
def rbox(w, d, y0, y1, r, cz=0.0):
    cs = CrossSection.square([w - 2 * r, d - 2 * r], True).offset(r, JoinType.Round, circular_segments=32)
    return Manifold.extrude(cs, y1 - y0).rotate([-90, 0, 0]).translate([0, y0, cz])


def cx(r, x0, x1, y=AY, z=AZ, seg=SEG):
    return cylx(r, x0, x1, y, z, seg=seg)


def hex_x(af, x0, x1, y, z):
    cs = CrossSection.circle(af / math.sqrt(3), 6).rotate(30)
    return Manifold.extrude(cs, x1 - x0).rotate([0, 90, 0]).translate([x0, y, z])


def thread_x(r, e, pitch, x0, x1, y, z):
    h = x1 - x0
    cs = CrossSection.circle(r, 48).translate([e, 0])
    m = Manifold.extrude(cs, h, n_divisions=max(8, int(h / pitch * 24)), twist_degrees=360.0 * h / pitch)
    return m.rotate([0, 90, 0]).translate([x0, y, z])


def vpin(r, y0, h, x, z, seg=32):
    return Manifold.cylinder(h, r, circular_segments=seg).rotate([-90, 0, 0]).translate([x, y0, z])


def rot_lid(m, t, shift=0.0):
    m = m.translate([shift, 0, 0]) if shift else m
    return m.translate([0, -AY, -AZ]).rotate([-t, 0, 0]).translate([0, AY, AZ])


def rot_pt(p, t, shift=0.0):
    x, y, z = p
    y0, z0 = y - AY, z - AZ
    a = math.radians(-t)
    return (x + shift, y0 * math.cos(a) - z0 * math.sin(a) + AY, y0 * math.sin(a) + z0 * math.cos(a) + AZ)


def bb(m):
    return tuple(round(c, 1) for c in m.bounding_box())


# ---------- cable route: straight runs + exact 3 mm arcs ----------
RX = -14.1                                                    # riser x (left-rear corner)
FIXED_OPS = dict(start=(0, 3.4, 13.6), heading=(0, 0, 1), ops=[
    ("A", 3, 90, (0, -1, 0)), ("L", 1.0),                    # out of the ATOM's plug, down through the floor slot
    ("A", 3, 90, (0, 0, -1)), ("L", 24.0),                   # back along the tray
    ("A", 3, 90, (-1, 0, 0)), ("L", -RX - 6.0),              # left, across the tray
    ("A", 3, 90, (0, 0, -1)), ("L", 1.6),                    # back into the left-rear corner
    ("A", 3, 90, (0, 1, 0)), ("L", 10.36),                   # up the corner groove
    ("A", 3, 45, (0, 0, -1)), ("L", 4.24),                   # lean back into the knuckle
    ("A", 3, 90, (1, 0, 0)), ("L", (-RX - 3.0) - 8.0)])      # onto the hinge axis, to x = -8
MOVING_OPS = dict(start=(-8.0, AY, AZ), heading=(1, 0, 0), ops=[
    ("L", 5.0),                                               # along the axis to x = -3
    ("A", 3, 90, (0, 1, 0)), ("A", 3, 90, (0, 0, 1)),         # up out of the bore, forward under the cap
    ("A", 3, 38.4, (0, -1, 0)), ("A", 3, 38.4, (0, 0, 1)),    # down into line with the IR's plug
    ("L", 5.27)])
TWIST_FREE = (-3.0) - (RX + 3.0)


# Which way the ribbon's width points along each route (by distance along the route, mm). A flat cable only
# bends flatwise (width along the bend axis) and twists gently on the straights between bends.
X_, Y_, Z_ = (1, 0, 0), (0, 1, 0), (0, 0, 1)
FIXED_KEYS = [(0, X_), (12, X_),                 # flat through the floor slot and onto the tray floor
              (32, Y_), (47, Y_),                # on edge for the two turns in the tray
              (59, X_), (69, X_),                # twists back flat round the corner, flat up the groove, flatwise lean-back
              (79, (0, -1, -1)), (90, Z_)]       # turning into the hinge
MOVING_KEYS = [(0, Z_), (4, Z_), (14.5, X_), (99, X_)]   # out of the bore, then flat to the IR's plug


def ribbon_wires(samples, keys, width, wire):
    """Centrelines of the 4 wires of a flat ribbon following `samples`, width direction from `keys`."""
    s = np.asarray(samples, float)
    t = np.gradient(s, axis=0)
    t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
    arc = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(s, axis=0), axis=1))])
    ks = np.array([k[0] for k in keys], float)
    kv = np.array([np.array(k[1], float) / np.linalg.norm(k[1]) for k in keys])
    ws, prev = [], None
    for a, tg in zip(arc, t):
        i = int(np.clip(np.searchsorted(ks, a) - 1, 0, len(ks) - 2))
        f = float(np.clip((a - ks[i]) / (ks[i + 1] - ks[i]), 0, 1))
        w = (1 - f) * kv[i] + f * kv[i + 1]
        w = w - np.dot(w, tg) * tg
        if np.linalg.norm(w) < 1e-3:
            w = prev - np.dot(prev, tg) * tg
        w /= np.linalg.norm(w)
        if prev is not None and np.dot(w, prev) < 0:
            w = -w
        ws.append(w)
        prev = w
    ws = np.array(ws)
    pitch = (width - wire) / 3.0
    return [s + ws * (k - 1.5) * pitch for k in range(4)], ws, arc


def ribbon(wires, wire, a=0, b=None):
    return U([tube(wl[a:b], wire / 2) for wl in wires])


def twist_rate(ws, arc, a=0, b=None):
    """Largest twist of the ribbon about its own length, degrees per mm (over 2 mm windows)."""
    ws, arc = ws[a:b], arc[a:b]
    best, j = 0.0, 0
    for i in range(len(ws)):
        while j < len(ws) - 1 and arc[j] - arc[i] < 2.0:
            j += 1
        if arc[j] - arc[i] >= 1.9:
            best = max(best, math.degrees(math.acos(min(1.0, abs(float(np.dot(ws[i], ws[j])))))) / (arc[j] - arc[i]))
    return best


def washer_m():
    w = cx(10.3, XW0, XWT, 0, 0) - cx(3.4, XW0 - 1, XWT + 1, 0, 0)
    teeth = []
    for k in range(24):
        a0 = math.radians(k * 15)
        pts = []
        for r in (3.7, 10.1):
            for da in (-7.5, 7.5):
                a = a0 + math.radians(da)
                pts.append([XWT, r * math.sin(a), r * math.cos(a)])
            pts.append([XW1, r * math.sin(a0), r * math.cos(a0)])
        teeth.append(Manifold.hull_points(pts))
    w = w + U(teeth)
    keys = U([cylx(1.35, XW0 - 1, XWT, 7.5 * math.sin(math.radians(a)), 7.5 * math.cos(math.radians(a)), seg=24)
              for a in (0, 90, 180, 270)])
    return w - keys


# ---------- parts ----------
def build():
    dg = W["DEV_GROW"]
    g = {}
    ridges = U([box(x0, x1, AY + RK - 0.7, AY + RK + 0.9, AZ - 2.6, AZ - 1.2)
                for x0, x1 in ((XL0, XL1 - 0.3), (XR0 + 0.2, XR1))])

    # ---- BASE (prints upright on its floor; tree supports under the knuckles behind the back edge)
    outer = rbox(2 * HW, ZF - ZB, 0, HB, 4.0, (ZF + ZB) / 2)
    base = outer + cx(RK, XL0, XL1) + cx(RK, XR0, XR1) + ridges
    side_open = U([box(-HW - 0.1, -11.0, -0.1, HB, -23.5, -17.0),            # corner groove up from the tray (6.2 x 6.5 open past the cover, fits the 5 mm ribbon flat)
                   box(-HW - 0.1, -11.5, 8.0, AY + 1.5, ZB, -18.5),            # bend into the knuckle
                   box(-HW - 0.1, -11.5, 10.0, AY + 1.5, ZB - 2.0, ZB),
                   cx(BORE, -HW - 0.1, -12.4)])                                # Ø13 bore, open at the left end
    lip_groove = rbox(34.9, 47.9, -0.1, 1.3, 2.95, (ZF + ZB) / 2) - rbox(31.9, 44.9, -1, 2, 1.45, (ZF + ZB) / 2)
    voids = [box(-12.3, 12.3, 2, HB + 1, -14.8, 9.8),                          # ATOM pocket
             box(-12.3, 12.3, 2, HB + 1, 9.8, 20.3),                           # front bay
             box(-6.0, 6.0, -0.1, 2.1, 12.0, 19.0),                            # floor slot down to the tray
             box(-USB_W / 2 - 0.5, USB_W / 2 + 0.5, 9.2 - USB_H / 2 - 0.75, 9.2 + USB_H / 2 + 0.75, 20.2, ZF + 1),  # USB-C 13 x 9
             box(-12.65, 12.65, 14.5, HB + 1, 9.85, 20.35),                    # bay cover rebate
             side_open, lip_groove]
    base = base - U(voids) - cx(RK + 0.4, XL1, XR0) - cx(BEAR, -12.5, XL1 + 0.01) - cx(3.4, XR0 - 1, XR1 + 1)
    base = base + box(5.5, 12.3, 2, 3.2, 10.0, 11.0) + box(-12.3, -5.5, 2, 3.2, 10.0, 11.0)   # low front stops
    base = base + box(-11, 11, 12.0, 13.0, -14.8, -13.5)                                    # rear lip over the ATOM
    keys_f = U([cylx(1.2, XR0 - 1.2, XR0 + 0.01, AY + 7.5 * math.sin(math.radians(a)), AZ + 7.5 * math.cos(math.radians(a)), seg=24)
                for a in (7.5, 187.5)])
    g["base"] = base + keys_f
    g["left_cover"] = side_open ^ box(-HW, -17.2, -5, 40, -40, 40)

    # ---- CABLE TRAY (open-top box under the base, 1.2 mm walls and floor, holds the spare cable; prints upright)
    tray = rbox(2 * HW, ZF - ZB, -TRAY, 0, 4.0, (ZF + ZB) / 2) - rbox(2 * HW - 2.4, ZF - ZB - 2.4, -TRAY + 1.2, 1, 2.8, (ZF + ZB) / 2)
    lip = rbox(34.6, 47.6, 0, 1.1, 2.8, (ZF + ZB) / 2) - rbox(32.2, 45.2, -1, 2, 1.6, (ZF + ZB) / 2)
    g["tray"] = tray + (lip - box(-HW, -14.0, -1, 2, -24.0, -11.0))      # gap in the lip along the cable's corner run

    # ---- BAY COVER
    cover = box(-12.2, 12.2, 11.8, 14.5, 9.9, 20.2) + box(-12.6, 12.6, 14.5, HB, 10.0, 20.2) \
        + box(-11.0, 11.0, 11.8, 12.8, 8.0, 9.9)
    g["bay_cover"] = cover - box(-USB_W / 2 - 0.3, USB_W / 2 + 0.3, 11.0, 9.2 + USB_H / 2 + 0.3, 5.0, 21.0)

    # ---- LID (prints upside down, flat top on the bed)
    lid = rbox(2 * HW, ZF - ZB, LY0, LT, 4.0, (ZF + ZB) / 2)
    lid = lid - box(-30, XC0 - 0.01, -10, 60, -40, NOTCH) - box(XC1, 30, -10, 60, -40, NOTCH)
    kn_c = cx(RK, XC0, XC1)
    back = box(XC0, XC1 - 0.3, AY, LT, AZ - 7.5, AZ)                    # squared back over the chamber
    trun = cx(TRUN, -11.0, XC0 + 0.01)
    keys_m = U([cylx(1.2, XC1 - 0.01, XC1 + 1.2, AY + 7.5 * math.sin(math.radians(a)), AZ + 7.5 * math.cos(math.radians(a)), seg=24)
                for a in (90, 270)])
    lid = lid + kn_c + back + trun + keys_m
    lvoids = [box(-12.3, 12.3, FL, LT + 1, -11.3, 21.3),                      # Unit IR pocket
              cx(BORE, -11.1, CH_X1),                                         # Ø13 bore through trunnion + knuckle
              box(CH_X0, CH_X1, AY, CAPB + 0.01, AZ - 5.6, AZ + 5.6),         # open-top chamber (plug tilts up)
              box(-5.5, 5.5, FL, CAPB + 0.01, AZ + 5.59, -11.29),             # forward under the cap to the IR
              box(-7.3, 6.15, CAPB, LT + 1, AZ - 5.9, -10.35),                # hood cap rebate
              hex_x(10.3, 5.6, XC1 + 0.01, AY, AZ)]                           # nut pocket
    for x in (-8.0, 8.0):
        lvoids += [vpin(2.35, LY0 - 0.1, 2.2, x, 1.0), vpin(3.5, LY0 - 0.1, 1.1, x, 1.0)]
    g["lid"] = lid - U(lvoids)
    g["hood_cap"] = box(-7.3, 6.15, CAPB, LT, AZ - 5.9, -10.35) - box(-12.3, 12.3, 0, FL + 8.2, -11.4, 0)
    g["pins"] = U([vpin(3.3, LY0, 1.0, x, 1.0) + vpin(2.4, LY0 + 1.0, 7.3, x, 1.0) for x in (-8.0, 8.0)])

    # ---- TOOTH LOCK
    wm = washer_m()
    g["washer_m"] = wm.translate([0, AY, AZ])
    ring = cx(10.2, XWT, XW1, 0, 0) - cx(3.6, XWT - 1, XW1 + 1, 0, 0)
    wf = cx(10.3, XW1, XR0, 0, 0) - cx(3.4, XW1 - 1, XR0 + 1, 0, 0) + (ring - wm)
    wf = wf - U([cylx(1.35, XW1, XR0 + 1, 7.5 * math.sin(math.radians(a)), 7.5 * math.cos(math.radians(a)), seg=24)
                 for a in (7.5, 97.5, 187.5, 277.5)])
    g["washer_f"] = wf.translate([0, AY, AZ])
    head = cx(6.5, XR1, XK1) + U([box(XR1 + 0.5, XK1, -0.7, 0.7, 6.0, 7.2).rotate([k * 30, 0, 0])
                                 for k in range(12)]).translate([0, AY, AZ])
    g["bolt"] = head + (thread_x(2.65, 0.35, 1.25, 0.0, XR1 + 0.01, AY, AZ) ^ box(6.1, 40, -40, 80, -60, 20))
    g["nut"] = hex_x(10.0, 5.9, XC1, AY, AZ) - thread_x(2.9, 0.35, 1.25, 0.0, XC1 + 0.2, AY, AZ)

    # ---- devices (seated)
    g["atom"] = box(-12 - dg, 12 + dg, 2, 11.5 + dg, -14.5 - dg, 9.5 + dg)
    g["atom_grove_plug"] = box(-4.3, 4.3, 2.2, 5.6, 9.5 + dg, 12.5)
    g["usb_plug"] = box(-USB_W / 2, USB_W / 2, 9.2 - USB_H / 2, 9.2 + USB_H / 2, 9.55 + dg, 34.5) \
        + cylz(3.0, 34.5, 54.5, 0, 9.2, r2=2.2)
    ir = box(-12 - dg, 12 + dg, FL, FL + 8 + dg, IZ - 16 - dg, IZ + 16 + dg)
    g["ir"] = ir - U([vpin(2.5, FL - 1, 10, x, 1.0) for x in (-8.0, 8.0)])
    g["ir_grove_plug"] = box(-5, 5, FL + 1.4, FL + 6.6, IZ - 19, IZ - 16)
    g["led"] = (5.0, FL + 8.1, IZ + 8)

    g["fixed_names"] = ["base", "tray", "left_cover", "bay_cover", "washer_f"]
    g["moving_names"] = ["lid", "hood_cap", "pins", "washer_m", "bolt", "nut"]
    g["env_fixed"] = outer + rbox(2 * HW, ZF - ZB, -TRAY, 0.01, 4.0, (ZF + ZB) / 2) + cx(RK, XL0, XR1) + cx(6.5, XR1, XK1) + ridges
    g["env_moving"] = rbox(2 * HW, ZF - ZB, LY0, LT, 4.0, (ZF + ZB) / 2) + kn_c + back
    return g


# ---------- STL ----------
def write_stl(m, path):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    f = np.asarray(mesh.tri_verts)
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as fh:
        fh.write(b"ATOM IR housing A v3 - PLA - mm".ljust(80, b" "))
        fh.write(struct.pack("<I", len(f)))
        fh.write(rec.tobytes())


ORIENT = {
    "base": ([90, 0, 0], 1), "tray": ([90, 0, 0], 1), "lid": ([-90, 0, 0], 1), "left_cover": ([0, -90, 0], 1),
    "bay_cover": ([-90, 0, 0], 1), "hood_cap": ([90, 0, 0], 1), "washer_m": ([0, -90, 0], 1),
    "washer_f": ([0, 90, 0], 1), "bolt": ([0, 90, 0], 1), "nut": ([0, -90, 0], 1), "pins": ([90, 0, 0], 1),
}


def to_bed(m, rot):
    m = m.rotate(rot)
    b = m.bounding_box()
    return m.translate([-(b[0] + b[3]) / 2, -(b[1] + b[4]) / 2, -b[2]])


def overhang_mm2(m, max_angle=45):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    t = v[f]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    area = np.linalg.norm(n, axis=1) / 2
    nz = n[:, 2] / np.maximum(np.linalg.norm(n, axis=1), 1e-12)
    zc = t[:, :, 2].mean(1)
    down = (nz < -math.cos(math.radians(max_angle))) & (zc > 0.3)
    return float(area[down].sum())


# ---------- simulation ----------
def run(label):
    g = build()
    R = {}
    fixed = U([g[k] for k in g["fixed_names"]] + [g["atom"], g["atom_grove_plug"], g["usb_plug"]])
    moving_parts = U([g[k] for k in ("lid", "hood_cap", "pins", "washer_m")] + [g["ir"], g["ir_grove_plug"]])
    moving_tight = U([moving_parts, g["nut"], g["bolt"]])
    lid_body = U([g["lid"], g["hood_cap"], g["pins"], g["ir"], g["ir_grove_plug"]])
    fixed_body = U([g[k] for k in g["fixed_names"] if k != "washer_f"] + [g["atom"], g["atom_grove_plug"], g["usb_plug"]])
    print(f"\n===== {label} =====")

    # 1 tilt
    rows = [(t, round(vol(rot_lid(moving_parts, t, -LOOSE) ^ fixed), 3)) for t in range(-6, TRAVEL + 9)]
    inside = [v for t, v in rows if 0 <= t <= TRAVEL]
    hit_lo = max((t for t, v in rows if t < 0 and v > 0.01), default=None)
    hit_hi = min((t for t, v in rows if t > TRAVEL and v > 0.01), default=None)
    R["sweep"] = report("1  tilt 0-75 deg, knob loose", max(inside) < 0.01, f"max overlap {max(inside)} mm3; stops catch at {hit_lo} and {hit_hi} deg")
    if max(inside) >= 0.01:
        t = max((r for r in rows if 0 <= r[0] <= TRAVEL), key=lambda r: r[1])[0]
        for k in ("lid", "hood_cap", "pins", "washer_m", "ir"):
            for f in g["fixed_names"] + ["atom"]:
                o = rot_lid(g[k], t, -LOOSE) ^ g[f]
                if vol(o) > 0.01:
                    print(f"      at {t} deg {k} x {f}: {vol(o):.2f} mm3 {bb(o)}")
    R["stops"] = report("1b end stops", hit_lo is not None and hit_lo >= -3 and hit_hi is not None and hit_hi <= TRAVEL + 6, f"{hit_lo} / {hit_hi} deg")
    locked = {t: round(vol(rot_lid(moving_tight, t) ^ fixed), 2) for t in LOCKS}
    between = {t + 7: round(vol(rot_lid(g["washer_m"], t + 7) ^ g["washer_f"]), 1) for t in LOCKS[:-1]}
    R["lock"] = report("1c knob tight: teeth mesh at each 15 deg step", max(locked.values()) < 0.5 and min(between.values()) > 2,
                       f"overlap at steps {locked} mm3; half a step off, the teeth would overlap {between} mm3")
    if max(locked.values()) >= 0.5:
        for k in ("lid", "hood_cap", "pins", "washer_m", "nut", "bolt"):
            for f in g["fixed_names"]:
                o = rot_lid(g[k], 15) ^ g[f]
                if vol(o) > 0.05:
                    print(f"      at 15 deg {k} x {f}: {vol(o):.2f} mm3 {bb(o)}")
    gaps = {t: round(rot_lid(lid_body, t, -LOOSE).min_gap(fixed_body, 5.0), 2) for t in LOCKS}
    R["clearance"] = report("2  smallest gap, lid to base", min(gaps.values()) >= 0.15, f"{gaps} mm")

    # 3 cable
    sf, sm = lay(**FIXED_OPS), lay(**MOVING_OPS)
    print(f"   (route: fixed ends {np.round(sf[-1], 2)}, lid part starts {np.round(sm[0], 2)}, ends {np.round(sm[-1], 2)})")
    rw, wd = W["RIB_W"], W["WIRE"]
    wf, wsf, af = ribbon_wires(sf, FIXED_KEYS, rw, wd)
    wm, wsm, am = ribbon_wires(sm, MOVING_KEYS, rw, wd)
    cf, cfp = ribbon(wf, wd), ribbon(wf, wd, 12)                    # first/last 3 mm = the cable entering a plug
    cm, cmp_ = ribbon(wm, wd), ribbon(wm, wd, 0, -12)
    vis_pts_f = np.vstack([w[::5] for w in wf[::3]])                # outer wires
    vis_pts_m = np.vstack([w[::4] for w in wm[::3]])
    pinch, exposed, vis = {}, {}, {}
    for t in LOCKS:
        mat = U([fixed, rot_lid(moving_parts, t)])
        pinch[t] = round(vol((cfp + rot_lid(cmp_, t)) ^ mat), 2)
        exposed[t] = round(vol((cf + rot_lid(cm, t)) - (g["env_fixed"] + rot_lid(g["env_moving"], t))), 2)
        if t in (0, 30, 75):
            vis[t] = escaping_rays(mat, np.vstack([vis_pts_f, np.array([rot_pt(p, t) for p in vis_pts_m])]))
    R["cable_fit"] = report(f"3a {rw} mm ribbon has room (no pinch)", max(pinch.values()) < 0.05, f"{pinch} mm3")
    if max(pinch.values()) >= 0.05:
        for k in g["fixed_names"] + g["moving_names"] + ["atom", "atom_grove_plug", "usb_plug", "ir", "ir_grove_plug"]:
            o = (cfp + cmp_) ^ g[k]
            if vol(o) > 0.02:
                print(f"      pinch at {k}: {vol(o):.2f} mm3 {bb(o)}")
    R["cable_out"] = report("3b cable inside the outline", max(exposed.values()) < 0.05, f"{exposed} mm3")
    R["cable_seen"] = report("3c cable can't be seen (42-direction ray test)", all(len(v) == 0 for v in vis.values()),
                             "; ".join(f"{t} deg: {len(v)} visible {[tuple(float(c) for c in p) for p in v[:4]]}" for t, v in vis.items()))
    rf, _ = min_bend_radius(sf)
    rm, _ = min_bend_radius(sm)
    R["bend"] = report("3d bends", min(rf, rm) >= 2.95, f"smallest radius {min(rf, rm):.2f} mm")
    R["twist"] = report("3e twist", 45 / TWIST_FREE <= 7, f"laid in at 45 deg: at most 45 deg over {TWIST_FREE:.1f} mm = {45 / TWIST_FREE:.1f} deg/mm")
    tr = max(twist_rate(wsf, af), twist_rate(wsm, am))
    R["ribbon_twist"] = report("3e2 flat ribbon twist as laid", tr <= 20, f"at most {tr:.1f} deg/mm (a 4-wire ribbon twists easily up to about 20)")
    Lr = length(sf) + length(sm)
    R["length"] = report("3f cable length", Lr + 12 <= 200, f"route {Lr:.0f} mm; about {200 - Lr - 12:.0f} mm spare goes in the tray "
                         f"(tray floor {2 * HW - 2.4:.0f} x {ZF - ZB - 2.4:.0f} mm, {TRAY - 1.2:.1f} mm deep)")

    # 4 assembly, in order
    atom_u = g["atom"] + g["atom_grove_plug"]
    dgw = W["DEV_GROW"]
    A0, back = 10, 0.3 - dgw - 0.02
    pose = lambda a, dz: atom_u.translate([0, -(11.5 + dgw), 14.5 + dgw]).rotate([-a, 0, 0]).translate([0, 11.5 + dgw, -14.5 - dgw + dz])
    hits = [vol(pose(A0, 4.0).translate([0, dy, 0]) ^ g["base"]) for dy in np.arange(15, -0.01, -0.5)]
    hits += [vol(pose(A0, dz) ^ g["base"]) for dz in np.arange(4.0, -back - 0.01, -0.25)]
    hits += [vol(pose(a, -back if a > 0 else 0.0) ^ g["base"]) for a in range(A0, -1, -1)]
    R["fit_atom"] = report("4a ATOM tilts in under the rear lip", max(hits) < 0.01, f"overlap {max(hits):.2f} mm3")
    lid_unit = U([g["lid"], g["pins"], g["nut"]])
    stat = U([g["base"], atom_u])
    lo = [vol(lid_unit.translate([3.4, dy, 0]) ^ stat) for dy in np.arange(20, -0.01, -0.5)]
    sl = [vol(lid_unit.translate([dx, 0, 0]) ^ stat) for dx in np.arange(3.4, -LOOSE - 0.01, -0.25)]
    R["fit_lid"] = report("4b lid goes on: lower beside, slide the hollow pin into the knuckle", max(lo + sl) < 0.01,
                          f"overlap lowering {max(lo):.2f}, sliding {max(sl):.2f} mm3")
    if max(lo + sl) >= 0.01:
        for dx in (3.4, 0.0, -LOOSE):
            o = lid_unit.translate([dx, 0, 0]) ^ stat
            if vol(o) > 0.01:
                print(f"      lid at dx {dx}: {vol(o):.2f} mm3 {bb(o)}")
    R["fit_lock"] = report("4c washers, nut and bolt fit (knob tight)", vol(g["bolt"] ^ U([g["nut"], g["base"], g["washer_f"], g["washer_m"], g["lid"]])) < 0.05,
                           f"bolt overlap {vol(g['bolt'] ^ U([g['nut'], g['base'], g['washer_f'], g['washer_m'], g['lid']])):.3f} mm3")
    # 4d threading: plug PLUG_L long (along travel) x PLUG_W x PLUG_T. It goes head first along the Ø13 bore
    # from the open left end, into the lid's chamber, tilts head up (swept 0..90 deg in 5 deg steps, kept
    # against the bore bottom) and lifts straight out of the top. Lid closed, hood cap and IR not fitted yet.
    plug0 = box(-PLUG_L / 2, PLUG_L / 2, -PLUG_T / 2, PLUG_T / 2, -PLUG_W / 2, PLUG_W / 2)   # L along x, T along y, W along z
    hard = U([g["base"], g["lid"], g["nut"]])
    steps = {}
    xc = (CH_X0 + CH_X1) / 2
    steps["along the bore"] = [vol(plug0.translate([x, AY, AZ]) ^ hard) for x in np.arange(-32, xc + 0.01, 0.5)]
    tilt = []
    for a in range(0, 91, 5):
        r = math.radians(a)
        hy = (PLUG_L * math.sin(r) + PLUG_T * math.cos(r)) / 2
        tilt.append(vol(plug0.rotate([0, 0, a]).translate([xc, AY - PLUG_T / 2 + hy, AZ]) ^ hard))
    steps["tilt head up"] = tilt
    y90 = AY - PLUG_T / 2 + PLUG_L / 2
    steps["lift out"] = [vol(plug0.rotate([0, 0, 90]).translate([xc, y, AZ]) ^ hard) for y in np.arange(y90, LT + 10, 0.5)]
    worst = {k: round(max(v), 2) for k, v in steps.items()}
    R["thread"] = report("4d Grove plug threads through the hinge and out of the lid", max(worst.values()) < 0.01,
                         f"plug {PLUG_L} x {PLUG_W} x {PLUG_T} mm; overlap by stage {worst} mm3")
    if max(worst.values()) >= 0.01:
        for a in range(0, 91, 15):
            r = math.radians(a)
            hy = (PLUG_L * math.sin(r) + PLUG_T * math.cos(r)) / 2
            o = plug0.rotate([0, 0, a]).translate([xc, AY - PLUG_T / 2 + hy, AZ]) ^ hard
            if vol(o) > 0.01:
                print(f"      tilt {a} deg: {vol(o):.2f} mm3 {bb(o)}")
    gp = max(vol(plug0.rotate([0, 0, 90]).translate([-HW - PLUG_T / 2 - 0.5, y, -21.0]) ^ g["base"]) for y in np.arange(-5, AY, 0.5))
    R["groove"] = report("4e plug passes up beside the left-rear corner (tray and cover off)", gp < 0.01, f"overlap {gp:.2f} mm3")
    cable_all0 = cf + cm
    lc = max(vol(g["left_cover"].translate([dx, 0, 0]) ^ U([g["base"], rot_lid(lid_unit, 0, -LOOSE), cable_all0])) for dx in np.arange(-8, 0.01, 0.5))
    R["fit_side"] = report("4f left side cover presses in", lc < 0.01, f"overlap {lc:.2f} mm3")
    tr = max(vol(g["tray"].translate([0, dy, 0]) ^ U([g["base"], cf])) for dy in np.arange(-12, 0.01, 0.5))
    R["fit_tray"] = report("4g cable tray presses on from below", tr < 0.01, f"overlap {tr:.2f} mm3")
    if tr >= 0.01:
        for k, m in (("base", g["base"]), ("cable", cf)):
            o = g["tray"] ^ m
            if vol(o) > 0.01:
                print(f"      tray hits {k}: {vol(o):.2f} mm3 {bb(o)}")
    cv = max(vol(g["bay_cover"].translate([0, dy, 0]) ^ U([g["base"], atom_u, cf])) for dy in np.arange(15, -0.01, -0.5))
    R["fit_cover"] = report("4h bay cover drops in", cv < 0.01, f"overlap {cv:.2f} mm3")
    us = max(vol(g["usb_plug"].translate([0, 0, dz]) ^ U([g["base"], g["bay_cover"], g["atom"], cf])) for dz in np.arange(40, -0.01, -1))
    R["fit_usb"] = report("4i USB-C plug pushes in through the 13 x 9 opening", us < 0.01, f"moulding {USB_W} x {USB_H} mm; overlap {us:.2f} mm3")
    iru = g["ir"] + g["ir_grove_plug"]
    ir_hit = max(vol(iru.translate([0, dy, 0]) ^ U([g["lid"], g["pins"]])) for dy in np.arange(20, -0.01, -0.5))
    R["fit_ir"] = report("4j Unit IR (plug attached) presses onto the pins", ir_hit < 0.01, f"overlap {ir_hit:.2f} mm3")
    hc = max(vol(g["hood_cap"].translate([0, dy, 0]) ^ U([g["lid"], iru, cmp_])) for dy in np.arange(12, -0.01, -0.5))
    R["fit_hood"] = report("4k hood cap drops into its rebate", hc < 0.01, f"overlap {hc:.2f} mm3")
    held = {k: vol(atom_u.translate(v) ^ U([g["base"], g["bay_cover"]])) > 0.01
            for k, v in {"up": [0, 0.6, 0], "fwd": [0, 0, 0.6], "back": [0, 0, -0.6], "side": [0.6, 0, 0]}.items()}
    R["held_atom"] = report("4l ATOM held", all(held.values()), f"{held}")
    heldi = {k: vol(iru.translate(v) ^ U([g["lid"], g["pins"], g["hood_cap"]])) > 0.01
             for k, v in {"up (plug end)": [0, 0.6, 0], "fwd": [0, 0, 0.6], "back": [0, 0, -0.6], "side": [0.6, 0, 0]}.items()}
    R["held_ir"] = report("4m Unit IR held", all(heldi.values()), f"{heldi}")

    # 5 beam
    cone = Manifold.cylinder(150, 0.05, 150 * math.tan(math.radians(17)), circular_segments=48).rotate([-90, 0, 0]).translate(list(g["led"]))
    others_m = U([g["lid"], g["hood_cap"], g["bolt"]])
    beam = {t: round(vol(rot_lid(cone, t) ^ U([fixed, rot_lid(others_m, t)])), 1) for t in LOCKS}
    R["beam"] = report("5  IR beam clear", max(beam.values()) < 0.5, f"{beam} mm3")

    # 6 tipping, 7 holding
    pla = 1.24e-3 * 0.5
    margins = {}
    for t in LOCKS:
        parts = [(fixed_body, None), (g["washer_f"], None), (g["atom"], 5.5), (g["usb_plug"], 3.0),
                 (rot_lid(U([g["lid"], g["hood_cap"], g["pins"], g["washer_m"], g["bolt"], g["nut"]]), t), None),
                 (rot_lid(g["ir"], t), 4.6)]
        M, S = 0.0, np.zeros(3)
        for m, grams in parts:
            mass = grams if grams else vol(m) * pla
            M += mass
            S += mass * centroid(m)
        c = S / M
        margins[t] = round(min(HW - abs(c[0]), min(ZF - c[2], c[2] - ZB)), 1)
    R["tip"] = report("6  stays upright", min(margins.values()) >= 5, f"COM margin {margins} mm, total about {M:.0f} g")
    lid_m = (vol(U([g["lid"], g["hood_cap"], g["pins"]])) * pla + 4.6) / 1000
    lc_ = centroid(U([g["lid"], g["hood_cap"], g["pins"]]))
    load = lid_m * 9.81 * math.hypot(lc_[1] - AY, lc_[2] - AZ) / 1000 + 0.002
    hold = (0.05 / (0.3 * 0.006)) * 0.0069 * 1.3 / 0.7
    R["hold"] = report("7  tooth lock", hold / load >= 10, f"load {load * 1000:.1f} mN*m; holds {hold * 1000:.0f} mN*m with the knob barely snug ({hold / load:.0f}x)")

    # 8 printability
    pr = {}
    for k, (rot, n) in ORIENT.items():
        m = to_bed(g[k], rot)
        b = m.bounding_box()
        pr[k] = dict(size=[round(b[3] - b[0], 1), round(b[4] - b[1], 1), round(b[5] - b[2], 1)],
                     overhang_mm2=round(overhang_mm2(m), 0), qty=n, volume_cm3=round(vol(m) / 1000, 2))
    R["print"] = report("8  every part fits the A1 bed", all(max(v["size"]) <= 250 for v in pr.values()),
                        ", ".join(f"{k} {v['size']} overhang {v['overhang_mm2']:.0f} mm2" for k, v in pr.items()))
    R["print_detail"] = pr
    n_fail = sum(1 for v in R.values() if isinstance(v, dict) and "pass" in v and not v["pass"])
    print(f"   -> {n_fail} failing check(s)")
    R["failing"] = n_fail
    return g, R


NAMES = {"base": "A_base", "tray": "A_cable_tray", "lid": "A_lid", "left_cover": "A_left_side_cover",
         "bay_cover": "A_bay_cover", "hood_cap": "A_hood_cap", "washer_m": "A_tooth_washer_lid_side",
         "washer_f": "A_tooth_washer_knob_side", "bolt": "A_thumb_bolt", "nut": "A_nut", "pins": "A_ir_pins_x2"}


def export(g):
    out = HERE / "stl"
    out.mkdir(exist_ok=True)
    for old in out.glob("*.stl"):
        old.unlink()
    for k, (rot, n) in ORIENT.items():
        write_stl(to_bed(g[k], rot), out / f"{NAMES[k]}.stl")
    # test kit: the two things the first print got wrong, in quick slices
    write_stl(to_bed(g["base"] ^ box(-30, 30, -1, 40, -40, -15.0), [90, 0, 0]), out / "TEST_hinge_base_part.stl")
    write_stl(to_bed(g["lid"] ^ box(-30, 30, 0, 40, -40, -14.0), [-90, 0, 0]), out / "TEST_hinge_lid_part.stl")
    write_stl(to_bed(g["base"] ^ box(-30, 30, -1, 40, 17.0, 30), [90, 0, 0]), out / "TEST_usb_opening.stl")
    return sorted(p.name for p in out.glob("*.stl"))


if __name__ == "__main__":
    results = {}
    g, r1 = run("run 1 (nominal)")
    results["run 1 (nominal)"] = r1
    W.update(DEV_GROW=0.15, RIB_W=5.4, WIRE=1.4)
    _, r2 = run("run 2 (worst case: 5.4 mm ribbon, ATOM and IR 0.15 mm bigger)")
    results["run 2 (worst case)"] = r2
    W.update(DEV_GROW=0.0, RIB_W=5.0, WIRE=1.25)
    (HERE / "a_print_results.json").write_text(json.dumps(results, indent=1, default=str), encoding="utf-8")
    if r1["failing"] == 0 and r2["failing"] == 0:
        print("\nexported:", ", ".join(export(g)))
    else:
        print("\nnot exported: fix the failing checks first")
