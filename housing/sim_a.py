"""Full simulation of housing A (Flip-Lid Stack), version 2: ATOM turned round so the USB-C
cable leaves the FRONT, opposite the hinge. Mirrors the 3D page geometry (mm, Y up, +Z = front,
hinge at the back, z = -23).

Layout of the base (35 x 46 mm, 15.5 mm tall):
  front wall | front bay (both ATOM plugs, under a snap-on bay cover) | ATOM pocket | rear wall
  side walls 5.2 mm thick, each with a 2.6 mm cable channel inside (symmetric):
    right channel = Grove route to the back; left channel = spare-cable loop
  rear crossing (inside the rear wall) -> riser into the LEFT hinge knuckle -> along the hinge axis
  -> radial exit in the lid's centre knuckle -> hood cavity -> Unit IR's Grove plug.

Checks (each prints PASS/FAIL):
  1 tilt sweep 0..75 deg (1 deg): no part collides; stops catch just outside the range
  2 clearance at each 15 deg lock position
  3 cable: fits its channels (no pinch) and stays inside the housing envelope (hidden) at every
    lock position; length vs cable; smallest bend radius; twist per mm on the hinge axis
  4 assembly: ATOM (+Grove plug) drops in past the side latches; bay cover, USB plug, Unit IR and
    hood cap go in without hitting anything; ATOM and IR are captured once fitted
  5 IR beam (+-17 deg cone) unobstructed at every lock position
  6 tipping: centre of mass stays over the footprint at every lock position
  7 tooth-lock holding torque vs load

Usage: python housing/sim_a.py  -> prints a report and writes housing/sim_a_results.json
"""
import json
import math
import sys
from functools import reduce
from pathlib import Path

import numpy as np
from manifold3d import Manifold

SEG = 64
P = dict(                       # design parameters (pass-1 values; edited by fixes)
    W=35.0, L=46.0, HB=15.5,    # base width, length, height
    LID_Y0=15.7, LID_TOP=25.7, HOOD_TOP=27.4, LID_FLOOR=2.0,
    AXIS_Y=19.0, AXIS_Z=-23.0, R_KN=8.0, CLR=0.3,
    TRAVEL=75,
    CH_X0=13.3, CH_X1=15.9, CH_Y1=9.0,          # side channel (mirrored for the left one)
    CROSS_Z0=-21.4, CROSS_Z1=-18.6,             # rear crossing inside the rear wall
    LATCH_IN=0.8,                               # latch hook protrudes into pocket
    CABLE_R=1.0, CABLE_LEN=200.0,               # Grove cable (round stand-in for the flat 4-wire cable)
    ATOM_G=5.5, IR_G=4.6, PLA=1.24e-3, FILL=0.5,
)


# ---------- primitives ----------
def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cylx(r, x0, x1, y=0.0, z=0.0, seg=SEG):
    return Manifold.cylinder(x1 - x0, r, circular_segments=seg).rotate([0, 90, 0]).translate([x0, y, z])


def cylz(r, z0, z1, x=0.0, y=0.0, r2=None, seg=SEG):
    return Manifold.cylinder(z1 - z0, r, r if r2 is None else r2, circular_segments=seg).translate([x, y, z0])


def sphere(r, c, seg=16):
    return Manifold.sphere(r, seg).translate(list(c))


def U(parts):
    parts = [p for p in parts if p is not None]
    while len(parts) > 1:
        parts = [parts[i] + parts[i + 1] if i + 1 < len(parts) else parts[i] for i in range(0, len(parts), 2)]
    return parts[0] if parts else Manifold()


def vol(m):
    return 0.0 if m.is_empty() else m.volume()


def rot_lid(m, t):
    """Lid opening by t degrees = rotation by -t about the hinge axis."""
    return m.translate([0, -P["AXIS_Y"], -P["AXIS_Z"]]).rotate([-t, 0, 0]).translate([0, P["AXIS_Y"], P["AXIS_Z"]])


def rot_pt(p, t):
    x, y, z = p
    y0, z0 = y - P["AXIS_Y"], z - P["AXIS_Z"]
    a = math.radians(-t)
    return (x, y0 * math.cos(a) - z0 * math.sin(a) + P["AXIS_Y"], y0 * math.sin(a) + z0 * math.cos(a) + P["AXIS_Z"])


def centroid(m):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    vols = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0
    return (vols[:, None] * (a + b + c) / 4.0).sum(0) / vols.sum()


# ---------- geometry ----------
def build():
    W, L, HB = P["W"], P["L"], P["HB"]
    hx, hz = W / 2, L / 2
    AY, AZ, RK, C = P["AXIS_Y"], P["AXIS_Z"], P["R_KN"], P["CLR"]
    ax = lambda m: m.translate([0, AY, AZ])
    g = {}

    # hinge (axis along X through origin, then moved to the axis)
    # FIX after pass 3 (3d/3e): left fixed knuckle widened to x -17 so the cable can rise in the
    # left-rear corner and run ~11 mm along the axis (twist <= 7 deg/mm) with 3 mm bends at both ends.
    slot = U([cylx(1.5 + C, -10.8, -8.5).translate([0, -5.5, 0]).rotate([-d, 0, 0]) for d in range(0, P["TRAVEL"] + 1)])
    lug = cylx(1.5, -10.5, -8.5).translate([0, -5.5, 0])
    kn_fixed = cylx(RK, -17.0, -9.0) + cylx(RK, 6.8 + C, 14.0) + cylx(6.5, 14.0, 19.0)
    kn_moving = cylx(RK, -9.0 + C, 6.8) + lug
    relief_for_moving = cylx(RK + 0.4, -9.0, 6.8 + C) + slot
    relief_for_fixed = cylx(RK + 0.4, -24.0, -9.0 + C) + cylx(RK + 0.4, 6.8, 24.0)
    bore_fixed = cylx(2.6, -16.0, -9.0)
    bore_moving = cylx(2.6, -9.0, 4.0)

    # base voids
    # FIX after pass 1: pocket moved 2.5 mm forward. At z -17.3 the hinge knuckles overhung the back
    # of the pocket and blocked the ATOM from dropping in (4a).
    pocket = box(-12.3, 12.3, 2, HB + 1, -14.8, 9.8)
    bay = box(-12.3, 12.3, 2, HB + 1, 9.8, 20.3)
    # FIX after pass 3 (3b2): USB hole Ø10 (was Ø11) plus a collar inside, so there is no sight line
    # from outside, past the plug, to the cable in the bay.
    usb_hole = cylz(5.0, 18.9, hz + 1, 0, 9.2)
    collar = cylz(6.0, 18.9, 20.3, 0, 9.2) - cylz(4.9, 18.0, 21.0, 0, 9.2)
    chans = []
    for s in (1, -1):
        x0, x1 = sorted((s * P["CH_X0"], s * P["CH_X1"]))
        chans.append(box(x0, x1, 2, P["CH_Y1"], P["CROSS_Z1"], 18.0))                     # side channel
        lx0, lx1 = sorted((s * 12.0, s * P["CH_X1"]))
        chans.append(box(lx0, lx1, 2, P["CH_Y1"], 12.0, 18.0))                           # link from bay
    # Route (pass 4): bay -> LEFT channel -> riser in the left-rear corner -> left knuckle -> axis.
    # The right channel is the same size and holds the spare cable as a doubled loop.
    x0, x1 = -P["CH_X1"], -P["CH_X0"]
    riser = box(x0, x1, 2, 17.0, P["CROSS_Z0"], -18.0) + box(x0, -10.5, 13.0, 21.0, -23.6, -18.0)
    base_outer = box(-hx, hx, 0, HB, -hz, hz)
    voids = U([pocket, bay, usb_hole, riser] + chans)
    # FIX after pass 1 (4f): front stops either side of the plugs, so the ATOM can't slide forward.
    stops = box(5.5, 12.3, 2, 6, 9.8, 10.8) + box(-12.3, -5.5, 2, 6, 9.8, 10.8)
    base = (base_outer + ax(kn_fixed)) - voids - ax(relief_for_moving) - ax(bore_fixed) + stops + collar
    g["base"] = base
    li = P["LATCH_IN"]
    g["latch_r"] = box(12.3 - li, 12.3, 11.8, 12.8, -6.5, 1.5)
    g["latch_l"] = box(-12.3, -12.3 + li, 11.8, 12.8, -6.5, 1.5)
    g["latches"] = g["latch_r"] + g["latch_l"]
    # FIX after the worst-case run (4b): lip 0.3 mm above the ATOM (was 0.1), so a slightly tall ATOM
    # doesn't stop the cover seating. Still captures it (4f moves it 0.6 mm).
    cover = box(-12.2, 12.2, 11.8, HB, 9.9, 20.2) + box(-11.0, 11.0, 11.8, 12.8, 8.0, 9.9)
    g["bay_cover"] = cover - cylz(4.8, 5.0, 21.0, 0, 9.2) - cylz(6.3, 18.6, 21.0, 0, 9.2)

    # devices (seated): ATOM turned round, plugs at the FRONT edge (z = 9.5)
    dg = P.get("DEV_GROW", 0.0)                                       # worst case: devices oversize
    g["atom"] = box(-12 - dg, 12 + dg, 2, 11.5 + dg, -14.5 - dg, 9.5 + dg)
    g["atom_grove_plug"] = box(-4.3, 4.3, 2.2, 5.6, 9.5 + dg, 12.5)
    g["usb_plug"] = cylz(4.5, 9.55 + dg, 29.5, 0, 9.2) + cylz(4.0, 29.5, 49.5, 0, 9.2, r2=2.4)  # moulding meets the port face

    # lid (moving), modelled at t = 0
    LY0, LT, HT, LF = P["LID_Y0"], P["LID_TOP"], P["HOOD_TOP"], P["LID_FLOOR"]
    fl = LY0 + LF                                                    # lid floor top = IR bottom
    # FIX after pass 4: Unit IR moved 0.5 mm forward (front wall still 1.7 mm) to give the cable room
    # for 3 mm bends between the hinge and the IR's plug.
    IZ = 0.5
    lid_outer = box(-hx, hx, LY0, LT, -hz, hz)
    # FIX after pass 5 (4d): hood block ends where the IR pocket starts, so the IR drops in clear.
    hood_block = box(-hx, hx, LT, HT, -hz, -11.8 + IZ)                 # raised hood over the hinge end
    ir_pocket = box(-12.3, 12.3, fl, LT + 1, -11.8 + IZ, 20.8 + IZ)
    exit_slot = box(-4.5, 4.5, 17.9, 24.5, -24.0, -19.0)
    pegs = U([Manifold.cylinder(6.3, 2.45, circular_segments=SEG).rotate([-90, 0, 0]).translate([x, fl, 0.5 + IZ]) for x in (-8, 8)])
    # FIX after pass 2 (3a): cavities are cut AFTER adding the centre knuckle (it was filling the hood
    # cavity the cable runs through).
    # FIX after pass 4 (3b2): the hood cap now sits in a rebate 0.65 mm wider than the cavity under it,
    # so there is a ledge under its edges and no straight gap to the cable.
    hood_cav = box(-5.5, 5.5, fl, 26.21, -21.0, -11.8 + IZ + 0.01)
    rebate = box(-6.15, 6.15, 26.2, HT + 1, -21.15, -11.8 + IZ + 0.01)
    lid = (lid_outer + hood_block - ax(relief_for_fixed)) + ax(kn_moving)
    lid = lid - ir_pocket - hood_cav - rebate - exit_slot - ax(bore_moving) + pegs
    g["lid"] = lid
    g["hood_cap"] = box(-6.0, 6.0, 26.2, HT, -21.0, -10.5 + IZ)         # front edge laps 1 mm over the IR's end
    ir = box(-12 - dg, 12 + dg, fl, fl + 8 + dg, -11.5 + IZ - dg, 20.5 + IZ + dg)
    ir = ir - U([Manifold.cylinder(10, 2.5, circular_segments=SEG).rotate([-90, 0, 0]).translate([x, fl - 1, 0.5 + IZ]) for x in (-8, 8)])
    g["ir"] = ir
    g["ir_grove_plug"] = box(-5, 5, fl + 1.4, fl + 6.6, -14.5 + IZ, -11.5 + IZ)
    g["led"] = (5.0, fl + 8.1, 12.5 + IZ)                           # IR LED window top (world, t=0)

    # envelopes (outer skin, no voids) for the outline check
    g["env_fixed"] = base_outer + ax(cylx(RK, -17.0, 19.0))
    g["env_moving"] = lid_outer + hood_block + ax(cylx(RK, -9.0, 6.8))
    g["usb_hole_void"] = usb_hole
    return g


# ---------- Grove cable ----------
# FIX after pass 1 (3a/3d): route re-laid for the moved pocket, ends start just outside the plugs,
# and every turn is opened up to >= 3 mm radius (the turns onto and off the hinge axis were 0.7 mm).
# FIX after pass 2: extra points keep the curve centred in the side channel and inside the riser,
# and the first turn out of the plug and the turn into the hood are opened up.
# FIX after pass 4 (3d): the route is now laid out like a designer would draw it, straight runs and
# arcs of exactly 3 mm radius, instead of a spline through hand-placed points (which kinked at the ends).
# ('L', length) = straight on; ('A', radius, degrees, toward) = arc turning the heading toward a direction.
D1 = (0, 2 / 5 ** 0.5, -1 / 5 ** 0.5)
CABLE_FIXED_OPS = dict(start=(0, 3.4, 13.6), heading=(0, 0, 1), ops=[   # y 3.4: clears the USB plug even for a thick cable
    ("A", 3, 90, (-1, 0, 0)), ("L", 8.6),                     # out of the ATOM's plug, turn left along the bay
    ("A", 3, 90, (0, 0, -1)), ("L", 30.2),                    # into the left channel, run to the back
    ("A", 3, 90, (0, 1, 0)), ("L", 5.1),                      # turn up the riser in the left-rear corner
    ("A", 3, 26.565, (0, 0, -1)), ("L", 3.9),                 # lean back into the hinge knuckle
    ("A", 3, 90, (1, 0, 0)), ("L", 3.6)])                     # onto the hinge axis -> ends at x = -8
CABLE_MOVING_OPS = dict(start=(-8.0, 19.0, -23.0), heading=(1, 0, 0), ops=[
    ("L", 5.0),                                               # along the axis to x = -3 (twist zone ends)
    ("A", 3, 90, (0, 0, 1)),                                  # turn forward inside the lid's knuckle
    ("A", 3, 56.6, (0, 1, 0)), ("A", 3, 56.6, (0, 0, 1))])    # rise 2.7 mm into line with the IR's plug


def rodrigues(v, k, a):
    return v * math.cos(a) + np.cross(k, v) * math.sin(a) + k * np.dot(k, v) * (1 - math.cos(a))


def lay(start, heading, ops, step=0.25):
    p, h = np.array(start, float), np.array(heading, float) / np.linalg.norm(heading)
    pts = [p.copy()]
    for op in ops:
        if op[0] == "L":
            n = max(1, int(round(op[1] / step)))
            for _ in range(n):
                p = p + h * op[1] / n
                pts.append(p.copy())
        else:
            _, r, deg, tgt = op
            tgt = np.array(tgt, float) / np.linalg.norm(tgt)
            k = np.cross(h, tgt)
            k /= np.linalg.norm(k)
            c = p + r * np.cross(k, h)
            n = max(2, int(round(r * math.radians(deg) / step)))
            for _ in range(n):
                a = math.radians(deg) / n
                p = c + rodrigues(p - c, k, a)
                h = rodrigues(h, k, a)
                pts.append(p.copy())
    return np.array(pts)


CABLE_FIXED_S = lay(**CABLE_FIXED_OPS)
CABLE_MOVING_S = lay(**CABLE_MOVING_OPS)
CABLE_FIXED, CABLE_MOVING = [tuple(p) for p in CABLE_FIXED_S], [tuple(p) for p in CABLE_MOVING_S]


def catmull(pts, n=10):
    p = np.array(pts, float)
    p = np.vstack([p[0] * 2 - p[1], p, p[-1] * 2 - p[-2]])
    out = []
    for i in range(1, len(p) - 2):
        p0, p1, p2, p3 = p[i - 1], p[i], p[i + 1], p[i + 2]
        t0 = 0.0
        t1 = t0 + max(np.linalg.norm(p1 - p0), 1e-6) ** 0.5
        t2 = t1 + max(np.linalg.norm(p2 - p1), 1e-6) ** 0.5
        t3 = t2 + max(np.linalg.norm(p3 - p2), 1e-6) ** 0.5
        for t in np.linspace(t1, t2, n, endpoint=False):
            a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1
            a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2
            a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3
            b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2
            b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3
            out.append((t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2)
    out.append(p[-2])
    return np.array(out)


def tube(samples, r):
    caps = [(sphere(r, a) + sphere(r, b)).hull() for a, b in zip(samples[:-1], samples[1:])]
    return U(caps)


def min_bend_radius(s):
    d1 = np.gradient(s, axis=0)
    d2 = np.gradient(d1, axis=0)
    num = np.linalg.norm(d1, axis=1) ** 3
    den = np.linalg.norm(np.cross(d1, d2), axis=1)
    rad = np.where(den > 1e-9, num / np.maximum(den, 1e-12), np.inf)
    i = int(np.argmin(rad[2:-2])) + 2
    return float(rad[i]), tuple(np.round(s[i], 1))


def escaping_rays(material, samples, n_dirs=42):
    """Sight lines from cable points that leave the housing without hitting material.
    Directions: an even spread over the sphere. Returns the points that can be seen from outside."""
    mesh = material.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    v0, e1, e2 = v[f[:, 0]], v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]
    k = np.arange(n_dirs) + 0.5
    phi, th = np.arccos(1 - 2 * k / n_dirs), np.pi * (1 + 5 ** 0.5) * k
    dirs = np.stack([np.cos(th) * np.sin(phi), np.cos(phi), np.sin(th) * np.sin(phi)], 1)
    seen = []
    for o in samples:
        for d in dirs:
            p = np.cross(d, e2)
            det = (e1 * p).sum(1)
            ok = np.abs(det) > 1e-9
            inv = np.where(ok, 1 / np.where(ok, det, 1), 0)
            s = o - v0
            u = (s * p).sum(1) * inv
            q = np.cross(s, e1)
            w = (q @ d) * inv
            t = (e2 * q).sum(1) * inv
            if not np.any(ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (t > 1e-6)):
                seen.append(tuple(np.round(o, 1)))
                break
    return seen


def length(s):
    return float(np.linalg.norm(np.diff(s, axis=0), axis=1).sum())


# ---------- checks ----------
def report(name, ok, detail):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    return {"pass": bool(ok), "detail": detail}


def run(label):
    g = build()
    R = {}
    T = P["TRAVEL"]
    locks = list(range(0, T + 1, 15))
    fixed = U([g["base"], g["latches"], g["bay_cover"], g["atom"], g["atom_grove_plug"], g["usb_plug"]])
    moving = U([g["lid"], g["hood_cap"], g["ir"], g["ir_grove_plug"]])
    print(f"\n===== {label} =====")

    # 1 sweep
    rows = [(t, round(vol(rot_lid(moving, t) ^ fixed), 3)) for t in range(-6, T + 7)]
    inside = [v for t, v in rows if 0 <= t <= T]
    hit_lo = max((t for t, v in rows if t < 0 and v > 0.01), default=None)
    hit_hi = min((t for t, v in rows if t > T and v > 0.01), default=None)
    worst = max((r for r in rows if 0 <= r[0] <= T), key=lambda r: r[1])
    R["sweep"] = report("1 tilt sweep 0-%d deg" % T, max(inside) < 0.01,
                        f"max overlap {max(inside)} mm3 (at {worst[0]} deg); stops catch at {hit_lo} and {hit_hi} deg")
    R["stops"] = report("1b end stops", hit_lo is not None and hit_lo >= -4 and hit_hi is not None and hit_hi <= T + 5,
                        f"low {hit_lo}, high {hit_hi}")

    # 2 clearance
    gaps = {t: round(rot_lid(moving, t).min_gap(fixed, 5.0), 2) for t in locks}
    R["clearance"] = report("2 clearance at lock positions", min(gaps.values()) >= 0.15, f"{gaps} mm")

    # 3 cable
    sf, sm = CABLE_FIXED_S, CABLE_MOVING_S
    print(f"  (route ends: fixed {np.round(sf[-1], 2)}, moving starts {np.round(sm[0], 2)}, ends {np.round(sm[-1], 2)})")
    cf = tube(sf, P["CABLE_R"])
    cf_pinch = tube(sf[8:], P["CABLE_R"])           # last 2 mm at each plug is the cable entering it
    pinch, exposed = {}, {}
    for t in locks:
        msp = np.array([rot_pt(p, t) for p in sm])
        cm = tube(msp, P["CABLE_R"])
        mat = U([fixed, rot_lid(moving, t)])
        pinch[t] = round(vol((cf_pinch + tube(msp[:-8], P["CABLE_R"])) ^ mat), 2)
        env = g["env_fixed"] + rot_lid(g["env_moving"], t)
        exposed[t] = round(vol((cf + cm) - env), 2)
    R["cable_fit"] = report("3a cable fits its channels (no pinch)", max(pinch.values()) < 0.05, f"overlap with parts {pinch} mm3")
    if max(pinch.values()) >= 0.05:   # say where
        named = {k: g[k] for k in ("base", "latches", "bay_cover", "atom", "atom_grove_plug", "usb_plug")}
        cm0 = tube(sm, P["CABLE_R"])
        for k, m in named.items():
            o = (cf + cm0) ^ m
            if vol(o) > 0.05:
                print(f"       pinch at {k}: {vol(o):.2f} mm3, bbox {tuple(round(c, 1) for c in o.bounding_box())}")
        for k in ("lid", "hood_cap", "ir", "ir_grove_plug"):
            o = (cf + cm0) ^ g[k]
            if vol(o) > 0.05:
                print(f"       pinch at {k}: {vol(o):.2f} mm3, bbox {tuple(round(c, 1) for c in o.bounding_box())}")
    R["cable_hidden"] = report("3b cable inside the housing outline", max(exposed.values()) < 0.05, f"outside envelope {exposed} mm3")
    # Stricter: can any point on the cable be SEEN from outside (sight lines in 42 directions)?
    vis = {}
    for t in (0, 30, 75):
        mat = U([fixed, rot_lid(moving, t)])
        pts = np.vstack([sf[::4], np.array([rot_pt(p, t) for p in sm[::3]])])
        vis[t] = escaping_rays(mat, pts)
    R["cable_seen"] = report("3b2 cable cannot be seen from outside (ray test)", all(len(v) == 0 for v in vis.values()),
                             "; ".join(f"{t} deg: {len(v)} visible point(s) {v[:4]}" for t, v in vis.items()))
    Lr = length(sf) + length(sm)
    spare = P["CABLE_LEN"] - Lr - 2 * 6                               # ~6 mm of each end is inside the plugs
    R["cable_len"] = report("3c cable length", spare >= 0, f"route {Lr:.0f} mm; spare {spare:.0f} mm of a {P['CABLE_LEN']:.0f} mm cable "
                            f"(right channel holds a doubled loop of about {2 * (18 - P['CROSS_Z1']):.0f} mm, the bay the rest)")
    rf, at_f = min_bend_radius(sf)
    rm, at_m = min_bend_radius(sm)
    R["bend"] = report("3d smallest bend radius", min(rf, rm) >= 2.95, f"fixed part {rf:.2f} mm; lid part {rm:.2f} mm (need >= 3)")
    # Free to twist from the end of the riser bend (x -11.6) to the start of the lid bend (x -3).
    # FIX after pass 4 (3e): the cable is laid in with the lid clicked at 45 deg, so over 0..75 deg it
    # twists at most 45 deg from its relaxed position (instead of the full 75).
    free_axis = -3.0 - (-11.6)
    worst = max(45, T - 45)
    R["twist"] = report("3e twist on the hinge axis", worst / free_axis <= 7.0,
                        f"laid in at 45 deg -> at most {worst} deg over {free_axis:.1f} mm = {worst / free_axis:.1f} deg/mm (keep <= 7)")

    # 4 assembly
    base_only = U([g["base"], g["latches"]])
    atom_unit = g["atom"] + g["atom_grove_plug"]
    hits, latch = [], []
    for dy in np.arange(25, -0.01, -0.5):
        a = atom_unit.translate([0, dy, 0])
        hits.append(vol(a ^ g["base"]))
        for side in ("latch_r", "latch_l"):      # how far each latch hook must flex out of the way
            lv = a ^ g[side]
            latch.append(0.0 if lv.is_empty() else lv.bounding_box()[3] - lv.bounding_box()[0])
    R["fit_atom"] = report("4a ATOM + Grove plug drop into the pocket", max(hits) < 0.01,
                           f"hits base {max(hits):.2f} mm3; side latches flex by {max(latch):.2f} mm")
    cover_hits = max(vol(g["bay_cover"].translate([0, dy, 0]) ^ U([g["base"], atom_unit, cf])) for dy in np.arange(20, -0.01, -0.5))
    R["fit_cover"] = report("4b bay cover snaps on (over plug and cable)", cover_hits < 0.01, f"overlap {cover_hits:.2f} mm3")
    usb_hits = max(vol(g["usb_plug"].translate([0, 0, dz]) ^ U([g["base"], g["bay_cover"], g["atom"], cf])) for dz in np.arange(40, -0.01, -1))
    R["fit_usb"] = report("4c USB-C plug pushes in through the front", usb_hits < 0.01, f"overlap {usb_hits:.2f} mm3")
    ir_unit = g["ir"] + g["ir_grove_plug"]
    ir_hits = max(vol(ir_unit.translate([0, dy, 0]) ^ g["lid"]) for dy in np.arange(20, -0.01, -0.5))
    R["fit_ir"] = report("4d Unit IR presses onto its pegs", ir_hits < 0.01, f"overlap {ir_hits:.2f} mm3")
    cap_hits = max(vol(g["hood_cap"].translate([0, dy, 0]) ^ U([g["lid"], ir_unit, tube(sm, P['CABLE_R'])])) for dy in np.arange(15, -0.01, -0.5))
    R["fit_cap"] = report("4e hood cap snaps on over the IR plug", cap_hits < 0.01, f"overlap {cap_hits:.2f} mm3")
    held_atom = {k: vol(atom_unit.translate(v) ^ U([g["base"], g["latches"], g["bay_cover"]])) > 0.01
                 for k, v in {"up": [0, 0.6, 0], "fwd": [0, 0, 0.6], "back": [0, 0, -0.6], "side": [0.6, 0, 0]}.items()}
    R["held_atom"] = report("4f ATOM captured once fitted", all(held_atom.values()), f"blocked moving {held_atom}")
    held_ir = {k: vol(ir_unit.translate(v) ^ U([g["lid"], g["hood_cap"]])) > 0.01
               for k, v in {"up (plug end)": [0, 0.6, 0], "fwd": [0, 0, 0.6], "back": [0, 0, -0.6], "side": [0.6, 0, 0]}.items()}
    R["held_ir"] = report("4g Unit IR captured once fitted", all(held_ir.values()), f"blocked moving {held_ir} (far end: held by the 2 pegs)")

    # 5 beam
    led = g["led"]
    cone = Manifold.cylinder(150, 0.05, 150 * math.tan(math.radians(17)), circular_segments=48).rotate([-90, 0, 0]).translate(list(led))
    others = U([fixed, g["lid"], g["hood_cap"]])
    blocked = {}
    for t in locks:
        mov = U([rot_lid(g["lid"], t), rot_lid(g["hood_cap"], t)])
        blocked[t] = round(vol(rot_lid(cone, t) ^ U([fixed, mov])), 1)
    R["beam"] = report("5 IR beam unobstructed", max(blocked.values()) < 0.5, f"cone overlap with parts {blocked} mm3")

    # 6 tipping
    pla = P["PLA"] * P["FILL"]
    comp = [(g["base"] + g["bay_cover"], None), (g["atom"], P["ATOM_G"]), (g["usb_plug"], 3.0)]
    margins = {}
    for t in locks:
        parts = comp + [(rot_lid(g["lid"] + g["hood_cap"], t), None), (rot_lid(g["ir"], t), P["IR_G"])]
        M, S = 0.0, np.zeros(3)
        for m, grams in parts:
            mass = grams if grams else vol(m) * pla
            M += mass
            S += mass * centroid(m)
        c = S / M
        margins[t] = round(min(P["W"] / 2 - abs(c[0]), P["L"] / 2 - abs(c[2])), 1)
    R["tip"] = report("6 stays upright (COM over footprint)", min(margins.values()) >= 5, f"margin to the edge {margins} mm")
    R["mass_g"] = round(M, 1)

    # 7 holding
    lid_mass = (vol(g["lid"] + g["hood_cap"]) * pla + P["IR_G"]) / 1000
    lid_c = centroid(g["lid"] + g["hood_cap"])
    lever = math.hypot(lid_c[1] - P["AXIS_Y"], lid_c[2] - P["AXIS_Z"]) / 1000
    load = lid_mass * 9.81 * lever + 0.002
    F = 0.05 / (0.3 * 0.008)
    hold = F * 0.0061 * (1 + 0.3) / (1 - 0.3)
    R["hold"] = report("7 tooth lock holds", hold / load >= 10, f"load {load * 1000:.1f} mN*m (lid {lid_mass * 1000:.0f} g at {lever * 1000:.0f} mm); "
                       f"holds {hold * 1000:.0f} mN*m with the knob barely snug = {hold / load:.0f}x")
    n_fail = sum(1 for v in R.values() if isinstance(v, dict) and "pass" in v and not v["pass"])
    print(f"  -> {n_fail} failing check(s)")
    return R


if __name__ == "__main__":
    label = sys.argv[1] if len(sys.argv) > 1 else "pass"
    if "--worst" in sys.argv:          # thicker cable, ATOM and IR 0.15 mm bigger all round
        P.update(CABLE_R=1.25, DEV_GROW=0.15)
    res = run(label)
    out = Path(__file__).parent / "sim_a_results.json"
    data = json.loads(out.read_text()) if out.exists() else {}
    data[label] = {"params": P, "results": res}
    out.write_text(json.dumps(data, indent=1, default=str), encoding="utf-8")
