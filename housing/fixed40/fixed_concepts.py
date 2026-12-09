"""Ten fixed-angle (40 deg) housings for the ATOM Lite + Unit IR: no hinge, low, all wiring hidden.

Every concept is a real solid: an outer form minus the cavities for the two devices, the plugs, the Grove
cable and the spare cable. Each one is checked the same way:
  height, footprint, part count
  fit         devices and cable don't touch printed parts
  hidden      sight lines from the cable surface in 42 directions all hit something (ray test)
  beam        a 15 deg cone from the IR LED leaves the case without touching it
  walls       cavities grown by 1.5 mm stay inside the outer form (except the window and the USB opening)
  insertion   for the slide-in sleeve: the devices slide out of the open end without hitting anything

World axes: x right, y up, z toward the fan. The Unit IR faces up and tilts 40 deg toward +z.
"""
import base64
import json
import math
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, JoinType, Manifold

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim_a import U, box, cylz, escaping_rays, tube, vol  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ribbon_route import CABLE_TOTAL, IN_PLUGS, RIB, Ribbon  # noqa: E402

TILT = 40.0
S40, C40 = math.sin(math.radians(TILT)), math.cos(math.radians(TILT))
N = np.array([0.0, C40, S40])          # IR aim
CL, WALL, FLOOR, LIP = 0.3, 1.6, 2.0, 1.2
TW = 5.0                      # straight run for each 90 deg twist of the ribbon (18 deg/mm)
BIG = 400.0


def cyly(r, y0, y1, x=0.0, z=0.0, seg=24):
    return Manifold.cylinder(y1 - y0, r, r, seg).rotate([-90, 0, 0]).translate([x, y0, z])


def rounded_prism(profile_zy, x0, x1, r):
    """Convex prism along x from a (z, y) profile, every edge rounded with radius r, outer size kept."""
    cs = CrossSection([[(z, y) for z, y in profile_zy]]).offset(-r, JoinType.Miter)
    pts = [p for poly in cs.to_polygons() for p in poly]
    sph = Manifold.sphere(r, 20)
    return Manifold.batch_hull([sph.translate([x, y, z]) for z, y in pts for x in (x0 + r, x1 - r)])


def rounded_box(x0, x1, y0, y1, z0, z1, r):
    return rounded_prism([(z0, y0), (z1, y0), (z1, y1), (z0, y1)], x0, x1, r)


def halfspace_below(n, point):
    """Everything with n.p <= n.point."""
    return lambda m: m.trim_by_plane((-n).tolist(), -float(np.dot(n, point)))


# ---------------------------------------------------------------- layouts
class Layout:
    """Where the devices sit, and how the Grove ribbon is laid. 'flip' turns the Unit IR end for end."""

    def __init__(self, name, ax, zb, flip, x_stack):
        self.name, self.ax, self.zb, self.flip, self.x_stack = name, ax, zb, flip, x_stack
        self.xi, self.yi, self.zi = 0.0, FLOOR + 12 * S40, 20.0 - 12 * C40   # IR front-bottom edge on the floor at z = 20
        self._rib = {}

    def ir(self, m):
        if self.flip:
            m = m.rotate([0, 180, 0])
        return m.rotate([TILT, 0, 0]).translate([self.xi, self.yi, self.zi])

    def ir_pt(self, p):
        x, y, z = p
        if self.flip:
            x, z = -x, -z
        return np.array([x + self.xi, y * C40 - z * S40 + self.yi, y * S40 + z * C40 + self.zi])

    def ir_dir(self, d):
        return self.ir_pt(d) - self.ir_pt((0, 0, 0))

    # devices (for display and for the fit / sight checks)
    def devices(self):
        a, zb = self.ax, self.zb
        atom = box(a - 12, a + 12, FLOOR, FLOOR + 10, zb, zb + 24)
        atom_plug = box(a - 5, a + 5, FLOOR, FLOOR + 3.4, zb - 3, zb)
        usb = U([box(a - 6, a + 6, FLOOR + 3.5, FLOOR + 11, zb - 20, zb),
                 cylz(3.2, zb - 34, zb - 20, x=a, y=FLOOR + 7.25, r2=2.4),
                 cylz(2.0, zb - 80, zb - 34, x=a, y=FLOOR + 7.25)])
        ir = self.ir(box(-16, 16, 0, 8, -12, 12))
        ir_plug = self.ir(box(16, 19, 1.4, 6.6, -5, 5))
        led = self.ir(cyly(2.5, 7.9, 8.6, -8, -5))
        rx = self.ir(cyly(2.5, 7.9, 8.6, -8, 5))
        return {"atom": atom, "atom_plug": atom_plug, "usb": usb, "ir": ir, "ir_plug": ir_plug, "led": led, "rx": rx}

    def led_point(self):
        return self.ir_pt((-8, 8.6, -5))

    def ribbon(self, kind="worst"):
        """The whole 188 mm of ribbon between the two plugs, laid flat and folded (see ribbon_route.py)."""
        if kind in self._rib:
            return self._rib[kind]
        yc = FLOOR + 1.4 / 2 + 0.05                                  # centre of a ribbon lying on the floor
        end = self.ir_pt((19, 4, 0))                                  # where the ribbon leaves the IR's plug
        k = self.ir_dir((0, 0, 1))                                    # plug's long side = ribbon width there
        sx = 1.0 if self.x_stack > self.ax else -1.0                  # which way the bay run goes
        X, Y, Z = np.eye(3)
        r = Ribbon((self.ax, FLOOR + 1.7, self.zb - 3), -Z, X, thickness=1.4)
        th1 = math.degrees(math.acos(1 - (FLOOR + 1.7 - yc) / 6))
        th2 = math.degrees(math.acos(1 - 1.4 / 6))
        r.S(1.0).A(3, th1, -Y).A(3, th1, -Z).S(0.5)                   # out of the ATOM's plug, down onto the floor
        r.C(sx * X).S(0.5).A(3, th2, -Y).A(3, th2, sx * X)            # 45-degree fold: now running along the bay floor
        r.S(abs(self.x_stack - r.p[0]))                               # under the USB plug to the stack column
        r.C(Z).S(0.5).A(3, th2, -Y).A(3, th2, Z)                      # fold again: now heading toward the fan
        z_s1, d = r.p[2], 1.0
        pitch = (end[1] - yc) / 4
        rf = pitch / 2
        z_end = end[2] - 3 - TW
        L5 = z_end - (z_s1 + d)
        fixed = r.length + 4 * math.pi * rf + TW + 3 * math.pi / 2 + TW
        Lm = (CABLE_TOTAL - IN_PLUGS - fixed - d - L5) / 4
        if Lm < 4:
            raise ValueError(f"{self.name}: cable too short for this route ({Lm:.1f})")
        r.S(Lm + d)                                                    # zig-zag stack of the spare, 5 layers
        for i in range(4):
            r.A(rf, 180, Y).S(Lm if i < 3 else L5)
        r.S(TW, twist_to=Y)                                            # twist onto its edge
        r.A(3, 90, np.sign(end[0] - self.x_stack) * X)                 # turn toward the IR's plug
        r.S(TW, twist_to=k)                                            # twist flat to match the plug
        err = float(np.linalg.norm(r.p - end))
        r.info = dict(length=round(r.length, 1), layers=5, pass_mm=round(Lm, 1), fold_r=round(rf, 2), miss_mm=round(err, 2),
                      stack_z=(round(z_s1, 1), round(z_s1 + d + Lm + rf, 1)), max_twist=round(r.max_twist, 1), min_r=round(r.min_r, 2))
        self._rib[kind] = r
        return r

    def cavities(self, g, slide_x=None):
        a, zb = self.ax, self.zb
        parts = [box(a - 12 - g, (slide_x or a + 12 + g), FLOOR, FLOOR + 10 + g, zb, zb + 24 + g),        # ATOM
                 box(a - 12 - g, (slide_x or a + 12 + g), FLOOR, FLOOR + 11.2 + g, zb - 11.5 - g, zb + .1),  # plug bay
                 self.ir(box(-16 - g, (slide_x or 16 + g), -g, 8 + g, -12 - g, 12 + g)),                   # Unit IR
                 self.ir(box(16 - g, 19.5 + g, 1.0 - g, 7.0 + g, -5.5 - g, 5.5 + g)),                       # IR plug
                 self.ribbon("worst").solid(*RIB["worst"], grow=0.4 + (g - CL))]                           # the ribbon itself
        return U(parts) ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG)     # nothing cuts into the floor

    def openings(self, g, slide_x=None):
        a, zb = self.ax, self.zb
        usb = box(a - 6.25 - g, a + 6.25 + g, FLOOR + 3.25 - g, FLOOR + 11.25 + g, zb - 40, zb - 8)
        wx = 14.8 + g                        # the lip always covers the IR's ends (the sleeve's IR slides in under it)
        win = self.ir(Manifold.hull_points([(x, y, z) for x in (-14.8 - g, wx) for y in (7.9,) for z in (-10.8 - g, 10.8 + g)]
                                           + [(x, 34, z) for x in (-26 - g, max(wx, 26 + g)) for z in (-22 - g, 22 + g)]))
        return U([usb, win])

    def lip_plane_cut(self, m):
        top = self.ir_pt((0, 8 + LIP, 12))
        return halfspace_below(N, top)(m)

    def face_z(self, y, off=LIP):
        """z of the (offset) IR face plane at height y, in the y-z section."""
        p = self.ir_pt((0, 8, 12)) + off * N
        return p[2] - (y - p[1]) * C40 / S40


# L1: ATOM under the high back of the slope, plugs facing back; ribbon folds along the bay to a stack on the right
L1 = Layout("behind", ax=-2.0, zb=-16.5, flip=False, x_stack=27.0)
# L2: ATOM beside the IR on the left, low pod; Unit IR turned so its plug faces the ATOM
L2 = Layout("beside", ax=-43.0, zb=-14.0, flip=True, x_stack=-27.0)

L1_X = (-18.4, 32.6)
L1_Z = (-30.2, 28.4)
L2_X = (-57.6, 18.6)
L2_Z = (-28.2, 28.4)


# ---------------------------------------------------------------- the ten outer forms
def ridge_profile(L, z0, z1, ridge_y, back_y, front_y=None):
    fz = lambda y: L.face_z(y)                                   # noqa: E731
    zf = z1
    yf = (fz(0) - zf) * S40 / C40 if front_y is None else front_y   # where the face line meets the front wall
    yf = max(0.0, (L.ir_pt((0, 8, 12)) + LIP * N)[1] - (zf - (L.ir_pt((0, 8, 12)) + LIP * N)[2]) * S40 / C40)
    return [(z0, 0), (zf, 0), (zf, yf), (fz(ridge_y), ridge_y), (z0, back_y)]


def f_ridge(L):
    return rounded_prism(ridge_profile(L, L1_Z[0], L1_Z[1], 25.2, 16.2), *L1_X, 2.5)


def f_scoop(L):
    return rounded_box(L1_X[0], L1_X[1], 0, 25.2, L1_Z[0], L1_Z[1], 3.0)


def f_ramp(L):
    zf = L.face_z(0)                                              # the face runs all the way down to the desk
    prof = [(L1_Z[0], 0), (zf, 0), (L.face_z(25.2), 25.2), (L1_Z[0] + 10, 25.2), (L1_Z[0], 17)]
    return rounded_prism(prof, *L1_X, 3.0)


def f_pebble(L):
    x0, x1, z0, z1 = L1_X[0] - 3, L1_X[1] + 3, L1_Z[0] - 1, L1_Z[1] + 1
    base = rounded_box(x0, x1, 0, 6, z0, z1, 2.0)                 # flat, crisp foot
    dome = rounded_box(x0, x1, 0, 25.6, z0, z1, 8.0)              # soft 8 mm top edges
    return Manifold.batch_hull([base, dome])


def f_plinth(L):
    low = rounded_box(L1_X[0], L1_X[1], 0, 16.6, L1_Z[0], L1_Z[1], 2.0)
    high = rounded_box(L1_X[0], L1_X[1], 0, 25.2, -1.2, L1_Z[1], 2.0)
    return U([low, high])


def f_puck(L):
    cx, cz = (L1_X[0] + L1_X[1]) / 2, (L1_Z[0] + L1_Z[1]) / 2
    r = 38.5
    disc = Manifold.cylinder(16.6, r, r, 96).rotate([-90, 0, 0]).translate([cx, 0, cz])
    crown = rounded_box(L1_X[0], L1_X[1], 0, 25.2, -1.2, 26.0, 3.0)
    return U([disc, crown]) ^ Manifold.cylinder(40, r, r, 96).rotate([-90, 0, 0]).translate([cx, -1, cz])


def f_sleeve(L):
    prof = ridge_profile(L, L1_Z[0], L1_Z[1], 25.2, 16.2)
    cs = CrossSection([[(-z, y) for z, y in reversed(prof)]]).offset(-3, JoinType.Miter).offset(3, JoinType.Round)
    return Manifold.extrude(cs, L1_X[1] - L1_X[0]).rotate([0, 90, 0]).translate([L1_X[0], 0, 0])


def f_pillow(L):
    z0, z1 = L1_Z[0] - 2.5, L1_Z[1] + 2.5
    prof = [(z0, 0), (z1, 0), (z1, 12.0), (L.face_z(25.4), 25.4), (z0, 18.0)]   # the lip-plane cut makes the IR face flat
    return rounded_prism(prof, L1_X[0] - 2.5, L1_X[1] + 2.5, 6.0)


def f_saddle(L):
    pod = rounded_box(L2_X[0] - 1, -27.0, 0, 17.0, L2_Z[0] - 1, L2_Z[1], 3.0)
    ramp = rounded_prism(ridge_profile(L, L2_Z[0], L2_Z[1], 25.6, 17.0), -31.5, L2_X[1], 3.0)
    return U([pod, ramp])


def f_wave(L):
    low = rounded_box(L2_X[0] - 1, L2_X[1] + 1, 0, 17.0, L2_Z[0] - 1, L2_Z[1] + 1, 4.0)
    high = rounded_prism(ridge_profile(L, L2_Z[0] - 1, L2_Z[1] + 1, 25.6, 18.0), -31.5, L2_X[1] + 1, 4.0)
    return Manifold.batch_hull([low, high])


CONCEPTS = [
    dict(id="a", name="Ridge", L=L1, form=f_ridge, cut=True, split="base",
         card="A tent-shaped body: the IR face slopes to the front, the roof slopes away behind it.",
         tag="One body and a flat base plate. The Unit IR sits in the front slope, the ATOM under the high back part. The ribbon folds flat along the floor behind the ATOM, and its spare stacks in five folds in a pocket on the right."),
    dict(id="b", name="Scoop Block", L=L1, form=f_scoop, cut=False, split="base",
         card="A plain rounded block with the IR sunk into a sloping scoop.",
         tag="A calm, flat-topped block. The IR sits at 40 deg in a scoop cut into the top, so nothing sticks out. Same inside as Ridge."),
    dict(id="c", name="Doorstop", L=L1, form=f_ramp, cut=True, split="base",
         card="One long slope from the desk up to the top, like a doorstop.",
         tag="The IR face continues all the way down to the desk as one clean ramp. Longer, but the lowest-looking from the front."),
    dict(id="d", name="Pebble", L=L1, form=f_pebble, cut=True, split="base",
         card="Soft, rounded edges all round, with one flat facet for the IR.",
         tag="Big 9 mm radii everywhere except the flat IR facet. Looks like a smooth stone on a shelf."),
    dict(id="e", name="Plinth", L=L1, form=f_plinth, cut=True, split="base",
         card="Two stacked blocks: a low one for the ATOM, a taller one for the IR.",
         tag="Architectural: the low step covers the ATOM and plugs, the taller step carries the 40 deg IR face."),
    dict(id="f", name="Puck", L=L1, form=f_puck, cut=True, split="base",
         card="A round puck with the IR on a raised, angled crown.",
         tag="Round footprint (77 mm). The ATOM and the folded spare ribbon sit in the low ring, the IR in the crown."),
    dict(id="g", name="Slide Sleeve", L=L1, form=f_sleeve, cut=True, split="sleeve",
         card="One extruded sleeve; the devices slide in from the side and an end cap closes it.",
         tag="Printed on its side as one piece with the floor built in. The ATOM and the Unit IR slide in from the right, then a thin end cap clicks on. No base plate."),
    dict(id="h", name="Pillow", L=L1, form=f_pillow, cut=True, split="half",
         card="A soft clamshell split around the middle.",
         tag="6 mm radii on every edge, split into a top and a bottom half that press together on printed pins."),
    dict(id="i", name="Side Saddle", L=L2, form=f_saddle, cut=True, split="base",
         card="The ATOM in a low pod beside the IR ramp.",
         tag="Wider, but the ATOM side is only 17 mm tall. The ribbon folds along the floor behind the ATOM, and its spare stacks between the ATOM and the ramp."),
    dict(id="j", name="Wave", L=L2, form=f_wave, cut=True, split="base",
         card="A single sculpted bar that rises from the ATOM end to the IR face.",
         tag="One smooth hull from the low ATOM end up to the IR ridge. Same layout as Side Saddle, softer shape."),
]


# ---------------------------------------------------------------- build and check
def beam_clear(material, origin, n_rays=24, half_angle=15.0):
    """Rays from the IR LED inside a cone round the aim; returns how many hit the case."""
    mesh = material.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    v0, e1, e2 = v[f[:, 0]], v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]
    a = np.cross(N, [1, 0, 0]); a /= np.linalg.norm(a)
    b = np.cross(N, a)
    dirs = [N]
    for k in range(n_rays):
        ph = 2 * math.pi * k / n_rays
        t = math.radians(half_angle)
        dirs.append(N * math.cos(t) + (a * math.cos(ph) + b * math.sin(ph)) * math.sin(t))
    hits = 0
    for d in dirs:
        p = np.cross(d, e2)
        det = (e1 * p).sum(1)
        ok = np.abs(det) > 1e-9
        inv = np.where(ok, 1 / np.where(ok, det, 1), 0)
        s = origin - v0
        u = (s * p).sum(1) * inv
        q = np.cross(s, e1)
        w = (q @ d) * inv
        t = (e2 * q).sum(1) * inv
        if np.any(ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (t > 1e-6)):
            hits += 1
    return hits


def build(c):
    L = c["L"]
    outer = c["form"](L)
    if c["cut"]:
        outer = L.lip_plane_cut(outer)
    bb = outer.bounding_box()
    slide_x = bb[3] - 2.0 if c["split"] == "sleeve" else None
    shell = outer - L.cavities(CL, slide_x) - L.openings(0, slide_x)
    if c["split"] == "base":
        parts = {"body": shell ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG), "base plate": shell ^ box(-BIG, BIG, -1, FLOOR, -BIG, BIG)}
    elif c["split"] == "half":
        parts = {"top half": shell ^ box(-BIG, BIG, 9.0, BIG, -BIG, BIG), "bottom half": shell ^ box(-BIG, BIG, -1, 9.0, -BIG, BIG)}
    else:
        parts = {"sleeve": shell ^ box(-BIG, slide_x, -1, BIG, -BIG, BIG), "end cap": shell ^ box(slide_x, BIG, -1, BIG, -BIG, BIG)}
    dev = L.devices()
    rw = L.ribbon("worst")
    cab_m = rw.solid(*RIB["nominal"])
    printed = U(list(parts.values()))
    R = {}
    R["height"] = round(bb[4], 1)
    R["footprint"] = (round(bb[3] - bb[0]), round(bb[5] - bb[2]))
    R["parts"] = len(parts)
    devs = U([dev[k] for k in ("atom", "atom_plug", "ir", "ir_plug", "led", "rx")])
    R["fit_mm3"] = round(vol(printed ^ U([devs, dev["usb"] ^ box(-BIG, BIG, -BIG, BIG, L.zb - 20, BIG)])), 2)
    # the real ribbon, nominal 5.0 x 1.25 and worst case 5.4 x 1.4, all 188 mm of it including the folded spare
    R["cable_mm3"] = round(max(vol(printed ^ rw.solid(*RIB[k])) for k in ("nominal", "worst")), 2)
    # sight lines from the four long edges of the worst-case ribbon, every 3 mm
    side = rw.edge_points(*RIB["worst"], every=3)
    usb_fit = U([box(L.ax - 6.25, L.ax + 6.25, FLOOR + 3.25, FLOOR + 11.25, L.zb - 20, L.zb), dev["usb"]])   # plug + its 0.25 mm push-fit gap
    R["seen"] = len(escaping_rays(U([printed, devs, usb_fit]), np.array(side)))
    R["beam_hits"] = beam_clear(printed, L.led_point() + N * 0.3)
    leak = L.cavities(CL + 1.5, slide_x) - outer - L.openings(1.9, slide_x) - L.ir(box(-BIG, BIG, 8.0, BIG, -BIG, BIG))  # lip over the IR face is 1.2 by design
    R["wall_leak_mm3"] = round(vol(leak), 1)
    R["ribbon"] = {k: (float(v) if not isinstance(v, tuple) else [float(x) for x in v]) for k, v in rw.info.items()}
    R["route_mm"] = R["ribbon"]["length"]
    R["bend_mm"] = R["ribbon"]["min_r"]
    R["twist"] = R["ribbon"]["max_twist"]
    if c["split"] == "sleeve":
        sl = parts["sleeve"]
        sweep_a = Manifold.batch_hull([U([dev["atom"], dev["atom_plug"]]), U([dev["atom"], dev["atom_plug"]]).translate([60, 0, 0])])
        sweep_i = Manifold.batch_hull([U([dev["ir"], dev["ir_plug"]]), U([dev["ir"], dev["ir_plug"]]).translate([60, 0, 0])])
        R["slide_mm3"] = round(vol(sl ^ U([sweep_a, sweep_i])), 2)
    ok = (R["fit_mm3"] < .05 and R["cable_mm3"] < .05 and R["seen"] == 0 and R["beam_hits"] == 0
          and R["wall_leak_mm3"] < 1.0 and R.get("slide_mm3", 0) < .05
          and abs(R["route_mm"] - (CABLE_TOTAL - IN_PLUGS)) < 0.5 and R["twist"] <= 20 and R["ribbon"]["miss_mm"] < 0.1)
    R["ok"] = bool(ok)
    return parts, dev, cab_m, R


# ---------------------------------------------------------------- export for the web page
def wires_of(L):
    """The 4 wires of the nominal ribbon as single polylines (pieces joined across the folds)."""
    W, d = RIB["nominal"]
    per = L.ribbon("nominal").wires(W, d)
    return [np.vstack(per[k]) for k in range(4)]


def pack(m):
    mesh = m.to_mesh()
    v = np.round(np.asarray(mesh.vert_properties)[:, :3], 2).astype(np.float32)
    f = np.asarray(mesh.tri_verts).astype(np.uint32 if len(v) > 65535 else np.uint16)
    return {"v": base64.b64encode(v.tobytes()).decode(), "i": base64.b64encode(f.tobytes()).decode(),
            "i32": bool(f.dtype == np.uint32)}


def export(out_path):
    data = {"tilt": TILT, "layouts": {}, "concepts": []}
    for L in (L1, L2):
        d = L.devices()
        data["layouts"][L.name] = {
            "atom": pack(U([d["atom"], d["atom_plug"]])), "usb": pack(d["usb"]), "ir": pack(U([d["ir"], d["ir_plug"]])),
            "led": pack(d["led"]), "rx": pack(d["rx"]),
            "wires": [pack(tube(w[::2], 0.6)) for w in wires_of(L)],
            "led_pt": [round(float(c), 2) for c in L.led_point()], "aim": [round(float(c), 4) for c in N]}
    for c in CONCEPTS:
        parts, dev, cab_m, R = build(c)
        print(c["id"], c["name"], R, flush=True)
        data["concepts"].append({
            "id": c["id"], "name": c["name"], "card": c["card"], "tag": c["tag"], "layout": c["L"].name,
            "split": c["split"], "stats": R, "parts": [{"name": k, "mesh": pack(m)} for k, m in parts.items()]})
    Path(out_path).write_text(json.dumps(data, separators=(",", ":")), encoding="utf-8")
    print("wrote", out_path, round(Path(out_path).stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__" and sys.argv[1:2] == ["export"]:
    export(sys.argv[2])
elif __name__ == "__main__":
    only = sys.argv[1:] or [c["id"] for c in CONCEPTS]
    for c in CONCEPTS:
        if c["id"] not in only:
            continue
        parts, dev, cab_m, R = build(c)
        print(c["id"], c["name"], R)


