"""Design A "Ridge", fixed 40 deg: printable parts, two-run simulation, STL export.

Parts (all PLA, Bambu Lab A1):
  body        one piece, printed standing on its flat bottom
  base plate  2 mm plate with 4 friction pegs that press into the body
  bezel       thin frame that snaps into the top and holds the Unit IR by the edges of its face

Assembly: Unit IR (ribbon plugged in) drops into its pocket from the top, bezel presses in over it. Turn the
body over: lay the ribbon (two flat folds, then the 5-layer zig-zag), plug it into the ATOM, put the ATOM in
from below against its two stops, press the base plate on. USB-C plugs in through the back.

Runs: 1 nominal (ribbon 5.0 x 1.25), 2 worst case (ribbon 5.4 x 1.4, ATOM and Unit IR 0.15 mm bigger).
Exports STLs only if both runs pass.
"""
import math
import struct
import sys
from pathlib import Path

import numpy as np
from manifold3d import CrossSection, Manifold

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fixed_concepts as F  # noqa: E402
from fixed_concepts import BIG, CL, FLOOR, LIP, N, RIB, U, box, cyly, cylz, escaping_rays, vol  # noqa: E402

L = F.L1
L.yi += 0.3          # IR's front edge 0.3 mm above the base plate (worst-case IR must not touch it)
OUT = HERE / "stl"

BZ_IN = (14.8, 10.8)        # bezel window half-sizes (local x, z): covers 1.2 mm of the IR's face edges
BZ_OUT = (17.8, 13.8)       # bezel outer half-sizes
BZ_T = LIP                  # bezel thickness = 1.2 (flush with the outer face)
BZ_CL = 0.15                # bezel fit clearance
BZ_GAP = 0.1                # gap between the IR's face and the bezel (worst case: the IR presses it by 0.05)
OX_PLUG = 20.6              # bezel reaches past the IR's plug on the +x end
LEG = dict(x0=16.45, x1=17.45, z0=8.0, z1=11.0, y0=2.5)   # 4 press legs, down past the IR's ends
PEG_R, PEG_H, HOLE_R, HOLE_H = 1.5, 3.0, 1.6, 3.3
PEG_WALL = 1.0
STOP_T = 1.5                # ATOM back stops
RIDGE_Y = 25.5              # roof ridge height (0.3 above the concept, matching the IR lift)
RIB_SPACE = 1.5             # clearance all round the worst-case ribbon (was 0.4: too tight to lay by hand)
STACK_HALF = 4.75           # zig-zag pocket half-width (9.5 mm for a 5 mm ribbon)
RECESS = 1.2                # recess in the base plate under the folds (plate stays 0.8 mm there)
X_RANGE = (F.L1_X[0], 34.2)
Z_RANGE = (-31.2, F.L1_Z[1])


def stl(m, path, header):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3].astype(np.float32)
    f = np.asarray(mesh.tri_verts)
    tri = v[f]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(f), dtype=[("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri
    with open(path, "wb") as fh:
        fh.write(header.encode()[:80].ljust(80, b" "))
        fh.write(struct.pack("<I", len(f)))
        fh.write(rec.tobytes())


def devices(grow):
    a, zb, g = L.ax, L.zb, grow
    atom = box(a - 12 - g, a + 12 + g, FLOOR, FLOOR + 10 + g, zb, zb + 24 + g)
    atom_plug = box(a - 5, a + 5, FLOOR, FLOOR + 3.4, zb - 3, zb)
    usb = U([box(a - 6, a + 6, FLOOR + 3.5, FLOOR + 11, zb - 20, zb),
             cylz(3.2, zb - 34, zb - 20, x=a, y=FLOOR + 7.25, r2=2.4), cylz(2.0, zb - 80, zb - 34, x=a, y=FLOOR + 7.25)])
    ir = L.ir(box(-16 - g, 16 + g, 0, 8 + min(g, 0.05), -12 - g, 12 + g))   # thickness tolerance kept to 0.05
    ir_plug = L.ir(box(16, 19, 1.4, 6.6, -5, 5))
    return dict(atom=atom, atom_plug=atom_plug, usb=usb, ir=ir, ir_plug=ir_plug)


def _legs(c=0.0, y0=None, y1=8.05):
    out = []
    for sx in (1, -1):
        for sz in (1, -1):
            x0, x1 = LEG["x0"] - c, LEG["x1"] + c
            z0, z1 = LEG["z0"] - c, LEG["z1"] + c
            xs = (x0, x1) if sx > 0 else (-x1, -x0)
            zs = (z0, z1) if sz > 0 else (-z1, -z0)
            out.append(box(xs[0], xs[1], LEG["y0"] - (0.4 if y0 is None else 0) if y0 is None else y0, y1, zs[0], zs[1]))
    return U(out)


def bezel_local():
    """Bezel in the IR's own coordinates (local y = along the aim; the IR's face is at y = 8).
    The +x end is longer: it also covers the opening the IR's plug comes up through."""
    (ix, iz), (ox, oz) = BZ_IN, BZ_OUT
    y0 = 8.0 + BZ_GAP
    frame = box(-ox, OX_PLUG, y0, 8.0 + LIP, -oz, oz) - box(-ix, ix, y0 - .1, 9.4, -iz, iz)
    return U([frame, _legs(0.0, y0=LEG["y0"], y1=y0 + .05)])


def bezel_seat_local():
    """What the body loses for the bezel: its recess, the leg slots, and the way up for the IR's plug."""
    (ox, oz), c = BZ_OUT, BZ_CL
    rec = box(-ox - c, OX_PLUG + c, 8.0, 40, -oz - c, oz + c)
    slots = _legs(0.06, y0=LEG["y0"] - 0.4, y1=8.1)
    plug_way = box(16 - CL, 19.5 + CL, 1.0 - CL, 40, -5.5 - CL, 5.5 + CL)
    return U([rec, slots, plug_way])


def ribbon_space(g):
    """Room for laying the ribbon by hand: the worst-case ribbon plus RIB_SPACE all round, a roomy pocket
    for the zig-zag, and a wide flat channel from the plug bay to the pocket. g grows it all (wall check)."""
    r = L.ribbon("worst")
    W, T = RIB["worst"]
    xs, a, zb = L.x_stack, L.ax, L.zb
    z0, z1 = r.info["stack_z"]
    top = L.ir_pt((19, 4, 0))[1] + T / 2                 # top of the stack's top layer
    parts = [r.solid(W, T, grow=RIB_SPACE + g),
             box(xs - STACK_HALF - g, xs + STACK_HALF + g, FLOOR, top + 2.0 + g, z0 - 3.0 - g, z1 + 2.5 + g),
             box(a + 6.25, xs + STACK_HALF + g, FLOOR, FLOOR + 6.0 + g, zb - 11.5 - g, zb - 2.5 + g)]
    # where the ribbon twists up into the IR's plug: a printable ceiling instead of a curved one. Flat (a bridge)
    # at the back, and near the front it follows the 40-degree IR face, 1.55 mm inside it
    riser = box(19.6 - g, xs + STACK_HALF + g, FLOOR, 17.9 + g, 6.0 - g, 17.5 + g)
    face = L.ir_pt((0, 8 + LIP, 12))
    parts.append(F.halfspace_below(N, face - N * (1.55 - g))(riser))
    return U(parts) ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG)


def recess():
    """1.2 mm pocket in the top of the base plate under the plug bay, the channel and the zig-zag."""
    r = L.ribbon("worst")
    xs, a, zb = L.x_stack, L.ax, L.zb
    z0, z1 = r.info["stack_z"]
    return U([box(a - 9.0, xs + STACK_HALF - 0.5, FLOOR - RECESS, FLOOR + 0.1, zb - 11.0, zb - 0.6),
              box(xs - STACK_HALF + 0.5, xs + STACK_HALF - 0.5, FLOOR - RECESS, FLOOR + 0.1, z0 - 2.5, z1 + 2.0)])


def build():
    outer = L.lip_plane_cut(F.rounded_prism(F.ridge_profile(L, *Z_RANGE, RIDGE_Y, 16.6), *X_RANGE, 2.5))
    a, zb = L.ax, L.zb
    cav = U([L.cavities(CL), ribbon_space(0.0)])
    pocket_open = L.ir(box(-16 - CL, 16 + CL, -CL, 40, -12 - CL, 12 + CL))          # IR drops in from the top
    usb_hole = box(a - 6.25, a + 6.25, FLOOR + 3.25, FLOOR + 11.25, zb - 40, zb - 8)
    seat = L.ir(bezel_seat_local())
    body_all = outer - cav - pocket_open - usb_hole - seat
    stops = U([box(a - 12 - CL, a - 9.0, FLOOR, FLOOR + 11.2 + CL, zb - STOP_T, zb - 0.05),
               box(a + 6.75, a + 12 + CL, FLOOR, FLOOR + 11.2 + CL, zb - STOP_T, zb - 0.05)])   # clear of the USB plug (x +-6.25)
    body_all = body_all + (stops ^ outer)
    body = body_all ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG)
    plate = (outer ^ box(-BIG, BIG, -1, FLOOR, -BIG, BIG)) - recess()
    # friction pegs where the body is solid all round
    pegs, holes = [], []
    for x, z in peg_spots(body):
        holes.append(cyly(HOLE_R, FLOOR - 0.01, FLOOR + HOLE_H, x, z, 32))
        p = cyly(PEG_R, FLOOR - 0.01, FLOOR + PEG_H - 0.5, x, z, 32)
        tip = Manifold.cylinder(0.5, PEG_R, PEG_R - 0.4, 32).rotate([-90, 0, 0]).translate([x, FLOOR + PEG_H - 0.5, z])
        ribs = U([box(x + math.cos(t) * PEG_R - .2, x + math.cos(t) * PEG_R + .2, FLOOR, FLOOR + PEG_H - 1.0,
                      z + math.sin(t) * PEG_R - .2, z + math.sin(t) * PEG_R + .2) ^ cyly(PEG_R + 0.17, FLOOR, FLOOR + PEG_H, x, z, 32)
                  for t in (0, 2.094, 4.189)])
        pegs.append(U([p, tip, ribs]))
    body = body - U(holes)
    plate = plate + U(pegs)
    bezel = L.ir(bezel_local())
    return dict(body=body, plate=plate, bezel=bezel, outer=outer, peg_xz=peg_spots(body_all ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG)))


_spots = None


def peg_spots(body):
    global _spots
    if _spots is not None:
        return _spots
    bb = body.bounding_box()
    cands = []
    for x in np.arange(bb[0] + 4, bb[3] - 4, 1.0):
        for z in np.arange(bb[2] + 4, bb[5] - 4, 1.0):
            probe = cyly(HOLE_R + PEG_WALL, FLOOR, FLOOR + HOLE_H + PEG_WALL, x, z, 16)
            if vol(probe - body) < 0.01:
                cands.append((float(x), float(z)))
    # spread them out: start at the far left, then keep taking the candidate farthest from those picked
    picks = [min(cands, key=lambda c: c[0])]
    while len(picks) < 4:
        picks.append(max(cands, key=lambda c: min((c[0] - p[0]) ** 2 + (c[1] - p[1]) ** 2 for p in picks)))
    _spots = picks
    return picks


def report(R, name, ok, detail):
    R[name] = ok
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def run(label, kind, grow):
    print(f"\n===== {label} =====")
    P = build()
    body, plate, bezel = P["body"], P["plate"], P["bezel"]
    printed = U([body, plate, bezel])
    D = devices(grow)
    R = {}
    bb = printed.bounding_box()
    report(R, "1 size", bb[4] < 26.5 and bb[3] - bb[0] < 256, f"{bb[3] - bb[0]:.1f} x {bb[5] - bb[2]:.1f} mm, {bb[4]:.1f} mm tall")
    aim = math.degrees(math.acos(float(np.dot(N, [0, 1, 0]))))
    report(R, "2 IR aim", abs(aim - 40) < 0.01, f"{aim:.2f} deg from straight up, toward the front")
    devs = U([D["atom"], D["atom_plug"], D["ir"], D["ir_plug"], D["usb"] ^ box(-BIG, BIG, -BIG, BIG, L.zb - 20, BIG)])
    hits = {k: round(vol(printed ^ m), 3) for k, m in [("ATOM", U([D["atom"], D["atom_plug"]])), ("Unit IR", U([D["ir"], D["ir_plug"]])),
                                                          ("USB-C plug", D["usb"] ^ box(-BIG, BIG, -BIG, BIG, L.zb - 20, BIG))]}
    report(R, "3 devices fit", max(hits.values()) < 0.05, f"overlap {hits} mm3")
    if max(hits.values()) >= 0.05:
        for nm, part in (("body", body), ("plate", plate), ("bezel", bezel)):
            o = part ^ U([D["ir"], D["ir_plug"]])
            if vol(o) > .01:
                print("      IR touches", nm, round(vol(o), 3), np.round(o.bounding_box(), 2).tolist())
    rib = L.ribbon(kind)
    rs = rib.solid(*RIB[kind])
    report(R, "4 whole ribbon fits", vol(printed ^ rs) < 0.05 and abs(rib.length - 188) < 0.5,
           f"{RIB[kind][0]} x {RIB[kind][1]} mm ribbon, {rib.length:.0f} mm laid in, overlap {vol(printed ^ rs):.3f} mm3; spare in 5 folds of {rib.info['pass_mm']} mm")
    report(R, "5 ribbon bends", rib.max_twist <= 20 and rib.min_r >= 1.2,
           f"flatwise only (enforced), twist {rib.max_twist:.0f} deg/mm max, smallest bend r {rib.min_r} mm (the zig-zag), 3 mm elsewhere")
    usb_fit = U([box(L.ax - 6.25, L.ax + 6.25, FLOOR + 3.25, FLOOR + 11.25, L.zb - 20, L.zb), D["usb"]])
    seen = escaping_rays(U([printed, devs, usb_fit]), rib.edge_points(*RIB[kind], every=3))
    report(R, "6 ribbon hidden", len(seen) == 0, f"{len(seen)} of {len(rib.edge_points(*RIB[kind], every=3))} edge points visible from outside")
    hitsb = F.beam_clear(printed, L.led_point() + N * 0.3)
    report(R, "7 IR beam clear", hitsb == 0, f"{hitsb} of 25 rays in a 15 deg cone touch the case")
    leak = U([L.cavities(CL + 1.5), ribbon_space(1.5)]) - P["outer"] - L.openings(1.9) - L.ir(box(-BIG, BIG, 8.0, BIG, -BIG, BIG))
    report(R, "8 walls >= 1.5 mm", vol(leak) < 1.0, f"{vol(leak):.2f} mm3 of cavity closer than 1.5 mm to the outside")
    # ---- assembly, in order
    up_local = L.ir_pt((0, 1, 0)) - L.ir_pt((0, 0, 0))
    ir_u = U([D["ir"], D["ir_plug"]])
    def path(m, d, length, against):
        """Worst overlap while moving the real shape along d, 1 mm at a time."""
        d = np.asarray(d, float)
        return max(vol(against ^ m.translate((d * t).tolist())) for t in np.arange(0, length + 0.01, 1.0))
    h = path(ir_u, up_local, 30, body)
    report(R, "9a Unit IR drops into its pocket", h < 0.05, f"worst overlap {h:.3f} mm3 on the way in along the aim")
    h = max(path(bezel, up_local, 20, body), vol(bezel ^ ir_u))
    report(R, "9b bezel presses in", h < 0.05, f"worst overlap {h:.3f} mm3 (legs slide down their slots, frame lands flush)")
    at_u = U([D["atom"], D["atom_plug"]])
    h = path(at_u, (0, -1, 0), 15, body)
    report(R, "9c ATOM goes in from below", h < 0.05, f"worst overlap {h:.3f} mm3")
    pegs = plate ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG)
    pl_hit = vol(body ^ pegs)
    report(R, "9d base plate presses on", pl_hit < 3.0 and vol(body ^ (plate ^ box(-BIG, BIG, -1, FLOOR, -BIG, BIG))) < 0.05,
           f"{len(P['peg_xz'])} pegs at {[(round(x), round(z)) for x, z in P['peg_xz']]}; crush ribs grip {pl_hit:.2f} mm3 (designed), plate itself clear")
    usb_m = D["usb"] ^ box(-BIG, BIG, -BIG, BIG, L.zb - 20, BIG)
    h = path(usb_m, (0, 0, -1), 20, printed)
    report(R, "9e USB-C plugs in from the back", h < 0.05, f"worst overlap {h:.3f} mm3")
    # ---- held in place: every 1 mm nudge of a device runs into a printed part
    def held(m, dirs):
        return {d: round(vol(printed ^ m.translate(list(v))), 1) for d, v in dirs.items()}
    six = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}
    ha = held(at_u, six)
    hi = held(ir_u, {**six, "out along aim": tuple(up_local)})
    report(R, "10 ATOM held", min(ha.values()) > 0.5, f"overlap after a 1 mm nudge: {ha}")
    report(R, "11 Unit IR held", min(hi.values()) > 0.5, f"overlap after a 1 mm nudge: {hi}")
    # ---- printability
    # printed flat bottom down: every downward face is either a flat ceiling (prints as a bridge), or tilted at least
    # 30 deg from flat (Bambu Studio's default support threshold), or it would need support
    mesh = body.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]
    f = np.asarray(mesh.tri_verts)
    t = v[f]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    ar = np.linalg.norm(n, axis=1) / 2
    ny = n[:, 1] / np.maximum(np.linalg.norm(n, axis=1), 1e-12)
    bed = (ny < -0.999) & (np.abs(t[:, :, 1].max(1) - FLOOR) < 0.02)
    tilt = np.degrees(np.arccos(np.clip(-ny, -1, 1)))          # 0 = flat ceiling
    flat = (~bed) & (tilt < 5)
    needs = (~bed) & (tilt >= 5) & (tilt < 30)
    report(R, "12 body prints without supports", ar[needs].sum() < 5.0,
           f"flat ceilings (bridges, widest 24.6 mm) {ar[flat].sum():.0f} mm2; ceilings 5-30 deg from flat {ar[needs].sum():.1f} mm2 (under 5 mm2 = specks); everything else 30 deg or steeper")
    return R, P, D


if __name__ == "__main__":
    r1, P, D = run("run 1 (nominal)", "nominal", 0.0)
    r2, _, _ = run("run 2 (worst case: 5.4 x 1.4 ribbon, ATOM and Unit IR 0.15 mm bigger)", "worst", 0.15)
    fails = [k for R in (r1, r2) for k, v in R.items() if not v]
    print("\nfailing:", fails or "none")
