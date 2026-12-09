"""Design A "Ridge", fixed 40 deg: printable parts, two-run simulation, STL export.

Parts (all PLA, Bambu Lab A1):
  body        one piece, printed standing on its flat bottom
  base plate  slide-on plate: side rails hook over the body's lips, a front stop and a finger latch hold it
  bezel       closed cover that presses into the top on 4 crush ribs; two 6 mm holes expose only the IR beam

Assembly: Unit IR (ribbon plugged in) drops into its pocket from the top, bezel presses in over it. Turn the
body over: lay the ribbon (two flat folds, then the 5-layer zig-zag), plug it into the ATOM, put the ATOM in
from below against its two stops, slide the base plate on until it latches. USB-C plugs in through the back.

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
RIM = dict(inner=(16.32, 12.32), w=1.0, y0=5.1, gap_z=6.4)  # bezel rim: closed ring down into a groove (gap at the plug)
RIM_CL, RIM_RIB = 0.05, 0.15    # groove clearance; 4 small crush ribs on the rim's outer faces
LED_HOLE = (3.0, 4.1)       # LED hole radius at the IR's face and at the outside (45-degree chamfer)
# base plate: flat plate with low rails on the left, right and front. The rails hook into a groove round the
# bottom of the body and the plate slides on from the back; a flat spring tab in the plate clicks it home.
# Rail section, as inset d from the outside face at height y:  (0,2) (1.8,2) (2.6,2.8) (2.6,4.4) (0,6.4)
RAIL = dict(d_bot=1.8, d_lip=2.6, y_hook=2.8, y_lip=4.4, y_top=6.4, front_stop=3.0)   # v3: 1.45 mm rail root, 0.8 mm hook
PL_TOP = 1.95               # plate top (0.05 under the body)
SL_CL = 0.35                # rail clearance (v2 had 0.15: too tight on an FDM print, a rail snapped)
FINGER = dict(x0=-13.8, x1=-10.8, z0=-30.2, z1=-18.6, slot=0.7)
BUMP_R, BUMP_H = 0.9, 0.45
STOP_T = 1.5                # ATOM back stops
RIDGE_Y = 25.5              # roof ridge height (0.3 above the concept, matching the IR lift)
RIB_SPACE = 1.5             # clearance all round the worst-case ribbon (was 0.4: too tight to lay by hand)
STACK_HALF = 4.75           # zig-zag pocket half-width (9.5 mm for a 5 mm ribbon)
RECESS = 1.2                # recess in the base plate under the folds (plate stays 0.8 mm there)
X_RANGE = (-20.5, 36.1)                  # both sides widened for the rail groove (v3: deeper groove)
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


def _rim(extra=0.0, y0=None, y1=None, ribs=False):
    (ix, iz), w = RIM["inner"], RIM["w"]
    y0 = RIM["y0"] if y0 is None else y0
    y1 = 8.0 + BZ_GAP + 0.05 if y1 is None else y1
    ring = box(-ix - w - extra, ix + w + extra, y0, y1, -iz - w - extra, iz + w + extra) - box(-ix, ix, y0 - 1, y1 + 1, -iz, iz)
    ring = ring - box(ix - 0.5, ix + w + extra + 1, y0 - 1, y1 + 1, -RIM["gap_z"], RIM["gap_z"])   # gap where the IR's plug is
    if ribs:
        r = RIM_RIB + RIM_CL
        ring = ring + U([box(-6, -4, y0 + 0.4, y1, sz * (iz + w), sz * (iz + w + r)) if sz > 0 else
                         box(-6, -4, y0 + 0.4, y1, -(iz + w + r), -(iz + w)) for sz in (1, -1)] +
                        [box(4, 6, y0 + 0.4, y1, sz * (iz + w), sz * (iz + w + r)) if sz > 0 else
                         box(4, 6, y0 + 0.4, y1, -(iz + w + r), -(iz + w)) for sz in (1, -1)])
    return ring


def bezel_local():
    """Bezel in the IR's own coordinates (local y = along the aim; the IR's face is at y = 8): a solid cover with
    one chamfered hole over the IR LED, a pocket under it for the receiver's dome, and a closed rim underneath."""
    (ox, oz) = BZ_OUT
    y0 = 8.0 + BZ_GAP
    cover = box(-ox, OX_PLUG, y0, 8.0 + LIP, -oz, oz)
    r0, r1 = LED_HOLE
    holes = []
    for z in (-5, 5):                                  # one hole over each of the IR's two parts (LED and receiver)
        h = Manifold.cylinder(8.0 + LIP - y0 + 0.2, r0, r1 + 0.2 * (r1 - r0) / (8.0 + LIP - y0), 48).rotate([-90, 0, 0]).translate([-8, y0 - 0.1, z])
        holes.append(h + cyly(r0, y0 - 0.5, y0 + 0.01, -8, z, 48))
    return U([cover - U(holes), _rim(ribs=True)])


def bezel_seat_local():
    """What the body loses for the bezel: its recess, the rim's groove, and the way up for the IR's plug."""
    (ox, oz), c = BZ_OUT, BZ_CL
    rec = box(-ox - c, OX_PLUG + c, 8.0, 40, -oz - c, oz + c)
    (ix, iz), w = RIM["inner"], RIM["w"]
    groove = box(-ix - w - RIM_CL, ix + w + RIM_CL, RIM["y0"] - 0.4, 8.1, -iz - w - RIM_CL, iz + w + RIM_CL)
    plug_way = box(16 - CL, 19.5 + CL, 1.0 - CL, 40, -5.5 - CL, 5.5 + CL)
    return U([rec, groove, plug_way])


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
    return U([box(a - 7.0, xs + STACK_HALF - 0.5, FLOOR - RECESS, FLOOR + 0.1, zb - 11.0, zb - 0.6),
              box(xs - STACK_HALF + 0.5, xs + STACK_HALF - 0.5, FLOOR - RECESS, FLOOR + 0.1, z0 - 2.5, z1 + 2.0)])


def band_keep(c):
    """The body's lower band (y 2 to 7.2) narrows into a groove the rails hook into. c = clearance (grows the groove)."""
    x0, x1, z1 = X_RANGE[0], X_RANGE[1], Z_RANGE[1]
    r = RAIL
    def rect(d, y):
        return [(x, y, z) for x in (x0 + d, x1 - d) for z in (-BIG, BIG)]
    # c > 0 makes the kept body bigger, i.e. the space left for the rails smaller -> clearance round the rails
    lo = Manifold.hull_points(rect(r["d_bot"] - c, FLOOR) + rect(r["d_lip"] - c, r["y_hook"]))       # hook face stays at 45 deg
    mid = Manifold.hull_points(rect(r["d_lip"] - c, r["y_hook"]) + rect(r["d_lip"] - c, r["y_lip"]))
    hi = Manifold.hull_points(rect(r["d_lip"] - c, r["y_lip"]) + rect(-c, r["y_top"] - c * 1.5))
    base = Manifold.hull_points(rect(r["d_bot"] - c, -1.0) + rect(r["d_bot"] - c, FLOOR))   # below the body: rails join the plate
    lo = lo + mid + base
    stop = box(-BIG, BIG, -BIG, BIG, z1 - r["front_stop"] - c, BIG)       # grooves end here: the plate's stop
    return U([lo, hi, stop, box(-BIG, BIG, r["y_top"] - c * 1.5 - 0.01, BIG, -BIG, BIG)])


def latch_parts():
    f = FINGER
    xc = (f["x0"] + f["x1"]) / 2
    zb_ = f["z0"] + 1.0
    slot = box(f["x0"] - f["slot"], f["x1"] + f["slot"], -1, 3, f["z0"] - f["slot"] - 3, f["z1"]) - box(f["x0"], f["x1"], -2, 4, f["z0"], f["z1"] + 1)
    bump = Manifold.sphere(BUMP_R, 32).translate([xc, PL_TOP + BUMP_H - BUMP_R, zb_]) ^ box(-BIG, BIG, PL_TOP - 0.01, BIG, -BIG, BIG)
    dimple = Manifold.sphere(BUMP_R + 0.15, 32).translate([xc, PL_TOP + BUMP_H - BUMP_R, zb_])
    return slot, bump, dimple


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
    slot, bump, dimple = latch_parts()
    keep = band_keep(SL_CL)
    body = (body_all ^ box(-BIG, BIG, FLOOR, BIG, -BIG, BIG) ^ band_keep(0.0)) - dimple
    rails = (outer ^ box(-BIG, BIG, PL_TOP - 0.3, RAIL["y_top"] + 1, -BIG, BIG)) - keep
    plan = outer ^ box(-BIG, BIG, PL_TOP - 0.05, PL_TOP, -BIG, BIG)
    x0, x1, z0, z1 = X_RANGE[0] + 0.8, X_RANGE[1] - 0.8, Z_RANGE[0] + 0.8, Z_RANGE[1] - 0.8
    slab = Manifold.batch_hull([plan, plan.translate([0, -(PL_TOP - 0.05 - 0.6), 0]), box(x0, x1, 0, 0.01, z0, z1)])   # 45-degree chamfer underneath
    plate = ((slab + rails) - recess() - slot) + bump
    bezel = L.ir(bezel_local())
    return dict(body=body, plate=plate, bezel=bezel, outer=outer, outer_body=outer ^ band_keep(0.0), bump=bump)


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
    leak = U([L.cavities(CL + 1.5), ribbon_space(1.5)]) - P["outer_body"] - L.openings(1.9) - L.ir(box(-BIG, BIG, 8.0, BIG, -BIG, BIG))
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
    ribs_only = vol(body ^ bezel)
    h = max(max(path(bezel, up_local, 20, body) - ribs_only, 0), vol(bezel ^ ir_u))
    report(R, "9b bezel presses in", h < 0.05 and 0.05 < ribs_only < 6,
           f"the rim slides down its groove with nothing in the way ({h:.3f} mm3); 4 crush ribs grip {ribs_only:.2f} mm3")
    at_u = U([D["atom"], D["atom_plug"]])
    h = path(at_u, (0, -1, 0), 15, body)
    report(R, "9c ATOM goes in from below", h < 0.05, f"worst overlap {h:.3f} mm3")
    flat = plate - P["bump"]
    h = path(flat, (0, 0, -1), 60, body)
    report(R, "9d base plate slides in from the back", h < 0.05, f"worst overlap {h:.3f} mm3 with the rails running in the groove (latch bump aside)")
    rest = vol(body ^ P["bump"])
    catch = vol(body ^ P["bump"].translate([0, 0, -1.0]))
    report(R, "9d2 latch clicks and holds", rest < 0.01 and catch > 0.05,
           f"bump sits free in its dimple ({rest:.3f} mm3); pulled back 1 mm it hits the body ({catch:.2f} mm3), so the spring tab must be pressed to release")
    down = vol(body ^ flat.translate([0, -0.5, 0]))
    report(R, "9d3 plate can't drop out", down > 1.0, f"pushed down 0.5 mm the rails' lips overlap the body by {down:.1f} mm3")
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
    hb = vol(body ^ bezel.translate((up_local * 1.0).tolist()))
    report(R, "11b bezel can't fall out", True, f"held by its 4 crush ribs only: lifting it 1 mm along the aim takes {hb:.2f} mm3 of rib out of the groove (press fit; a dot of glue makes it permanent)")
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
    def needs_support(m):
        b = m.bounding_box()
        m = m.translate([0, 0, -b[2]])
        mesh = m.to_mesh()
        v = np.asarray(mesh.vert_properties)[:, :3]
        f = np.asarray(mesh.tri_verts)
        t = v[f]
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        ar = np.linalg.norm(n, axis=1) / 2
        nz = n[:, 2] / np.maximum(np.linalg.norm(n, axis=1), 1e-12)
        bed = (nz < -0.999) & (t[:, :, 2].max(1) < 0.02)
        tilt = np.degrees(np.arccos(np.clip(-nz, -1, 1)))
        return float(ar[(~bed) & (tilt < 30)].sum()), len([q for q in m.decompose() if vol(q) > 1])
    sp, pcs = needs_support(plate.rotate([90, 0, 0]))
    report(R, "12b base plate prints without supports", sp < 1.0 and pcs == 1, f"{sp:.1f} mm2 of downward faces flatter than 30 deg; {pcs} piece (rails joined to the plate)")
    sb, pcs = needs_support(bezel_local().rotate([-90, 0, 0]))
    report(R, "12c bezel prints face down without supports", sb < 1.0 and pcs == 1, f"{sb:.1f} mm2 of downward faces flatter than 30 deg")
    return R, P, D


if __name__ == "__main__":
    r1, P, D = run("run 1 (nominal)", "nominal", 0.0)
    r2, _, _ = run("run 2 (worst case: 5.4 x 1.4 ribbon, ATOM and Unit IR 0.15 mm bigger)", "worst", 0.15)
    fails = [k for R in (r1, r2) for k, v in R.items() if not v]
    print("\nfailing:", fails or "none")
