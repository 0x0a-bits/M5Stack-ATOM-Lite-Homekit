"""Simulate the tooth-lock hinge on housings A (Flip-Lid) and G (Flat Plate).

What it checks, using real solid geometry (manifold3d, mm, Y up, same layout as the 3D page):
  1. Sweep: rotate the moving part through its range in 1 deg steps and measure the
     overlap volume with every fixed part. Free travel = no overlap.
  2. Stops: a lug on the moving knuckle runs in an arc slot in the fixed knuckle. Going
     past either end must collide (that is the stop), inside the range must not.
  3. Clearance: smallest gap between moving and fixed parts across the range.
  4. Holding: torque the tooth lock can hold vs the torque gravity and the cable apply.

Usage: python housing/sim_hinge.py   (writes housing/sim_results.json)
"""
import json
import math
from pathlib import Path

from manifold3d import Manifold

SEG = 96
CLR = 0.3                 # printed clearance on moving fits (mm)
R_KN = 8.0                # knuckle radius (Ø16)
R_RELIEF = R_KN + 0.4     # clearance cut around the other part's knuckles


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cylx(r, x0, x1, y=0.0, z=0.0):
    """Cylinder along +X from x0 to x1, axis through (y, z)."""
    return Manifold.cylinder(x1 - x0, r, circular_segments=SEG).rotate([0, 90, 0]).translate([x0, y, z])


def cylz(r, z0, z1, x=0.0, y=0.0):
    return Manifold.cylinder(z1 - z0, r, circular_segments=SEG).translate([x, y, z0])


def about_axis(m, deg, y, z):
    """Rotate a solid about the X-parallel axis through (y, z)."""
    return m.translate([0, -y, -z]).rotate([deg, 0, 0]).translate([0, y, z])


def vol(m):
    return m.volume() if not m.is_empty() else 0.0


# ---------- the shared tooth-lock hinge (axis along X through the origin) ----------
# Left to right: fixed left knuckle (cable bore, lug slot) | moving centre knuckle (lug) |
# toothed washer pair at x=6.8 | fixed right knuckle | M8 thumb knob.
LUG_R, LUG_AT = 1.5, 5.5          # lug pin radius and its distance from the axis


def lug(at_deg):
    """Lug pin on the centre knuckle's left face, pointing -X into the fixed knuckle."""
    pin = cylx(LUG_R, -9.0, -7.0, 0.0, 0.0).translate([0, -LUG_AT, 0])   # sits below the axis at 0 deg
    return pin.rotate([at_deg, 0, 0])


def hinge_parts(sweep_from, sweep_to):
    """Fixed knuckles (left one with an arc slot covering the lug's travel) and moving knuckle."""
    slot = Manifold()
    step = 1 if sweep_to >= sweep_from else -1
    for d in range(int(sweep_from), int(sweep_to) + step, step):
        slot = slot + cylx(LUG_R + CLR, -9.3, -7.0, 0, 0).translate([0, -LUG_AT, 0]).rotate([d, 0, 0])
    fixed = cylx(R_KN, -14.0, -7.5) + cylx(R_KN, 6.8 + CLR, 14.0) + cylx(6.5, 14.0, 19.0)
    moving = cylx(R_KN, -7.5 + CLR, 6.8) - cylx(2.6, -7.5, 0.0) + lug(0)
    # Cut from EVERYTHING fixed (the left knuckle is fused to the base/arm, so the lug slot
    # and cable bore must go through that material too - found by the first sim run).
    relief_for_moving = cylx(R_RELIEF, -7.5, 6.8 + CLR) + slot + cylx(2.6, -14.0, -7.5)
    relief_for_fixed = cylx(R_RELIEF, -16.0, -7.5 + CLR) + cylx(R_RELIEF, 6.8, 20.0)  # cut from moving parts
    return fixed, moving, relief_for_moving, relief_for_fixed


# ---------- A: Flip-Lid Stack ----------
def build_a():
    # Axis raised from y=19 to y=23 so the Ø16 knuckles clear the USB-C plug (top at y=13.7)
    # that leaves through the back wall right under the hinge - found by the first sim run.
    AY, AZ = 23.0, -23.0
    lo, hi = 0, 75                                  # lid opening, degrees
    # A's lid opens by rotating -a about X (see the 3D page), so the lug travels 0 .. -75.
    hf, hm, rel_m, rel_f = hinge_parts(0, -hi)
    tr = lambda m: m.translate([0, AY, AZ])
    base = box(-15, 15, 0, 15.5, -23, 23) - box(-12.3, 12.3, 2, 16, -20.3, 20.3) \
        + box(-12.4, 12.4, 11.6, 15.5, -20.3, -4.3)                       # bay cover
    atom = box(-12, 12, 2, 11.5, -4, 20)
    plug = cylz(4.5, -44, -4, 0, 9.2)                                     # USB-C plug + boot (centre y 2 + 7.2)
    fixed = ((base + tr(hf)) - tr(rel_m)) + atom + plug
    lid = box(-14.5, 14.5, 15.7, 25.7, -23, 23) + box(-14.5, 14.5, 25.7, 27.4, -23, -11)
    moving = (lid - tr(rel_f)) + tr(hm)
    angle = lambda a: -a                            # slider value -> rotation about X
    return dict(name="A Flip-Lid", fixed=fixed, moving=moving, axis=(AY, AZ), angle=angle, lo=lo, hi=hi,
                lid_com_local=(0, 21.0, 0.0), lever_desc="lid")


# ---------- G: Flat Plate ----------
def build_g():
    AY, AZ = 74.5, 38.0
    lo, hi = 0, 90                                  # tilt value; pivot rotation = 90 - tilt
    hf, hm, rel_m, rel_f = hinge_parts(0, 90)       # lug travels 0..90 as the pivot goes 0..90
    tr = lambda m: m.translate([0, AY, AZ])
    plate = box(-22, 22, 0, 90, 0, 6)
    tray = box(-15, 15, 7, 53, 6, 21.5)
    arm = box(-12, 12, 70, 79, 6, 36)
    fixed = plate + tray + ((arm + tr(hf)) - tr(rel_m))
    # Pod in the pivot frame: x mirrored (irrelevant, symmetric), y 1..12.7, z 4..50.
    pod = box(-14.5, 14.5, 1, 11, 4, 50) + box(-14.5, 14.5, 11, 12.7, 4, 16)
    moving = (pod - rel_f) + hm
    moving = moving.translate([0, AY, AZ])
    angle = lambda t: 90 - t
    return dict(name="G Flat Plate", fixed=fixed, moving=moving, axis=(AY, AZ), angle=angle, lo=lo, hi=hi,
                lid_com_local=None, lever_desc="pod")


def sweep(d, extra=6):
    AY, AZ = d["axis"]
    rows = []
    for t in range(d["lo"] - extra, d["hi"] + extra + 1):
        mv = about_axis(d["moving"], d["angle"](t), AY, AZ)
        ov = vol(mv ^ d["fixed"])
        rows.append((t, round(ov, 3)))
    return rows


def min_gap(d, t):
    """Smallest distance between the moving part and any fixed part at angle t (mm)."""
    AY, AZ = d["axis"]
    mv = about_axis(d["moving"], d["angle"](t), AY, AZ)
    return round(mv.min_gap(d["fixed"], 5.0), 2)


def holding(d):
    """Tooth-lock holding torque vs load torque (N*m)."""
    g = 9.81
    pla = 1.24e-3                                    # g/mm^3
    fill = 0.55                                      # 3 walls + 20% gyroid, small parts
    m_print = vol(d["moving"]) * pla * fill          # grams (solid-volume based, cavities ignored -> high)
    m_ir = 4.6
    m = (m_print + m_ir) / 1000.0                    # kg
    lever = 0.025 if d["name"].startswith("A") else 0.027   # axis to pod centre of mass, m (worst case, horizontal)
    t_gravity = m * g * lever
    t_cable = 0.002                                  # generous: Grove cable twisted 90 deg over 15 mm
    t_load = t_gravity + t_cable
    # Knob: M8 printed thread, finger torque on a Ø13 knob.
    K = 0.3                                          # nut factor, PLA on PLA
    d_thread = 0.008
    mu = 0.3
    phi = math.radians(45)                           # tooth flank angle (90 deg included)
    r_m = 0.0061                                     # mean tooth radius (washer Ø8.6..Ø16)
    out = {"moving_mass_g": round(m * 1000, 1), "load_Nm": round(t_load, 4)}
    for label, t_knob in (("snug (0.05 N*m)", 0.05), ("finger-tight (0.15 N*m)", 0.15)):
        F = t_knob / (K * d_thread)
        t_ride = F * r_m * (math.tan(phi) + mu) / (1 - mu * math.tan(phi))
        out[label] = {"axial_N": round(F, 1), "slip_torque_Nm": round(t_ride, 3),
                      "safety_factor": round(t_ride / t_load, 0)}
    # If the knob is tight the teeth cannot lift at all: they would have to shear.
    teeth, h, pitch_mean, radial = 24, 0.8, 2 * math.pi * r_m * 1000 / 24, (16 - 8.6) / 2
    shear_area = teeth * (pitch_mean / 2) * radial   # mm^2, tooth roots
    tau = 15.0                                       # MPa, PLA across layers (conservative)
    out["tooth_shear_torque_Nm"] = round(shear_area * tau * r_m, 2)
    out["tooth_pitch_mm"] = {"inner": round(2 * math.pi * 4.3 / 24, 2), "mean": round(pitch_mean, 2),
                             "outer": round(2 * math.pi * 8 / 24, 2)}
    out["disengage"] = "tooth height 0.8 + 0.3 clearance = 1.1 mm -> M8x1.25: loosen 1 full turn"
    return out


def main():
    results = {}
    for d in (build_a(), build_g()):
        rows = sweep(d)
        inside = [ov for t, ov in rows if d["lo"] <= t <= d["hi"]]
        below = [ov for t, ov in rows if t < d["lo"] - 3]
        above = [ov for t, ov in rows if t > d["hi"] + 3]
        first_hit_lo = max((t for t, ov in rows if t < d["lo"] and ov > 0.01), default=None)
        first_hit_hi = min((t for t, ov in rows if t > d["hi"] and ov > 0.01), default=None)
        worst_inside = max(rows, key=lambda r: r[1] if d["lo"] <= r[0] <= d["hi"] else -1)
        res = {
            "range": [d["lo"], d["hi"]],
            "free_inside_range": max(inside) < 0.01,
            "max_overlap_inside_mm3": max(inside),
            "worst_angle_inside": worst_inside[0],
            "stop_low_hits_at": first_hit_lo,
            "stop_high_hits_at": first_hit_hi,
            "stops_work": bool(below) and min(below) > 0.01 and bool(above) and min(above) > 0.01,
            "sweep": rows,
            "holding": holding(d),
            "twist_deg_per_mm": round((d["hi"] - d["lo"]) / 15.0, 1),
        }
        gaps = {t: min_gap(d, t) for t in range(d["lo"], d["hi"] + 1, 15)}
        res["clearance_mm_by_angle"] = gaps
        results[d["name"]] = res
        print(f"\n== {d['name']}  range {d['lo']}..{d['hi']} deg")
        print(f"  free inside range: {res['free_inside_range']}  (max overlap {res['max_overlap_inside_mm3']} mm3 at {res['worst_angle_inside']} deg)")
        print(f"  stops: low hits at {first_hit_lo} deg, high hits at {first_hit_hi} deg -> work: {res['stops_work']}")
        print(f"  clearance by angle (mm, first touch when grown): {gaps}")
        print(f"  holding: {json.dumps(res['holding'])}")
    out = {k: {kk: vv for kk, vv in v.items()} for k, v in results.items()}
    (Path(__file__).parent / "sim_results.json").write_text(json.dumps(out, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
