# Housing A, version 3: print and assembly guide

ATOM Lite + Unit IR, IR lid on a tooth-lock hinge, USB-C out the front, Grove cable hidden. All parts are PLA, printed on a Bambu Lab A1 (0.4 mm nozzle).

## What changed since your first print

| Problem on the first print | Version 3 |
|---|---|
| The USB-C plug didn't fit the round hole, so the front had to be cut. | A **rectangular 13 × 9 mm opening**, sized for a rectangular plug moulding of about 12 × 7.5 mm. |
| The Grove plug had to be forced or cut through the hinge. | **Hinge Ø21 with a Ø13 hollow centre.** Inside the lid there's an open-top **chamber** where the plug tilts up and lifts out. The check uses a 10 × 10.5 × 5.5 mm plug, bigger than the photos suggest, and sweeps its whole swing. |
| The spare cable hung outside. | An 8 mm **cable tray** presses on under the base. The cable drops through a big slot in the bay floor, the spare (about 81 mm) coils in the tray, and the cable rises up the left-rear corner into the hinge. |
| Narrow side channels and strips were fiddly. | **Removed.** The tray replaces them. |

### Your ruler measurements (update 2)

| Item | Measured | Model uses |
|---|---|---|
| USB-C plug moulding | about 12 × 6.5–7 mm | 12 × 7.5 mm, so the 13 × 9 mm opening stays |
| Grove plug | about 10 mm wide | 10.5 × 5.5 × 10 mm, so the Ø13 hinge centre stays |
| Grove cable | a **flat 4-wire ribbon, about 5 mm wide** | 5.0 mm ribbon (worst case 5.4 mm) |

The earlier model treated the cable as a thin round wire. A 5 mm flat ribbon needs more room where it turns, so this update:
- widens the left-rear corner groove to 6.2 mm, and moves the cable run 1.7 mm in from the left wall
- deepens the cable tray from 7 to 8 mm, so the ribbon can stand on edge where it turns in the tray

The check now follows the ribbon flat, on edge and twisting (at most 16° per mm) the way a flat cable lies.

`housing/a_print.py` re-ran the full check twice: at nominal sizes, and as a worst case with a 5.4 mm ribbon and the ATOM and Unit IR each 0.15 mm larger. **Both runs pass every check.** The checks cover tilt and stops, the tooth lock, cable room, concealment (ray test), bends and twist, every assembly step including the plug threading, holding, the IR beam, tipping and printability.

## 1. Quick test prints first (re-use the washers, bolt and nut)

| File | What to check |
|---|---|
| `TEST_usb_opening.stl` | The USB-C plug pushes through the opening. |
| `TEST_hinge_base_part.stl` + `TEST_hinge_lid_part.stl` | The **Grove plug** goes into the open left end of the hinge, along the hollow centre, and tilts up out of the chamber in the lid. The knob still locks in 15° steps. |

If you can, also measure the Grove plug's thickness and length. Only its width was in the photos.

## 2. Print settings (Bambu Studio)

Use these for everything unless the table says otherwise:
- **Process:** 0.20 mm Standard
- **Filament:** Bambu PLA Basic or Generic PLA
- **Walls and infill:** 3 walls, 20% gyroid

Don't use Auto orient, because the STLs are already the right way up. Keep X-Y hole and contour compensation at 0 for now.

| File | Notes |
|---|---|
| `A_base.stl` | Upright. **Supports: tree(auto), build plate only.** They go under the two knuckles behind the back edge. If supports appear inside the USB-C opening, paint a blocker there. |
| `A_cable_tray.stl` | Upright (open top). No supports. |
| `A_lid.stl` | Upside down, no supports. Turn on **Thick bridges** for the floor over the IR pocket. |
| `A_left_side_cover.stl`, `A_bay_cover.stl`, `A_hood_cap.stl` | Defaults. |
| `A_tooth_washer_lid_side.stl`, `A_tooth_washer_knob_side.stl` | 0.12 mm layers, 100% infill, teeth up. They're two different parts that mesh. |
| `A_thumb_bolt.stl` | 0.12 mm layers, 100% infill, 4 walls, 3 mm brim, head down. The thread is printed, not metric. |
| `A_nut.stl` | 0.12 mm layers, 100% infill. |
| `A_ir_pins_x2.stl` | 100% infill, small brim. |

## 3. Assembly order

1. **Pins:** press the two pins into the lid floor from underneath.
2. **Nut:** push the nut into the hex pocket on the right face of the lid's hinge knuckle.
3. **ATOM:**
   - Plug the Grove cable into the ATOM.
   - Tilt the ATOM front-up about 10° and lower it in about 4 mm forward of its place.
   - Slide it back under the rear lip, then press the front down.
   - Drop the Grove cable through the slot in the bay floor, so it hangs under the base.
4. **Lid:**
   - Lower the lid onto the base about 3.5 mm to the right of its place.
   - Slide it left so its hollow pin goes into the left knuckle.
5. **Lock:**
   - Fit the lid-side washer (teeth outward) and the knob-side washer (teeth inward) on their pegs.
   - Screw the thumb bolt in from the right.
   - **Set the lid to 45° and tighten.** This is the relaxed position for the cable.
6. **Thread the cable** (tray, left side cover, hood cap and Unit IR all off):
   1. Take the free end of the cable from under the base, round to the left side, and up past the left-rear corner.
   2. Push the plug **head first into the open left end of the hinge**, along the Ø13 hollow centre, until it reaches the chamber inside the lid.
   3. Tilt the plug's head up and lift it out of the top.
7. **Lay the cable:**
   - Lay it **flat** into the left-rear corner groove (flat side against the side cover), then into the knuckle. In the tray it's fine for the ribbon to stand on edge at the turns.
   - Press the **left side cover** in flush.
   - Coil the spare cable loosely under the base and press the **cable tray** on. Its lip has a gap on the left where the cable runs.
8. **Unit IR:**
   1. Plug the cable into the Unit IR.
   2. Press the Unit IR onto its pins, laying the cable forward under the hood.
   3. Press the **hood cap** into its recess.
9. **Bay cover:** press it into the bay.
10. **USB-C:** push the plug through the front opening into the ATOM.

## 4. Using it

Loosen the knob about one turn, tilt the lid (0–75°, 15° clicks), then tighten. The lid rests on the base at 0°, and ridges on the outer knuckles stop it at about 79°. Point the hinge side toward the fan, and turn the whole box to aim left or right.

## 5. Limits

- The cable and USB sizes now come from your ruler photos. The Grove plug's thickness and length are still estimates.
- Press fits (tray, side cover, hood cap, pins, bay cover) are checked for fit, not grip. If the tray is loose, tell me and I'll add snap bumps.
- The threading check moves a rigid plug. A real cable also has to bend behind the plug, which is why the chamber is open at the top and the bore is Ø13.
