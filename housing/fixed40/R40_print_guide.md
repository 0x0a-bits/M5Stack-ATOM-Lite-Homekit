# Ridge, fixed 40°: print and assembly guide (version 3)

ATOM Lite + Unit IR case, design A "Ridge". The Unit IR is fixed at 40° toward the fan, with no hinge. The whole 200 mm flat Grove ribbon is folded away inside. There are 3 PLA parts, printed on a Bambu Lab A1. The case is 57 × 60 mm and 26 mm tall.

## What changed after the first print

| Problem | Version 2 |
|---|---|
| The base plate's pegs snapped off when closing it. | **No pegs.** The plate has two low side rails, 5 mm tall, running its full length, each with a 45° hook along the inside. They slide into a groove round the bottom of the body, from the back. A flat spring tab, cut into the plate itself, clicks it home. Nothing stands up on its own to break off. |
| v2: a base-plate rail split off along its base. | **v3: looser, thicker rails.** The fit now has 0.35 mm of clearance (v2 had 0.15 mm, which is a press fit on an FDM print, made worse by the body's slightly flared first layers). Each rail is 1.45 mm thick at its base instead of 1.0 mm, and a little lower. They slide without bending, and the 45° hooks still overlap 0.45 mm, so the plate can't drop out. |
| The bezel's legs were fragile. | **No legs.** A closed rim runs round the underside and drops into a groove, held by 4 small crush ribs. |
| The bezel opening was too big. | **Solid cover with two round holes**, one over each of the Unit IR's round parts (LED and receiver), 10 mm apart. Each is 6 mm, widening outward at 45° so the beam isn't clipped. (v2 had one hole, which landed over the wrong part.) |

`housing/fixed40/a40_print.py` checks everything twice:
- **Run 1:** nominal sizes.
- **Run 2:** worst case, with a 5.4 × 1.4 mm ribbon and the ATOM and Unit IR 0.15 mm bigger.

Both runs pass every check:
- **Fit and ribbon:** device fit; the whole 188 mm ribbon with 1.5 mm clearance; flat-only bends; the ribbon hidden.
- **Case:** a clear IR beam; walls of at least 1.5 mm.
- **Assembly:** every step, including the plate sliding on, the tab clicking and holding, and the plate not dropping out.
- **Holding:** both devices held.
- **Printing:** **all three parts print without supports**.

## Room for the ribbon

| Where | Space |
|---|---|
| All along its path | 1.5 mm all round, even for a 5.4 × 1.4 mm ribbon |
| Zig-zag pocket for the spare | 9.5 mm wide × 31 mm long × 15 mm tall |
| Under the USB plug, where a 45° fold doubles the ribbon | 4.7 mm (1.2 mm recess in the plate) |
| Channel from the plug bay to the pocket | 9 mm deep × 6 mm tall |

## Files

| File | On the bed | Settings |
|---|---|---|
| `R40_body.stl` | Flat bottom down, as exported | 0.20 mm Standard, Bambu PLA Basic, 3 walls, 15% gyroid. **No supports.** The ceilings inside are flat bridges (widest 24.6 mm), or slope at 40° under the IR's plug. Turn on *Thick bridges*. |
| `R40_base_plate.stl` | Flat, rails up | 0.20 mm Standard, **5 walls** (so the rails print solid), 30% infill. **No supports.** |
| `R40_bezel.stl` | Face down, rim up | 0.12 mm Fine, 100% infill, 4 walls. **No supports**, no brim. |

Leave Auto-orient off, and keep X-Y hole compensation at 0.

## Assembly

1. **Plug the ribbon into the Unit IR.**
2. **Drop the Unit IR into its pocket from the top.** Face up, with the LED and receiver at the left end and the plug at the right. The plug goes down into its own slot, and the ribbon trails down into the body.
3. **Press the bezel in.** Its rim drops into the groove round the IR, with the two holes over the IR's two round parts and the longer end over the plug. Add a dot of glue if you never want it off.
4. **Turn the body over and lay the ribbon.**
   - From the IR, the ribbon comes down the right-hand side.
   - Fold the spare into a loose zig-zag of five layers, about 23 mm each, in the pocket on the right.
   - Make a flat 45° fold along the floor behind the ATOM's place.
   - Make a second 45° fold so the end points at the ATOM's plug socket.
5. **Plug the ribbon into the ATOM and put the ATOM in from below.** Ports go toward the back. Push it in until it rests against the two small stops.
6. **Slide the base plate on from the back.** Its rails hook into the groove along both sides. Push it forward until it stops and the spring tab clicks.
   - To remove it: at the plate's back edge, on the left when the IR faces you, pull the tab's free end down slightly with a fingernail, then slide the plate back.
7. **Plug the USB-C cable in through the back.** It's the only cable outside the case.

## Limits

- The rails have 0.35 mm clearance, so the plate should slide easily and may rattle a little until the tab clicks. Don't force it: if it binds, look for a stray string or blob in the groove. If it's too loose for you, tell me and I'll tighten it.
- The bezel's ribs and the spring tab are sized for an A1 printing true to size.
