# Design rules for Hawkridge originals (shared by the 2026-12-24 originals run)

Written by the O1 design card; later cards reuse it. This copy adds the O2 (line-maze-robot) rules at the end. Sources: `docs/sources.md` (S10, S11).
Every value lives in the slug's `cad/params.py` so a builder can change it.

## Screw clearance holes (ISO 273, S10)

| Thread | Fine (close) | Medium (normal, default) | Coarse (loose) |
|---|---|---|---|
| M2 | 2.2 | **2.4** | 2.6 |
| M2.5 | 2.7 | **2.9** | 3.1 |
| M3 | 3.2 | **3.4** | 3.6 |
| M4 | 4.3 | **4.5** | 4.8 |

Use medium for printed parts (printed holes come out slightly small). Use coarse only where several parts stack.

## Heat-set inserts (S11)

| Insert | Pilot hole | Hole depth | Min wall around the hole |
|---|---|---|---|
| M3 x 5.7 (OD about 4.4-4.6 knurl) | **4.0 mm** | insert length + 1.3 (7.0) | 1.6 mm |

The maker (CNC Kitchen) recommends 4.0 mm for its M3 inserts. Some AliExpress "M3 x 5 x 4" inserts have a 4.0 mm
knurl OD and need a smaller hole: the BOM names an insert with a 4.4-4.6 mm OD so 4.0 mm stays right.
In assembly checks the insert stand-in (OD 4.4) overlaps its pilot hole by design: that overlap is a declared
"melt-in" fit, every other overlap is an error.

## Nuts

M2 hex nut (ISO 4032: 4.0 mm across flats, 1.6 mm thick): hex pocket 4.4 mm across flats, 2.0 mm deep, opening on
the bed face so it prints without supports.

## Fits (per side)

| Fit | Clearance | Use |
|---|---|---|
| Press / melt-in | negative, declared | heat-set inserts, wheels on D-shafts (bought) |
| Sliding fit | **0.2 mm** | boards in pockets and slots, motors in cradles |
| Loose locating fit | **0.3 mm** | nut pockets, covers |
| Moving clearance | **>= 1.0 mm** | wheels and anything that turns, checked by sampling the travel |

## Printing

- Walls and floors >= 1.6 mm (4 lines of 0.4 mm). Floors carrying screws >= 2.4 mm.
- No supports where avoidable: each part has one print orientation, named in `cad/export.py`, with every overhang
  <= 45 degrees or a short bridge. Horizontal holes <= 4 mm are allowed without supports.
- Parts fit a 220 x 220 mm bed.
- Bought parts for anything precise (wheels with tyres, bearings, shafts, belts).
- Estimates (no slicer on the build host): filament = (area x 1.2 mm skin + remaining volume x 30 % infill) x
  1.24 g/cm3 for PLA; time = that volume / 8 mm3/s. Settings: 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 30 %
  infill. A real slicer will differ; the guide says so.

## Checks (originals rule 4)

`cad/checks/geometry_check.py` in each slug: STL manifold (welded vertices, every edge used by exactly two
triangles, consistent orientation) and STL bbox == CAD bbox (0.01 mm); pairwise interference of all parts with the
declared fits; screw-hole axes <= 0.05 mm on both parts; moving parts sampled over their travel. `MUTATE=...` runs
prove the check fails on a broken design.

## Added by the O2 design card (line-maze-robot)

- **One-deck layout:** when everything can hang under one plate, print that plate top-down so pedestals, towers and
  ribs grow up from the bed (no supports). Separate small parts only where a builder may want to change a height
  (sensor mount) or must reach inside (caster cap).
- **Header strips through slots:** boards with pins already soldered downwards sit on the deck with the header
  spacer in a slot 0.3 mm wider per side than the 2.54 mm spacer; a keep-out box of at least 14 mm under the slot
  stays free for Dupont plugs (checked).
- **Bought-board holes near pins:** when a mounting hole is closer than about 4 mm to a pin hole, use a U-slot open
  away from the pin instead of a closed hole with a thin wall, and keep printed parts out of a 0.9 mm ring around
  the pin (checked as a keep-out).
- **Ball casters:** bought bearing-grade steel ball, cavity 0.3 mm larger per side, roof at exactly the ball
  diameter (the ball touches the roof when the robot stands), retaining lip with 0.3 mm vertical play (checked by
  dropping the ball by the play: it must then touch the lip without overlap).
- **Stability:** centre of mass (printed parts from the filament estimate, bought parts from typical masses) at least
  10 mm inside the wheel/caster support triangle (checked).
- **Minimum ground clearance:** 2.0 mm for every part that is not a wheel or caster ball (checked).
