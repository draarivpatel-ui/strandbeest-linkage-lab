# StrandbeestLab

StrandbeestLab is a zero-dependency, offline-first Theo Jansen 11-bar walking-linkage studio and printable single-leg desktop CAD kit. It is designed as a local educational entry artifact for Instructables-style math and sculpture contests; this repository does not register, submit, deploy, or transmit an entry.

The project is **CAD-render-only**. No physical print, photograph, measurement, contest result, or durability result is claimed. There are zero fabricated physical-build claims in this documentation.

The demonstrator is a **horizontal tabletop** planar linkage model. The flat display stand and z-tiered print geometry are explicitly designed for that horizontal motion plane; this is **not a vertical wall-frame** model and is not represented as a full walking machine.

## Exact Theo Jansen proportions

The generator uses the published dimensionless Jansen proportions, often called the holy numbers, at a uniform scale of exactly **1.0 mm per Jansen unit**. Because the scale is uniform, every proportion is preserved exactly.

| letter | scaled mm | meaning |
| --- | ---: | --- |
| a | 38.0 | fixed X offset of pivot Y relative to crank axle O |
| b | 41.5 | Y-X bar |
| c | 39.3 | Y-W bar |
| d | 40.1 | Y-V bar |
| e | 55.8 | X-V bar |
| f | 39.4 | V-U bar |
| g | 36.7 | W-U bar |
| h | 65.7 | U-T foot bar |
| i | 49.0 | W-T bar |
| j | 50.0 | Z-X bar |
| k | 61.9 | Z-W bar |
| l | 7.8 | fixed Y offset of pivot Y relative to crank axle O |
| m | 15.0 | O-Z crank-wheel offset |

O is the crank axle at `(0, 0)`, Y is the fixed pivot at `(-a, -l)`, Z is the crank pin, and T is the foot tip. The fixed pivot spacing is:

```text
OY = sqrt(a^2 + l^2) = 38.79220785078677 mm
```

The deterministic circle-intersection branches are:

```text
X = upper intersection of circles Z(j), Y(b)
W = lower intersection of circles Z(k), Y(c)
V = left intersection of circles Y(d), X(e)
U = left intersection of circles V(f), W(g)
T = lower intersection of circles U(h), W(i)
```

## Files

- `index.html` - self-contained offline HTML5/Canvas gait-locus studio; no external scripts, fonts, images, stylesheets, or network calls.
- `cad/generate_strandbeest.py` - pure Python standard-library parametric binary-STL generator.
- `cad/strandbeest_reference.scad` - dependency-free OpenSCAD reference model using the same proportions and z tiers.
- `cad/strandbeest_tabletop_stand.stl` - printable horizontal tabletop display stand with fixed pivot bores and a recessed stride datum.
- `cad/strandbeest_links_print_plate.stl` - printable flat plate containing the ten binary bars b through k.
- `cad/strandbeest_crank_wheel.stl` - printable crank wheel embodying the exact O-Z offset m.
- `cad/strandbeest_snap_pins_print_plate.stl` - printable slotted snap-pivot pins and tier-spacing collars.
- `cad/strandbeest_z_tier_assembly_preview.stl` - inspection-only z-tier assembly preview; do not print as one piece.
- `cad/dimensions.json` - deterministic dimensions, closure audits, collision audit, gait metrics, STL metrics, layouts, and print settings.
- `tests/test_suite.py` - pure Python unittest verification suite.
- `INSTRUCTABLES_WORKSHEET.md` - honest contest-planning worksheet with no fabricated physical-build claims.

## Run locally

No package installation is required. Python 3 and a modern browser are enough.

Generate all binary STL artifacts and `dimensions.json`:

```sh
python3 cad/generate_strandbeest.py
```

Run the complete deterministic verification suite:

```sh
python3 -m unittest
```

For verbose output:

```sh
python3 -m unittest -v
```

Open the offline studio directly:

```sh
open index.html
```

Or serve the directory locally without installing anything:

```sh
python3 -m http.server 8000
```

The studio also works when opened as a local file. It contains a restrictive Content Security Policy, computes all geometry locally, and exports SVG locally in the browser.

## Browser studio features

- exact circle-intersection linkage pose at every crank angle;
- exact dense foot trajectory sampled at 3,600 positions;
- flat-stride stance fraction using the explicit lowest-15-percent height-band definition;
- vertical lift height and stance horizontal travel;
- horizontal velocity chart with central-stance constancy statistics;
- live closure-residual readout;
- deterministic 30 second judge demo covering exactly two crank revolutions;
- demo cancel and replay controls;
- color-coded eleven-tier collision-avoidance stack;
- true-millimetre SVG template export generated locally.

The horizontal velocity is **measured, not idealized**. Over the central half of the stance arc, after trimming reversal endpoints, the coefficient of variation is about 7.49%. This is approximate constancy suitable for explaining the design; it is not claimed to be mathematically constant.

## Deterministic gait and closure metrics

The independent test suite verifies exactly 360 one-degree crank poses. Current deterministic values are:

| metric | value |
| --- | ---: |
| maximum individual link-length residual | 3.552713678800501e-14 mm |
| maximum 4-bar/triad vector-loop closure residual | 9.769962616701378e-15 mm |
| collision violations | 0 / 19,800 pair-samples |
| foot vertical lift | 22.4572 mm |
| total horizontal foot span | 67.9084 mm |
| flat-stride stance fraction | 61.5833% |
| stance crank angle | 221.7 degrees |
| stance horizontal travel | 67.7894 mm |
| central-stance mean dx/dtheta | 22.5632 mm/rad |
| central-stance speed coefficient of variation | 7.49% |
| central-stance maximum speed deviation | 16.93% |

The stance arc is the longest contiguous arc in the lowest 15 percent of vertical foot range. Velocity statistics use the central half of that arc. Endpoint reversal regions are not hidden; the browser chart shows the full stance velocity curve and marks the central measurement band.

## Collision-clearance architecture

The crank wheel and ten binary bars occupy eleven unique z tiers:

| tier | rigid body | z bottom |
| ---: | --- | ---: |
| 0 | m crank wheel, O-Z | 4.6 mm |
| 1 | j, Z-X | 7.4 mm |
| 2 | b, Y-X | 10.2 mm |
| 3 | e, X-V | 13.0 mm |
| 4 | d, Y-V | 15.8 mm |
| 5 | k, Z-W | 18.6 mm |
| 6 | c, Y-W | 21.4 mm |
| 7 | f, V-U | 24.2 mm |
| 8 | g, W-U | 27.0 mm |
| 9 | i, W-T | 29.8 mm |
| 10 | h, U-T | 32.6 mm |

Key clearances:

- link thickness: 2.40 mm;
- z-tier pitch: 2.80 mm;
- adjacent-tier air gap: 0.40 mm;
- base-to-lowest-moving-body air gap: 0.60 mm;
- required minimum FDM clearance: 0.30 mm;
- snap-pin nominal diameter: 5.00 mm;
- ideal pivot bore diameter: 5.64 mm;
- radial running clearance: 0.32 mm;
- bore polygons: 64 sides with inscribed-polygon compensation so bore flats are tangent to the ideal circle;
- minimum conservative moving-envelope margin inside the stand edge: 7.032 mm.

The collision sweep is deliberately conservative: binary bars are treated as solid 5.8 mm radius capsules and the crank as an even larger capsule bounded by its 22.5 mm outer radius, ignoring material removed by bores. Even with that over-counting, all horizontal overlaps are separated vertically by at least the 0.40 mm tier gap. A separate envelope audit uses the exact crank disk footprint and endpoint-expanded bar capsules; the swept assembly remains inside the 150 x 160 mm stand with edge margins of at least 7.032 mm. Snap pins and spacer collars are intentional coaxial fasteners and are not counted as unintended collisions.

## Generated STL metrics

The deterministic generator currently reports:

| STL | triangles | bytes | signed volume | XY span |
| --- | ---: | ---: | ---: | --- |
| `strandbeest_crank_wheel.stl` | 900 | 45,084 | 3,694.295 mm^3 | 45.00 x 45.00 mm |
| `strandbeest_links_print_plate.stl` | 7,800 | 390,084 | 14,678.662 mm^3 | 157.50 x 75.60 mm |
| `strandbeest_snap_pins_print_plate.stl` | 34,816 | 1,740,884 | 4,689.696 mm^3 | 140.25 x 42.25 mm |
| `strandbeest_tabletop_stand.stl` | 708 | 35,484 | 95,545.365 mm^3 | 150.00 x 160.00 mm |
| `strandbeest_z_tier_assembly_preview.stl` | 9,408 | 470,484 | 113,918.322 mm^3 | 150.00 x 160.00 mm |

Every file is a binary STL with positive signed volume, finite vertices, paired oriented manifold edges, correctly oriented stored normals, and an XY span below the 180 x 180 mm bed budget. The tests re-parse the binary files rather than trusting generator metadata.

The assembly preview is watertight because each body is a watertight shell separated in z, but it is not a print plate. Print the flat stand, link plate, crank wheel, and pin plate instead.

## OpenSCAD reference

OpenSCAD is optional. The checked-in binary STLs are generated by the Python script, not by OpenSCAD. To inspect or render the parametric reference with a locally installed OpenSCAD binary, choose a part selector such as:

```sh
openscad -D 'part="assembly"' -o cad/reference_assembly.stl cad/strandbeest_reference.scad
```

Valid selectors are `assembly`, `stand`, `links`, `crank`, and `pins`. The reference file uses no external libraries.

## Printing notes, without physical claims

Suggested starting point only:

- PETG for flexing snap pins; PLA is a reasonable starting point for rigid bars, crank wheel, and stand.
- 0.2 mm layer height and 0.4 mm nozzle.
- 4 perimeters and 40 percent infill.
- no modeled supports in the documented orientations.
- stand, links, and crank wheel flat; pins and spacer collars upright.

These are CAD-derived recommendations, not results from a physical print. If you choose to print the kit, first print one pin, one spacer, and one sacrificial link; measure your printer's actual hole shrinkage and flexure behavior before committing to the full set. The 0.40 mm tier shims are thin by design and may need careful slow printing. These parts are educational demonstrators, not load-rated machine components.

## Assembly outline

The exact spacer counts are recorded in `dimensions.json`. In overview:

1. Insert the fixed O axle pin and its 0.60 mm base shim; place the crank wheel in tier 0.
2. Insert the fixed Y frame pin, using the 6.20 mm base spacer before the tier-2 b bar.
3. At each moving joint, follow the tier table rather than squeezing links into one plane.
4. Use the 0.40 mm, 3.20 mm, 6.00 mm, and 8.80 mm spacer collars to fill empty tier gaps.
5. Confirm by hand that the crank rotates through a full turn without forcing any joint.

This is an assembly outline for the CAD design, not a report of completed physical assembly.

## Offline and privacy posture

- zero CDN scripts, fonts, images, analytics, or beacons;
- no `package.json`, `node_modules`, `requirements.txt`, or runtime package dependency chain;
- no external resource requests by the studio;
- SVG export is generated locally in the browser;
- no fabricated photographs or physical print claims;
- no personal names, email addresses, hardcoded local paths, or account identifiers in the project text;
- nothing in this repository submits contest material.

## License

MIT License. See `LICENSE`.
