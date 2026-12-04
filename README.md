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
- `cad/strandbeest_tabletop_stand.stl` - printable horizontal tabletop display stand with counterbored fixed pivot bores and a recessed stride datum.
- `cad/strandbeest_links_print_plate.stl` - printable flat plate containing the ten binary bars b through k.
- `cad/strandbeest_crank_wheel.stl` - printable crank wheel embodying the exact O-Z offset m.
- `cad/strandbeest_snap_pins_print_plate.stl` - printable slotted snap-pivot pins, each sized for one joint, and tier-spacing collars.
- `cad/strandbeest_z_tier_assembly_preview.stl` - inspection-only z-tier assembly preview; do not print as one piece.
- `cad/dimensions.json` - dimensions, closure bounds, collision audit, gait metrics, STL metrics, layouts, and print settings.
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

The suite regenerates the artifacts in a scratch folder and compares them with the checked-in files, so running it never rewrites the repository. Two optional smoke tests open the studio in a headless Chrome and are skipped when Chrome is not installed.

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
- an in-browser collision sweep of the bars, crank wheel, stand, pins, flanges and spacers over 360 crank poses;
- deterministic 30 second judge demo covering exactly two crank revolutions;
- demo cancel and replay controls;
- color-coded six-tier collision-avoidance stack;
- true-millimetre SVG template export generated locally.

Every audit value shown in the studio is computed in the browser session that displays it. The two headline values, the closure residual and the collision count, come from a 360-pose sweep that uses the same conservative model as the Python generator and reproduces its counts.

The horizontal velocity is **measured, not idealized**. Over the central half of the stance arc, after trimming reversal endpoints, the coefficient of variation is about 7.49%. This is approximate constancy suitable for explaining the design; it is not claimed to be mathematically constant.

## Deterministic gait and closure metrics

The independent test suite verifies exactly 360 one-degree crank poses. Current deterministic values are:

| metric | value |
| --- | ---: |
| maximum individual link-length residual | below 1e-12 mm (enforced bound) |
| maximum 4-bar/triad vector-loop closure residual | below 1e-12 mm (enforced bound) |
| collision violations | 0 / 19,800 body-pair samples and 0 / 160,920 stand and fastener checks |
| foot vertical lift | 22.4572 mm |
| total horizontal foot span | 67.9084 mm |
| flat-stride stance fraction | 61.5833% |
| stance crank angle | 221.7 degrees |
| stance horizontal travel | 67.7894 mm |
| central-stance mean dx/dtheta | 22.5632 mm/rad |
| central-stance speed coefficient of variation | 7.49% |
| central-stance maximum speed deviation | 16.93% |

A closure residual is a sum of floating-point rounding errors. While this revision was prepared the largest link residual measured about 3e-14 mm, but that figure changes between Python versions and operating systems even though every pose solves the same way. The generator therefore enforces and publishes the 1e-12 mm bound instead of a measured maximum, and `dimensions.json` rounds its other floats to 12 significant digits so the file is identical whichever Python build produces it.

The stance arc is the longest contiguous arc in the lowest 15 percent of vertical foot range. Velocity statistics use the central half of that arc. Endpoint reversal regions are not hidden; the browser chart shows the full stance velocity curve and marks the central measurement band.

## Collision-clearance architecture

The crank wheel and ten binary bars occupy six z tiers:

| tier | rigid bodies | z bottom |
| ---: | --- | ---: |
| 0 | m crank wheel, O-Z | 6.4 mm |
| 1 | d, Y-V | 9.2 mm |
| 2 | b, f, i | 12.0 mm |
| 3 | c, e, h | 14.8 mm |
| 4 | g, j | 17.6 mm |
| 5 | k, Z-W | 20.4 mm |

Bars share a tier only where the sweep shows that their paths never come within the required clearance; the closest same-tier pair, f and i, keeps 1.65 mm. Two placements are dictated by the pins. Bars j and k both sweep straight across the crank axle, so the crank axle pin ends in a snap crest 0.67 mm above the crank wheel and tier 1 holds bar d alone. Bar k also sweeps across the fixed pivot Y, so it sits in tier 5, clear of that pin and of its crest.

Key clearances:

- link thickness: 2.40 mm;
- z-tier pitch: 2.80 mm;
- adjacent-tier air gap: 0.40 mm;
- base-to-lowest-moving-body air gap: 2.4 mm above the stand, which leaves room for the crank pin's flange underneath the crank wheel;
- required minimum FDM clearance: 0.30 mm;
- snap-pin nominal diameter: 5.00 mm;
- ideal pivot bore diameter: 5.64 mm;
- radial running clearance: 0.32 mm;
- bore polygons: 64 sides with inscribed-polygon compensation so bore flats are tangent to the ideal circle;
- minimum conservative moving-envelope margin inside the stand edge: 7.032 mm.

The collision sweep is deliberately conservative. Binary bars are treated as solid 5.8 mm radius capsules and the crank as an even larger capsule bounded by its 22.5 mm outer radius, ignoring material removed by bores. Bodies that overlap horizontally must be separated vertically by at least 0.40 mm. The same sweep models every fastener. Each joint's pin is swept as its flange, shaft and snap crest in both of its seating positions at once, and every spacer collar is swept as a 4.05 mm radius ring. A flange, shaft, crest or collar collides with a bar when their z ranges overlap and the joint lies within the part's radius of the bar's outline. The two fixed pins are checked against the stand as well: their flanges must stay inside the counterbores and above the table plane, and their shafts must keep the 0.32 mm bore clearance. A pin inside the bore of a bar it joins is an intentional fit and is not counted as a collision.

A separate envelope audit uses the exact crank disk footprint and endpoint-expanded bar capsules; the swept assembly remains inside the 150 x 160 mm stand with edge margins of at least 7.032 mm.

## Pins, spacers and the stand

Each pin is a single printed part with a flange, a plain shaft and four slotted snap fingers. It is inserted from below with its flange last and ends at its snap crest, so nothing rises above the crest to strike a bar in the next tier. Each pin is sized for the stack it retains: with the flange seated, the snap ramp starts at the top face of the stack and the whole crest stays exposed. A pin that is not held by its flange can drop 0.53 mm before its ramp bears on the top face, and it still retains there, with 0.13 mm of crest showing.

The slots between the fingers are 30 degrees wide, which is 0.47 mm at the relief bore and wider than a 0.4 mm nozzle. The fingers are 60 degrees wide.

The stand is 4.0 mm thick. Each fixed pivot bore opens into a 9.2 mm diameter, 2.4 mm deep counterbore in the bottom face. The fixed pin flanges seat inside these recesses and stay at least 0.66 mm above the table plane, so the stand rests on its own bottom face and never wobbles on a pin flange.

The joint stacks are:

| joint | order from the flange upward | pin length | spacers |
| --- | --- | ---: | --- |
| O, fixed | counterbore, collar, crank wheel | 8.27 mm | one 2.40 mm collar |
| Y, fixed | counterbore, collar, d, b, c | 16.67 mm | one 5.20 mm collar, two 0.40 mm shims |
| Z | flange under the crank wheel, crank wheel, collar, j, k | 18.27 mm | one 8.80 mm collar, one 0.40 mm shim |
| X | flange, b, e, j | 9.87 mm | two 0.40 mm shims |
| V | flange, d, f, e | 9.87 mm | two 0.40 mm shims |
| U | flange, f, h, g | 9.87 mm | two 0.40 mm shims |
| W | flange, i, c, g, k | 12.67 mm | three 0.40 mm shims |
| T | flange, i, h | 7.07 mm | one 0.40 mm shim |

The assembly needs thirteen 0.40 mm shims and one collar each of 2.40 mm, 5.20 mm and 8.80 mm. The pin plate carries those parts plus spares.

## Generated STL metrics

The deterministic generator currently reports:

| STL | triangles | bytes | signed volume | XY span |
| --- | ---: | ---: | ---: | --- |
| `strandbeest_crank_wheel.stl` | 900 | 45,084 | 3,694.295 mm^3 | 45.00 x 45.00 mm |
| `strandbeest_links_print_plate.stl` | 7,800 | 390,084 | 14,678.662 mm^3 | 157.50 x 75.60 mm |
| `strandbeest_snap_pins_print_plate.stl` | 31,616 | 1,580,884 | 3,468.942 mm^3 | 140.40 x 42.25 mm |
| `strandbeest_tabletop_stand.stl` | 1,220 | 61,084 | 95,346.808 mm^3 | 150.00 x 160.00 mm |
| `strandbeest_z_tier_assembly_preview.stl` | 9,920 | 496,084 | 113,719.765 mm^3 | 150.00 x 160.00 mm |

Every file is a binary STL with positive signed volume, finite vertices, paired oriented manifold edges, correctly oriented stored normals, a lowest point at z = 0, and an XY span below the 180 x 180 mm bed budget. The tests re-parse the binary files rather than trusting generator metadata.

The assembly preview is watertight because each body is a watertight shell separated in z, but it is not a print plate. Print the flat stand, link plate, crank wheel, and pin plate instead.

## OpenSCAD reference

OpenSCAD is optional. The checked-in binary STLs are generated by the Python script, not by OpenSCAD. To inspect or render the parametric reference with a locally installed OpenSCAD binary, choose a part selector such as:

```sh
openscad -D 'part="assembly"' -o cad/reference_assembly.stl cad/strandbeest_reference.scad
```

Valid selectors are `assembly`, `stand`, `links`, `crank`, and `pins`. The reference file uses no external libraries. It mirrors the Python tiers, counterbores and pin profile, but it has not been compiled in this revision because OpenSCAD was not available; treat the Python generator as authoritative.

## Printing notes, without physical claims

Suggested starting point only:

- PETG for flexing snap pins; PLA is a reasonable starting point for rigid bars, crank wheel, and stand.
- 0.2 mm layer height and 0.4 mm nozzle.
- 4 perimeters and 40 percent infill.
- no modeled supports in the documented orientations.
- stand flat with its counterbores on the print bed; links and crank wheel flat; pins and spacer collars upright on their flanges.

These are CAD-derived recommendations, not results from a physical print. If you choose to print the kit, first print one pin, one spacer, and one sacrificial link; measure your printer's actual hole shrinkage and flexure behavior before committing to the full set. The 0.40 mm tier shims are thin by design and may need careful slow printing. These parts are educational demonstrators, not load-rated machine components.

## Assembly outline

The exact spacer counts are recorded in `dimensions.json`. In overview:

1. Turn the stand over and push the fixed O and Y pins up from below, flange last, until each flange seats in its counterbore and its snap crest shows above the stand.
2. Slide the 2.40 mm collar over the O pin and place the crank wheel in tier 0.
3. At Y, add the 5.20 mm collar, then bars d, b and c in tiers 1, 2 and 3 with a 0.40 mm shim between each pair.
4. At the crank pin Z, the flange sits under the crank wheel; add the 8.80 mm collar, bar j in tier 4, a shim, and bar k in tier 5.
5. At each remaining joint, follow the joint table above. Every pin goes in from below with its flange last.
6. Confirm by hand that the crank rotates through a full turn without forcing any joint.

This is an assembly outline for the CAD design, not a report of completed physical assembly. The fit of the pins, spacers and counterbores has been checked by a numerical sweep only.

## Offline and privacy posture

- zero CDN scripts, fonts, images, analytics, or beacons;
- no `package.json`, `node_modules`, `requirements.txt`, or runtime package dependency chain;
- no external resource requests by the studio;
- SVG export is generated locally in the browser;
- no fabricated photographs or physical print claims;
- no personal names, email addresses, hardcoded local paths, or account identifiers in the project text;
- nothing in this repository submits contest material.

## License

MIT License. See `LICENSE`, which also carries the ISC notice for the adapted ear-cutting triangulator used by the generator.
