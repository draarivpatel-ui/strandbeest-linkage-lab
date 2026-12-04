# StrandbeestLab INSTRUCTABLES_WORKSHEET

This is an honest **planning worksheet** for a possible Instructables-style writeup. Contest labels supplied in the project brief are "Made with Math" (Jan 25) and "Art and Sculpture" (Dec 21). The Instructables contests page listed "Made with Math" as closing Jan. 25, 2027 when it was checked on 2026-12-04; no prize amount has been verified, and the "Art and Sculpture" label has not been checked against a source. This file does not verify eligibility, judging criteria, or availability; those must be checked independently before any use.

**Status: CAD-render-only.** No physical print, physical assembly, photograph, measurement, durability result, or contest result exists in this repository. Zero fabricated physical evidence is included or implied.

**Do not submit** this repository or any derivative writeup as if physical work has already occurred. A real writeup would need actual printed parts, measured fit results, original photographs or video, and a truthful account of failures and revisions.

## what is true today

- The repository contains a deterministic parametric Python generator.
- The generator emits binary STL files for a horizontal tabletop single-leg demonstrator.
- The mechanism uses the exact scaled Theo Jansen proportions at 1.0 mm per dimensionless unit.
- The independent test suite verifies link and loop closure residuals below 1e-10 mm across exactly 360 one-degree crank poses.
- The collision audit sweeps the bars, crank wheel, stand, pins, flanges, snap crests and spacer collars and reports zero collisions across 19,800 body-pair samples and 160,920 stand and fastener checks.
- The pin, flange and counterbore geometry has been checked by that numerical sweep only. No pin has been inserted into a printed part.
- The offline browser studio plots the foot locus, stance fraction, vertical lift, and horizontal velocity constancy without network access, and computes its own closure and collision audit values.
- The STLs are CAD artifacts only; they are not evidence of a completed physical object.

## what remains unclaimed

- No printed part exists as project evidence.
- No snap-pin fit has been physically measured.
- No counterbore, flange or spacer fit has been physically measured.
- No crank rotation has been physically demonstrated.
- No tabletop gait motion has been physically demonstrated.
- No surface finish, strength, dimensional accuracy, or durability is claimed.
- No photograph, video, or physical measurement is claimed.
- No contest registration, acceptance, ranking, prize, or result is claimed.

## Concept summary for a future honest article

StrandbeestLab presents Theo Jansen's walking linkage as a mathematical sculpture kit. The mathematical core is a one-degree-of-freedom chain of circle intersections. The visual centerpiece is the foot-tip locus: a long, nearly flat stride followed by a lifted return stroke. The printable desktop model makes the hidden z-tier collision problem visible by assigning the crank wheel and ten binary bars to six horizontal planes chosen so that no bar, pin or spacer can strike another.

Possible honest title:

> StrandbeestLab: Plotting the Exact Jansen Gait Locus with a Six-Tier Printable Linkage

Possible honest opening paragraph:

> This project is a CAD and browser-based mathematical study of Theo Jansen's walking linkage. The first prototype presented here is computational and printable in principle; any physical build results will be reported separately and only after printing, measuring, and photographing actual parts.

## Mathematical evidence to preserve

Keep these statements exact and do not round them into false perfection:

- Holy numbers: a 38.0, b 41.5, c 39.3, d 40.1, e 55.8, f 39.4, g 36.7, h 65.7, i 49.0, j 50.0, k 61.9, l 7.8, m 15.0.
- Uniform scale: 1.0 mm per dimensionless Jansen unit.
- Link-length and vector-loop closure residuals: below 1e-12 mm across 360 poses. This is the bound the generator enforces. Do not quote a measured maximum such as 3e-14 mm as if it were exact, because that number is floating-point rounding noise and differs between Python builds.
- Foot vertical lift: 22.4572 mm at the shipped scale.
- Flat-stride stance fraction: 61.5833% under the explicitly documented lowest-15-percent height-band definition.
- Stance horizontal travel: 67.7894 mm.
- Central-stance speed coefficient of variation: 7.49%.
- Collision audit: 0 collisions across 19,800 body-pair samples and 160,920 stand and fastener checks, with pins, flanges and spacers included.

The velocity constancy claim must remain careful: the central stance speed is approximately constant, not exactly constant. Show the full velocity chart and explain that endpoint reversal regions are trimmed only for the coefficient-of-variation statistic.

## CAD evidence to preserve

Use only renders or screenshots actually generated from the repository artifacts. Label them as CAD renders or screen captures. Suitable evidence checklist:

- CAD render or viewer capture of `strandbeest_z_tier_assembly_preview.stl`.
- CAD render or viewer capture of the flat link print plate.
- CAD render or viewer capture of the crank wheel.
- CAD render or viewer capture of the snap-pin and spacer plate.
- Browser screen capture of the exact foot locus.
- Browser screen capture of the velocity-constancy chart.
- Table copied from `dimensions.json` or this README with exact metric definitions.

Do not caption CAD renders as photographs. Do not crop or arrange them in a way that implies a physical prototype.

## materials checklist

If a physical build is later attempted, record actual materials honestly. Candidate starting list only:

- PETG filament for slotted snap-fit pins and spacer collars.
- PLA or PETG filament for rigid bars, crank wheel, and tabletop stand.
- 0.4 mm nozzle FDM printer capable of the stated XY footprint.
- Digital calipers for bore and pin measurement.
- Fine tweezers or needle-nose pliers for small spacer collars.
- Optional dry lubricant suitable for the chosen plastic.
- Safety glasses for snap-pin insertion and removal.

## tools and software checklist

- Python 3 for the generator and tests.
- A modern browser for the offline studio.
- A local STL viewer or CAD viewer for renders.
- A slicer for print preparation.
- Optional OpenSCAD for inspecting `strandbeest_reference.scad`; the authoritative STLs do not require it.

## Print-preparation plan, conditional and unverified

1. Print one sacrificial short bar, one snap pin, and one spacer collar first.
2. Measure the printed pin diameter and bore fit with calipers.
3. Record the measured radial clearance rather than assuming the CAD 0.32 mm clearance survives printing.
4. If the pin is too tight, scale or adjust the generator parameters deliberately and regenerate all artifacts.
5. If the pin is too loose, do not hide the issue; document it and revise.
6. Print thin tier shims slowly and verify that their actual thickness matches the intended 0.40 mm, 2.40 mm, 5.20 mm, or 8.80 mm size.
7. Only after a successful single-pin and single-link test, consider printing the complete plates.

## Assembly plan, conditional and unverified

1. Turn the tabletop stand over so its bottom face, with the two counterbores, is reachable.
2. Push the fixed O and Y pins up from below, flange last, until each flange seats in its counterbore and a snap crest shows above the stand.
3. Place the crank wheel in tier 0 on its 2.40 mm collar and confirm by hand that it can rotate without scraping the stand.
4. Assemble joint X with b, e, and j in tiers 2, 3, and 4.
5. Assemble fixed pivot Y with d, b, and c in tiers 1, 2, and 3, using the 5.20 mm base collar.
6. Assemble crank pin Z with the crank wheel, j, and k in tiers 0, 4, and 5, using the 8.80 mm collar under bar j.
7. Assemble W, V, U, and T according to the joint table in the README.
8. Rotate the crank slowly by hand through a full turn while watching for rubbing, bending, or pin migration.
9. Stop at the first sign of binding; do not force the mechanism.
10. Record actual observations, including failures, before revising the design.

## safety checklist

- Wear safety glasses when inserting or removing snap-fit pins.
- Keep fingers clear of pinch points while rotating the crank.
- Do not use the model as a load-bearing machine component.
- Keep small pins and spacer collars away from young children and pets.
- Follow printer manufacturer ventilation, temperature, and electrical-safety guidance.
- Do not leave a printing job unattended if your printer or workspace setup is not appropriate for unattended operation.
- Dispose of failed prints and sharp support remnants safely.

## photo and video evidence checklist

If a physical build is later completed, capture original evidence and label it accurately:

- Wide photograph of the complete tabletop demonstrator.
- Close photograph of the fixed O and Y pivots.
- Close photograph of at least one moving multi-tier joint.
- Video of one continuous hand-turned crank revolution.
- Video or time-lapse of the foot tip following the recessed stance datum region.
- Photograph of calipers measuring one bore and one pin.
- Photograph of any failure, crack, warp, or collision encountered during the build.
- Side-by-side comparison of the measured trajectory with the browser-computed trajectory, if measured.

No stock photographs, borrowed build photographs, or CAD renders mislabeled as physical photographs are acceptable.

## Draft article outline

1. Introduction: why Jansen's mechanism is both sculpture and mathematics.
2. The holy numbers and the meaning of uniform scaling.
3. Circle-intersection construction with branch diagrams.
4. Foot-locus measurement: lift, stance fraction, travel, and speed constancy.
5. Why a flat planar linkage cannot be physically stacked in one plane.
6. Six-tier z-offset design and the 0.40 mm air-gap budget.
7. Watertight STL generation and independent verification.
8. Conditional print-preparation notes, clearly marked as unverified unless actually performed.
9. Physical build results, only if they actually occur.
10. Limitations, failure modes, and future improvements.

## Honesty checklist before any public writeup

- Every physical claim is backed by original evidence.
- Every CAD render is labeled as a CAD render.
- Every measurement states the measuring tool and sample count.
- Every velocity statement says "approximately constant" unless a stronger statement is independently proved.
- Every contest rule and deadline is checked against current official information.
- No personal private information is included.
- No hardcoded machine-specific paths are included.
- No network-dependent assets are required for the studio.
- No generated artifact is misrepresented as handmade physical evidence.

## Do not submit checklist

Do not submit the current repository as a finished physical project. Do not imply that printing, assembly, measurement, photography, video recording, or contest acceptance has happened. The current honest state is a verified CAD and mathematics kit with a local interactive studio.
