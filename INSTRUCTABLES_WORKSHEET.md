# Instructables Worksheet — EllipticalGearLab

**Working title:** EllipticalGearLab — Confocal Non-Circular Gear-Pair CAD & Variable-Ratio Kit
**Contest:** Made with Math
**Deadline:** January 25, 2027
**Status:** CAD-render-only draft worksheet

## Required honesty disclosure

This worksheet describes a complete CAD and mathematics package, but it does **not** claim completion of a physical print. No prototype has been printed, assembled, measured, photographed, filmed, or physically tested by the author from this repository. All current visuals are mathematical renders, screenshots, or exported CAD/SVG frames. Any future physical-build section must be updated only after real fabrication and must distinguish measurements from predictions.

No personal names, email addresses, street addresses, usernames, or local machine paths are intentionally included in this worksheet.

## One-sentence summary

EllipticalGearLab turns the ellipse's focal geometry into a printable-looking tabletop demonstrator whose two identical non-circular gears maintain exact centre distance while their output speed ratio varies smoothly through each revolution.

## Audience and learning outcome

A reader with basic algebra and trigonometry can learn:

1. why an ellipse has a constant sum of focal distances;
2. how a pair of focal-pivot ellipses can roll with fixed centres;
3. why the output speed ratio is variable rather than constant;
4. why elliptic integrals are needed for equal arc-length spacing;
5. why odd tooth counts matter in this symmetric identical-pair layout;
6. why CAD collision auditing is different from claiming physical performance.

## Bill of materials for the CAD kit

- Generated driver gear STL (`elliptical_gear_A.stl`)
- Generated identical driven gear STL (`elliptical_gear_B.stl`)
- Generated dual-axle base STL (`dual_axle_base_plate.stl`)
- Offline interactive `index.html` studio
- Parametric Python and OpenSCAD source files

## If physically fabricated later

Suggested starting materials only, not results:

- PLA or PETG filament
- 0.2 mm layer height
- three or more perimeters
- light silicone-free or PTFE-safe lubricant only if compatible with the plastic
- optional printed or metal washers to control vertical location

No fastener, bearing, or adhesive is required by the CAD concept. The axles are integral to the base plate.

## Mathematics step

Use semi-major axis `a`, eccentricity `e`, and focal radius

```text
r1(θ) = a(1-e²)/(1-e cos θ)
```

The exact output-angle magnitude `ψ` obeys

```text
tan(ψ/2) = ((1+e)/(1-e)) tan(θ/2)
```

The mating focal radius is

```text
r2(ψ) = a(1-e²)/(1+e cos ψ)
```

Substitution gives the fixed-centre identity

```text
r1(θ)+r2(ψ)=2a
```

The speed-ratio magnitude is

```text
ω2/ω1=(1-e²)/(1+e²-2e cos θ)
```

and its ratio swing is

```text
((1+e)/(1-e))²
```

The ellipse perimeter is `4aE(e)`, where `E(e)` is the complete elliptic integral of the second kind. Equal circular pitch therefore requires equal arc length, not equal polar angle.

## CAD step

The Python generator:

- uses focal-polar pitch geometry;
- applies tooth scallops phase-locked to equal arc length;
- uses an odd 25-tooth default count;
- cuts a focal bore with 0.35 mm nominal radial axle clearance;
- emits watertight binary STL files;
- places base axles exactly `2a = 70 mm` apart;
- audits 360 input poses for rigid-body overlap.

The OpenSCAD file is a readable reference implementation for readers who prefer visual parametric CAD.

## Interactive studio step

Open `index.html` locally. It provides:

- animated meshing gears;
- instantaneous speed-ratio and ideal torque-ratio plots;
- a 30-second judge demo;
- cancel and replay controls;
- SVG export of the current frame;
- no network or external library dependency.

## Current verification evidence

The deterministic local suite verifies mathematics, mesh topology, byte-level STL validity, documentation constraints, and a zero-collision 360-pose audit for the default CAD geometry. Exact current counts and artifact metrics should be copied from the final local test output rather than invented.

## Planned Instructables structure

1. **Introduction** — the ellipse focal-sum idea and a render of the pair.
2. **The math** — derive centre distance and variable speed ratio.
3. **Why tooth spacing is hard** — elliptic integrals and arc length.
4. **CAD generation** — Python workflow and OpenSCAD reference.
5. **Collision auditing** — what zero overlap does and does not prove.
6. **Offline judge studio** — interactive animation and plots.
7. **Optional fabrication notes** — clearly labelled as untested unless a real print is later completed.
8. **Limitations** — scalloped demonstration teeth, unknown torque capacity, unknown print fit.
9. **Files and license** — attach STLs/source and select a license at publication time.

## Limitations to state prominently

- The teeth are scalloped demonstration teeth, not certified conjugate production gear teeth.
- No torque rating, efficiency measurement, wear life, backlash measurement, noise measurement, or load capacity is claimed.
- Nominal CAD clearance does not guarantee fit on every printer.
- The collision audit checks rigid-body overlap of the generated polygons; it is not a finite-element, tolerance-stack, thermal, or material analysis.
- The ideal torque curve assumes lossless gearing and is a mathematical reciprocal, not a measurement.

## Image and video plan

Until a physical prototype exists, use only honestly labelled media:

- canvas screenshots labelled “interactive mathematical render”;
- SVG frame exports labelled “CAD-derived SVG”;
- STL mesh screenshots labelled “CAD render”;
- plots generated by the local studio.

Do not use staged photographs that imply a completed print.

## Publication checklist

- [ ] Re-run the generator and full unittest suite immediately before drafting the final article.
- [ ] Copy exact test counts and STL metrics from real output.
- [ ] Replace this checklist item only if true: physical prototype printed and measured.
- [ ] If fabricated, photograph actual parts and report measured rather than nominal centre distance, bore fit, backlash, and rotation behavior.
- [ ] Keep all source and generated artifacts attached or linked in the final article.
- [ ] Confirm no personal information or machine-specific paths appear in exported files or screenshots.
