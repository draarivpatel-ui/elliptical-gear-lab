# EllipticalGearLab

**Confocal Non-Circular Gear-Pair CAD & Variable-Ratio Kit** — a zero-dependency, local-only entry drafted for the Instructables **Made with Math** contest (deadline: January 25, 2027).

EllipticalGearLab generates a printable demonstration pair of identical elliptical gears pivoted at focal points. The pair has exact fixed centre distance `C = 2a`, an analytically varying speed ratio, equal-arc-length tooth spacing based on the complete elliptic integral `E(e)`, a dual-axle tabletop base plate, and an offline browser studio for judges.

> **Honesty status:** this repository is a CAD/mathematics deliverable. It does **not** claim that the author printed, assembled, photographed, or physically tested a prototype. See `INSTRUCTABLES_WORKSHEET.md` for the contest-draft disclosure.

## What is included

```text
cad/generate_elliptical_gears.py      Parametric binary-STL generator (stdlib only)
cad/elliptical_gears_reference.scad   Parametric OpenSCAD reference model
elliptical_gear_lab/math_core.py      Exact kinematics and elliptic-integral utilities
elliptical_gear_lab/geometry.py       Tooth geometry, manifold meshes, collision audit
elliptical_gear_lab/stl.py            Binary STL writer/validator
index.html                            Offline HTML5/Canvas studio, demo, and SVG export
tests/                                Deterministic unittest suite
build/                                Generated STL artifacts and machine-readable manifest
INSTRUCTABLES_WORKSHEET.md            Honest draft content plan for the contest entry
```

Generated STL artifacts:

- `build/elliptical_gear_A.stl`
- `build/elliptical_gear_B.stl`
- `build/dual_axle_base_plate.stl`
- `build/generation_manifest.json`

## Quick start

Requires only Python 3 (standard library) and a modern browser. No packages need to be installed.

```sh
python3 cad/generate_elliptical_gears.py
python3 -m unittest
```

Open `index.html` directly in a browser for the offline studio. The studio animates the meshing pair, plots speed and ideal torque ratio, provides a 30-second judge demo with cancel/replay controls, and exports the current frame as SVG locally.

## Default geometry

| Parameter | Default |
|---|---:|
| semi-major axis `a` | 35.0 mm |
| eccentricity `e` | 0.32 |
| exact centre distance `C = 2a` | 70.0 mm |
| tooth count | 25 (odd) |
| pitch perimeter `4aE(e)` | 214.168772750 mm |
| equal-arc circular pitch | 8.566750910 mm |
| gear thickness | 8.0 mm |
| axle-post radius | 5.0 mm |
| gear-bore radius | 5.35 mm |
| radial axle clearance | 0.35 mm |
| plate size | 136 × 82 × 5 mm |
| post height above plate | 11.0 mm |

Every generated XY footprint is smaller than a 180 × 180 mm bed. The minimum bore-to-root ligament in the default gear is about 17.3 mm, far above the 2.4 mm structural minimum. The plate thickness is 5 mm and axle footprints retain much more than 2.4 mm of edge material.

## Exact kinematics

Let `p = a(1-e^2)`. With the input angle `θ` measured at the driver focal pivot, the radius toward the mesh is

```text
r1(θ) = p / (1 - e cos θ)
```

The positive-magnitude output angle `ψ` satisfies the exact half-angle relation

```text
tan(ψ/2) = ((1+e)/(1-e)) tan(θ/2)
```

so

```text
r2(ψ) = p / (1 + e cos ψ)
r1(θ) + r2(ψ) = 2a
```

The positive speed-ratio magnitude is

```text
ω2/ω1 = (1-e^2) / (1+e^2 - 2e cos θ)
```

The physical external gears counter-rotate; the signed output ratio is the negative of this magnitude when both shafts use the same positive-angle convention. At `θ = 0` and `θ = π`:

```text
max(ω2/ω1) = (1+e)/(1-e)
min(ω2/ω1) = (1-e)/(1+e)
max/min swing = ((1+e)/(1-e))^2
```

For `e = 0.32`, the ratio ranges from 0.5151515 to 1.9411765, a swing of 3.7681661.

Ideal lossless torque magnification is the reciprocal of speed ratio. Real printed torque capacity is unknown and is not claimed.

## Equal-arc tooth spacing

The ellipse perimeter is

```text
P = 4aE(e)
E(e) = integral from 0 to π/2 of sqrt(1-e^2 sin^2 t) dt
```

The default 25 tooth centres are spaced by `P/25` along the pitch ellipse, not by uniform polar angle. This is important because uniform angles would crowd teeth unevenly around a focal pivot. The odd tooth count creates the half-pitch phase reversal needed for a tooth centre on one member to align with a space centre on the mating member through the symmetric focal meshing cycle.

## Tooth-form scope and limitation

The generated teeth are a **low-clearance scalloped demonstration form**: narrow positive crests and broader, deeper roots, phased by equal arc length. They make the meshing phase and variable ratio easy to see and are audited for positive-area rigid-body overlap. They are **not** represented as production conjugate power-transmission teeth, and no torque, wear, efficiency, or printed-life rating is claimed.

Nominal radial tip-to-root clearance is `dedendum - addendum = 0.50 mm` for the default pair. The deterministic polygon-edge audit found zero collisions in 360 one-degree input poses and approximately 0.471 mm minimum edge separation for the default 1200-segment STL outlines. Tangential ideal pitch-curve contact is a kinematic construction, not a rigid-body overlap.

## Collision audit

For each of 360 input poses, the audit:

1. rotates the driver by `θ`;
2. rotates the driven member by the physically signed angle `-ψ(θ)`;
3. places the axle centres exactly `2a` apart;
4. scans the generated 1200-segment outlines used to write the STL meshes for transverse boundary crossings or containment;
5. records tangential contact separately rather than mislabelling it overlap.

The machine-readable result is stored in `build/generation_manifest.json`.

## STL meshing notes

The Python writer emits strict binary STL files. Gear bodies are annular prisms triangulated directly between their star-shaped outer boundary and focal bore. The base is not a collection of overlapping plate/post shells: its top surface is triangulated as a rectangle minus two post footprints, then connected to integral post walls and caps. The validator checks byte count, positive signed volume, degenerate triangles, and exact pairwise edge closure.

The 64-sided axle posts are dimensioned by their vertex radius. Because the nearly circular bore has radius `post radius + 0.35 mm`, the nominal radial clearance is at least 0.35 mm at the post vertices and slightly larger along the flats.

## Print-oriented guidance (untested, not a claim)

If a reader chooses to fabricate the design, a conservative starting point would be PLA or PETG, 0.2 mm layers, three or more perimeters, and enough top/bottom layers for a solid 8 mm gear face. Print the gears flat and the base plate flat. The axle fit may depend on printer calibration, elephant-foot compensation, material, and orientation; measure and ream or regenerate with larger clearance if needed. These are general fabrication considerations, not results from a completed prototype.

## Tests

Run:

```sh
python3 -m unittest
```

The suite verifies:

- the constant-centre-distance identity across angles and eccentricities;
- endpoint and max/min velocity ratios;
- agreement between the analytical derivative and the half-angle kinematics;
- complete elliptic integral reference values;
- equal-arc tooth spacing;
- zero rigid-body collisions in 360 poses;
- exact binary STL lengths, positive volumes, watertight edge closure, and bed fit;
- generator CLI operation;
- documentation honesty constraints and offline-only HTML dependencies.

## Contest and sharing boundary

This project is local-only. Nothing in this repository registers, submits, deploys, publishes, or pushes the entry anywhere. The included worksheet is a draft aid, not a submission receipt.
