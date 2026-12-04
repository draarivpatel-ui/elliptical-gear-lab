#!/usr/bin/env python3
"""Generate watertight binary STLs for the EllipticalGearLab kit.

Uses only the Python standard library.  The default output is the repository's
``build`` directory, but any local output directory may be supplied.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# Allow both ``python3 cad/generate_elliptical_gears.py`` and module execution.
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from elliptical_gear_lab.geometry import (  # noqa: E402
    GearSpec,
    base_plate_triangles,
    collision_audit,
    gear_triangles,
)
from elliptical_gear_lab.math_core import max_over_min_speed_ratio, ratio_extremes  # noqa: E402
from elliptical_gear_lab.stl import validate_binary_stl, write_binary_stl  # noqa: E402


def build_spec(args: argparse.Namespace) -> GearSpec:
    return GearSpec(
        semi_major=args.semi_major,
        eccentricity=args.eccentricity,
        tooth_count=args.teeth,
        gear_thickness=args.gear_thickness,
        outline_samples=args.samples,
        tooth_addendum=args.tooth_addendum,
        tooth_dedendum=args.tooth_dedendum,
        post_radius=args.post_radius,
        radial_axle_clearance=args.radial_axle_clearance,
        plate_length=args.plate_length,
        plate_width=args.plate_width,
        plate_thickness=args.plate_thickness,
        post_height=args.post_height,
    )


def generate_kit(output_dir: Path, spec: GearSpec, pose_count: int = 360, run_audit: bool = True) -> dict:
    output_dir.mkdir(parents=True, exist_ok=True)

    gear_mesh = gear_triangles(spec)
    base_mesh = base_plate_triangles(spec)

    files = {
        "gear_a": output_dir / "elliptical_gear_A.stl",
        "gear_b": output_dir / "elliptical_gear_B.stl",
        "base": output_dir / "dual_axle_base_plate.stl",
    }
    write_binary_stl(str(files["gear_a"]), gear_mesh, "elliptical_gear_A")
    write_binary_stl(str(files["gear_b"]), gear_mesh, "elliptical_gear_B")
    write_binary_stl(str(files["base"]), base_mesh, "dual_axle_base_plate")

    metrics = {}
    for name, path in files.items():
        metric = validate_binary_stl(str(path))
        # Manifests are portable artifacts: store the file name, never a machine-
        # specific absolute path.
        metric["path"] = path.name
        metrics[name] = metric
    audit = collision_audit(spec, pose_count=pose_count) if run_audit else None

    ratio_min, ratio_max = ratio_extremes(spec.eccentricity)
    manifest = {
        "kit": "EllipticalGearLab - Confocal Non-Circular Gear-Pair CAD & Variable-Ratio Kit",
        "units": "millimetres",
        "parameters": {
            "semi_major_a": spec.semi_major,
            "eccentricity_e": spec.eccentricity,
            "tooth_count": spec.tooth_count,
            "center_distance_C_equals_2a": spec.center_distance,
            "gear_thickness": spec.gear_thickness,
            "outline_samples": spec.outline_samples,
            "tooth_addendum": spec.tooth_addendum,
            "tooth_dedendum": spec.tooth_dedendum,
            "tooth_width_fraction": spec.tooth_width_fraction,
            "tooth_transition_fraction": spec.tooth_transition_fraction,
            "post_radius": spec.post_radius,
            "gear_bore_radius": spec.bore_radius,
            "radial_axle_clearance": spec.radial_axle_clearance,
            "plate_length": spec.plate_length,
            "plate_width": spec.plate_width,
            "plate_thickness": spec.plate_thickness,
            "post_height_above_plate": spec.post_height,
        },
        "derived": {
            "pitch_perimeter_4aE": spec.perimeter,
            "equal_arc_circular_pitch": spec.circular_pitch,
            "velocity_ratio_min": ratio_min,
            "velocity_ratio_max": ratio_max,
            "velocity_ratio_swing_max_over_min": max_over_min_speed_ratio(spec.eccentricity),
            "minimum_bore_ligament_mm": spec.bore_ligament,
            "nominal_tip_root_radial_clearance_mm": spec.tooth_dedendum - spec.tooth_addendum,
        },
        "files": {name: str(path.name) for name, path in files.items()},
        "stl_metrics": metrics,
        "bed_fit_limit_mm": 180.0,
        "bed_fit_pass": {
            name: max(metric["bbox_size_mm"][0], metric["bbox_size_mm"][1]) <= 180.0
            for name, metric in metrics.items()
        },
        "collision_audit_360" if pose_count == 360 else "collision_audit": audit,
    }

    manifest_path = output_dir / "generation_manifest.json"
    manifest["files"]["manifest"] = manifest_path.name
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return manifest


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=REPO_ROOT / "build", help="output directory")
    parser.add_argument("--semi-major", type=float, default=35.0, help="ellipse semi-major axis a, mm")
    parser.add_argument("--eccentricity", type=float, default=0.32, help="ellipse eccentricity e")
    parser.add_argument("--teeth", type=int, default=25, help="odd tooth count")
    parser.add_argument("--gear-thickness", type=float, default=8.0)
    parser.add_argument("--samples", type=int, default=1200, help="outline samples per gear")
    parser.add_argument("--tooth-addendum", type=float, default=0.65)
    parser.add_argument("--tooth-dedendum", type=float, default=1.15)
    parser.add_argument("--post-radius", type=float, default=5.0)
    parser.add_argument("--radial-axle-clearance", type=float, default=0.35)
    parser.add_argument("--plate-length", type=float, default=136.0)
    parser.add_argument("--plate-width", type=float, default=82.0)
    parser.add_argument("--plate-thickness", type=float, default=5.0)
    parser.add_argument("--post-height", type=float, default=11.0)
    parser.add_argument("--poses", type=int, default=360, help="collision audit input poses")
    parser.add_argument("--skip-audit", action="store_true", help="skip the expensive rigid-body audit")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    spec = build_spec(args)
    manifest = generate_kit(args.output, spec, pose_count=args.poses, run_audit=not args.skip_audit)

    print("EllipticalGearLab generation complete")
    for name, metric in manifest["stl_metrics"].items():
        size = metric["bbox_size_mm"]
        print(
            f"  {name}: {metric['triangle_count']} triangles, "
            f"volume {metric['signed_volume_mm3']:.3f} mm^3, "
            f"bbox {size[0]:.3f} x {size[1]:.3f} x {size[2]:.3f} mm, "
            f"watertight={metric['watertight_edge_closed']}"
        )
    audit = manifest.get("collision_audit_360") or manifest.get("collision_audit")
    if audit:
        print(
            f"  collision audit: {audit['collision_count']}/{audit['pose_count']} collisions, "
            f"minimum edge separation {audit['minimum_edge_distance_mm']:.6f} mm, "
            f"max centre-distance error {audit['maximum_center_distance_error_mm']:.3e} mm"
        )
    print(f"  manifest: {args.output / 'generation_manifest.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
