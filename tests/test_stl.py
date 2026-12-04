import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from elliptical_gear_lab.geometry import (
    GearSpec,
    base_plate_triangles,
    gear_triangles,
    polygon_signed_area,
    triangulate_plate_top_with_post_footprints,
)
from elliptical_gear_lab.stl import read_binary_stl, validate_binary_stl, write_binary_stl

REPO_ROOT = Path(__file__).resolve().parents[1]


def _orient2(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _clip_ccw_triangle(subject, clip):
    """Sutherland-Hodgman intersection of two convex CCW triangles."""

    def intersect_line_boundary(p, q, a, b):
        # Parametric intersection of segment p->q with the infinite line a->b.
        num = _orient2(a, b, p)
        den = _orient2(a, b, p) - _orient2(a, b, q)
        if abs(den) < 1e-18:
            return q
        t = num / den
        return (p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]))

    output = list(subject)
    for edge_index in range(3):
        a = clip[edge_index]
        b = clip[(edge_index + 1) % 3]
        if not output:
            return []
        incoming = output
        output = []
        previous = incoming[-1]
        previous_inside = _orient2(a, b, previous) >= -1e-11
        for current in incoming:
            current_inside = _orient2(a, b, current) >= -1e-11
            if current_inside:
                if not previous_inside:
                    output.append(intersect_line_boundary(previous, current, a, b))
                output.append(current)
            elif previous_inside:
                output.append(intersect_line_boundary(previous, current, a, b))
            previous = current
            previous_inside = current_inside
    return output


class TestBinarySTLValidity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.spec = GearSpec()
        cls.tempdir = tempfile.TemporaryDirectory()
        cls.out = Path(cls.tempdir.name)
        cls.gear_path = cls.out / "gear_test.stl"
        cls.base_path = cls.out / "base_test.stl"
        write_binary_stl(str(cls.gear_path), gear_triangles(cls.spec), "gear_test")
        write_binary_stl(str(cls.base_path), base_plate_triangles(cls.spec), "base_test")
        cls.gear_metrics = validate_binary_stl(str(cls.gear_path))
        cls.base_metrics = validate_binary_stl(str(cls.base_path))

    @classmethod
    def tearDownClass(cls):
        cls.tempdir.cleanup()

    def test_binary_stl_exact_length_and_parse(self):
        for path in (self.gear_path, self.base_path):
            with self.subTest(path=path.name):
                triangles = read_binary_stl(str(path))
                self.assertEqual(os.path.getsize(path), 84 + 50 * len(triangles))

    def test_gear_watertight_positive_volume(self):
        metric = self.gear_metrics
        self.assertTrue(metric["binary_length_exact"])
        self.assertTrue(metric["watertight_edge_closed"])
        self.assertEqual(metric["nonmanifold_or_boundary_edges"], 0)
        self.assertTrue(metric["positive_volume"])
        self.assertEqual(metric["degenerate_triangles"], 0)
        self.assertEqual(metric["triangle_count"], 9600)

    def test_base_watertight_positive_volume(self):
        metric = self.base_metrics
        self.assertTrue(metric["binary_length_exact"])
        self.assertTrue(metric["watertight_edge_closed"])
        self.assertEqual(metric["nonmanifold_or_boundary_edges"], 0)
        self.assertTrue(metric["positive_volume"])
        self.assertEqual(metric["degenerate_triangles"], 0)
        self.assertEqual(metric["triangle_count"], 536)

    def test_bed_fit_180_mm(self):
        for metric in (self.gear_metrics, self.base_metrics):
            size = metric["bbox_size_mm"]
            with self.subTest(size=size):
                self.assertLessEqual(size[0], 180.0)
                self.assertLessEqual(size[1], 180.0)

    def test_structural_dimensions(self):
        spec = self.spec
        self.assertGreaterEqual(spec.gear_thickness, 2.4)
        self.assertGreaterEqual(spec.plate_thickness, 2.4)
        self.assertGreaterEqual(spec.bore_ligament, 2.4)
        self.assertAlmostEqual(spec.center_distance, 2 * spec.semi_major, places=13)
        self.assertAlmostEqual(spec.bore_radius - spec.post_radius, spec.radial_axle_clearance, places=13)
        self.assertGreaterEqual(spec.radial_axle_clearance, 0.30)


    def test_plate_top_triangulation_area_and_nonoverlap(self):
        spec = self.spec
        triangles, _outer, holes = triangulate_plate_top_with_post_footprints(spec)
        plate_area = spec.plate_length * spec.plate_width
        hole_area = sum(abs(polygon_signed_area(hole)) for hole in holes)
        triangulated_area = sum(abs(polygon_signed_area(tri)) for tri in triangles)
        self.assertAlmostEqual(triangulated_area, plate_area - hole_area, delta=1e-7)

        # Pairwise convex clipping proves that the coplanar ear triangulation has
        # no positive-area overlaps; shared edges have zero clipped area.
        worst_overlap = 0.0
        for i in range(len(triangles)):
            for j in range(i + 1, len(triangles)):
                overlap = _clip_ccw_triangle(triangles[i], triangles[j])
                if len(overlap) >= 3:
                    worst_overlap = max(worst_overlap, abs(polygon_signed_area(overlap)))
        self.assertLessEqual(worst_overlap, 1e-8)

    def test_generated_volume_reasonableness(self):
        # These broad bounds catch orientation flips, empty meshes, and scale errors
        # without freezing irrelevant triangulation details.
        self.assertGreater(self.gear_metrics["signed_volume_mm3"], 20000.0)
        self.assertLess(self.gear_metrics["signed_volume_mm3"], 35000.0)
        self.assertGreater(self.base_metrics["signed_volume_mm3"], 50000.0)
        self.assertLess(self.base_metrics["signed_volume_mm3"], 65000.0)


class TestGeneratorCLI(unittest.TestCase):
    def test_generator_writes_files_without_network_or_dependencies(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            result = subprocess.run(
                [
                    sys.executable,
                    str(REPO_ROOT / "cad" / "generate_elliptical_gears.py"),
                    "--output",
                    str(out),
                    "--skip-audit",
                ],
                cwd=str(REPO_ROOT),
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                check=False,
            )
            self.assertEqual(result.returncode, 0, msg=result.stderr)
            for name in ("elliptical_gear_A.stl", "elliptical_gear_B.stl", "dual_axle_base_plate.stl", "generation_manifest.json"):
                self.assertTrue((out / name).is_file(), name)
            metric = validate_binary_stl(str(out / "elliptical_gear_A.stl"))
            self.assertTrue(metric["watertight_edge_closed"])
            self.assertTrue(metric["positive_volume"])


if __name__ == "__main__":
    unittest.main()
