import unittest

from elliptical_gear_lab.geometry import GearSpec, collision_audit


class TestCollisionAudit360(unittest.TestCase):
    """Full-resolution deterministic audit; intentionally not a reduced smoke test."""

    @classmethod
    def setUpClass(cls):
        cls.spec = GearSpec()
        cls.audit = collision_audit(cls.spec, pose_count=360)

    def test_exactly_360_poses(self):
        self.assertEqual(self.audit["pose_count"], 360)
        self.assertEqual(len(self.audit["poses"]), 360)
        self.assertEqual([p["pose_degrees"] for p in self.audit["poses"]], list(range(360)))

    def test_zero_positive_area_rigid_body_collisions(self):
        self.assertEqual(self.audit["collision_count"], 0)
        self.assertEqual(self.audit["colliding_poses_degrees"], [])
        self.assertTrue(all(not p["collision"] for p in self.audit["poses"]))
        self.assertTrue(all(p["proper_crossings"] == 0 for p in self.audit["poses"]))

    def test_no_boundary_touches_in_default_clearance_design(self):
        self.assertEqual(self.audit["touching_pose_count"], 0)

    def test_minimum_edge_clearance_meets_fdm_target(self):
        self.assertGreaterEqual(self.audit["minimum_edge_distance_mm"], 0.30)

    def test_center_distance_identity_during_audit(self):
        self.assertLessEqual(self.audit["maximum_center_distance_error_mm"], 2e-11)

    def test_ratio_extremes_during_audit(self):
        self.assertAlmostEqual(self.audit["velocity_ratio_min"], (1 - 0.32) / (1 + 0.32), places=12)
        self.assertAlmostEqual(self.audit["velocity_ratio_max"], (1 + 0.32) / (1 - 0.32), places=12)

    def test_odd_tooth_count_and_clearance_parameters(self):
        self.assertEqual(self.spec.tooth_count % 2, 1)
        self.assertGreaterEqual(self.spec.radial_axle_clearance, 0.30)
        self.assertGreaterEqual(self.spec.tooth_dedendum - self.spec.tooth_addendum, 0.30)


if __name__ == "__main__":
    unittest.main()
