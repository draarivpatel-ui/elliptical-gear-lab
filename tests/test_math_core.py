import math
import unittest

from elliptical_gear_lab.math_core import (
    TAU,
    EllipseKinematics,
    arc_length_from_eccentric_anomaly,
    arc_length_from_focal_polar,
    center_distance_sum,
    complete_elliptic_e,
    driven_angle_unwrapped,
    driver_contact_radius,
    driven_contact_radius,
    eccentric_anomaly_at_arc_length,
    ellipse_perimeter,
    equal_arc_eccentric_anomalies,
    equal_arc_focal_polar_angles,
    half_angle_scale,
    max_over_min_speed_ratio,
    ratio_extremes,
    velocity_ratio,
)


class TestExactKinematics(unittest.TestCase):
    def test_center_distance_identity_multiple_eccentricities(self):
        a = 35.0
        for e in (0.0, 0.18, 0.32, 0.55):
            with self.subTest(e=e):
                worst = 0.0
                for i in range(97):
                    theta = -1.5 * TAU + i * (3.0 * TAU / 96.0)
                    worst = max(worst, abs(center_distance_sum(theta, a, e) - 2.0 * a))
                self.assertLessEqual(worst, 2e-10)

    def test_half_angle_relation(self):
        e = 0.32
        k = half_angle_scale(e)
        for degrees in (1.0, 17.5, 43.0, 89.0, 135.0, 181.0, 269.0, 358.5):
            theta = math.radians(degrees)
            psi = driven_angle_unwrapped(theta, e)
            lhs = math.sin(0.5 * psi) / math.cos(0.5 * psi)
            rhs = k * math.sin(0.5 * theta) / math.cos(0.5 * theta)
            self.assertAlmostEqual(lhs, rhs, places=10)

    def test_half_angle_derivative_matches_velocity_ratio(self):
        e = 0.32
        h = 1e-5
        for degrees in (10.0, 45.0, 90.0, 135.0, 170.0, 190.0, 270.0, 350.0):
            theta = math.radians(degrees)
            derivative = (
                driven_angle_unwrapped(theta + h, e) - driven_angle_unwrapped(theta - h, e)
            ) / (2.0 * h)
            self.assertAlmostEqual(derivative, velocity_ratio(theta, e), delta=2e-7)

    def test_velocity_ratio_extremes_and_swing(self):
        e = 0.32
        lo, hi = ratio_extremes(e)
        self.assertAlmostEqual(velocity_ratio(0.0, e), hi, places=14)
        self.assertAlmostEqual(velocity_ratio(math.pi, e), lo, places=14)
        self.assertAlmostEqual(hi / lo, max_over_min_speed_ratio(e), places=14)
        self.assertAlmostEqual(max_over_min_speed_ratio(e), ((1 + e) / (1 - e)) ** 2, places=14)


    def test_contact_arc_lengths_roll_without_slipping(self):
        ellipse = EllipseKinematics(35.0, 0.32)
        half_perimeter = ellipse.perimeter / 2.0
        for degrees in (0.0, 1.0, 17.0, 74.0, 90.0, 179.0, 180.0, 181.0, 270.0, 359.0):
            theta = math.radians(degrees)
            psi = driven_angle_unwrapped(theta, 0.32)
            driver_beta = (-theta) % TAU
            driven_beta = (math.pi + psi) % TAU
            contact_sum = (ellipse.arc_length(driver_beta) + ellipse.arc_length(driven_beta)) % ellipse.perimeter
            wrapped_error = abs(contact_sum - half_perimeter)
            wrapped_error = min(wrapped_error, ellipse.perimeter - wrapped_error)
            self.assertLessEqual(wrapped_error, 2e-5)

    def test_odd_tooth_count_gives_half_pitch_contact_phase(self):
        count = 25
        ellipse = EllipseKinematics(35.0, 0.32)
        pitch = ellipse.perimeter / count
        theta = math.radians(74.0)
        psi = driven_angle_unwrapped(theta, 0.32)
        driver_phase = ellipse.arc_length((-theta) % TAU) / pitch
        driven_phase = ellipse.arc_length((math.pi + psi) % TAU) / pitch
        phase_sum = (driver_phase + driven_phase) % 1.0
        self.assertAlmostEqual(phase_sum, 0.5, delta=2e-6)

    def test_speed_ratio_equals_pitch_radius_ratio(self):
        a = 35.0
        e = 0.32
        for degrees in range(0, 360, 17):
            theta = math.radians(degrees)
            r1 = driver_contact_radius(theta, a, e)
            r2 = driven_contact_radius(theta, a, e)
            self.assertAlmostEqual(velocity_ratio(theta, e), r1 / r2, places=12)


class TestEllipticArcLength(unittest.TestCase):
    def test_complete_elliptic_integral_reference_values(self):
        self.assertAlmostEqual(complete_elliptic_e(0.0), math.pi / 2, places=13)
        self.assertAlmostEqual(complete_elliptic_e(0.5), 1.4674622093394272, places=12)

    def test_perimeter_uses_complete_integral(self):
        a = 35.0
        e = 0.32
        self.assertAlmostEqual(ellipse_perimeter(a, e), 4 * a * complete_elliptic_e(e), places=12)

    def test_equal_arc_tooth_spacing_by_independent_integration(self):
        a = 35.0
        e = 0.32
        count = 25
        perimeter = ellipse_perimeter(a, e)
        pitch = perimeter / count
        anomalies = equal_arc_eccentric_anomalies(count, a, e)
        self.assertEqual(len(anomalies), count)
        for i in range(count):
            s0 = arc_length_from_eccentric_anomaly(anomalies[i], a, e)
            if i + 1 < count:
                s1 = arc_length_from_eccentric_anomaly(anomalies[i + 1], a, e)
            else:
                s1 = perimeter
            self.assertAlmostEqual(s1 - s0, pitch, delta=2e-11)

    def test_fast_arc_table_matches_direct_integration(self):
        ellipse = EllipseKinematics(35.0, 0.32)
        worst = 0.0
        for i in range(73):
            beta = TAU * i / 73
            worst = max(worst, abs(ellipse.arc_length(beta) - arc_length_from_focal_polar(beta, 35.0, 0.32)))
        self.assertLessEqual(worst, 2e-6)

    def test_equal_arc_focal_angles_land_on_tooth_phase(self):
        a = 35.0
        e = 0.32
        count = 25
        pitch = ellipse_perimeter(a, e) / count
        ellipse = EllipseKinematics(a, e)
        for beta in equal_arc_focal_polar_angles(count, a, e):
            phase = ellipse.arc_length(beta) / pitch
            distance_to_integer = abs(phase - round(phase))
            self.assertLessEqual(distance_to_integer * pitch, 2e-5)

    def test_arc_inversion_endpoints(self):
        a = 35.0
        e = 0.32
        perimeter = ellipse_perimeter(a, e)
        self.assertAlmostEqual(eccentric_anomaly_at_arc_length(0.0, a, e), 0.0, places=14)
        # One full perimeter wraps to the same eccentric anomaly.
        self.assertAlmostEqual(eccentric_anomaly_at_arc_length(perimeter, a, e), 0.0, places=14)


if __name__ == "__main__":
    unittest.main()
