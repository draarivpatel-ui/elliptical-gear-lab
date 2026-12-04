"""Exact focal-pivot elliptical-gear kinematics and arc-length utilities.

The module is deliberately dependency-free.  Angles are in radians and lengths in
millimetres.  The output shaft turns opposite the input shaft in a physical external
mesh; functions named ``velocity_ratio`` return the positive magnitude traditionally
quoted for this gear pair, while ``signed_output_ratio`` exposes the physical sign.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

TAU = 2.0 * math.pi


def validate_eccentricity(eccentricity: float) -> float:
    e = float(eccentricity)
    if not math.isfinite(e) or e < 0.0 or e >= 1.0:
        raise ValueError("eccentricity must be finite and satisfy 0 <= e < 1")
    return e


def validate_semi_major(semi_major: float) -> float:
    a = float(semi_major)
    if not math.isfinite(a) or a <= 0.0:
        raise ValueError("semi-major axis must be positive and finite")
    return a


def focal_polar_radius(angle: float, semi_major: float, eccentricity: float) -> float:
    """Radius of the pitch ellipse from its focal pivot.

    The unrotated ellipse has its long-radius vertex in the +x direction, so
    r(0) = a(1+e) and r(pi) = a(1-e).
    """

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    return a * (1.0 - e * e) / (1.0 - e * math.cos(angle))


def half_angle_scale(eccentricity: float) -> float:
    """Scale k in tan(phi/2) = k tan(theta/2)."""

    e = validate_eccentricity(eccentricity)
    return (1.0 + e) / (1.0 - e)


def driven_angle_unwrapped(input_angle: float, eccentricity: float) -> float:
    """Positive-magnitude output angle psi for input angle theta.

    The exact half-angle relation is tan(psi/2) = ((1+e)/(1-e)) tan(theta/2).
    This implementation preserves cumulative revolutions instead of wrapping at
    pi, which is essential for animation, phase calculations, and audits.
    """

    e = validate_eccentricity(eccentricity)
    theta = float(input_angle)
    if not math.isfinite(theta):
        raise ValueError("input angle must be finite")
    k = half_angle_scale(e)
    turns = math.floor(theta / TAU)
    rem = theta - turns * TAU
    # For rem in [0, 2*pi), sin(rem/2) is non-negative and this atan2 branch
    # sweeps continuously from 0 through 2*pi.
    base = 2.0 * math.atan2(k * math.sin(0.5 * rem), math.cos(0.5 * rem))
    return base + turns * TAU


def signed_output_angle(input_angle: float, eccentricity: float) -> float:
    """Physical output rotation angle; external gears counter-rotate."""

    return -driven_angle_unwrapped(input_angle, eccentricity)


def velocity_ratio(input_angle: float, eccentricity: float) -> float:
    """Positive magnitude omega2/omega1 for the confocal elliptical pair."""

    e = validate_eccentricity(eccentricity)
    theta = float(input_angle)
    numerator = 1.0 - e * e
    denominator = 1.0 + e * e - 2.0 * e * math.cos(theta)
    return numerator / denominator


def signed_output_ratio(input_angle: float, eccentricity: float) -> float:
    """Signed omega2/omega1 for CCW-positive input rotation."""

    return -velocity_ratio(input_angle, eccentricity)


def torque_ratio(input_angle: float, eccentricity: float) -> float:
    """Ideal lossless torque magnification T2/T1, the inverse speed ratio."""

    return 1.0 / velocity_ratio(input_angle, eccentricity)


def ratio_extremes(eccentricity: float) -> tuple[float, float]:
    """Return (minimum, maximum) positive speed ratio over one revolution."""

    e = validate_eccentricity(eccentricity)
    lo = (1.0 - e) / (1.0 + e)
    hi = (1.0 + e) / (1.0 - e)
    return lo, hi


def max_over_min_speed_ratio(eccentricity: float) -> float:
    """The exact ratio swing ((1+e)/(1-e))^2."""

    e = validate_eccentricity(eccentricity)
    return ((1.0 + e) / (1.0 - e)) ** 2


def driver_contact_radius(input_angle: float, semi_major: float, eccentricity: float) -> float:
    """Driver pitch radius toward the mate at input angle theta."""

    return focal_polar_radius(input_angle, semi_major, eccentricity)


def driven_contact_radius(input_angle: float, semi_major: float, eccentricity: float) -> float:
    """Driven pitch radius toward the driver at input angle theta."""

    psi = driven_angle_unwrapped(input_angle, eccentricity)
    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    # The driven member is the same ellipse, but the facing ray is the reversed
    # major-axis direction.  Its magnitude rotation psi therefore uses a sign
    # reversal in the denominator.
    return a * (1.0 - e * e) / (1.0 + e * math.cos(psi))


def center_distance_sum(input_angle: float, semi_major: float, eccentricity: float) -> float:
    """Instantaneous r1(theta) + r2(psi), ideally exactly 2a."""

    return driver_contact_radius(input_angle, semi_major, eccentricity) + driven_contact_radius(
        input_angle, semi_major, eccentricity
    )


def _simpson_integral(func, lo: float, hi: float, panels: int) -> float:
    if panels % 2:
        raise ValueError("Simpson integration requires an even panel count")
    h = (hi - lo) / panels
    total = func(lo) + func(hi)
    odd = 0.0
    even = 0.0
    for i in range(1, panels):
        value = func(lo + i * h)
        if i % 2:
            odd += value
        else:
            even += value
    return (h / 3.0) * (total + 4.0 * odd + 2.0 * even)


@lru_cache(maxsize=64)
def complete_elliptic_e(eccentricity: float) -> float:
    """Complete elliptic integral of the second kind E(e), modulus convention.

    E(e) = integral_0^(pi/2) sqrt(1 - e^2 sin^2 t) dt.
    A fixed high-order deterministic Simpson grid is used; for the smooth integrand
    its error is far below the tolerances used by the tests.
    """

    e = validate_eccentricity(eccentricity)
    e2 = e * e
    return _simpson_integral(
        lambda t: math.sqrt(1.0 - e2 * math.sin(t) * math.sin(t)), 0.0, 0.5 * math.pi, 4096
    )


def incomplete_cos_elliptic_integral(u: float, eccentricity: float) -> float:
    """Dimensionless integral int_0^u sqrt(1-e^2 cos^2 v) dv.

    This is the natural arc-length integrand when the ellipse is parameterized by
    eccentric anomaly measured from its +x vertex.  Periodic reduction keeps the
    function accurate for multi-revolution input.
    """

    e = validate_eccentricity(eccentricity)
    u = float(u)
    if not math.isfinite(u):
        raise ValueError("eccentric anomaly must be finite")
    if u == 0.0:
        return 0.0
    if u < 0.0:
        return -incomplete_cos_elliptic_integral(-u, e)

    # cos^2 has period pi.  The integral over one pi period is 2E(e).
    period_integral = 2.0 * complete_elliptic_e(e)
    periods = math.floor(u / math.pi)
    rem = u - periods * math.pi
    e2 = e * e

    # Simpson with a fixed even panel count scaled to the integration interval.
    # 512 panels is deliberately conservative and deterministic.
    panels = 512
    partial = _simpson_integral(lambda v: math.sqrt(1.0 - e2 * math.cos(v) * math.cos(v)), 0.0, rem, panels)
    return periods * period_integral + partial


def ellipse_perimeter(semi_major: float, eccentricity: float) -> float:
    """Exact pitch-ellipse perimeter 4aE(e)."""

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    return 4.0 * a * complete_elliptic_e(e)


def arc_length_from_eccentric_anomaly(u: float, semi_major: float, eccentricity: float) -> float:
    """Arc length along the pitch ellipse from eccentric anomaly 0 to u."""

    return validate_semi_major(semi_major) * incomplete_cos_elliptic_integral(u, eccentricity)


def eccentric_anomaly_at_arc_length(
    arc_length: float, semi_major: float, eccentricity: float, iterations: int = 80
) -> float:
    """Invert elliptical arc length by deterministic bisection.

    The returned eccentric anomaly is in [0, 2pi).  The input arc length is
    interpreted modulo the full perimeter.
    """

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    perimeter = ellipse_perimeter(a, e)
    target = float(arc_length) % perimeter
    if target == 0.0:
        return 0.0
    lo = 0.0
    hi = TAU
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        if arc_length_from_eccentric_anomaly(mid, a, e) < target:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def focal_polar_from_eccentric_anomaly(u: float, semi_major: float, eccentricity: float) -> float:
    """Polar angle about the focal pivot for eccentric anomaly u."""

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    b = a * math.sqrt(1.0 - e * e)
    x = a * e + a * math.cos(u)
    y = b * math.sin(u)
    return math.atan2(y, x)


def eccentric_anomaly_from_focal_polar(beta: float, semi_major: float, eccentricity: float) -> float:
    """Eccentric anomaly in [0, 2pi) corresponding to focal polar angle beta."""

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    r = focal_polar_radius(beta, a, e)
    x = r * math.cos(beta)
    y = r * math.sin(beta)
    b = a * math.sqrt(1.0 - e * e)
    u = math.atan2(y / b, (x - a * e) / a)
    if u < 0.0:
        u += TAU
    return u


def arc_length_from_focal_polar(beta: float, semi_major: float, eccentricity: float) -> float:
    """CCW pitch-curve arc coordinate at focal polar angle beta."""

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    u = eccentric_anomaly_from_focal_polar(beta, a, e)
    return arc_length_from_eccentric_anomaly(u, a, e)


def equal_arc_eccentric_anomalies(count: int, semi_major: float, eccentricity: float) -> list[float]:
    """Eccentric anomalies of count equally arc-spaced tooth centres."""

    if count <= 0:
        raise ValueError("tooth count must be positive")
    perimeter = ellipse_perimeter(semi_major, eccentricity)
    pitch = perimeter / count
    return [eccentric_anomaly_at_arc_length(i * pitch, semi_major, eccentricity) for i in range(count)]


def equal_arc_focal_polar_angles(count: int, semi_major: float, eccentricity: float) -> list[float]:
    """Focal polar angles of count equally arc-spaced tooth centres."""

    a = validate_semi_major(semi_major)
    e = validate_eccentricity(eccentricity)
    return [focal_polar_from_eccentric_anomaly(u, a, e) for u in equal_arc_eccentric_anomalies(count, a, e)]


@dataclass(frozen=True)
class EllipseKinematics:
    """Convenience cache for one pitch ellipse.

    A fixed periodic trapezoid table makes the many arc-length evaluations needed
    by CAD generation fast.  The table is normalized to the independently computed
    exact perimeter 4aE(e); interpolation error is orders of magnitude below FDM
    dimensional tolerances.
    """

    semi_major: float
    eccentricity: float

    def __post_init__(self) -> None:
        a = validate_semi_major(self.semi_major)
        e = validate_eccentricity(self.eccentricity)
        perimeter = ellipse_perimeter(a, e)
        object.__setattr__(self, "perimeter", perimeter)

        nodes = 16384
        step = TAU / nodes
        e2 = e * e
        cumulative = [0.0]
        previous = math.sqrt(1.0 - e2)  # cos(0)^2
        for i in range(1, nodes + 1):
            u = i * step
            current = math.sqrt(1.0 - e2 * math.cos(u) * math.cos(u))
            cumulative.append(cumulative[-1] + 0.5 * (previous + current) * step)
            previous = current
        raw_total = cumulative[-1]
        scale = (perimeter / a) / raw_total
        object.__setattr__(self, "_arc_step", step)
        object.__setattr__(self, "_arc_nodes", nodes)
        object.__setattr__(self, "_arc_cumulative", tuple(value * scale for value in cumulative))

    def radius(self, beta: float) -> float:
        return focal_polar_radius(beta, self.semi_major, self.eccentricity)

    def arc_length_from_u(self, u: float) -> float:
        """Fast arc length from eccentric anomaly, accurate to interpolation error."""

        a = self.semi_major
        turns = math.floor(u / TAU)
        rem = u - turns * TAU
        nodes = self._arc_nodes
        position = rem / self._arc_step
        index = int(math.floor(position))
        if index >= nodes:
            index = nodes - 1
            fraction = 1.0
        else:
            fraction = position - index
        table = self._arc_cumulative
        partial = table[index] * (1.0 - fraction) + table[index + 1] * fraction
        return a * (turns * (self.perimeter / a) + partial)

    def arc_length(self, beta: float) -> float:
        u = self.eccentric_anomaly(beta)
        return self.arc_length_from_u(u)

    def eccentric_anomaly(self, beta: float) -> float:
        return eccentric_anomaly_from_focal_polar(beta, self.semi_major, self.eccentricity)

    def eccentric_anomaly_at_arc_length_fast(self, arc_length: float) -> float:
        target = float(arc_length) % self.perimeter
        lo = 0.0
        hi = TAU
        for _ in range(64):
            mid = 0.5 * (lo + hi)
            if self.arc_length_from_u(mid) < target:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    def polar_at_arc_length(self, arc_length: float) -> float:
        return focal_polar_from_eccentric_anomaly(
            self.eccentric_anomaly_at_arc_length_fast(arc_length),
            self.semi_major,
            self.eccentricity,
        )
