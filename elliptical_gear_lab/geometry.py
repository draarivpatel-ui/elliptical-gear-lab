"""Parametric geometry and deterministic rigid-body collision audit."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

from .math_core import (
    TAU,
    EllipseKinematics,
    center_distance_sum,
    driven_angle_unwrapped,
    ellipse_perimeter,
    signed_output_angle,
    velocity_ratio,
)

COLLISION_PROXIMITY_MARGIN_MM = 1.0

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]
Triangle = tuple[Point3, Point3, Point3]


@dataclass(frozen=True)
class GearSpec:
    """Dimensions for the default printable demonstration pair (millimetres)."""

    semi_major: float = 35.0
    eccentricity: float = 0.32
    tooth_count: int = 25
    gear_thickness: float = 8.0
    outline_samples: int = 1200
    tooth_addendum: float = 0.65
    tooth_dedendum: float = 1.15
    tooth_width_fraction: float = 0.34
    tooth_transition_fraction: float = 0.10
    post_radius: float = 5.0
    radial_axle_clearance: float = 0.35
    plate_thickness: float = 5.0
    post_height: float = 11.0
    plate_length: float = 136.0
    plate_width: float = 82.0
    post_polygon_segments: int = 64

    def __post_init__(self) -> None:
        if self.semi_major <= 0.0:
            raise ValueError("semi_major must be positive")
        if not (0.0 <= self.eccentricity < 1.0):
            raise ValueError("eccentricity must satisfy 0 <= e < 1")
        if self.tooth_count < 5 or self.tooth_count % 2 == 0:
            raise ValueError("tooth_count must be an odd integer >= 5 for symmetric focal meshing")
        if self.outline_samples < 4 * self.tooth_count:
            raise ValueError("outline_samples are too coarse for the requested tooth count")
        if self.tooth_addendum <= 0.0 or self.tooth_dedendum <= 0.0:
            raise ValueError("tooth addendum and dedendum must be positive")
        if self.tooth_width_fraction + 2.0 * self.tooth_transition_fraction >= 1.0:
            raise ValueError("tooth width plus transitions must be less than one circular pitch")
        if self.radial_axle_clearance < 0.30:
            raise ValueError("FDM radial axle clearance must be at least 0.30 mm")
        if self.plate_thickness < 2.4 or self.gear_thickness < 2.4:
            raise ValueError("structural wall/thickness must be at least 2.4 mm")
        object.__setattr__(self, "_perimeter", ellipse_perimeter(self.semi_major, self.eccentricity))
        object.__setattr__(self, "_circular_pitch", self._perimeter / self.tooth_count)

    @property
    def center_distance(self) -> float:
        return 2.0 * self.semi_major

    @property
    def bore_radius(self) -> float:
        return self.post_radius + self.radial_axle_clearance

    @property
    def perimeter(self) -> float:
        return self._perimeter

    @property
    def circular_pitch(self) -> float:
        return self._circular_pitch

    @property
    def minimum_pitch_radius(self) -> float:
        return self.semi_major * (1.0 - self.eccentricity)

    @property
    def maximum_pitch_radius(self) -> float:
        return self.semi_major * (1.0 + self.eccentricity)

    @property
    def minimum_root_radius(self) -> float:
        return self.minimum_pitch_radius - self.tooth_dedendum

    @property
    def bore_ligament(self) -> float:
        return self.minimum_root_radius - self.bore_radius


def smoothstep01(value: float) -> float:
    t = min(1.0, max(0.0, value))
    return t * t * (3.0 - 2.0 * t)


def tooth_offset_at_arc_length(arc_length: float, spec: GearSpec = GearSpec()) -> float:
    """Radial tooth offset as a function of equal-arc-length pitch coordinate.

    Tooth centres are at integer multiples of circular pitch.  A narrow positive
    scallop and broad deeper root provide FDM backlash while keeping the odd-count
    half-pitch meshing symmetry visible.
    """

    pitch = spec.circular_pitch
    q = (arc_length / pitch) % 1.0
    centre_distance = min(q, 1.0 - q)
    half_width = 0.5 * spec.tooth_width_fraction
    transition = spec.tooth_transition_fraction
    if centre_distance <= half_width:
        return spec.tooth_addendum
    if centre_distance >= half_width + transition:
        return -spec.tooth_dedendum
    blend = smoothstep01((centre_distance - half_width) / transition)
    return spec.tooth_addendum + (-spec.tooth_dedendum - spec.tooth_addendum) * blend


def gear_outline_points(spec: GearSpec = GearSpec(), samples: int | None = None) -> list[Point2]:
    """Star-shaped focal-polar boundary points in counter-clockwise order."""

    n = samples or spec.outline_samples
    ellipse = EllipseKinematics(spec.semi_major, spec.eccentricity)
    points: list[Point2] = []
    for i in range(n):
        beta = TAU * i / n
        pitch_radius = ellipse.radius(beta)
        arc = ellipse.arc_length(beta)
        radius = pitch_radius + tooth_offset_at_arc_length(arc, spec)
        points.append((radius * math.cos(beta), radius * math.sin(beta)))
    return points


def rotate2(point: Point2, angle: float) -> Point2:
    c = math.cos(angle)
    s = math.sin(angle)
    return (point[0] * c - point[1] * s, point[0] * s + point[1] * c)


def transform_points(points: Sequence[Point2], angle: float, translation: Point2 = (0.0, 0.0)) -> list[Point2]:
    c = math.cos(angle)
    s = math.sin(angle)
    tx, ty = translation
    return [(x * c - y * s + tx, x * s + y * c + ty) for x, y in points]


def _orient(a: Point2, b: Point2, c: Point2) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_properly_intersect(a: Point2, b: Point2, c: Point2, d: Point2, eps: float = 1e-10) -> bool:
    """True only for transverse interior crossings, not tangential contact."""

    o1 = _orient(a, b, c)
    o2 = _orient(a, b, d)
    o3 = _orient(c, d, a)
    o4 = _orient(c, d, b)
    return (o1 * o2 < -eps) and (o3 * o4 < -eps)


def segments_intersect_including_touch(a: Point2, b: Point2, c: Point2, d: Point2, eps: float = 1e-9) -> bool:
    o1 = _orient(a, b, c)
    o2 = _orient(a, b, d)
    o3 = _orient(c, d, a)
    o4 = _orient(c, d, b)
    if (o1 * o2 < -eps) and (o3 * o4 < -eps):
        return True

    def on_segment(p: Point2, q: Point2, r: Point2) -> bool:
        return (
            min(p[0], r[0]) - eps <= q[0] <= max(p[0], r[0]) + eps
            and min(p[1], r[1]) - eps <= q[1] <= max(p[1], r[1]) + eps
        )

    if abs(o1) <= eps and on_segment(a, c, b):
        return True
    if abs(o2) <= eps and on_segment(a, d, b):
        return True
    if abs(o3) <= eps and on_segment(c, a, d):
        return True
    if abs(o4) <= eps and on_segment(c, b, d):
        return True
    return False


def point_segment_distance(point: Point2, a: Point2, b: Point2) -> float:
    px, py = point
    ax, ay = a
    bx, by = b
    dx = bx - ax
    dy = by - ay
    length2 = dx * dx + dy * dy
    if length2 == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    x = ax + t * dx
    y = ay + t * dy
    return math.hypot(px - x, py - y)


def segment_distance(a: Point2, b: Point2, c: Point2, d: Point2) -> float:
    if segments_intersect_including_touch(a, b, c, d):
        return 0.0
    return min(
        point_segment_distance(a, c, d),
        point_segment_distance(b, c, d),
        point_segment_distance(c, a, b),
        point_segment_distance(d, a, b),
    )


def point_in_polygon(point: Point2, polygon: Sequence[Point2]) -> bool:
    x, y = point
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if (yi > y) != (yj > y):
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi
            if x < x_cross:
                inside = not inside
        j = i
    return inside


def _edge_grid(poly: Sequence[Point2], cell_size: float, margin: float = 0.0) -> dict[tuple[int, int], list[int]]:
    grid: dict[tuple[int, int], list[int]] = {}
    n = len(poly)
    for i in range(n):
        a = poly[i]
        b = poly[(i + 1) % n]
        minx = int(math.floor((min(a[0], b[0]) - margin) / cell_size))
        maxx = int(math.floor((max(a[0], b[0]) + margin) / cell_size))
        miny = int(math.floor((min(a[1], b[1]) - margin) / cell_size))
        maxy = int(math.floor((max(a[1], b[1]) + margin) / cell_size))
        for ix in range(minx, maxx + 1):
            for iy in range(miny, maxy + 1):
                grid.setdefault((ix, iy), []).append(i)
    return grid


def polygon_boundary_scan(poly1: Sequence[Point2], poly2: Sequence[Point2], cell_size: float = 2.0) -> dict:
    """Broad/narrow-phase scan for proper crossings, touches, and minimum edge distance."""

    n1 = len(poly1)
    n2 = len(poly2)
    proximity_margin = COLLISION_PROXIMITY_MARGIN_MM
    grid = _edge_grid(poly1, cell_size, proximity_margin)
    proper_crossings = 0
    touch_intersections = 0
    minimum_distance = float("inf")
    candidate_tests = 0

    for j in range(n2):
        c = poly2[j]
        d = poly2[(j + 1) % n2]
        minx = int(math.floor((min(c[0], d[0]) - proximity_margin) / cell_size))
        maxx = int(math.floor((max(c[0], d[0]) + proximity_margin) / cell_size))
        miny = int(math.floor((min(c[1], d[1]) - proximity_margin) / cell_size))
        maxy = int(math.floor((max(c[1], d[1]) + proximity_margin) / cell_size))
        candidates: set[int] = set()
        for ix in range(minx, maxx + 1):
            for iy in range(miny, maxy + 1):
                candidates.update(grid.get((ix, iy), ()))
        for i in candidates:
            a = poly1[i]
            b = poly1[(i + 1) % n1]
            # Exact axis-aligned rejection: pairs outside the proximity margin in
            # either axis can neither intersect nor determine the sub-millimetre
            # minimum separation reported by the audit.
            if max(a[0], b[0]) + proximity_margin < min(c[0], d[0]):
                continue
            if min(a[0], b[0]) - proximity_margin > max(c[0], d[0]):
                continue
            if max(a[1], b[1]) + proximity_margin < min(c[1], d[1]):
                continue
            if min(a[1], b[1]) - proximity_margin > max(c[1], d[1]):
                continue
            candidate_tests += 1
            if segments_properly_intersect(a, b, c, d):
                proper_crossings += 1
            elif segments_intersect_including_touch(a, b, c, d):
                touch_intersections += 1
            dist = segment_distance(a, b, c, d)
            if dist < minimum_distance:
                minimum_distance = dist

    return {
        "proper_crossings": proper_crossings,
        "touch_intersections": touch_intersections,
        "minimum_edge_distance": minimum_distance,
        "candidate_tests": candidate_tests,
        "proximity_margin_mm": proximity_margin,
    }


def polygons_rigidly_collide(poly1: Sequence[Point2], poly2: Sequence[Point2]) -> tuple[bool, dict]:
    scan = polygon_boundary_scan(poly1, poly2)
    if scan["proper_crossings"] > 0:
        return True, scan
    # Containment cannot occur for correctly tangent external pitch ellipses, but
    # checking it makes the audit valid for arbitrary parameter experiments.
    if point_in_polygon(poly1[0], poly2) or point_in_polygon(poly2[0], poly1):
        return True, scan
    return False, scan


def collision_audit(spec: GearSpec = GearSpec(), pose_count: int = 360, samples: int | None = None) -> dict:
    """Audit input poses theta=0..359 degrees by default.

    Collision means positive-area rigid-body overlap.  Transverse boundary crossings
    or containment count as collisions; tangential touching is reported separately
    because ideal conjugate contact is not a collision.
    """

    outline = gear_outline_points(spec, samples)
    center = spec.center_distance
    results: list[dict] = []
    colliding: list[int] = []
    touching: list[int] = []
    minimum_edge_distance = float("inf")
    maximum_center_error = 0.0
    ratio_min = float("inf")
    ratio_max = 0.0
    candidate_tests = 0

    for pose in range(pose_count):
        theta = TAU * pose / pose_count
        output_rotation = signed_output_angle(theta, spec.eccentricity)
        driver = transform_points(outline, theta)
        driven = transform_points(outline, output_rotation, (center, 0.0))
        collides, scan = polygons_rigidly_collide(driver, driven)
        distance = scan["minimum_edge_distance"]
        minimum_edge_distance = min(minimum_edge_distance, distance)
        candidate_tests += scan["candidate_tests"]
        if collides:
            colliding.append(pose)
        if scan["touch_intersections"]:
            touching.append(pose)
        err = abs(center_distance_sum(theta, spec.semi_major, spec.eccentricity) - center)
        maximum_center_error = max(maximum_center_error, err)
        ratio = velocity_ratio(theta, spec.eccentricity)
        ratio_min = min(ratio_min, ratio)
        ratio_max = max(ratio_max, ratio)
        results.append(
            {
                "pose_degrees": pose,
                "input_angle_radians": theta,
                "output_angle_radians": output_rotation,
                "output_angle_magnitude_radians": driven_angle_unwrapped(theta, spec.eccentricity),
                "collision": collides,
                "proper_crossings": scan["proper_crossings"],
                "touch_intersections": scan["touch_intersections"],
                "minimum_edge_distance": distance,
                "velocity_ratio": ratio,
            }
        )

    return {
        "pose_count": pose_count,
        "collision_count": len(colliding),
        "colliding_poses_degrees": colliding,
        "touching_pose_count": len(touching),
        "touching_poses_degrees": touching,
        "minimum_edge_distance_mm": minimum_edge_distance,
        "maximum_center_distance_error_mm": maximum_center_error,
        "velocity_ratio_min": ratio_min,
        "velocity_ratio_max": ratio_max,
        "candidate_tests": candidate_tests,
        "proximity_margin_mm": COLLISION_PROXIMITY_MARGIN_MM,
        "poses": results,
    }


def polygon_signed_area(points: Sequence[Point2]) -> float:
    return 0.5 * sum(
        points[i][0] * points[(i + 1) % len(points)][1]
        - points[(i + 1) % len(points)][0] * points[i][1]
        for i in range(len(points))
    )


def _triangle_signed_area(a: Point2, b: Point2, c: Point2) -> float:
    return 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))


def _strictly_inside_ccw_triangle(point: Point2, a: Point2, b: Point2, c: Point2, eps: float = 1e-11) -> bool:
    return (
        _orient(a, b, point) > eps
        and _orient(b, c, point) > eps
        and _orient(c, a, point) > eps
    )


def triangulate_simple_polygon_ccw(points: Sequence[Point2]) -> list[tuple[Point2, Point2, Point2]]:
    """Deterministic ear-clipping triangulation of a weakly simple CCW polygon.

    The base-plate top is first converted to a weakly simple polygon by slit
    bridges.  Points lying exactly on a candidate ear boundary therefore do not
    block the ear; strictly interior points do.  Zero-area ears are never emitted.
    """

    if len(points) < 3:
        raise ValueError("polygon requires at least three vertices")
    if polygon_signed_area(points) <= 0.0:
        raise ValueError("polygon must be counter-clockwise")
    indices = list(range(len(points)))
    triangles: list[tuple[Point2, Point2, Point2]] = []
    guard = 0
    while len(indices) > 3:
        guard += 1
        if guard > 20 * len(points) * len(points):
            raise RuntimeError("ear clipping did not converge")
        count = len(indices)
        clipped = False
        for position in range(count):
            prev_index = indices[(position - 1) % count]
            current_index = indices[position]
            next_index = indices[(position + 1) % count]
            a = points[prev_index]
            b = points[current_index]
            c = points[next_index]
            if _triangle_signed_area(a, b, c) <= 1e-11:
                continue
            blocked = False
            for other_index in indices:
                if other_index in (prev_index, current_index, next_index):
                    continue
                if _strictly_inside_ccw_triangle(points[other_index], a, b, c):
                    blocked = True
                    break
            if blocked:
                continue
            triangles.append((a, b, c))
            del indices[position]
            clipped = True
            break
        if not clipped:
            raise RuntimeError("no valid ear found; check hole bridges and polygon simplicity")
    final = tuple(points[i] for i in indices)
    if _triangle_signed_area(*final) > 1e-11:
        triangles.append(final)  # type: ignore[arg-type]
    return triangles


def _snapped_regular_polygon(cx: float, cy: float, radius: float, segments: int) -> list[Point2]:
    if segments < 8 or segments % 4:
        raise ValueError("post polygon segments must be a multiple of 4 and at least 8")
    points: list[Point2] = []
    for i in range(segments):
        angle = TAU * i / segments
        ca = math.cos(angle)
        sa = math.sin(angle)
        if abs(ca) < 1e-14:
            ca = 0.0
        if abs(sa) < 1e-14:
            sa = 0.0
        points.append((cx + radius * ca, cy + radius * sa))
    return points


def _rotate_sequence(sequence: Sequence[Point2], start: int) -> list[Point2]:
    return list(sequence[start:]) + list(sequence[:start])


def _bridge_hole_into_outer(
    outer: Sequence[Point2], hole_clockwise: Sequence[Point2], outer_index: int, hole_index: int
) -> list[Point2]:
    """Insert one clockwise hole into a CCW boundary using a duplicated slit bridge."""

    hole_path = _rotate_sequence(hole_clockwise, hole_index)
    return (
        list(outer[: outer_index + 1])
        + hole_path
        + [hole_clockwise[hole_index], outer[outer_index]]
        + list(outer[outer_index + 1 :])
    )


def triangulate_plate_top_with_post_footprints(spec: GearSpec) -> tuple[list[tuple[Point2, Point2, Point2]], list[Point2], list[list[Point2]]]:
    """Triangulate the exact rectangle-minus-two-post-footprints top surface.

    Returns (triangles, subdivided_outer_boundary, ccw_post_polygons).  Vertical
    slit bridges are only a triangulation construction; duplicated slit edges are
    internal and are not part of the final physical boundary.
    """

    half_length = 0.5 * spec.plate_length
    half_width = 0.5 * spec.plate_width
    centers = (-spec.semi_major, spec.semi_major)
    for cx in centers:
        if abs(cx) + spec.post_radius + 2.4 > half_length:
            raise ValueError("post footprint violates the 2.4 mm plate end wall")
        if spec.post_radius + 2.4 > half_width:
            raise ValueError("post footprint violates the 2.4 mm plate side wall")
    if 2.0 * spec.post_radius >= spec.center_distance:
        raise ValueError("post footprints overlap one another")

    top_xs = sorted(centers, reverse=True)
    outer: list[Point2] = [
        (-half_length, -half_width),
        (half_length, -half_width),
        (half_length, half_width),
    ]
    outer.extend((x, half_width) for x in top_xs)
    outer.append((-half_length, half_width))

    holes_ccw = [
        _snapped_regular_polygon(cx, 0.0, spec.post_radius, spec.post_polygon_segments) for cx in centers
    ]

    merged = list(outer)
    for cx, hole_ccw in zip(centers, holes_ccw):
        hole_cw = list(reversed(hole_ccw))
        hole_top_index = max(range(len(hole_cw)), key=lambda i: (hole_cw[i][1], -abs(hole_cw[i][0] - cx)))
        try:
            outer_index = merged.index((cx, half_width))
        except ValueError as exc:
            raise RuntimeError("bridge vertex missing from outer plate boundary") from exc
        merged = _bridge_hole_into_outer(merged, hole_cw, outer_index, hole_top_index)

    if polygon_signed_area(merged) <= 0.0:
        raise RuntimeError("merged plate boundary orientation is invalid")
    triangles = triangulate_simple_polygon_ccw(merged)
    expected_count = len(merged) - 2
    if len(triangles) != expected_count:
        raise RuntimeError(f"plate triangulation count mismatch: {len(triangles)} != {expected_count}")
    signed_sum = sum(_triangle_signed_area(*tri) for tri in triangles)
    boundary_area = polygon_signed_area(merged)
    if abs(signed_sum - boundary_area) > 1e-7 * max(1.0, boundary_area):
        raise RuntimeError("plate triangulation does not conserve planar area")
    return triangles, outer, holes_ccw


def extrude_annular_outline(
    outline: Sequence[Point2], bore_radius: float, thickness: float, z_base: float = 0.0
) -> list[Triangle]:
    """Create a closed annular prism from a star-shaped CCW outer boundary."""

    n = len(outline)
    if n < 8:
        raise ValueError("outline needs at least 8 points")
    outer_bottom = [(x, y, z_base) for x, y in outline]
    outer_top = [(x, y, z_base + thickness) for x, y in outline]
    inner_bottom: list[Point3] = []
    inner_top: list[Point3] = []
    for i in range(n):
        angle = TAU * i / n
        x = bore_radius * math.cos(angle)
        y = bore_radius * math.sin(angle)
        inner_bottom.append((x, y, z_base))
        inner_top.append((x, y, z_base + thickness))

    triangles: list[Triangle] = []

    def add(a: Point3, b: Point3, c: Point3) -> None:
        triangles.append((a, b, c))

    for i in range(n):
        j = (i + 1) % n
        obi, obj = outer_bottom[i], outer_bottom[j]
        oti, otj = outer_top[i], outer_top[j]
        ibi, ibj = inner_bottom[i], inner_bottom[j]
        iti, itj = inner_top[i], inner_top[j]

        # Top annulus, upward normal.
        add(oti, itj, iti)
        add(oti, otj, itj)
        # Bottom annulus, downward normal.
        add(obi, ibi, ibj)
        add(obi, ibj, obj)
        # Outer cylindrical wall, outward normal.
        add(obi, obj, otj)
        add(obi, otj, oti)
        # Inner bore wall, normal points into the empty bore.
        add(ibi, itj, ibj)
        add(ibi, iti, itj)

    return triangles


def gear_triangles(spec: GearSpec = GearSpec()) -> list[Triangle]:
    return extrude_annular_outline(gear_outline_points(spec), spec.bore_radius, spec.gear_thickness)


def box_triangles(
    x_min: float, x_max: float, y_min: float, y_max: float, z_min: float, z_max: float
) -> list[Triangle]:
    def p(x: float, y: float, z: float) -> Point3:
        return (x, y, z)

    quads = [
        # bottom
        [p(x_min, y_min, z_min), p(x_min, y_max, z_min), p(x_max, y_max, z_min), p(x_max, y_min, z_min)],
        # top
        [p(x_min, y_min, z_max), p(x_max, y_min, z_max), p(x_max, y_max, z_max), p(x_min, y_max, z_max)],
        # y-min side
        [p(x_min, y_min, z_min), p(x_max, y_min, z_min), p(x_max, y_min, z_max), p(x_min, y_min, z_max)],
        # x-max side
        [p(x_max, y_min, z_min), p(x_max, y_max, z_min), p(x_max, y_max, z_max), p(x_max, y_min, z_max)],
        # y-max side
        [p(x_max, y_max, z_min), p(x_min, y_max, z_min), p(x_min, y_max, z_max), p(x_max, y_max, z_max)],
        # x-min side
        [p(x_min, y_max, z_min), p(x_min, y_min, z_min), p(x_min, y_min, z_max), p(x_min, y_max, z_max)],
    ]
    triangles: list[Triangle] = []
    for q in quads:
        triangles.append((q[0], q[1], q[2]))
        triangles.append((q[0], q[2], q[3]))
    return triangles


def cylinder_prism_triangles(
    center_x: float,
    center_y: float,
    radius: float,
    z_min: float,
    z_max: float,
    segments: int,
) -> list[Triangle]:
    if segments < 8:
        raise ValueError("cylinder approximation needs at least 8 segments")
    bottom = [
        (center_x + radius * math.cos(TAU * i / segments), center_y + radius * math.sin(TAU * i / segments), z_min)
        for i in range(segments)
    ]
    top = [(x, y, z_max) for x, y, _ in bottom]
    cb = (center_x, center_y, z_min)
    ct = (center_x, center_y, z_max)
    triangles: list[Triangle] = []
    for i in range(segments):
        j = (i + 1) % segments
        # Bottom cap faces downward.
        triangles.append((cb, bottom[j], bottom[i]))
        # Top cap faces upward.
        triangles.append((ct, top[i], top[j]))
        # Side wall faces outward.
        triangles.append((bottom[i], bottom[j], top[j]))
        triangles.append((bottom[i], top[j], top[i]))
    return triangles


def base_plate_triangles(spec: GearSpec = GearSpec()) -> list[Triangle]:
    """Strictly closed dual-axle tabletop base mesh.

    The plate top is triangulated as rectangle-minus-post-footprints, so the posts
    are part of one continuous exterior surface rather than overlapping shells.
    Axle centres are exactly +/-a on the x axis, giving C=2a.
    """

    z0 = 0.0
    z1 = spec.plate_thickness
    z2 = spec.plate_thickness + spec.post_height
    top_triangles, outer_boundary, post_polygons = triangulate_plate_top_with_post_footprints(spec)
    triangles: list[Triangle] = []

    # Plate top (horizontal region outside both post footprints).
    for a, b, c in top_triangles:
        triangles.append(((a[0], a[1], z1), (b[0], b[1], z1), (c[0], c[1], z1)))

    # Bottom face.  The outer boundary is convex apart from collinear bridge
    # vertices, so a reversed CCW fan is exact and manifold.
    bottom = [(x, y, z0) for x, y in outer_boundary]
    for i in range(1, len(bottom) - 1):
        triangles.append((bottom[0], bottom[i + 1], bottom[i]))

    # Rectangular side walls, subdivided exactly like the top/bottom boundary.
    n = len(outer_boundary)
    top_ring = [(x, y, z1) for x, y in outer_boundary]
    for i in range(n):
        j = (i + 1) % n
        bi = bottom[i]
        bj = bottom[j]
        ti = top_ring[i]
        tj = top_ring[j]
        triangles.append((bi, bj, tj))
        triangles.append((bi, tj, ti))

    # Integral axle posts.  Their lower rings share the holes in the plate top;
    # no coincident internal cap is emitted.
    for poly in post_polygons:
        segments = len(poly)
        lower = [(x, y, z1) for x, y in poly]
        upper = [(x, y, z2) for x, y in poly]
        centre_top = (sum(x for x, _ in poly) / segments, sum(y for _, y in poly) / segments, z2)
        for i in range(segments):
            j = (i + 1) % segments
            # Outward cylindrical wall.
            triangles.append((lower[i], lower[j], upper[j]))
            triangles.append((lower[i], upper[j], upper[i]))
            # Upward flat top cap.
            triangles.append((centre_top, upper[i], upper[j]))

    return triangles
