"""Dependency-free binary STL writing and deterministic validation."""

from __future__ import annotations

import math
import os
import struct
from collections import Counter
from typing import Iterable, Sequence

Point = tuple[float, float, float]
Triangle = tuple[Point, Point, Point]


def _sub(a: Point, b: Point) -> Point:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a: Point, b: Point) -> Point:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _dot(a: Point, b: Point) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def triangle_normal(triangle: Triangle) -> Point:
    a, b, c = triangle
    n = _cross(_sub(b, a), _sub(c, a))
    length = math.sqrt(_dot(n, n))
    if length == 0.0:
        return (0.0, 0.0, 0.0)
    return (n[0] / length, n[1] / length, n[2] / length)


def triangle_area(triangle: Triangle) -> float:
    a, b, c = triangle
    n = _cross(_sub(b, a), _sub(c, a))
    return 0.5 * math.sqrt(_dot(n, n))


def write_binary_stl(path: str, triangles: Iterable[Triangle], solid_name: str = "elliptical_gear_lab") -> int:
    """Write triangles as a deterministic binary STL and return the count."""

    tris = list(triangles)
    header_text = ("EllipticalGearLab " + solid_name).encode("ascii", "replace")[:80]
    header = header_text + b" " * (80 - len(header_text))
    with open(path, "wb") as fh:
        fh.write(header)
        fh.write(struct.pack("<I", len(tris)))
        for tri in tris:
            normal = triangle_normal(tri)
            fh.write(struct.pack("<3f", *normal))
            for vertex in tri:
                fh.write(struct.pack("<3f", *vertex))
            fh.write(struct.pack("<H", 0))
    return len(tris)


def read_binary_stl(path: str) -> list[Triangle]:
    """Read a binary STL strictly, rejecting trailing bytes or count mismatches."""

    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) < 84:
        raise ValueError("binary STL is shorter than the 84-byte header")
    (count,) = struct.unpack_from("<I", data, 80)
    expected = 84 + count * 50
    if len(data) != expected:
        raise ValueError(f"binary STL byte count mismatch: got {len(data)}, expected {expected}")
    triangles: list[Triangle] = []
    offset = 84
    for _ in range(count):
        # The stored normal is deliberately ignored; validity is derived from geometry.
        values = struct.unpack_from("<12fH", data, offset)
        offset += 50
        coords = values[3:12]
        triangles.append(
            (
                (coords[0], coords[1], coords[2]),
                (coords[3], coords[4], coords[5]),
                (coords[6], coords[7], coords[8]),
            )
        )
    return triangles


def signed_volume(triangles: Sequence[Triangle]) -> float:
    """Signed divergence-theorem volume; positive for outward-oriented triangles."""

    volume = 0.0
    for a, b, c in triangles:
        volume += _dot(a, _cross(b, c)) / 6.0
    return volume


def surface_area(triangles: Sequence[Triangle]) -> float:
    return sum(triangle_area(tri) for tri in triangles)


def bounding_box(triangles: Sequence[Triangle]) -> tuple[Point, Point]:
    if not triangles:
        raise ValueError("empty mesh has no bounding box")
    xs: list[float] = []
    ys: list[float] = []
    zs: list[float] = []
    for tri in triangles:
        for x, y, z in tri:
            xs.append(x)
            ys.append(y)
            zs.append(z)
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def _canonical_coordinate(value: float) -> float:
    # float32 zero can otherwise carry a sign bit and split logically identical edges.
    return 0.0 if value == 0.0 else value


def _vertex_key(point: Point) -> Point:
    return tuple(_canonical_coordinate(v) for v in point)  # type: ignore[return-value]


def edge_incidence(triangles: Sequence[Triangle]) -> Counter:
    """Count undirected edge incidences after binary-STL float quantization."""

    edges: Counter = Counter()
    for a, b, c in triangles:
        verts = (_vertex_key(a), _vertex_key(b), _vertex_key(c))
        for i in range(3):
            p = verts[i]
            q = verts[(i + 1) % 3]
            if p == q:
                continue
            edges[tuple(sorted((p, q)))] += 1
    return edges


def mesh_metrics(triangles: Sequence[Triangle]) -> dict:
    if not triangles:
        raise ValueError("empty mesh")
    lo, hi = bounding_box(triangles)
    edges = edge_incidence(triangles)
    boundary_edges = sum(1 for count in edges.values() if count != 2)
    degenerate = sum(1 for tri in triangles if triangle_area(tri) <= 1e-12)
    volume = signed_volume(triangles)
    return {
        "triangle_count": len(triangles),
        "surface_area_mm2": surface_area(triangles),
        "signed_volume_mm3": volume,
        "positive_volume": volume > 0.0,
        "bbox_min_mm": lo,
        "bbox_max_mm": hi,
        "bbox_size_mm": (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]),
        "edge_count": len(edges),
        "nonmanifold_or_boundary_edges": boundary_edges,
        "watertight_edge_closed": boundary_edges == 0,
        "degenerate_triangles": degenerate,
    }


def validate_binary_stl(path: str) -> dict:
    triangles = read_binary_stl(path)
    metrics = mesh_metrics(triangles)
    metrics["path"] = path
    metrics["file_size_bytes"] = os.path.getsize(path)
    metrics["binary_length_exact"] = os.path.getsize(path) == 84 + 50 * len(triangles)
    return metrics
