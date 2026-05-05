"""Path smoothing and simplification algorithms.

References:
  [3] Zhou et al., "Fast-Planner", IEEE RA-L 2019 — B-spline optimization.
  Catmull-Rom to Bezier conversion used as simpler alternative.
  Douglas-Peucker for path simplification before smoothing.
"""
import math
from typing import List

from drone_explore.types import Path, Point3D


def smooth_path_bezier_3d(path: Path, num_points: int = 50) -> Path:
    """Cubic Bezier curve smoothing via Catmull-Rom to Bezier conversion.

    Args:
        path: list of (x, y, z) waypoints
        num_points: approximate number of output points

    Returns:
        Smoothed path with approximately num_points entries
    """
    if len(path) < 3:
        return list(path)

    result: Path = []
    segments = max(1, len(path) - 1)
    steps_per_seg = max(2, num_points // segments)

    for i in range(len(path) - 1):
        p0 = path[max(0, i - 1)]
        p1 = path[i]
        p2 = path[min(len(path) - 1, i + 1)]
        p3 = path[min(len(path) - 1, i + 2)]

        # Catmull-Rom to Bezier control points
        cp1 = (p1[0] + (p2[0] - p0[0]) / 6.0,
               p1[1] + (p2[1] - p0[1]) / 6.0,
               p1[2] + (p2[2] - p0[2]) / 6.0)
        cp2 = (p2[0] - (p3[0] - p1[0]) / 6.0,
               p2[1] - (p3[1] - p1[1]) / 6.0,
               p2[2] - (p3[2] - p1[2]) / 6.0)

        for j in range(steps_per_seg):
            t = j / steps_per_seg
            t2 = t * t
            t3 = t2 * t
            mt = 1 - t
            mt2 = mt * mt
            mt3 = mt2 * mt
            x = mt3 * p1[0] + 3 * mt2 * t * cp1[0] + 3 * mt * t2 * cp2[0] + t3 * p2[0]
            y = mt3 * p1[1] + 3 * mt2 * t * cp1[1] + 3 * mt * t2 * cp2[1] + t3 * p2[1]
            z = mt3 * p1[2] + 3 * mt2 * t * cp1[2] + 3 * mt * t2 * cp2[2] + t3 * p2[2]
            result.append((x, y, z))

    result.append(path[-1])
    return result


def smooth_path_douglas_peucker_3d(path: Path, epsilon: float = 0.5) -> Path:
    """Douglas-Peucker path simplification for 3D paths.

    Recursively removes points that deviate less than epsilon from the
    line connecting their neighbors.
    """
    if len(path) <= 2:
        return list(path)

    first, last = path[0], path[-1]
    max_dist = 0.0
    max_idx = 0

    for i in range(1, len(path) - 1):
        d = _point_line_distance_3d(path[i], first, last)
        if d > max_dist:
            max_dist = d
            max_idx = i

    if max_dist > epsilon:
        left = smooth_path_douglas_peucker_3d(path[:max_idx + 1], epsilon)
        right = smooth_path_douglas_peucker_3d(path[max_idx:], epsilon)
        return left[:-1] + right
    return [first, last]


def _point_line_distance_3d(point: Point3D, line_start: Point3D,
                            line_end: Point3D) -> float:
    """Perpendicular distance from point to line segment in 3D."""
    px, py, pz = point
    ax, ay, az = line_start
    bx, by, bz = line_end
    dx, dy, dz = bx - ax, by - ay, bz - az
    len_sq = dx * dx + dy * dy + dz * dz
    if len_sq < 1e-12:
        return math.sqrt((px - ax) ** 2 + (py - ay) ** 2 + (pz - az) ** 2)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / len_sq))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    proj_z = az + t * dz
    return math.sqrt((px - proj_x) ** 2 + (py - proj_y) ** 2 + (pz - proj_z) ** 2)
