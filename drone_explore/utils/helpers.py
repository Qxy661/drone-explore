"""Shared helper functions."""
import math
from typing import Tuple

from drone_explore.types import Point3D


def distance_3d(a: Point3D, b: Point3D) -> float:
    """Euclidean distance between two 3D points."""
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


def normalize(value: float, max_val: float) -> float:
    """Normalize value to [0, 1]. Returns 0 if max_val <= 0."""
    return value / max_val if max_val > 0 else 0.0
