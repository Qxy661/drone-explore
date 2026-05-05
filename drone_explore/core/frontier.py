"""Frontier-based exploration decision engine.

References:
  [1] Zhou et al., "FUEL: Fast UAV Exploration using Incremental Frontier
      Structure and Hierarchical Planning", IEEE RA-L 2021.
  [12] Delmerico et al., "Comparison of Volumetric Information Gain
       Metrics for Active 3D Object Reconstruction", 2018.

Detects frontiers (boundaries between known and unknown space), clusters them,
evaluates by information gain and distance, and selects the best target.
"""
import math
from dataclasses import dataclass, field
from typing import List, Tuple

from drone_explore.types import Point3D


@dataclass
class Frontier:
    """A frontier cluster with evaluation metrics."""
    position: Point3D
    size: int = 0
    info_gain: float = 0.0
    distance: float = 0.0
    score: float = 0.0
    visited_count: int = 0


@dataclass
class ExplorationState:
    """Current state of exploration."""
    phase: str = 'IDLE'
    target: Point3D = (0.0, 0.0, 3.0)
    frontiers: List[Frontier] = field(default_factory=list)
    explored_volume: float = 0.0
    total_volume: float = 0.0
    coverage: float = 0.0


class FrontierDetector:
    """Detect and cluster frontier points from map data.

    Clusters nearby frontier points using grid-based clustering.
    Each cluster's centroid becomes a candidate exploration target.
    """

    def __init__(self, min_size: int = 5, cluster_radius: float = 2.0):
        if min_size < 1:
            raise ValueError(f"min_size must be >= 1, got {min_size}")
        if cluster_radius <= 0:
            raise ValueError(f"cluster_radius must be positive, got {cluster_radius}")
        self.min_size = min_size
        self.cluster_radius = cluster_radius

    def detect_from_map(self, map_data: dict, drone_pos: Point3D) -> List[Frontier]:
        """Detect frontiers from map data.

        Args:
            map_data: dict with 'frontiers' key containing list of (x,y,z) tuples
            drone_pos: current drone position for distance calculation

        Returns:
            List of Frontier objects with evaluated metrics
        """
        raw_frontiers = map_data.get('frontiers', [])
        if not raw_frontiers:
            return []

        clusters = self._cluster_frontiers(raw_frontiers)
        frontiers: List[Frontier] = []

        for cluster in clusters:
            if len(cluster) < self.min_size:
                continue

            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            cz = sum(p[2] for p in cluster) / len(cluster)

            dx = cx - drone_pos[0]
            dy = cy - drone_pos[1]
            dz = cz - drone_pos[2]
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

            frontiers.append(Frontier(
                position=(cx, cy, cz),
                size=len(cluster),
                info_gain=float(len(cluster)),
                distance=dist,
            ))

        return frontiers

    def _cluster_frontiers(self, points: list) -> List[list]:
        """Grid-based clustering of frontier points."""
        if not points:
            return []

        clusters: List[list] = []
        used = set()
        r_sq = self.cluster_radius * self.cluster_radius

        for i, pt in enumerate(points):
            if i in used:
                continue
            cluster = [pt]
            used.add(i)
            for j in range(i + 1, len(points)):
                if j in used:
                    continue
                other = points[j]
                dx = pt[0] - other[0]
                dy = pt[1] - other[1]
                dz = pt[2] - other[2]
                if dx * dx + dy * dy + dz * dz < r_sq:
                    cluster.append(other)
                    used.add(j)
            clusters.append(cluster)

        return clusters


class FrontierEvaluator:
    """Evaluate and rank frontiers for exploration target selection.

    Scoring: score = w_info * info_norm + w_dist * (1 - dist_norm) - w_revisit * visits
    """

    def __init__(self, info_weight: float = 1.0, dist_weight: float = 0.5,
                 revisit_penalty: float = 0.3, region_size: float = 5.0):
        self.w_info = info_weight
        self.w_dist = dist_weight
        self.w_revisit = revisit_penalty
        self.region_size = region_size
        self.visit_history: dict = {}

    def evaluate(self, frontiers: List[Frontier]) -> List[Frontier]:
        """Score and rank frontiers. Returns sorted list (best first)."""
        if not frontiers:
            return frontiers

        max_info = max(f.info_gain for f in frontiers)
        if max_info <= 0:
            max_info = 1.0
        max_dist = max(f.distance for f in frontiers)
        if max_dist <= 0:
            max_dist = 1.0

        for f in frontiers:
            info_norm = f.info_gain / max_info
            dist_norm = f.distance / max_dist
            region_key = self._region_key(f.position)
            visits = self.visit_history.get(region_key, 0)

            f.score = (self.w_info * info_norm
                       + self.w_dist * (1.0 - dist_norm)
                       - self.w_revisit * visits)

        frontiers.sort(key=lambda f: f.score, reverse=True)
        return frontiers

    def record_visit(self, position: Point3D):
        key = self._region_key(position)
        self.visit_history[key] = self.visit_history.get(key, 0) + 1

    def _region_key(self, pos: Point3D) -> str:
        s = self.region_size
        return f"{int(pos[0] / s)}_{int(pos[1] / s)}_{int(pos[2] / s)}"
