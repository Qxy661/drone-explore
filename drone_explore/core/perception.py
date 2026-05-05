"""Point cloud processing: voxel downsampling, ground removal, DBSCAN clustering.

References:
  [9] Oleynikova et al., "Voxblox", IROS 2017 — voxel-based processing.
  Ester et al., "DBSCAN: A density-based clustering algorithm", KDD 1996.
"""
from typing import List, Tuple

import numpy as np

from drone_explore.types import Point3D


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Voxel grid downsampling — keeps centroid per voxel.

    Args:
        points: (N, 3) array of 3D points
        voxel_size: side length of each voxel

    Returns:
        (M, 3) array where M <= N, one point per occupied voxel
    """
    if len(points) == 0:
        return points

    indices = np.floor(points / voxel_size).astype(int)

    # Group points by voxel key using dict
    seen: dict = {}
    for i in range(len(indices)):
        key = (int(indices[i, 0]), int(indices[i, 1]), int(indices[i, 2]))
        if key not in seen:
            seen[key] = []
        seen[key].append(i)

    result = np.array([np.mean(points[idxs], axis=0) for idxs in seen.values()])
    return result


def remove_ground(points: np.ndarray, height_threshold: float = 0.2,
                  ground_z: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """Ground plane segmentation using height threshold.

    Returns:
        (non_ground, ground) — two (M, 3) and (K, 3) arrays
    """
    if len(points) == 0:
        empty = np.empty((0, 3))
        return empty, empty

    ground_mask = points[:, 2] < (ground_z + height_threshold)
    return points[~ground_mask], points[ground_mask]


def dbscan_cluster(points: np.ndarray, eps: float = 0.5,
                   min_points: int = 10) -> List[np.ndarray]:
    """DBSCAN clustering for obstacle detection.

    Args:
        points: (N, 3) array of 3D points
        eps: neighborhood radius
        min_points: minimum neighbors for core point

    Returns:
        List of (K, 3) arrays, one per cluster (noise excluded)
    """
    n = len(points)
    if n == 0:
        return []

    labels = -np.ones(n, dtype=int)
    cluster_id = 0

    for i in range(n):
        if labels[i] != -1:
            continue

        # Find neighbors
        neighbors = _find_neighbors(points, i, eps)

        if len(neighbors) < min_points:
            continue  # noise — skip

        # Start new cluster
        labels[i] = cluster_id
        seed_set = list(neighbors)

        idx = 0
        while idx < len(seed_set):
            q = seed_set[idx]
            if labels[q] == -1:
                labels[q] = cluster_id
                # Only expand unvisited points
                q_neighbors = _find_neighbors(points, q, eps)
                if len(q_neighbors) >= min_points:
                    for nb in q_neighbors:
                        if labels[nb] == -1:
                            seed_set.append(nb)
            idx += 1

        cluster_id += 1

    clusters = []
    for cid in range(cluster_id):
        mask = labels == cid
        if np.sum(mask) > 0:
            clusters.append(points[mask])
    return clusters


def _find_neighbors(points: np.ndarray, idx: int, eps: float) -> List[int]:
    """Find all points within eps distance of points[idx]."""
    diffs = points - points[idx]
    dists_sq = np.sum(diffs * diffs, axis=1)
    eps_sq = eps * eps
    return [j for j in range(len(points)) if j != idx and dists_sq[j] < eps_sq]


class Obstacle:
    """Detected obstacle with position and bounding box."""

    def __init__(self, points: np.ndarray):
        self.points = points
        self.centroid: np.ndarray = np.mean(points, axis=0)
        self.bbox_min: np.ndarray = np.min(points, axis=0)
        self.bbox_max: np.ndarray = np.max(points, axis=0)
        self.size: np.ndarray = self.bbox_max - self.bbox_min
        self.volume: float = float(np.prod(self.size))

    def to_dict(self) -> dict:
        return {
            'centroid': self.centroid.tolist(),
            'size': self.size.tolist(),
            'volume': self.volume,
            'num_points': len(self.points),
        }
