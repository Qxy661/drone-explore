"""3D Occupancy Grid using OctoMap-style log-odds probabilistic model.

References:
  [10] Hornung et al., "OctoMap: An Efficient Probabilistic 3D Mapping
       Framework Based on Octrees", Autonomous Robots, 2013.

Each voxel stores a log-odds value l, where P(occupied) = 1 - 1/(1 + exp(l)).
Sensor updates: hit → l += l_occ, miss → l += l_free, clamped to [l_min, l_max].
"""
import json
import math
from typing import List, Optional, Tuple

import numpy as np

from drone_explore.types import GridCoord, Point3D


class OccupancyGrid3D:
    """3D occupancy grid with log-odds probabilistic update.

    Grid origin is at (-size_x, -size_y, 0), covering [-size_x, size_x] x
    [-size_y, size_y] x [0, size_z] in world coordinates.
    """

    def __init__(self, resolution: float = 0.2,
                 size_x: float = 50.0, size_y: float = 50.0,
                 size_z: float = 10.0,
                 prob_hit: float = 0.7, prob_miss: float = 0.4,
                 clamp_min: float = 0.12, clamp_max: float = 0.97,
                 threshold: float = 0.5):
        if resolution <= 0:
            raise ValueError(f"resolution must be positive, got {resolution}")
        if size_x <= 0 or size_y <= 0 or size_z <= 0:
            raise ValueError("grid sizes must be positive")
        if not (0.0 < prob_miss < prob_hit < 1.0):
            raise ValueError("require 0 < prob_miss < prob_hit < 1")

        self.res = resolution
        self.size_x = size_x
        self.size_y = size_y
        self.size_z = size_z

        self.nx = int(2 * size_x / resolution)
        self.ny = int(2 * size_y / resolution)
        self.nz = int(size_z / resolution)

        self.origin_x = -size_x
        self.origin_y = -size_y
        self.origin_z = 0.0

        self.grid = np.zeros((self.nx, self.ny, self.nz), dtype=np.float32)

        # Pre-compute log-odds updates
        self.l_occ = math.log(prob_hit / (1.0 - prob_hit))
        self.l_free = math.log(prob_miss / (1.0 - prob_miss))
        self.l_min = math.log(clamp_min / (1.0 - clamp_min))
        self.l_max = math.log(clamp_max / (1.0 - clamp_max))

        self.threshold = threshold
        self.update_count = 0

    def world_to_grid(self, x: float, y: float, z: float) -> Optional[GridCoord]:
        """Convert world coordinates to grid indices. Returns None if out of bounds."""
        gx = int((x - self.origin_x) / self.res)
        gy = int((y - self.origin_y) / self.res)
        gz = int((z - self.origin_z) / self.res)
        if 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz:
            return (gx, gy, gz)
        return None

    def grid_to_world(self, gx: int, gy: int, gz: int) -> Point3D:
        """Convert grid indices to world coordinates (voxel center)."""
        x = gx * self.res + self.origin_x + self.res / 2
        y = gy * self.res + self.origin_y + self.res / 2
        z = gz * self.res + self.origin_z + self.res / 2
        return (x, y, z)

    def in_bounds(self, gx: int, gy: int, gz: int) -> bool:
        """Check if grid coordinates are within bounds."""
        return 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz

    def _log_odds_threshold(self) -> float:
        return math.log(self.threshold / (1.0 - self.threshold))

    def is_occupied(self, gx: int, gy: int, gz: int) -> bool:
        if not self.in_bounds(gx, gy, gz):
            return False
        return float(self.grid[gx, gy, gz]) > self._log_odds_threshold()

    def is_free(self, gx: int, gy: int, gz: int) -> bool:
        if not self.in_bounds(gx, gy, gz):
            return False
        return float(self.grid[gx, gy, gz]) < -self._log_odds_threshold()

    def is_unknown(self, gx: int, gy: int, gz: int) -> bool:
        if not self.in_bounds(gx, gy, gz):
            return True
        return abs(float(self.grid[gx, gy, gz])) <= self._log_odds_threshold()

    def update_point(self, x: float, y: float, z: float, occupied: bool):
        """Update a single voxel's log-odds value. Silently skips out-of-bounds."""
        coord = self.world_to_grid(x, y, z)
        if coord is None:
            return
        gx, gy, gz = coord
        update = self.l_occ if occupied else self.l_free
        self.grid[gx, gy, gz] = np.clip(
            self.grid[gx, gy, gz] + update, self.l_min, self.l_max)

    def update_ray(self, ox: float, oy: float, oz: float,
                   ex: float, ey: float, ez: float):
        """Raycasting: mark voxels along ray as free, endpoint as occupied."""
        self.update_point(ex, ey, ez, occupied=True)

        dx, dy, dz = ex - ox, ey - oy, ez - oz
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-6:
            return

        steps = max(int(dist / self.res), 1)
        for i in range(steps):
            t = i / steps
            self.update_point(ox + t * dx, oy + t * dy, oz + t * dz,
                              occupied=False)

        self.update_count += 1

    def update_pointcloud(self, points: np.ndarray, origin: Point3D):
        """Update map from a point cloud with sensor origin."""
        ox, oy, oz = origin
        for pt in points:
            self.update_ray(ox, oy, oz, float(pt[0]), float(pt[1]), float(pt[2]))

    def get_frontiers(self) -> List[Point3D]:
        """Detect frontier voxels: free voxels adjacent to unknown space."""
        frontiers: List[Point3D] = []
        step = 2  # subsample for performance
        for gx in range(0, self.nx, step):
            for gy in range(0, self.ny, step):
                for gz in range(0, self.nz, step):
                    if not self.is_free(gx, gy, gz):
                        continue
                    for dx, dy, dz in [(1,0,0),(-1,0,0),(0,1,0),
                                       (0,-1,0),(0,0,1),(0,0,-1)]:
                        nx, ny, nz = gx + dx, gy + dy, gz + dz
                        if self.is_unknown(nx, ny, nz):
                            frontiers.append(self.grid_to_world(gx, gy, gz))
                            break
        return frontiers

    def get_occupied_voxels(self) -> List[Point3D]:
        """Get all occupied voxel positions."""
        xs, ys, zs = np.where(self.grid > self._log_odds_threshold())
        return [self.grid_to_world(int(gx), int(gy), int(gz))
                for gx, gy, gz in zip(xs, ys, zs)]

    def to_json(self, max_voxels: int = 2000) -> str:
        """Serialize map state for visualization."""
        occupied = self.get_occupied_voxels()
        frontiers = self.get_frontiers()
        if len(occupied) > max_voxels:
            indices = np.random.choice(len(occupied), max_voxels, replace=False)
            occupied = [occupied[i] for i in indices]
        return json.dumps({
            'occupied': occupied,
            'frontiers': frontiers,
            'resolution': self.res,
            'update_count': self.update_count,
        })
