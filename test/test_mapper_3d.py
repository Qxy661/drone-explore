"""Tests for mapper_3d.py — 3D occupancy grid mapping."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import math
import numpy as np
from drone_explore.mapper_3d import OccupancyGrid3D


class TestOccupancyGrid3D:
    def test_init(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.nx == 20
        assert grid.ny == 20
        assert grid.nz == 5

    def test_world_to_grid(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        # Origin is at (-10, -10, 0), so (0,0,0) maps to (10,10,0)
        coord = grid.world_to_grid(0, 0, 0)
        assert coord == (10, 10, 0)

    def test_world_to_grid_out_of_bounds(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.world_to_grid(100, 100, 100) is None

    def test_grid_to_world(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        x, y, z = grid.grid_to_world(10, 10, 0)
        assert abs(x - 0.5) < 0.01  # center of voxel

    def test_update_point_occupied(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_point(0, 0, 0, occupied=True)
        coord = grid.world_to_grid(0, 0, 0)
        assert grid.grid[coord[0], coord[1], coord[2]] > 0

    def test_update_point_free(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_point(0, 0, 0, occupied=False)
        coord = grid.world_to_grid(0, 0, 0)
        assert grid.grid[coord[0], coord[1], coord[2]] < 0

    def test_update_ray(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_ray(0, 0, 0, 5, 0, 0)
        assert grid.update_count == 1
        # Endpoint should be occupied
        coord = grid.world_to_grid(5, 0, 0)
        assert grid.is_occupied(*coord)

    def test_is_occupied_threshold(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        # Multiple updates to exceed threshold
        for _ in range(10):
            grid.update_point(0, 0, 0, occupied=True)
        coord = grid.world_to_grid(0, 0, 0)
        assert grid.is_occupied(*coord)

    def test_is_free_threshold(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        for _ in range(10):
            grid.update_point(0, 0, 0, occupied=False)
        coord = grid.world_to_grid(0, 0, 0)
        assert grid.is_free(*coord)

    def test_is_unknown_initially(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.is_unknown(5, 5, 5)

    def test_get_frontiers_empty(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        frontiers = grid.get_frontiers()
        assert len(frontiers) == 0  # no free voxels near unknown

    def test_get_frontiers_after_update(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        # Create a free region surrounded by unknown
        for x in range(-3, 4):
            for y in range(-3, 4):
                grid.update_point(x, y, 2, occupied=False)
        frontiers = grid.get_frontiers()
        assert len(frontiers) > 0

    def test_to_json(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_point(0, 0, 0, occupied=True)
        import json
        data = json.loads(grid.to_json())
        assert 'occupied' in data
        assert 'frontiers' in data
        assert 'resolution' in data


if __name__ == '__main__':
    import pytest
    pytest.main([__file__, '-v'])
