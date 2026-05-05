"""Tests for core.occupancy_grid — 3D occupancy grid mapping."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import math
import numpy as np
import pytest
from drone_explore.core.occupancy_grid import OccupancyGrid3D


class TestOccupancyGrid3D:
    def test_init(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.nx == 20
        assert grid.ny == 20
        assert grid.nz == 5

    def test_init_validation(self):
        with pytest.raises(ValueError):
            OccupancyGrid3D(resolution=-1)
        with pytest.raises(ValueError):
            OccupancyGrid3D(size_x=0)
        with pytest.raises(ValueError):
            OccupancyGrid3D(prob_hit=0.3, prob_miss=0.7)

    def test_world_to_grid(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        coord = grid.world_to_grid(0, 0, 0)
        assert coord == (10, 10, 0)

    def test_world_to_grid_out_of_bounds(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.world_to_grid(100, 100, 100) is None

    def test_grid_to_world(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        x, y, z = grid.grid_to_world(10, 10, 0)
        assert abs(x - 0.5) < 0.01

    def test_in_bounds(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.in_bounds(0, 0, 0)
        assert grid.in_bounds(19, 19, 4)
        assert not grid.in_bounds(20, 0, 0)
        assert not grid.in_bounds(-1, 0, 0)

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

    def test_update_point_out_of_bounds(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        # Should not raise
        grid.update_point(100, 100, 100, occupied=True)

    def test_update_ray(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_ray(0, 0, 0, 5, 0, 0)
        assert grid.update_count == 1
        coord = grid.world_to_grid(5, 0, 0)
        assert grid.is_occupied(*coord)

    def test_is_occupied_threshold(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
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

    def test_is_unknown_out_of_bounds(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        assert grid.is_unknown(-1, 0, 0)  # out of bounds → unknown

    def test_get_frontiers_empty(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        frontiers = grid.get_frontiers()
        assert len(frontiers) == 0

    def test_get_frontiers_after_update(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        for x in range(-3, 4):
            for y in range(-3, 4):
                grid.update_point(x, y, 2, occupied=False)
        frontiers = grid.get_frontiers()
        assert len(frontiers) > 0

    def test_get_occupied_voxels(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        for _ in range(10):
            grid.update_point(0, 0, 0, occupied=True)
        voxels = grid.get_occupied_voxels()
        assert len(voxels) >= 1

    def test_to_json(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        grid.update_point(0, 0, 0, occupied=True)
        import json
        data = json.loads(grid.to_json())
        assert 'occupied' in data
        assert 'frontiers' in data
        assert 'resolution' in data

    def test_update_pointcloud(self):
        grid = OccupancyGrid3D(resolution=1.0, size_x=10, size_y=10, size_z=5)
        points = np.array([[5, 0, 0], [0, 5, 0]])
        grid.update_pointcloud(points, (0.0, 0.0, 0.0))
        assert grid.update_count == 2


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
