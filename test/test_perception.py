"""Tests for perception.py — point cloud processing."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
from drone_explore.perception import voxel_downsample, remove_ground, dbscan_cluster


class TestVoxelDownsample:
    def test_empty(self):
        result = voxel_downsample(np.array([]).reshape(0, 3), 0.1)
        assert len(result) == 0

    def test_downsample(self):
        points = np.array([[0, 0, 0], [0.01, 0.01, 0.01], [5, 5, 5]])
        result = voxel_downsample(points, 0.5)
        assert len(result) <= len(points)
        assert len(result) >= 1

    def test_unique_voxels(self):
        points = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]])
        result = voxel_downsample(points, 1.0)
        assert len(result) == 3  # each in different voxel


class TestGroundRemoval:
    def test_empty(self):
        pts, ground = remove_ground(np.array([]).reshape(0, 3))
        assert len(pts) == 0

    def test_remove_ground_plane(self):
        points = np.array([
            [0, 0, 0.05],   # ground
            [1, 0, 0.05],   # ground
            [0, 0, 1.0],    # above ground
            [1, 0, 2.0],    # above ground
        ])
        non_ground, ground = remove_ground(points, height_threshold=0.2)
        assert len(ground) == 2
        assert len(non_ground) == 2


class TestDBSCAN:
    def test_empty(self):
        clusters = dbscan_cluster(np.array([]).reshape(0, 3))
        assert clusters == []

    def test_single_cluster(self):
        points = np.array([
            [0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1],
            [0.05, 0.05, 0.05],
        ])
        clusters = dbscan_cluster(points, eps=0.5, min_points=2)
        assert len(clusters) == 1

    def test_two_clusters(self):
        points = np.array([
            [0, 0, 0], [0.1, 0, 0], [0, 0.1, 0],
            [10, 10, 10], [10.1, 10, 10], [10, 10.1, 10],
        ])
        clusters = dbscan_cluster(points, eps=0.5, min_points=2)
        assert len(clusters) == 2

    def test_noise_points(self):
        points = np.array([
            [0, 0, 0],  # isolated, below min_points
            [10, 10, 10],
        ])
        clusters = dbscan_cluster(points, eps=0.5, min_points=3)
        assert len(clusters) == 0


if __name__ == '__main__':
    import pytest
    pytest.main([__file__, '-v'])
