"""Tests for core.perception — point cloud processing."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
import pytest
from drone_explore.core.perception import voxel_downsample, remove_ground, dbscan_cluster, Obstacle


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
        assert len(result) == 3


class TestGroundRemoval:
    def test_empty(self):
        pts, ground = remove_ground(np.array([]).reshape(0, 3))
        assert len(pts) == 0
        assert len(ground) == 0

    def test_remove_ground_plane(self):
        points = np.array([
            [0, 0, 0.05], [1, 0, 0.05],
            [0, 0, 1.0], [1, 0, 2.0],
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
        points = np.array([[0, 0, 0], [10, 10, 10]])
        clusters = dbscan_cluster(points, eps=0.5, min_points=3)
        assert len(clusters) == 0

    def test_noise_not_in_cluster(self):
        """Noise points should not be assigned to any cluster."""
        points = np.array([
            [0, 0, 0], [0.1, 0, 0], [0, 0.1, 0],
            [100, 100, 100],  # isolated noise
        ])
        clusters = dbscan_cluster(points, eps=0.5, min_points=2)
        assert len(clusters) == 1
        # Noise point should not be in the cluster
        for c in clusters:
            assert not any(np.allclose(p, [100, 100, 100]) for p in c)


class TestObstacle:
    def test_obstacle_properties(self):
        points = np.array([
            [0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0],
            [0, 0, 1], [1, 0, 1], [0, 1, 1], [1, 1, 1],
        ])
        obs = Obstacle(points)
        assert obs.volume > 0
        assert len(obs.centroid) == 3

    def test_obstacle_to_dict(self):
        points = np.array([[0, 0, 0], [1, 1, 1]])
        obs = Obstacle(points)
        d = obs.to_dict()
        assert 'centroid' in d
        assert 'volume' in d
        assert 'num_points' in d


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
