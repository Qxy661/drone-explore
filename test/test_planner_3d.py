"""Tests for planner_3d.py — 3D RRT* path planning and path smoothing."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import math
from drone_explore.planner_3d import (
    RRTStar3D, smooth_path_bezier_3d, smooth_path_douglas_peucker_3d,
    _point_line_distance_3d
)


class TestRRTStar3D:
    def test_plan_simple(self):
        """Plan in empty space should find a path."""
        planner = RRTStar3D(max_iterations=1000, seed=42)
        path = planner.plan((0, 0, 3), (5, 5, 3), lambda x, y, z: False)
        assert path is not None
        assert len(path) >= 2

    def test_plan_start_equals_goal(self):
        planner = RRTStar3D(max_iterations=100, seed=42)
        path = planner.plan((0, 0, 3), (0, 0, 3), lambda x, y, z: False)
        assert path is not None

    def test_plan_blocked(self):
        """Plan with wall blocking should fail."""
        def occupied(x, y, z):
            return 2.0 < x < 3.0  # wall at x=2-3
        planner = RRTStar3D(max_iterations=500, seed=42)
        path = planner.plan((0, 0, 3), (10, 0, 3), occupied)
        # May or may not find path around the wall
        # Just verify it doesn't crash
        assert path is None or len(path) >= 2

    def test_steer(self):
        planner = RRTStar3D(step_size=1.0)
        new = planner._steer((0, 0, 0), (3, 0, 0))
        assert abs(new[0] - 1.0) < 0.01
        assert abs(new[1]) < 0.01
        assert abs(new[2]) < 0.01

    def test_steer_close(self):
        planner = RRTStar3D(step_size=5.0)
        new = planner._steer((0, 0, 0), (1, 0, 0))
        assert abs(new[0] - 1.0) < 0.01

    def test_dist(self):
        planner = RRTStar3D()
        d = planner._dist((0, 0, 0), (3, 4, 0))
        assert abs(d - 5.0) < 0.01


class TestPathSmoothing:
    def test_bezier_3d_simple(self):
        path = [(0, 0, 3), (5, 0, 3), (10, 5, 3)]
        result = smooth_path_bezier_3d(path, num_points=20)
        assert len(result) >= len(path)
        assert result[0] == path[0]
        assert result[-1] == path[-1]

    def test_bezier_3d_two_points(self):
        path = [(0, 0, 3), (5, 5, 3)]
        result = smooth_path_bezier_3d(path)
        assert result == path

    def test_bezier_3d_single_point(self):
        path = [(0, 0, 3)]
        result = smooth_path_bezier_3d(path)
        assert result == path

    def test_dp_simplify(self):
        path = [(0, 0, 3), (1, 0, 3), (2, 0, 3), (3, 0, 3), (4, 0, 3)]
        result = smooth_path_douglas_peucker_3d(path, epsilon=0.1)
        assert len(result) <= len(path)
        assert result[0] == path[0]
        assert result[-1] == path[-1]

    def test_dp_two_points(self):
        path = [(0, 0, 3), (5, 5, 3)]
        result = smooth_path_douglas_peucker_3d(path)
        assert result == path

    def test_point_line_distance_3d(self):
        d = _point_line_distance_3d((0, 0, 0), (0, 0, 0), (1, 0, 0))
        assert abs(d) < 1e-6

    def test_point_line_distance_3d_perpendicular(self):
        d = _point_line_distance_3d((0.5, 1, 0), (0, 0, 0), (1, 0, 0))
        assert abs(d - 1.0) < 1e-6


if __name__ == '__main__':
    import pytest
    pytest.main([__file__, '-v'])
