"""Tests for utils.helpers."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import math
from drone_explore.utils.helpers import distance_3d, normalize


class TestDistance3D:
    def test_zero(self):
        assert distance_3d((0, 0, 0), (0, 0, 0)) == 0.0

    def test_unit(self):
        assert abs(distance_3d((0, 0, 0), (1, 0, 0)) - 1.0) < 1e-9

    def test_3d(self):
        assert abs(distance_3d((0, 0, 0), (3, 4, 0)) - 5.0) < 1e-9

    def test_symmetric(self):
        a, b = (1, 2, 3), (4, 5, 6)
        assert abs(distance_3d(a, b) - distance_3d(b, a)) < 1e-9


class TestNormalize:
    def test_normal(self):
        assert abs(normalize(5, 10) - 0.5) < 1e-9

    def test_zero_max(self):
        assert normalize(5, 0) == 0.0

    def test_full(self):
        assert abs(normalize(10, 10) - 1.0) < 1e-9
