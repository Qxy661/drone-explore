"""Tests for core.frontier — frontier detection and evaluation."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import pytest
from drone_explore.core.frontier import Frontier, FrontierDetector, FrontierEvaluator


class TestFrontierDetector:
    def test_detect_empty_map(self):
        det = FrontierDetector(min_size=1)
        result = det.detect_from_map({}, (0, 0, 0))
        assert result == []

    def test_detect_with_frontiers(self):
        det = FrontierDetector(min_size=1)
        map_data = {
            'frontiers': [(1, 0, 2), (1.1, 0.1, 2.1), (10, 10, 2)]
        }
        result = det.detect_from_map(map_data, (0, 0, 0))
        assert len(result) > 0

    def test_cluster_small_frontiers_filtered(self):
        det = FrontierDetector(min_size=5)
        map_data = {'frontiers': [(1, 0, 2)]}
        result = det.detect_from_map(map_data, (0, 0, 0))
        assert len(result) == 0

    def test_validation(self):
        with pytest.raises(ValueError):
            FrontierDetector(min_size=0)
        with pytest.raises(ValueError):
            FrontierDetector(cluster_radius=-1)

    def test_distance_calculation(self):
        det = FrontierDetector(min_size=1)
        map_data = {'frontiers': [(10, 0, 3)]}
        result = det.detect_from_map(map_data, (0, 0, 0))
        assert len(result) == 1
        assert abs(result[0].distance - 10.44) < 0.1


class TestFrontierEvaluator:
    def test_evaluate_empty(self):
        ev = FrontierEvaluator()
        result = ev.evaluate([])
        assert result == []

    def test_evaluate_ranking(self):
        ev = FrontierEvaluator(info_weight=1.0, dist_weight=0.5)
        frontiers = [
            Frontier(position=(10, 0, 3), size=10, info_gain=10, distance=10),
            Frontier(position=(2, 0, 3), size=5, info_gain=5, distance=2),
        ]
        ranked = ev.evaluate(frontiers)
        assert ranked[0].score >= ranked[1].score

    def test_evaluate_info_gain_priority(self):
        ev = FrontierEvaluator(info_weight=2.0, dist_weight=0.1)
        frontiers = [
            Frontier(position=(10, 0, 3), size=100, info_gain=100, distance=10),
            Frontier(position=(2, 0, 3), size=1, info_gain=1, distance=2),
        ]
        ranked = ev.evaluate(frontiers)
        assert ranked[0].info_gain > ranked[1].info_gain

    def test_record_visit(self):
        ev = FrontierEvaluator(revisit_penalty=1.0)
        ev.record_visit((5, 5, 3))
        ev.record_visit((5, 5, 3))
        frontiers = [
            Frontier(position=(5, 5, 3), size=10, info_gain=10, distance=1),
            Frontier(position=(20, 20, 3), size=10, info_gain=10, distance=5),
        ]
        ranked = ev.evaluate(frontiers)
        assert ranked[0].position != (5, 5, 3)

    def test_all_same_metrics(self):
        ev = FrontierEvaluator()
        frontiers = [
            Frontier(position=(1, 0, 3), size=5, info_gain=5, distance=5),
            Frontier(position=(2, 0, 3), size=5, info_gain=5, distance=5),
        ]
        ranked = ev.evaluate(frontiers)
        assert len(ranked) == 2


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
