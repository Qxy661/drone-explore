"""Tests for explorer.py — frontier exploration decision engine."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from drone_explore.explorer import FrontierDetector, FrontierEvaluator, Frontier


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
        map_data = {
            'frontiers': [(1, 0, 2)]  # single point, below min_size
        }
        result = det.detect_from_map(map_data, (0, 0, 0))
        assert len(result) == 0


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
        # Closer frontier with moderate info gain should score well
        assert ranked[0].score >= ranked[1].score

    def test_evaluate_info_gain_priority(self):
        ev = FrontierEvaluator(info_weight=2.0, dist_weight=0.1)
        frontiers = [
            Frontier(position=(10, 0, 3), size=100, info_gain=100, distance=10),
            Frontier(position=(2, 0, 3), size=1, info_gain=1, distance=2),
        ]
        ranked = ev.evaluate(frontiers)
        # High info gain should win despite being farther
        assert ranked[0].info_gain > ranked[1].info_gain

    def test_record_visit(self):
        ev = FrontierEvaluator(revisit_penalty=1.0)
        ev.record_visit((5, 5, 3))
        ev.record_visit((5, 5, 3))
        # Same region visited twice — high penalty
        frontiers = [
            Frontier(position=(5, 5, 3), size=10, info_gain=10, distance=1),
            Frontier(position=(20, 20, 3), size=10, info_gain=10, distance=5),
        ]
        ranked = ev.evaluate(frontiers)
        # Unvisited frontier should rank higher despite being farther
        assert ranked[0].position != (5, 5, 3)


if __name__ == '__main__':
    import pytest
    pytest.main([__file__, '-v'])
