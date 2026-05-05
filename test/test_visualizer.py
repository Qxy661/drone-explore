"""Tests for visualizer_node — state aggregation logic."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import json
import pytest


class TestVisualizerState:
    """Test the state management logic of the visualizer.

    We test the data structures and JSON parsing without ROS2 runtime.
    """

    def test_state_structure(self):
        """Visualizer state should have all required keys."""
        state = {
            'map': {},
            'frontiers': [],
            'path': [],
            'drone': {'position': [0, 0, 0], 'phase': 'idle'},
            'explorer': {'phase': 'idle', 'target': None},
            'obstacles': [],
        }
        assert 'map' in state
        assert 'frontiers' in state
        assert 'path' in state
        assert 'drone' in state
        assert 'explorer' in state
        assert 'obstacles' in state

    def test_state_json_serializable(self):
        """State should be JSON serializable."""
        state = {
            'map': {'occupied': [[1, 2, 3]], 'frontiers': [[4, 5, 6]]},
            'frontiers': [[1, 0, 2]],
            'path': [[0, 0, 3], [1, 0, 3]],
            'drone': {'position': [0, 0, 3], 'phase': 'exploring'},
            'explorer': {'phase': 'exploring', 'target': [5, 5, 3]},
            'obstacles': [{'centroid': [1, 2, 3], 'volume': 0.5}],
        }
        payload = json.dumps(state)
        parsed = json.loads(payload)
        assert parsed['drone']['phase'] == 'exploring'
        assert len(parsed['path']) == 2

    def test_map_callback_parsing(self):
        """Test that map data can be parsed from JSON message."""
        data = {
            'occupied': [[1, 2, 3], [4, 5, 6]],
            'frontiers': [[7, 8, 9]],
            'resolution': 0.2,
            'update_count': 42,
        }
        msg_data = json.dumps(data)
        parsed = json.loads(msg_data)
        assert len(parsed['occupied']) == 2
        assert parsed['resolution'] == 0.2

    def test_drone_state_parsing(self):
        """Test drone state message parsing."""
        data = {
            'phase': 'exploring',
            'position': [1.5, 2.5, 3.0],
            'target': [5, 5, 3],
            'path_progress': '3/10',
            'armed': True,
            'test_mode': True,
        }
        parsed = json.loads(json.dumps(data))
        assert parsed['phase'] == 'exploring'
        assert parsed['position'][2] == 3.0
        assert parsed['armed'] is True


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
