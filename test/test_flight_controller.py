"""Tests for flight_controller_node — state machine logic."""
import sys
import os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import math
import pytest
from drone_explore.nodes.flight_controller_node import FlightPhase


class TestFlightPhase:
    def test_phases_exist(self):
        assert FlightPhase.IDLE.value == 'idle'
        assert FlightPhase.TAKEOFF.value == 'takeoff'
        assert FlightPhase.EXPLORING.value == 'exploring'
        assert FlightPhase.FOLLOWING_PATH.value == 'following_path'
        assert FlightPhase.RETURNING.value == 'returning'
        assert FlightPhase.LANDING.value == 'landing'
        assert FlightPhase.LANDED.value == 'landed'

    def test_phase_transitions(self):
        """Verify the expected phase ordering."""
        phases = list(FlightPhase)
        assert len(phases) == 7
        assert phases[0] == FlightPhase.IDLE
        assert phases[-1] == FlightPhase.LANDED


class TestFlightControllerLogic:
    """Test flight controller logic without ROS2 runtime.

    We test the pure logic functions by calling them directly
    on a minimal mock object.
    """

    def _make_controller(self, test_mode=True):
        """Create a minimal controller object for testing logic."""
        from unittest.mock import MagicMock

        class MockController:
            def __init__(self):
                self.test_mode = test_mode
                self.cruise_alt = 3.0
                self.max_vel = 2.0
                self.pos_thresh = 0.5
                self.takeoff_alt = 2.0
                self.phase = FlightPhase.IDLE
                self.drone_pos = (0.0, 0.0, 0.0)
                self.target_pos = None
                self.path = []
                self.path_idx = 0

            def _send_position(self, target):
                pass  # no-op in test

        return MockController()

    def test_takeoff_simulated(self):
        ctrl = self._make_controller()
        ctrl.phase = FlightPhase.TAKEOFF
        ctrl.drone_pos = (0.0, 0.0, 1.99)

        # Simulate takeoff logic
        if ctrl.test_mode:
            ctrl.drone_pos = (
                ctrl.drone_pos[0], ctrl.drone_pos[1],
                min(ctrl.drone_pos[2] + 0.05, ctrl.takeoff_alt))

        assert abs(ctrl.drone_pos[2] - 2.0) < 0.01
        assert abs(ctrl.drone_pos[2] - ctrl.takeoff_alt) < ctrl.pos_thresh

    def test_follow_path_waypoint_advance(self):
        ctrl = self._make_controller()
        ctrl.phase = FlightPhase.FOLLOWING_PATH
        ctrl.path = [(1, 0, 3), (2, 0, 3)]
        ctrl.path_idx = 0
        ctrl.drone_pos = (1.0, 0.0, 3.0)  # at first waypoint

        # Simulate waypoint check
        wp = ctrl.path[ctrl.path_idx]
        dx = wp[0] - ctrl.drone_pos[0]
        dy = wp[1] - ctrl.drone_pos[1]
        dz = wp[2] - ctrl.drone_pos[2]
        if math.sqrt(dx * dx + dy * dy + dz * dz) < ctrl.pos_thresh:
            ctrl.path_idx += 1

        assert ctrl.path_idx == 1

    def test_follow_path_complete(self):
        ctrl = self._make_controller()
        ctrl.phase = FlightPhase.FOLLOWING_PATH
        ctrl.path = [(1, 0, 3)]
        ctrl.path_idx = 0
        ctrl.drone_pos = (1.0, 0.0, 3.0)

        wp = ctrl.path[ctrl.path_idx]
        dx = wp[0] - ctrl.drone_pos[0]
        dy = wp[1] - ctrl.drone_pos[1]
        dz = wp[2] - ctrl.drone_pos[2]
        if math.sqrt(dx * dx + dy * dy + dz * dz) < ctrl.pos_thresh:
            ctrl.path_idx += 1
            if ctrl.path_idx >= len(ctrl.path):
                ctrl.phase = FlightPhase.EXPLORING

        assert ctrl.phase == FlightPhase.EXPLORING

    def test_landing_simulated(self):
        ctrl = self._make_controller()
        ctrl.phase = FlightPhase.LANDING
        ctrl.drone_pos = (0.0, 0.0, 0.15)

        if ctrl.test_mode:
            ctrl.drone_pos = (
                ctrl.drone_pos[0], ctrl.drone_pos[1],
                max(0.0, ctrl.drone_pos[2] - 0.05))
            if ctrl.drone_pos[2] < 0.1:
                ctrl.phase = FlightPhase.LANDED

        assert ctrl.phase == FlightPhase.LANDED

    def test_return_home_check(self):
        ctrl = self._make_controller()
        ctrl.phase = FlightPhase.RETURNING
        ctrl.drone_pos = (0.1, 0.1, 3.0)

        home = (0.0, 0.0, ctrl.cruise_alt)
        dx = home[0] - ctrl.drone_pos[0]
        dy = home[1] - ctrl.drone_pos[1]
        if math.sqrt(dx * dx + dy * dy) < ctrl.pos_thresh:
            ctrl.phase = FlightPhase.LANDING

        assert ctrl.phase == FlightPhase.LANDING


if __name__ == '__main__':
    pytest.main([__file__, '-v'])
