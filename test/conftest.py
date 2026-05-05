"""Shared test fixtures for drone_explore."""
import sys
import os

# Ensure drone_explore is importable without ROS2 setup
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
