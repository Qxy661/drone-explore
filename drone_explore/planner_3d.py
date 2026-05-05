"""Backward-compatible shim — import from drone_explore.core and drone_explore.nodes."""
from drone_explore.core.rrt_star import RRTStar3D
from drone_explore.core.path_smoothing import (
    smooth_path_bezier_3d, smooth_path_douglas_peucker_3d, _point_line_distance_3d,
)
from drone_explore.nodes.planner_node import Planner3DNode, main

__all__ = ['RRTStar3D', 'smooth_path_bezier_3d', 'smooth_path_douglas_peucker_3d',
           '_point_line_distance_3d', 'Planner3DNode', 'main']
