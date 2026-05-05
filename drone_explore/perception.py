"""Backward-compatible shim — import from drone_explore.core and drone_explore.nodes."""
from drone_explore.core.perception import (
    voxel_downsample, remove_ground, dbscan_cluster, Obstacle,
)
from drone_explore.nodes.perception_node import PerceptionNode, main

__all__ = ['voxel_downsample', 'remove_ground', 'dbscan_cluster',
           'Obstacle', 'PerceptionNode', 'main']
