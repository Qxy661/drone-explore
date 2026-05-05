"""Shared type definitions and constants for drone_explore."""
from typing import List, Tuple

# 3D point types
Point3D = Tuple[float, float, float]
Path = List[Point3D]

# Grid coordinate type
GridCoord = Tuple[int, int, int]

# Occupancy states
OCCUPIED = 1
FREE = -1
UNKNOWN = 0

# Default topic names
TOPIC_MAP = '/explore/map'
TOPIC_FRONTIERS = '/explore/frontiers'
TOPIC_TARGET = '/explore/target'
TOPIC_PATH = '/explore/path'
TOPIC_DRONE_STATE = '/explore/drone_state'
TOPIC_EXPLORER_STATE = '/explore/explorer_state'
TOPIC_OBSTACLES = '/explore/obstacles'
TOPIC_POINTCLOUD = '/drone/pointcloud'
TOPIC_POINTCLOUD_JSON = '/drone/pointcloud_json'
TOPIC_POINTCLOUD_PROCESSED = '/drone/pointcloud_processed'
