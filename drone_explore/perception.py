"""Depth Camera Perception — point cloud processing and obstacle detection.

References:
  [9] Oleynikova et al., "Voxblox: Incremental 3D ESDF for On-Board
      MAV Planning", IROS 2017.

Handles point cloud filtering, ground segmentation, and obstacle clustering.
"""
import json
import math
from typing import List, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def voxel_downsample(points: np.ndarray, voxel_size: float) -> np.ndarray:
    """Voxel grid downsampling.

    Divides space into voxels and keeps one point per voxel (centroid).
    """
    if len(points) == 0:
        return points

    # Quantize to voxel grid
    indices = np.floor(points / voxel_size).astype(int)

    # Use dictionary to keep unique voxels
    seen = {}
    for i, idx in enumerate(indices):
        key = (idx[0], idx[1], idx[2])
        if key not in seen:
            seen[key] = []
        seen[key].append(i)

    # Compute centroid for each voxel
    result = []
    for indices_list in seen.values():
        result.append(np.mean(points[indices_list], axis=0))

    return np.array(result)


def remove_ground(points: np.ndarray, height_threshold: float = 0.2,
                  ground_z: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """Ground plane segmentation using height threshold.

    Simple approach: points below ground_z + threshold are ground.
    """
    if len(points) == 0:
        return points, np.array([]).reshape(0, 3)

    ground_mask = points[:, 2] < (ground_z + height_threshold)
    non_ground = points[~ground_mask]
    ground = points[ground_mask]
    return non_ground, ground


def dbscan_cluster(points: np.ndarray, eps: float = 0.5,
                   min_points: int = 10) -> List[np.ndarray]:
    """Simple DBSCAN clustering for obstacle detection.

    Groups nearby points into clusters representing individual obstacles.
    """
    if len(points) == 0:
        return []

    n = len(points)
    labels = -np.ones(n, dtype=int)
    cluster_id = 0

    for i in range(n):
        if labels[i] != -1:
            continue

        # Find neighbors
        neighbors = []
        for j in range(n):
            if i == j:
                continue
            d = np.sqrt(np.sum((points[i] - points[j])**2))
            if d < eps:
                neighbors.append(j)

        if len(neighbors) < min_points:
            continue

        # Start new cluster
        labels[i] = cluster_id
        seed_set = list(neighbors)

        idx = 0
        while idx < len(seed_set):
            q = seed_set[idx]
            if labels[q] == -1:
                labels[q] = cluster_id
            elif labels[q] != -1:
                idx += 1
                continue

            # Find neighbors of q
            q_neighbors = []
            for j in range(n):
                if j == q:
                    continue
                d = np.sqrt(np.sum((points[q] - points[j])**2))
                if d < eps:
                    q_neighbors.append(j)

            if len(q_neighbors) >= min_points:
                for nb in q_neighbors:
                    if labels[nb] == -1:
                        seed_set.append(nb)

            idx += 1

        cluster_id += 1

    # Extract clusters
    clusters = []
    for cid in range(cluster_id):
        mask = labels == cid
        if np.sum(mask) > 0:
            clusters.append(points[mask])

    return clusters


class Obstacle:
    """Detected obstacle with position and size."""

    def __init__(self, points: np.ndarray):
        self.points = points
        self.centroid = np.mean(points, axis=0)
        self.bbox_min = np.min(points, axis=0)
        self.bbox_max = np.max(points, axis=0)
        self.size = self.bbox_max - self.bbox_min
        self.volume = np.prod(self.size)

    def to_dict(self) -> dict:
        return {
            'centroid': self.centroid.tolist(),
            'size': self.size.tolist(),
            'volume': float(self.volume),
            'num_points': len(self.points),
        }


class PerceptionNode(Node):
    """ROS2 node for depth camera perception.

    Processes raw point clouds:
      1. Voxel downsampling
      2. Ground removal
      3. Obstacle clustering (DBSCAN)
    Publishes processed data for mapper and planner.
    """

    def __init__(self):
        super().__init__('perception')

        # Parameters
        self.declare_parameter('voxel_downsample_size', 0.05)
        self.declare_parameter('ground_threshold', 0.2)
        self.declare_parameter('dbscan_eps', 0.5)
        self.declare_parameter('dbscan_min_points', 10)

        self.voxel_size = self.get_parameter('voxel_downsample_size').value
        self.ground_thresh = self.get_parameter('ground_threshold').value
        self.dbscan_eps = self.get_parameter('dbscan_eps').value
        self.dbscan_min = self.get_parameter('dbscan_min_points').value

        # State
        self.drone_pos = (0.0, 0.0, 0.0)

        # Subscribers
        self.create_subscription(String, '/drone/pointcloud_json',
                                 self._pointcloud_cb, 10)
        self.create_subscription(String, '/explore/drone_state',
                                 self._drone_cb, 10)

        # Publishers
        self.obstacle_pub = self.create_publisher(String, '/explore/obstacles', 10)
        self.processed_pub = self.create_publisher(String, '/drone/pointcloud_processed', 10)

        self.get_logger().info('Perception started')

    def _drone_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            pos = data.get('position', [0, 0, 0])
            self.drone_pos = (pos[0], pos[1], pos[2])
        except json.JSONDecodeError:
            pass

    def _pointcloud_cb(self, msg: String):
        """Process incoming point cloud."""
        try:
            data = json.loads(msg.data)
            points = np.array(data['points'])
        except (json.JSONDecodeError, KeyError):
            return

        if len(points) < 10:
            return

        # 1. Voxel downsampling
        points = voxel_downsample(points, self.voxel_size)

        # 2. Ground removal
        non_ground, ground = remove_ground(points, self.ground_thresh)

        # 3. Obstacle clustering
        obstacles = []
        if len(non_ground) >= self.dbscan_min:
            clusters = dbscan_cluster(non_ground, self.dbscan_eps, self.dbscan_min)
            for cluster in clusters:
                obs = Obstacle(cluster)
                obstacles.append(obs)

        # Publish processed points for mapper
        all_points = non_ground.tolist()
        processed_msg = String()
        processed_msg.data = json.dumps({
            'points': all_points,
            'origin': list(self.drone_pos),
        })
        self.processed_pub.publish(processed_msg)

        # Publish obstacle detections
        obs_msg = String()
        obs_msg.data = json.dumps({
            'obstacles': [o.to_dict() for o in obstacles],
            'num_ground_points': len(ground),
            'num_obstacle_points': len(non_ground),
        })
        self.obstacle_pub.publish(obs_msg)

        if obstacles:
            self.get_logger().info(
                f'Perception: {len(obstacles)} obstacles detected, '
                f'{len(ground)} ground points removed')


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
