"""ROS2 node for depth camera perception.

Processes raw point clouds: voxel downsampling → ground removal → obstacle clustering.
"""
import json

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_explore.core.perception import (
    voxel_downsample, remove_ground, dbscan_cluster, Obstacle,
)
from drone_explore.types import TOPIC_POINTCLOUD_JSON, TOPIC_DRONE_STATE, TOPIC_OBSTACLES


class PerceptionNode(Node):
    """ROS2 wrapper around perception pipeline."""

    def __init__(self):
        super().__init__('perception')

        self.declare_parameter('voxel_downsample_size', 0.05)
        self.declare_parameter('ground_threshold', 0.2)
        self.declare_parameter('dbscan_eps', 0.5)
        self.declare_parameter('dbscan_min_points', 10)

        self.voxel_size = self.get_parameter('voxel_downsample_size').value
        self.ground_thresh = self.get_parameter('ground_threshold').value
        self.dbscan_eps = self.get_parameter('dbscan_eps').value
        self.dbscan_min = self.get_parameter('dbscan_min_points').value

        self.drone_pos = (0.0, 0.0, 0.0)

        self.create_subscription(String, TOPIC_POINTCLOUD_JSON,
                                 self._pointcloud_cb, 10)
        self.create_subscription(String, TOPIC_DRONE_STATE,
                                 self._drone_cb, 10)

        self.obstacle_pub = self.create_publisher(String, TOPIC_OBSTACLES, 10)
        self.processed_pub = self.create_publisher(
            String, '/drone/pointcloud_processed', 10)

        self.get_logger().info('Perception started')

    def _drone_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            pos = data.get('position', [0, 0, 0])
            self.drone_pos = (pos[0], pos[1], pos[2])
        except json.JSONDecodeError:
            pass

    def _pointcloud_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            points = np.array(data['points'])
        except (json.JSONDecodeError, KeyError):
            return

        if len(points) < 10:
            return

        points = voxel_downsample(points, self.voxel_size)
        non_ground, ground = remove_ground(points, self.ground_thresh)

        obstacles = []
        if len(non_ground) >= self.dbscan_min:
            clusters = dbscan_cluster(non_ground, self.dbscan_eps, self.dbscan_min)
            for cluster in clusters:
                obstacles.append(Obstacle(cluster))

        processed_msg = String()
        processed_msg.data = json.dumps({
            'points': non_ground.tolist(),
            'origin': list(self.drone_pos),
        })
        self.processed_pub.publish(processed_msg)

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
