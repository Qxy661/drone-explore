"""ROS2 node for 3D occupancy grid mapping.

Subscribes to point cloud data, maintains a probabilistic 3D map,
and publishes map state and frontier detections.
"""
import json

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2

from drone_explore.core.occupancy_grid import OccupancyGrid3D
from drone_explore.types import TOPIC_MAP, TOPIC_FRONTIERS, TOPIC_POINTCLOUD, TOPIC_POINTCLOUD_JSON


class Mapper3DNode(Node):
    """ROS2 wrapper around OccupancyGrid3D."""

    def __init__(self):
        super().__init__('mapper_3d')

        self.declare_parameter('map_resolution', 0.2)
        self.declare_parameter('map_size_x', 50.0)
        self.declare_parameter('map_size_y', 50.0)
        self.declare_parameter('map_size_z', 10.0)
        self.declare_parameter('prob_hit', 0.7)
        self.declare_parameter('prob_miss', 0.4)
        self.declare_parameter('clamp_min', 0.12)
        self.declare_parameter('clamp_max', 0.97)
        self.declare_parameter('occupancy_threshold', 0.5)

        self.grid = OccupancyGrid3D(
            resolution=self.get_parameter('map_resolution').value,
            size_x=self.get_parameter('map_size_x').value,
            size_y=self.get_parameter('map_size_y').value,
            size_z=self.get_parameter('map_size_z').value,
            prob_hit=self.get_parameter('prob_hit').value,
            prob_miss=self.get_parameter('prob_miss').value,
            clamp_min=self.get_parameter('clamp_min').value,
            clamp_max=self.get_parameter('clamp_max').value,
            threshold=self.get_parameter('occupancy_threshold').value,
        )

        self.create_subscription(PointCloud2, TOPIC_POINTCLOUD,
                                 self._pointcloud_cb, 10)
        self.create_subscription(String, TOPIC_POINTCLOUD_JSON,
                                 self._json_pointcloud_cb, 10)

        self.map_pub = self.create_publisher(String, TOPIC_MAP, 10)
        self.frontier_pub = self.create_publisher(String, TOPIC_FRONTIERS, 10)

        self.create_timer(1.0, self._publish_map)

        self.get_logger().info(
            f'Mapper3D started: {self.grid.nx}x{self.grid.ny}x{self.grid.nz} '
            f'grid, resolution={self.grid.res}m')

    def _pointcloud_cb(self, msg: PointCloud2):
        points = []
        for p in pc2.read_points(msg, skip_nans=True):
            points.append([p[0], p[1], p[2]])
        if points:
            self.grid.update_pointcloud(np.array(points), (0.0, 0.0, 0.0))

    def _json_pointcloud_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            points = np.array(data['points'])
            origin = tuple(data.get('origin', [0, 0, 0]))
            self.grid.update_pointcloud(points, origin)
        except (json.JSONDecodeError, KeyError) as e:
            self.get_logger().warn(f'Failed to parse pointcloud: {e}')

    def _publish_map(self):
        map_msg = String()
        map_msg.data = self.grid.to_json()
        self.map_pub.publish(map_msg)

        frontiers = self.grid.get_frontiers()
        fmsg = String()
        fmsg.data = json.dumps({'frontiers': frontiers})
        self.frontier_pub.publish(fmsg)

        if self.grid.update_count % 10 == 0:
            self.get_logger().info(
                f'Map: {self.grid.update_count} updates, '
                f'{len(frontiers)} frontiers detected')


def main(args=None):
    rclpy.init(args=args)
    node = Mapper3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
