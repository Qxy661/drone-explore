"""ROS2 node for 3D path planning.

Subscribes to exploration targets and map data.
Publishes planned paths for the flight controller.
"""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_explore.core.rrt_star import RRTStar3D
from drone_explore.core.path_smoothing import (
    smooth_path_bezier_3d, smooth_path_douglas_peucker_3d,
)
from drone_explore.types import (
    TOPIC_TARGET, TOPIC_MAP, TOPIC_DRONE_STATE, TOPIC_PATH,
)


class Planner3DNode(Node):
    """ROS2 wrapper around RRTStar3D + path smoothing."""

    def __init__(self):
        super().__init__('planner_3d')

        self.declare_parameter('planner_resolution', 0.5)
        self.declare_parameter('max_iterations', 5000)
        self.declare_parameter('step_size', 1.0)
        self.declare_parameter('goal_bias', 0.1)
        self.declare_parameter('goal_threshold', 1.0)
        self.declare_parameter('search_radius', 3.0)
        self.declare_parameter('smoothing_epsilon', 0.5)

        self.planner = RRTStar3D(
            resolution=self.get_parameter('planner_resolution').value,
            max_iterations=self.get_parameter('max_iterations').value,
            step_size=self.get_parameter('step_size').value,
            goal_bias=self.get_parameter('goal_bias').value,
            goal_threshold=self.get_parameter('goal_threshold').value,
            search_radius=self.get_parameter('search_radius').value,
        )
        self.smooth_eps = self.get_parameter('smoothing_epsilon').value

        self.drone_pos = (0.0, 0.0, 0.0)
        self.target_pos = None
        self.current_path = None
        self.map_occupied: set = set()

        self.create_subscription(String, TOPIC_TARGET, self._target_cb, 10)
        self.create_subscription(String, TOPIC_MAP, self._map_cb, 10)
        self.create_subscription(String, TOPIC_DRONE_STATE, self._drone_cb, 10)

        self.path_pub = self.create_publisher(String, TOPIC_PATH, 10)

        self.create_timer(2.0, self._plan_loop)

        self.get_logger().info('Planner3D started (RRT* + B-spline smoothing)')

    def _target_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.target_pos = tuple(data['target'])
        except (json.JSONDecodeError, KeyError):
            pass

    def _map_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.map_occupied = set()
            for v in data.get('occupied', []):
                self.map_occupied.add((round(v[0], 1), round(v[1], 1), round(v[2], 1)))
        except json.JSONDecodeError:
            pass

    def _drone_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            pos = data.get('position', [0, 0, 0])
            self.drone_pos = (pos[0], pos[1], pos[2])
        except json.JSONDecodeError:
            pass

    def _is_occupied(self, x: float, y: float, z: float) -> bool:
        key = (round(x, 1), round(y, 1), round(z, 1))
        return key in self.map_occupied

    def _plan_loop(self):
        if self.target_pos is None:
            return

        raw_path = self.planner.plan(self.drone_pos, self.target_pos,
                                     self._is_occupied)
        if raw_path is None:
            self.get_logger().warn('No path found to target!')
            return

        simplified = smooth_path_douglas_peucker_3d(raw_path, self.smooth_eps)
        smoothed = smooth_path_bezier_3d(simplified, num_points=30)
        self.current_path = smoothed

        msg = String()
        msg.data = json.dumps({
            'path': [list(p) for p in smoothed],
            'raw_length': len(raw_path),
            'smoothed_length': len(smoothed),
            'target': list(self.target_pos),
        })
        self.path_pub.publish(msg)

        self.get_logger().info(
            f'Path planned: {len(raw_path)} -> {len(smoothed)} waypoints '
            f'to ({self.target_pos[0]:.1f}, {self.target_pos[1]:.1f}, '
            f'{self.target_pos[2]:.1f})')


def main(args=None):
    rclpy.init(args=args)
    node = Planner3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
