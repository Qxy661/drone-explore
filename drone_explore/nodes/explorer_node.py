"""ROS2 node for frontier-based exploration decision making.

Subscribes to map and frontier data from mapper_3d.
Publishes exploration targets for planner_3d.
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_explore.core.frontier import FrontierDetector, FrontierEvaluator, ExplorationState
from drone_explore.types import (
    TOPIC_MAP, TOPIC_FRONTIERS, TOPIC_TARGET,
    TOPIC_DRONE_STATE, TOPIC_EXPLORER_STATE,
)


class ExplorerNode(Node):
    """ROS2 wrapper around FrontierDetector + FrontierEvaluator."""

    def __init__(self):
        super().__init__('explorer')

        self.declare_parameter('frontier_min_size', 5)
        self.declare_parameter('info_gain_weight', 1.0)
        self.declare_parameter('distance_weight', 0.5)
        self.declare_parameter('revisit_penalty', 0.3)
        self.declare_parameter('cruise_altitude', 3.0)

        self.cruise_alt = self.get_parameter('cruise_altitude').value

        self.detector = FrontierDetector(
            min_size=self.get_parameter('frontier_min_size').value)
        self.evaluator = FrontierEvaluator(
            info_weight=self.get_parameter('info_gain_weight').value,
            dist_weight=self.get_parameter('distance_weight').value,
            revisit_penalty=self.get_parameter('revisit_penalty').value)

        self.state = ExplorationState()
        self.drone_pos = (0.0, 0.0, 0.0)
        self.map_data: dict = {}

        self.create_subscription(String, TOPIC_MAP, self._map_cb, 10)
        self.create_subscription(String, TOPIC_FRONTIERS, self._frontier_cb, 10)
        self.create_subscription(String, TOPIC_DRONE_STATE, self._drone_cb, 10)

        self.target_pub = self.create_publisher(String, TOPIC_TARGET, 10)
        self.state_pub = self.create_publisher(String, TOPIC_EXPLORER_STATE, 10)

        self.create_timer(2.0, self._decision_loop)

        self.get_logger().info('Explorer started (frontier-based exploration)')

    def _map_cb(self, msg: String):
        try:
            self.map_data = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _frontier_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.map_data['frontiers'] = data.get('frontiers', [])
        except json.JSONDecodeError:
            pass

    def _drone_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            pos = data.get('position', [0, 0, 0])
            self.drone_pos = (pos[0], pos[1], pos[2])
        except json.JSONDecodeError:
            pass

    def _decision_loop(self):
        frontiers = self.detector.detect_from_map(self.map_data, self.drone_pos)

        if not frontiers:
            if self.state.phase == 'EXPLORING':
                self.get_logger().info('No frontiers found — exploration complete!')
                self.state.phase = 'DONE'
            self._publish_state()
            return

        ranked = self.evaluator.evaluate(frontiers)
        best = ranked[0]

        # Record visit if close to current target
        if self.state.phase == 'EXPLORING':
            tx, ty, tz = self.state.target
            dx = self.drone_pos[0] - tx
            dy = self.drone_pos[1] - ty
            dz = self.drone_pos[2] - tz
            if math.sqrt(dx * dx + dy * dy + dz * dz) < 3.0:
                self.evaluator.record_visit(self.state.target)

        self.state.target = best.position
        self.state.frontiers = ranked
        self.state.phase = 'EXPLORING'

        target_msg = String()
        target_msg.data = json.dumps({
            'target': list(best.position),
            'frontier_score': best.score,
            'frontier_size': best.size,
            'num_frontiers': len(ranked),
        })
        self.target_pub.publish(target_msg)

        self.get_logger().info(
            f'Target: ({best.position[0]:.1f}, {best.position[1]:.1f}, '
            f'{best.position[2]:.1f}) score={best.score:.2f} '
            f'size={best.size} [{len(ranked)} frontiers]')

        self._publish_state()

    def _publish_state(self):
        msg = String()
        msg.data = json.dumps({
            'phase': self.state.phase,
            'target': list(self.state.target),
            'num_frontiers': len(self.state.frontiers),
            'drone_pos': list(self.drone_pos),
        })
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
