"""Flight Controller — MAVROS interface for autonomous exploration.

References:
  [13] Fernandez-Cortizas et al., "Aerostack2: A software framework
       for developing multi-robot aerial systems", arXiv 2023.
  [14] Baca et al., "The MRS UAV System", JIRS 2021.

Handles drone state machine: takeoff → explore → return → land.
Publishes position commands via MAVROS or test mode topics.
"""
import json
import math
import time
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, TwistStamped

try:
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandBool, SetMode
    HAS_MAVROS = True
except ImportError:
    HAS_MAVROS = False


class FlightPhase(Enum):
    IDLE = 'idle'
    TAKEOFF = 'takeoff'
    EXPLORING = 'exploring'
    FOLLOWING_PATH = 'following_path'
    RETURNING = 'returning'
    LANDING = 'landing'
    LANDED = 'landed'


class FlightControllerNode(Node):
    """Flight controller with state machine and safety constraints.

    State machine:
      IDLE → TAKEOFF → EXPLORING → FOLLOWING_PATH → RETURNING → LANDING → LANDED

    In EXPLORING phase, waits for path from planner_3d and follows waypoints.
    In test mode, publishes to /explore/drone_state instead of MAVROS.
    """

    def __init__(self):
        super().__init__('flight_controller')

        # Parameters
        self.declare_parameter('test_mode', True)
        self.declare_parameter('cruise_altitude', 3.0)
        self.declare_parameter('max_velocity', 2.0)
        self.declare_parameter('max_tilt', 0.3)
        self.declare_parameter('position_threshold', 0.5)
        self.declare_parameter('takeoff_altitude', 2.0)

        self.test_mode = self.get_parameter('test_mode').value
        self.cruise_alt = self.get_parameter('cruise_altitude').value
        self.max_vel = self.get_parameter('max_velocity').value
        self.pos_thresh = self.get_parameter('position_threshold').value
        self.takeoff_alt = self.get_parameter('takeoff_altitude').value

        # State
        self.phase = FlightPhase.IDLE
        self.drone_pos = (0.0, 0.0, 0.0)
        self.target_pos = None
        self.path = []
        self.path_idx = 0
        self.fcu_connected = False
        self.armed = False

        # Subscribers
        self.create_subscription(String, '/explore/path', self._path_cb, 10)
        self.create_subscription(String, '/explore/target', self._target_cb, 10)

        if not self.test_mode and HAS_MAVROS:
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(State, '/mavros/state', self._state_cb, 10)
            self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                     self._pos_cb, qos)
            self.pos_pub = self.create_publisher(
                PoseStamped, '/mavros/setpoint_position/local', 10)
            self.vel_pub = self.create_publisher(
                TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
            self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
            self.mode_client = self.create_client(SetMode, '/mavros/set_mode')

        # Publishers
        self.state_pub = self.create_publisher(String, '/explore/drone_state', 10)

        # Control loop 10Hz
        self.create_timer(0.1, self._control_loop)

        mode_str = 'TEST' if self.test_mode else 'REAL'
        self.get_logger().info(f'FlightController started ({mode_str})')

    def _state_cb(self, msg):
        self.fcu_connected = msg.connected
        self.armed = msg.armed

    def _pos_cb(self, msg: PoseStamped):
        p = msg.pose.position
        self.drone_pos = (p.x, p.y, p.z)

    def _path_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.path = [tuple(p) for p in data.get('path', [])]
            self.path_idx = 0
            if self.path and self.phase == FlightPhase.EXPLORING:
                self.phase = FlightPhase.FOLLOWING_PATH
                self.get_logger().info(
                    f'Received path with {len(self.path)} waypoints')
        except json.JSONDecodeError:
            pass

    def _target_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.target_pos = tuple(data.get('target', [0, 0, self.cruise_alt]))
            if self.phase == FlightPhase.IDLE:
                self.phase = FlightPhase.TAKEOFF
        except json.JSONDecodeError:
            pass

    def _control_loop(self):
        """Main control loop — state machine execution."""
        if self.phase == FlightPhase.IDLE:
            self._publish_state()
            return

        elif self.phase == FlightPhase.TAKEOFF:
            self._do_takeoff()

        elif self.phase == FlightPhase.EXPLORING:
            # Wait for path from planner
            pass

        elif self.phase == FlightPhase.FOLLOWING_PATH:
            self._follow_path()

        elif self.phase == FlightPhase.RETURNING:
            self._return_home()

        elif self.phase == FlightPhase.LANDING:
            self._do_landing()

        elif self.phase == FlightPhase.LANDED:
            pass

        self._publish_state()

    def _do_takeoff(self):
        """Takeoff to cruise altitude."""
        target = (self.drone_pos[0], self.drone_pos[1], self.takeoff_alt)
        self._send_position(target)

        # In test mode, simulate altitude
        if self.test_mode:
            self.drone_pos = (
                self.drone_pos[0],
                self.drone_pos[1],
                min(self.drone_pos[2] + 0.05, self.takeoff_alt))

        # Check if reached takeoff altitude
        if abs(self.drone_pos[2] - self.takeoff_alt) < self.pos_thresh:
            self.phase = FlightPhase.EXPLORING
            self.get_logger().info(
                f'Takeoff complete at {self.drone_pos[2]:.1f}m')

    def _follow_path(self):
        """Follow planned path waypoints."""
        if not self.path or self.path_idx >= len(self.path):
            self.phase = FlightPhase.EXPLORING
            self.get_logger().info('Path complete, waiting for next path')
            return

        wp = self.path[self.path_idx]
        self._send_position(wp)

        # In test mode, simulate movement
        if self.test_mode:
            dx = wp[0] - self.drone_pos[0]
            dy = wp[1] - self.drone_pos[1]
            dz = wp[2] - self.drone_pos[2]
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)
            if dist > 0.1:
                speed = min(self.max_vel, dist)
                self.drone_pos = (
                    self.drone_pos[0] + dx/dist * speed * 0.1,
                    self.drone_pos[1] + dy/dist * speed * 0.1,
                    self.drone_pos[2] + dz/dist * speed * 0.1)

        # Check if reached waypoint
        dx = wp[0] - self.drone_pos[0]
        dy = wp[1] - self.drone_pos[1]
        dz = wp[2] - self.drone_pos[2]
        if math.sqrt(dx*dx + dy*dy + dz*dz) < self.pos_thresh:
            self.path_idx += 1
            if self.path_idx >= len(self.path):
                self.phase = FlightPhase.EXPLORING
                self.get_logger().info('Reached end of path')

    def _return_home(self):
        """Return to home position."""
        home = (0.0, 0.0, self.cruise_alt)
        self._send_position(home)

        dx = home[0] - self.drone_pos[0]
        dy = home[1] - self.drone_pos[1]
        if math.sqrt(dx*dx + dy*dy) < self.pos_thresh:
            self.phase = FlightPhase.LANDING
            self.get_logger().info('Reached home, landing')

    def _do_landing(self):
        """Land the drone."""
        if self.test_mode:
            self.drone_pos = (
                self.drone_pos[0], self.drone_pos[1],
                max(0, self.drone_pos[2] - 0.05))
            if self.drone_pos[2] < 0.1:
                self.phase = FlightPhase.LANDED
                self.get_logger().info('LANDED')
        else:
            if HAS_MAVROS:
                self._set_mode('LAND')

    def _send_position(self, target):
        """Send position command."""
        if not self.test_mode and HAS_MAVROS:
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(target[0])
            msg.pose.position.y = float(target[1])
            msg.pose.position.z = float(target[2])
            self.pos_pub.publish(msg)

    def _set_mode(self, mode):
        if HAS_MAVROS and self.mode_client.wait_for_service(timeout_sec=1.0):
            req = SetMode.Request()
            req.custom_mode = mode
            self.mode_client.call_async(req)

    def _publish_state(self):
        msg = String()
        msg.data = json.dumps({
            'phase': self.phase.value,
            'position': list(self.drone_pos),
            'target': list(self.target_pos) if self.target_pos else None,
            'path_progress': f'{self.path_idx}/{len(self.path)}' if self.path else '0/0',
            'armed': self.armed,
            'test_mode': self.test_mode,
        })
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FlightControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
