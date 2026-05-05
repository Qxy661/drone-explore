"""3D Path Planning with RRT* and B-spline smoothing.

References:
  [2] Zhou et al., "EGO-Planner: An ESDF-free Gradient-based Local
      Planner for Quadrotors", IEEE RA-L 2020. arXiv:2008.08835
  [3] Zhou et al., "Robust and Efficient Quadrotor Trajectory
      Generation for Fast Autonomous Flight", IEEE RA-L 2019.
  [6] Wang et al., "Geometrically Constrained Trajectory Optimization
      for Multicopters (GCOPTER)", IEEE T-RO 2022.

Implements 3D RRT* for global path planning with B-spline path smoothing.
Designed for integration with occupancy grid maps from mapper_3d.
"""
import json
import math
import random
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

Path = List[Tuple[float, float, float]]


class RRTStar3D:
    """RRT* planner for 3D occupancy grid maps.

    Extended from the 2D RRT* in drone-nav/path_planner.py to 3D space.
    Uses sampling-based planning with rewiring for asymptotic optimality.
    """

    def __init__(self, resolution: float = 0.5, max_iterations: int = 5000,
                 step_size: float = 1.0, goal_bias: float = 0.1,
                 goal_threshold: float = 1.0, search_radius: float = 3.0,
                 seed: int = None):
        self.res = resolution
        self.max_iter = max_iterations
        self.step_size = step_size
        self.goal_bias = goal_bias
        self.goal_thresh = goal_threshold
        self.search_radius = search_radius
        self._rng = random.Random(seed)

    def plan(self, start: Tuple[float, float, float],
             goal: Tuple[float, float, float],
             is_occupied_fn) -> Optional[Path]:
        """Plan a 3D path from start to goal.

        Args:
            start: (x, y, z) start position
            goal: (x, y, z) goal position
            is_occupied_fn: callable(x, y, z) -> bool for collision checking

        Returns:
            List of (x, y, z) waypoints or None if no path found
        """
        tree = [start]
        parent = {0: -1}
        cost = {0: 0.0}
        best_goal_idx = None
        best_goal_cost = float('inf')

        for _ in range(self.max_iter):
            # Sample: goal bias or random
            if self._rng.random() < self.goal_bias:
                rand = goal
            else:
                rand = (
                    self._rng.uniform(-30, 30),
                    self._rng.uniform(-30, 30),
                    self._rng.uniform(0.5, 8.0),
                )

            # Nearest node
            min_d, ni = float('inf'), 0
            for i, nd in enumerate(tree):
                d = self._dist(nd, rand)
                if d < min_d:
                    min_d, ni = d, i

            # Steer
            new = self._steer(tree[ni], rand)

            # Collision check
            if not self._collision_free(tree[ni], new, is_occupied_fn):
                continue

            # RRT* rewiring: find best parent among nearby nodes
            near = self._near(tree, new)
            best_pi = ni
            best_c = cost[ni] + self._dist(tree[ni], new)

            for qi in near:
                c = cost[qi] + self._dist(tree[qi], new)
                if c < best_c and self._collision_free(tree[qi], new, is_occupied_fn):
                    best_pi = qi
                    best_c = c

            # Add node
            idx = len(tree)
            tree.append(new)
            parent[idx] = best_pi
            cost[idx] = best_c

            # Rewire nearby nodes through new node
            for qi in near:
                pc = cost[idx] + self._dist(new, tree[qi])
                if pc < cost[qi] and self._collision_free(new, tree[qi], is_occupied_fn):
                    parent[qi] = idx
                    cost[qi] = pc

            # Check goal
            dg = self._dist(new, goal)
            if dg <= self.goal_thresh:
                tc = cost[idx] + dg
                if tc < best_goal_cost:
                    best_goal_cost = tc
                    best_goal_idx = idx

        # Reconstruct path
        if best_goal_idx is not None:
            path = [goal]
            j = best_goal_idx
            while j != -1:
                path.append(tree[j])
                j = parent[j]
            path.reverse()
            return path
        return None

    def _dist(self, a, b):
        return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2)

    def _steer(self, fr, to):
        dx, dy, dz = to[0]-fr[0], to[1]-fr[1], to[2]-fr[2]
        d = math.sqrt(dx*dx + dy*dy + dz*dz)
        if d <= self.step_size:
            return to
        r = self.step_size / d
        return (fr[0]+dx*r, fr[1]+dy*r, fr[2]+dz*r)

    def _near(self, tree, point):
        n = len(tree)
        d = 3  # dimension
        gamma = 2.0 * math.sqrt(1.0 + 1.0 / d)
        r = min(self.search_radius,
                gamma * (math.log(n + 1) / (n + 1)) ** (1.0 / d))
        r = max(r, self.step_size)
        return [i for i, nd in enumerate(tree) if self._dist(nd, point) <= r]

    def _collision_free(self, p1, p2, is_occupied_fn) -> bool:
        """Check if path between two points is collision-free.

        Uses ray marching through the occupancy grid.
        """
        dx, dy, dz = p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        if dist < 1e-6:
            return True
        steps = max(int(dist / self.res * 2), 1)
        for i in range(steps + 1):
            t = i / steps
            x, y, z = p1[0]+t*dx, p1[1]+t*dy, p1[2]+t*dz
            if is_occupied_fn(x, y, z):
                return False
        return True


def smooth_path_bezier_3d(path: Path, num_points: int = 50) -> Path:
    """Cubic Bezier curve smoothing for 3D paths.

    Uses Catmull-Rom to Bezier conversion (same approach as
    drone-nav/path_planner.py smooth_path_bezier, extended to 3D).

    Reference: Fast-Planner [3] uses B-spline optimization.
    We use Catmull-Rom interpolation as a simpler alternative.
    """
    if len(path) < 2:
        return list(path)
    if len(path) == 2:
        return list(path)

    result = []
    for i in range(len(path) - 1):
        p0 = path[max(0, i - 1)]
        p1 = path[i]
        p2 = path[min(len(path) - 1, i + 1)]
        p3 = path[min(len(path) - 1, i + 2)]

        # Catmull-Rom to Bezier control points
        cp1 = (p1[0] + (p2[0] - p0[0]) / 6.0,
               p1[1] + (p2[1] - p0[1]) / 6.0,
               p1[2] + (p2[2] - p0[2]) / 6.0)
        cp2 = (p2[0] - (p3[0] - p1[0]) / 6.0,
               p2[1] - (p3[1] - p1[1]) / 6.0,
               p2[2] - (p3[2] - p1[2]) / 6.0)

        steps = max(2, num_points // max(1, len(path) - 1))
        for j in range(steps):
            t = j / steps
            t2 = t * t
            t3 = t2 * t
            mt = 1 - t
            mt2 = mt * mt
            mt3 = mt2 * mt
            x = mt3*p1[0] + 3*mt2*t*cp1[0] + 3*mt*t2*cp2[0] + t3*p2[0]
            y = mt3*p1[1] + 3*mt2*t*cp1[1] + 3*mt*t2*cp2[1] + t3*p2[1]
            z = mt3*p1[2] + 3*mt2*t*cp1[2] + 3*mt*t2*cp2[2] + t3*p2[2]
            result.append((x, y, z))

    result.append(path[-1])
    return result


def smooth_path_douglas_peucker_3d(path: Path, epsilon: float = 0.5) -> Path:
    """Douglas-Peucker path simplification extended to 3D.

    Same algorithm as drone-nav/path_planner.py, extended to 3D coordinates.
    """
    if len(path) <= 2:
        return list(path)

    first, last = path[0], path[-1]
    max_dist = 0.0
    max_idx = 0
    for i in range(1, len(path) - 1):
        d = _point_line_distance_3d(path[i], first, last)
        if d > max_dist:
            max_dist = d
            max_idx = i

    if max_dist > epsilon:
        left = smooth_path_douglas_peucker_3d(path[:max_idx + 1], epsilon)
        right = smooth_path_douglas_peucker_3d(path[max_idx:], epsilon)
        return left[:-1] + right
    else:
        return [first, last]


def _point_line_distance_3d(point, line_start, line_end):
    """3D perpendicular distance from point to line segment."""
    px, py, pz = point
    ax, ay, az = line_start
    bx, by, bz = line_end
    dx, dy, dz = bx-ax, by-ay, bz-az
    if abs(dx) < 1e-9 and abs(dy) < 1e-9 and abs(dz) < 1e-9:
        return math.sqrt((px-ax)**2 + (py-ay)**2 + (pz-az)**2)
    t = max(0, min(1, ((px-ax)*dx + (py-ay)*dy + (pz-az)*dz) / (dx*dx + dy*dy + dz*dz)))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    proj_z = az + t * dz
    return math.sqrt((px-proj_x)**2 + (py-proj_y)**2 + (pz-proj_z)**2)


class Planner3DNode(Node):
    """ROS2 node for 3D path planning.

    Subscribes to exploration targets and map data.
    Publishes planned paths for the flight controller.
    """

    def __init__(self):
        super().__init__('planner_3d')

        # Parameters
        self.declare_parameter('planner_resolution', 0.5)
        self.declare_parameter('max_iterations', 5000)
        self.declare_parameter('step_size', 1.0)
        self.declare_parameter('goal_bias', 0.1)
        self.declare_parameter('goal_threshold', 1.0)
        self.declare_parameter('search_radius', 3.0)
        self.declare_parameter('smoothing_epsilon', 0.5)

        # RRT* planner
        self.planner = RRTStar3D(
            resolution=self.get_parameter('planner_resolution').value,
            max_iterations=self.get_parameter('max_iterations').value,
            step_size=self.get_parameter('step_size').value,
            goal_bias=self.get_parameter('goal_bias').value,
            goal_threshold=self.get_parameter('goal_threshold').value,
            search_radius=self.get_parameter('search_radius').value,
        )
        self.smooth_eps = self.get_parameter('smoothing_epsilon').value

        # State
        self.drone_pos = (0.0, 0.0, 0.0)
        self.target_pos = None
        self.current_path = None
        self.map_occupied = set()  # Simple occupied set for collision checking

        # Subscribers
        self.create_subscription(String, '/explore/target', self._target_cb, 10)
        self.create_subscription(String, '/explore/map', self._map_cb, 10)
        self.create_subscription(String, '/explore/drone_state', self._drone_cb, 10)

        # Publishers
        self.path_pub = self.create_publisher(String, '/explore/path', 10)

        # Planning loop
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
            # Store occupied voxels for collision checking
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
        """Check if a point is in an occupied voxel."""
        key = (round(x, 1), round(y, 1), round(z, 1))
        return key in self.map_occupied

    def _plan_loop(self):
        """Plan path from current position to exploration target."""
        if self.target_pos is None:
            return

        # Plan with RRT*
        raw_path = self.planner.plan(self.drone_pos, self.target_pos,
                                     self._is_occupied)

        if raw_path is None:
            self.get_logger().warn('No path found to target!')
            return

        # Smooth path
        simplified = smooth_path_douglas_peucker_3d(raw_path, self.smooth_eps)
        smoothed = smooth_path_bezier_3d(simplified, num_points=30)

        self.current_path = smoothed

        # Publish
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
