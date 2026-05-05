"""Frontier-based Exploration Decision Engine.

References:
  [1] Zhou et al., "FUEL: Fast UAV Exploration using Incremental Frontier
      Structure and Hierarchical Planning", IEEE RA-L 2021.
      arXiv:2010.11561
  [11] Bircher et al., "Receding Horizon Next-Best-View Planner for
       3D Exploration", 2016.
  [12] Delmerico et al., "Comparison of Volumetric Information Gain
       Metrics for Active 3D Object Reconstruction", 2018.

Implements frontier-based exploration with information gain evaluation.
The explorer detects frontiers (boundaries between known and unknown space),
evaluates each frontier by information gain and distance, and selects the
best frontier as the next exploration target.
"""
import json
import math
from dataclasses import dataclass, field
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


@dataclass
class Frontier:
    """A frontier point with evaluation metrics."""
    position: Tuple[float, float, float]
    size: int = 0               # Number of frontier voxels in cluster
    info_gain: float = 0.0      # Expected information gain
    distance: float = 0.0       # Distance from drone
    score: float = 0.0          # Combined evaluation score
    visited_count: int = 0      # How many times we've visited this area


@dataclass
class ExplorationState:
    """Current state of exploration."""
    phase: str = 'IDLE'         # IDLE, EXPLORING, RETURNING, DONE
    target: Tuple[float, float, float] = (0.0, 0.0, 3.0)
    frontiers: List[Frontier] = field(default_factory=list)
    explored_volume: float = 0.0
    total_volume: float = 0.0
    coverage: float = 0.0


class FrontierDetector:
    """Detect and cluster frontier points from map data.

    Following FUEL's approach, frontiers are free voxels adjacent to
    unknown space. We cluster nearby frontiers and evaluate each cluster.
    """

    def __init__(self, min_size: int = 5):
        self.min_size = min_size

    def detect_from_map(self, map_data: dict, drone_pos: Tuple[float, float, float]
                        ) -> List[Frontier]:
        """Detect frontiers from map data.

        Args:
            map_data: Map data from mapper_3d containing 'frontiers' list
            drone_pos: Current drone position for distance calculation

        Returns:
            List of Frontier objects with evaluated metrics
        """
        raw_frontiers = map_data.get('frontiers', [])
        if not raw_frontiers:
            return []

        # Cluster nearby frontiers using simple grid-based clustering
        clusters = self._cluster_frontiers(raw_frontiers, cluster_radius=2.0)

        # Evaluate each cluster
        frontiers = []
        for cluster in clusters:
            if len(cluster) < self.min_size:
                continue

            # Centroid of cluster
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            cz = sum(p[2] for p in cluster) / len(cluster)

            # Distance from drone
            dx = cx - drone_pos[0]
            dy = cy - drone_pos[1]
            dz = cz - drone_pos[2]
            dist = math.sqrt(dx*dx + dy*dy + dz*dz)

            # Information gain: proportional to cluster size
            # (more unknown voxels nearby = more information)
            info_gain = len(cluster)

            frontiers.append(Frontier(
                position=(cx, cy, cz),
                size=len(cluster),
                info_gain=info_gain,
                distance=dist,
            ))

        return frontiers

    def _cluster_frontiers(self, points: list, cluster_radius: float) -> list:
        """Simple grid-based clustering of frontier points."""
        if not points:
            return []

        clusters = []
        used = set()

        for i, pt in enumerate(points):
            if i in used:
                continue
            cluster = [pt]
            used.add(i)
            for j, other in enumerate(points):
                if j in used:
                    continue
                dx = pt[0] - other[0]
                dy = pt[1] - other[1]
                dz = pt[2] - other[2]
                if dx*dx + dy*dy + dz*dz < cluster_radius * cluster_radius:
                    cluster.append(other)
                    used.add(j)
            clusters.append(cluster)

        return clusters


class FrontierEvaluator:
    """Evaluate and rank frontiers for exploration target selection.

    Scoring follows a weighted combination:
      score = w_info * info_gain_norm + w_dist * (1 - dist_norm) - w_revisit * visit_penalty

    This balances information gain (explore new areas) with travel cost
    (prefer nearby targets) and revisit penalty (avoid going back).
    """

    def __init__(self, info_weight: float = 1.0, dist_weight: float = 0.5,
                 revisit_penalty: float = 0.3):
        self.w_info = info_weight
        self.w_dist = dist_weight
        self.w_revisit = revisit_penalty
        self.visit_history = {}  # region_key -> visit_count

    def evaluate(self, frontiers: List[Frontier]) -> List[Frontier]:
        """Score and rank frontiers."""
        if not frontiers:
            return frontiers

        # Normalize metrics
        max_info = max(f.info_gain for f in frontiers) or 1.0
        max_dist = max(f.distance for f in frontiers) or 1.0

        for f in frontiers:
            info_norm = f.info_gain / max_info
            dist_norm = f.distance / max_dist

            # Visit penalty: regions we've been to before get penalized
            region_key = self._region_key(f.position)
            visits = self.visit_history.get(region_key, 0)
            visit_penalty = visits * self.w_revisit

            f.score = (self.w_info * info_norm
                       + self.w_dist * (1.0 - dist_norm)
                       - visit_penalty)

        # Sort by score descending
        frontiers.sort(key=lambda f: f.score, reverse=True)
        return frontiers

    def record_visit(self, position: Tuple[float, float, float]):
        """Record that we visited a region."""
        key = self._region_key(position)
        self.visit_history[key] = self.visit_history.get(key, 0) + 1

    def _region_key(self, pos: Tuple[float, float, float]) -> str:
        """Discretize position into a region key for visit tracking."""
        return f"{int(pos[0]/5)}_{int(pos[1]/5)}_{int(pos[2]/5)}"


class ExplorerNode(Node):
    """ROS2 node for frontier-based exploration decision making.

    Subscribes to map and frontier data from mapper_3d.
    Publishes exploration targets for planner_3d.
    """

    def __init__(self):
        super().__init__('explorer')

        # Parameters
        self.declare_parameter('frontier_min_size', 5)
        self.declare_parameter('info_gain_weight', 1.0)
        self.declare_parameter('distance_weight', 0.5)
        self.declare_parameter('revisit_penalty', 0.3)
        self.declare_parameter('cruise_altitude', 3.0)

        self.cruise_alt = self.get_parameter('cruise_altitude').value

        # Components
        self.detector = FrontierDetector(
            min_size=self.get_parameter('frontier_min_size').value)
        self.evaluator = FrontierEvaluator(
            info_weight=self.get_parameter('info_gain_weight').value,
            dist_weight=self.get_parameter('distance_weight').value,
            revisit_penalty=self.get_parameter('revisit_penalty').value)

        # State
        self.state = ExplorationState()
        self.drone_pos = (0.0, 0.0, 0.0)
        self.map_data = {}

        # Subscribers
        self.create_subscription(String, '/explore/map', self._map_cb, 10)
        self.create_subscription(String, '/explore/frontiers', self._frontier_cb, 10)
        self.create_subscription(String, '/explore/drone_state', self._drone_cb, 10)

        # Publishers
        self.target_pub = self.create_publisher(String, '/explore/target', 10)
        self.state_pub = self.create_publisher(String, '/explore/explorer_state', 10)

        # Decision loop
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
            raw = data.get('frontiers', [])
            # Update map_data with latest frontiers
            self.map_data['frontiers'] = raw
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
        """Main exploration decision loop.

        1. Detect frontiers from current map
        2. Evaluate and rank frontiers
        3. Select best frontier as target
        4. Publish target for planner
        """
        # Detect frontiers
        frontiers = self.detector.detect_from_map(self.map_data, self.drone_pos)

        if not frontiers:
            if self.state.phase == 'EXPLORING':
                self.get_logger().info('No frontiers found — exploration complete!')
                self.state.phase = 'DONE'
            self._publish_state()
            return

        # Evaluate and select target
        ranked = self.evaluator.evaluate(frontiers)
        best = ranked[0]

        # Check if we're close enough to current target to record visit
        if self.state.phase == 'EXPLORING':
            tx, ty, tz = self.state.target
            dx = self.drone_pos[0] - tx
            dy = self.drone_pos[1] - ty
            dz = self.drone_pos[2] - tz
            if math.sqrt(dx*dx + dy*dy + dz*dz) < 3.0:
                self.evaluator.record_visit(self.state.target)

        # Update state
        self.state.target = best.position
        self.state.frontiers = ranked
        self.state.phase = 'EXPLORING'

        # Publish target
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
