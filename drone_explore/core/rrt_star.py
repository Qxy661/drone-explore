"""3D RRT* path planner.

References:
  [2] Zhou et al., "EGO-Planner: An ESDF-free Gradient-based Local
      Planner for Quadrotors", IEEE RA-L 2020.
  [3] Zhou et al., "Robust and Efficient Quadrotor Trajectory
      Generation for Fast Autonomous Flight", IEEE RA-L 2019.

RRT* extends RRT with rewiring for asymptotic optimality.
Search radius adapts with tree size: r = min(R, gamma * (log(n+1)/(n+1))^(1/d)).
"""
import math
import random
from typing import Callable, List, Optional, Tuple

from drone_explore.types import Path, Point3D


class RRTStar3D:
    """RRT* planner for 3D occupancy grid maps.

    Sampling-based planning with goal bias, step-size control, and
    RRT* rewiring for path quality improvement.
    """

    def __init__(self, resolution: float = 0.5, max_iterations: int = 5000,
                 step_size: float = 1.0, goal_bias: float = 0.1,
                 goal_threshold: float = 1.0, search_radius: float = 3.0,
                 sample_range: Tuple[float, float, float] = (30.0, 30.0, 8.0),
                 seed: Optional[int] = None):
        if resolution <= 0:
            raise ValueError(f"resolution must be positive, got {resolution}")
        if max_iterations < 1:
            raise ValueError(f"max_iterations must be >= 1, got {max_iterations}")
        if step_size <= 0:
            raise ValueError(f"step_size must be positive, got {step_size}")

        self.res = resolution
        self.max_iter = max_iterations
        self.step_size = step_size
        self.goal_bias = goal_bias
        self.goal_thresh = goal_threshold
        self.search_radius = search_radius
        self.sample_range = sample_range
        self._rng = random.Random(seed)

    def plan(self, start: Point3D, goal: Point3D,
             is_occupied: Callable[[float, float, float], bool]) -> Optional[Path]:
        """Plan a 3D path from start to goal.

        Args:
            start: (x, y, z) start position
            goal: (x, y, z) goal position
            is_occupied: callable(x, y, z) -> bool for collision checking

        Returns:
            List of (x, y, z) waypoints or None if no path found
        """
        # Edge case: start == goal
        if self._dist(start, goal) <= self.goal_thresh:
            return [start, goal]

        tree: List[Point3D] = [start]
        parent = {0: -1}
        cost = {0: 0.0}
        best_goal_idx = None
        best_goal_cost = float('inf')

        sr = self.sample_range

        for _ in range(self.max_iter):
            # Sample: goal bias or random
            if self._rng.random() < self.goal_bias:
                rand = goal
            else:
                rand = (
                    self._rng.uniform(-sr[0], sr[0]),
                    self._rng.uniform(-sr[1], sr[1]),
                    self._rng.uniform(0.5, sr[2]),
                )

            # Nearest node (linear scan — fine for <10k nodes)
            min_d, ni = float('inf'), 0
            for i, nd in enumerate(tree):
                d = self._dist(nd, rand)
                if d < min_d:
                    min_d, ni = d, i

            # Steer
            new = self._steer(tree[ni], rand)

            # Collision check
            if not self._collision_free(tree[ni], new, is_occupied):
                continue

            # RRT* rewiring: find best parent among nearby nodes
            near = self._near(tree, new)
            best_pi = ni
            best_c = cost[ni] + self._dist(tree[ni], new)

            for qi in near:
                c = cost[qi] + self._dist(tree[qi], new)
                if c < best_c and self._collision_free(tree[qi], new, is_occupied):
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
                if pc < cost[qi] and self._collision_free(new, tree[qi], is_occupied):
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

    def _dist(self, a: Point3D, b: Point3D) -> float:
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

    def _steer(self, fr: Point3D, to: Point3D) -> Point3D:
        dx, dy, dz = to[0] - fr[0], to[1] - fr[1], to[2] - fr[2]
        d = math.sqrt(dx * dx + dy * dy + dz * dz)
        if d <= self.step_size:
            return to
        r = self.step_size / d
        return (fr[0] + dx * r, fr[1] + dy * r, fr[2] + dz * r)

    def _near(self, tree: List[Point3D], point: Point3D) -> List[int]:
        n = len(tree)
        d = 3  # dimension
        gamma = 2.0 * math.sqrt(1.0 + 1.0 / d)
        r = min(self.search_radius,
                gamma * (math.log(n + 1) / (n + 1)) ** (1.0 / d))
        r = max(r, self.step_size)
        return [i for i, nd in enumerate(tree) if self._dist(nd, point) <= r]

    def _collision_free(self, p1: Point3D, p2: Point3D,
                        is_occupied: Callable[[float, float, float], bool]) -> bool:
        """Check if path between two points is collision-free via ray marching."""
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-6:
            return True
        steps = max(int(dist / self.res * 2), 1)
        for i in range(steps + 1):
            t = i / steps
            x, y, z = p1[0] + t * dx, p1[1] + t * dy, p1[2] + t * dz
            if is_occupied(x, y, z):
                return False
        return True
