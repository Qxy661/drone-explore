"""3D Occupancy Grid Mapping using octree-based probabilistic model.

References:
  [10] Hornung et al., "OctoMap: An Efficient Probabilistic 3D Mapping
       Framework Based on Octrees", Autonomous Robots, 2013.
  [9]  Oleynikova et al., "Voxblox: Incremental 3D Euclidean Signed
       Distance Fields for On-Board MAV Planning", IROS 2017.

Implements a simplified OctoMap-style 3D occupancy grid in pure Python.
Each voxel stores a log-odds probability of being occupied.
"""
import json
import math
from typing import Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2

GridCoord = Tuple[int, int, int]


class OccupancyGrid3D:
    """3D occupancy grid with log-odds probabilistic update.

    Based on OctoMap's probabilistic occupancy model:
      P(occupied | z) = 1 - 1/(1 + exp(l))
    where l is the log-odds value stored per voxel.
    """

    def __init__(self, resolution: float = 0.2,
                 size_x: float = 50.0, size_y: float = 50.0,
                 size_z: float = 10.0,
                 prob_hit: float = 0.7, prob_miss: float = 0.4,
                 clamp_min: float = 0.12, clamp_max: float = 0.97,
                 threshold: float = 0.5):
        self.res = resolution
        self.size_x = size_x
        self.size_y = size_y
        self.size_z = size_z

        # Grid dimensions in voxels
        self.nx = int(2 * size_x / resolution)
        self.ny = int(2 * size_y / resolution)
        self.nz = int(size_z / resolution)

        # Origin (grid center at ground level)
        self.origin_x = -size_x
        self.origin_y = -size_y
        self.origin_z = 0.0

        # Log-odds grid (0 = unknown)
        self.grid = np.zeros((self.nx, self.ny, self.nz), dtype=np.float32)

        # Pre-compute log-odds updates (OctoMap model)
        self.l_occ = math.log(prob_hit / (1.0 - prob_hit))
        self.l_free = math.log(prob_miss / (1.0 - prob_miss))
        self.l_min = math.log(clamp_min / (1.0 - clamp_min))
        self.l_max = math.log(clamp_max / (1.0 - clamp_max))

        self.threshold = threshold
        self.update_count = 0

    def world_to_grid(self, x: float, y: float, z: float) -> Optional[GridCoord]:
        """Convert world coordinates to grid indices."""
        gx = int((x - self.origin_x) / self.res)
        gy = int((y - self.origin_y) / self.res)
        gz = int((z - self.origin_z) / self.res)
        if 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz:
            return (gx, gy, gz)
        return None

    def grid_to_world(self, gx: int, gy: int, gz: int) -> Tuple[float, float, float]:
        """Convert grid indices to world coordinates (voxel center)."""
        x = gx * self.res + self.origin_x + self.res / 2
        y = gy * self.res + self.origin_y + self.res / 2
        z = gz * self.res + self.origin_z + self.res / 2
        return (x, y, z)

    def is_occupied(self, gx: int, gy: int, gz: int) -> bool:
        """Check if a voxel is occupied."""
        if 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz:
            return self.grid[gx, gy, gz] > self._log_odds_threshold()
        return False

    def is_free(self, gx: int, gy: int, gz: int) -> bool:
        """Check if a voxel is free."""
        if 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz:
            return self.grid[gx, gy, gz] < -self._log_odds_threshold()
        return False

    def is_unknown(self, gx: int, gy: int, gz: int) -> bool:
        """Check if a voxel is unknown."""
        if 0 <= gx < self.nx and 0 <= gy < self.ny and 0 <= gz < self.nz:
            return abs(self.grid[gx, gy, gz]) <= self._log_odds_threshold()
        return True

    def _log_odds_threshold(self) -> float:
        return math.log(self.threshold / (1.0 - self.threshold))

    def update_point(self, x: float, y: float, z: float, occupied: bool):
        """Update a single voxel's log-odds value."""
        coord = self.world_to_grid(x, y, z)
        if coord is None:
            return
        gx, gy, gz = coord
        update = self.l_occ if occupied else self.l_free
        self.grid[gx, gy, gz] = np.clip(
            self.grid[gx, gy, gz] + update, self.l_min, self.l_max)

    def update_ray(self, ox: float, oy: float, oz: float,
                   ex: float, ey: float, ez: float):
        """Raycasting update: mark voxels along ray as free, endpoint as occupied.

        This is the core OctoMap update: for each sensor reading, all voxels
        between the sensor origin and the measured point are marked free,
        while the endpoint voxel is marked occupied.
        """
        # Mark endpoint as occupied
        self.update_point(ex, ey, ez, occupied=True)

        # Ray marching from origin to endpoint, marking as free
        dx, dy, dz = ex - ox, ey - oy, ez - oz
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        if dist < 1e-6:
            return

        steps = max(int(dist / self.res), 1)
        for i in range(steps):
            t = i / steps
            x = ox + t * dx
            y = oy + t * dy
            z = oz + t * dz
            coord = self.world_to_grid(x, y, z)
            if coord:
                self.update_point(x, y, z, occupied=False)

        self.update_count += 1

    def update_pointcloud(self, points: np.ndarray, origin: Tuple[float, float, float]):
        """Update map from a point cloud with sensor origin.

        Args:
            points: (N, 3) array of measured points in world frame
            origin: (x, y, z) sensor position
        """
        for pt in points:
            self.update_ray(origin[0], origin[1], origin[2],
                            pt[0], pt[1], pt[2])

    def get_frontiers(self) -> list:
        """Detect frontier voxels: free voxels adjacent to unknown space.

        Frontier detection follows Yamauchi (1997) extended to 3D:
        A voxel is a frontier if it is free AND has at least one unknown neighbor.
        """
        frontiers = []
        # Check a subset for performance (every other voxel)
        step = 2
        for gx in range(0, self.nx, step):
            for gy in range(0, self.ny, step):
                for gz in range(0, self.nz, step):
                    if not self.is_free(gx, gy, gz):
                        continue
                    # Check 6-connected neighbors for unknown
                    for dx, dy, dz in [(1,0,0),(-1,0,0),(0,1,0),
                                       (0,-1,0),(0,0,1),(0,0,-1)]:
                        nx, ny, nz = gx+dx, gy+dy, gz+dz
                        if self.is_unknown(nx, ny, nz):
                            frontiers.append(self.grid_to_world(gx, gy, gz))
                            break
        return frontiers

    def get_occupied_voxels(self) -> list:
        """Get all occupied voxel positions for visualization."""
        occupied = []
        xs, ys, zs = np.where(self.grid > self._log_odds_threshold())
        for gx, gy, gz in zip(xs, ys, zs):
            occupied.append(self.grid_to_world(int(gx), int(gy), int(gz)))
        return occupied

    def to_json(self) -> str:
        """Serialize map state for visualization."""
        occupied = self.get_occupied_voxels()
        frontiers = self.get_frontiers()
        # Subsample for performance
        max_voxels = 2000
        if len(occupied) > max_voxels:
            indices = np.random.choice(len(occupied), max_voxels, replace=False)
            occupied = [occupied[i] for i in indices]
        return json.dumps({
            'occupied': occupied,
            'frontiers': frontiers,
            'resolution': self.res,
            'update_count': self.update_count,
        })


class Mapper3DNode(Node):
    """ROS2 node for 3D occupancy grid mapping.

    Subscribes to point cloud data and maintains a probabilistic 3D map.
    Publishes map state for exploration and visualization.
    """

    def __init__(self):
        super().__init__('mapper_3d')

        # Parameters
        self.declare_parameter('map_resolution', 0.2)
        self.declare_parameter('map_size_x', 50.0)
        self.declare_parameter('map_size_y', 50.0)
        self.declare_parameter('map_size_z', 10.0)
        self.declare_parameter('prob_hit', 0.7)
        self.declare_parameter('prob_miss', 0.4)
        self.declare_parameter('clamp_min', 0.12)
        self.declare_parameter('clamp_max', 0.97)
        self.declare_parameter('occupancy_threshold', 0.5)

        # Create occupancy grid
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

        # Subscribers
        self.create_subscription(
            PointCloud2, '/drone/pointcloud', self._pointcloud_cb, 10)
        # For testing: accept simulated point cloud as JSON
        self.create_subscription(
            String, '/drone/pointcloud_json', self._json_pointcloud_cb, 10)

        # Publishers
        self.map_pub = self.create_publisher(String, '/explore/map', 10)
        self.frontier_pub = self.create_publisher(String, '/explore/frontiers', 10)

        # Publish map state periodically
        self.create_timer(1.0, self._publish_map)

        self.get_logger().info(
            f'Mapper3D started: {self.grid.nx}x{self.grid.ny}x{self.grid.nz} '
            f'grid, resolution={self.grid.res}m')

    def _pointcloud_cb(self, msg: PointCloud2):
        """Process PointCloud2 message."""
        points = []
        for p in pc2.read_points(msg, skip_nans=True):
            points.append([p[0], p[1], p[2]])
        if points:
            pts = np.array(points)
            origin = (0.0, 0.0, 0.0)  # TODO: get from TF
            self.grid.update_pointcloud(pts, origin)

    def _json_pointcloud_cb(self, msg: String):
        """Process simulated point cloud from JSON (for testing)."""
        try:
            data = json.loads(msg.data)
            points = np.array(data['points'])
            origin = tuple(data.get('origin', [0, 0, 0]))
            self.grid.update_pointcloud(points, origin)
        except (json.JSONDecodeError, KeyError) as e:
            self.get_logger().warn(f'Failed to parse pointcloud: {e}')

    def _publish_map(self):
        """Publish current map state."""
        msg = String()
        msg.data = self.grid.to_json()
        self.map_pub.publish(msg)

        # Publish frontiers separately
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
