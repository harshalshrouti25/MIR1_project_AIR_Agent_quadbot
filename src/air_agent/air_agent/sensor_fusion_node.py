#!/usr/bin/env python3
"""
sensor_fusion_node.py
AIR-Agent: Autonomous Indoor Robot with Agentic AI
Component: Agent 4 -- Sensor Fusion (occupancy grid + robot pose estimate)
Author: Harshal Shrouti | MSc Intelligent Robotics | University of Galway

Subscribes:
  /scan                       sensor_msgs/LaserScan       (10 Hz)
  /imu/data                   sensor_msgs/Imu             (100 Hz)
  /ultrasound/front           sensor_msgs/Range           (10 Hz)
  /ultrasound/rear            sensor_msgs/Range           (10 Hz)
  /odom                       nav_msgs/Odometry           (30 Hz)
  /detections                 std_msgs/String (JSON)      (~10 Hz)

Publishes:
  /map/occupancy_grid         nav_msgs/OccupancyGrid      (1 Hz)
  /robot/pose_estimate        geometry_msgs/PoseStamped   (10 Hz)
  /fusion/status              std_msgs/String (JSON)      (2 Hz)

Design notes:
  * Occupancy grid is a 100x100 numpy array at 0.1 m resolution covering
    [-5, +5] x [-5, +5] in world frame. Cells: 0=free, 100=occupied, -1=unknown
    (we initialise -1 and let LIDAR carve out free + occupied cells).
  * LIDAR rays are ray-cast via Bresenham from sensor cell to endpoint cell;
    cells along the ray go to FREE, the endpoint to OCCUPIED (unless the ray
    is at range_max which means "no return").
  * Pose: /odom is ground truth in sim. We still fuse IMU yaw via a simple
    complementary filter (alpha=0.98) so the same plumbing works when /odom
    is the noisier XGo BLE odom on real hardware.
  * Detections (Agent 2 JSON) are merely counted into fusion/status; the
    perception node has no depth, so we cannot place objects on the grid
    accurately. That's left for Phase 6 (depth from camera intrinsics +
    bbox bottom edge).
"""

import json
import math
import time
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan, Imu, Range
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #
def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract yaw (Z rotation) from a quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def bresenham(x0: int, y0: int, x1: int, y1: int):
    """Yield (x, y) cells along the line from (x0,y0) to (x1,y1) inclusive."""
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x, y = x0, y0
    while True:
        yield x, y
        if x == x1 and y == y1:
            return
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


# --------------------------------------------------------------------------- #
# Sensor fusion node
# --------------------------------------------------------------------------- #
class SensorFusionNode(Node):

    def __init__(self):
        super().__init__("sensor_fusion_node")

        # ------ Parameters ------
        self.declare_parameter("grid_size_cells", 100)        # 100 x 100
        self.declare_parameter("grid_resolution_m", 0.10)     # 10 cm / cell
        self.declare_parameter("grid_frame", "map")
        self.declare_parameter("pose_alpha", 0.98)            # comp. filter weight on odom yaw
        self.declare_parameter("map_publish_rate_hz", 1.0)
        self.declare_parameter("pose_publish_rate_hz", 10.0)
        self.declare_parameter("status_publish_rate_hz", 2.0)

        self.N    = int(self.get_parameter("grid_size_cells").value)
        self.res  = float(self.get_parameter("grid_resolution_m").value)
        self.grid_frame = self.get_parameter("grid_frame").value
        self.alpha = float(self.get_parameter("pose_alpha").value)

        # Origin is the world coordinate of cell (0,0).
        # We centre the grid on the world origin: bottom-left at (-N*res/2, -N*res/2).
        self.origin_x = -0.5 * self.N * self.res
        self.origin_y = -0.5 * self.N * self.res

        # Grid: int8 [-1=unknown, 0=free, 100=occupied]; start unknown.
        self.grid = -np.ones((self.N, self.N), dtype=np.int8)

        # ------ State ------
        self.last_scan:   Optional[LaserScan] = None
        self.last_imu:    Optional[Imu]       = None
        self.last_us_f:   Optional[Range]     = None
        self.last_us_r:   Optional[Range]     = None
        self.last_odom:   Optional[Odometry]  = None
        self.last_detections: list = []

        # Pose: estimate stored as (x, y, yaw); start at origin.
        self.est_x  = 0.0
        self.est_y  = 0.0
        self.est_yaw = 0.0
        self._last_imu_t: Optional[float] = None
        self._objects_in_map = 0

        # ------ Subscriptions ------
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Range, "/ultrasound/front", self._on_us_front, qos_profile_sensor_data)
        self.create_subscription(Range, "/ultrasound/rear",  self._on_us_rear,  qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(String, "/detections", self._on_detections, 10)

        # ------ Publishers ------
        self.pub_map    = self.create_publisher(OccupancyGrid, "/map/occupancy_grid", 1)
        self.pub_pose   = self.create_publisher(PoseStamped, "/robot/pose_estimate", 10)
        self.pub_status = self.create_publisher(String, "/fusion/status", 10)

        # ------ Timers ------
        self.create_timer(1.0 / float(self.get_parameter("map_publish_rate_hz").value),
                          self._publish_map)
        self.create_timer(1.0 / float(self.get_parameter("pose_publish_rate_hz").value),
                          self._publish_pose)
        self.create_timer(1.0 / float(self.get_parameter("status_publish_rate_hz").value),
                          self._publish_status)

        self.get_logger().info(
            f"sensor_fusion_node ready (grid={self.N}x{self.N} @ {self.res} m, "
            f"alpha={self.alpha})"
        )

    # ====================================================================== #
    # Callbacks
    # ====================================================================== #
    def _on_scan(self, msg: LaserScan) -> None:
        self.last_scan = msg
        self._integrate_scan(msg)

    def _on_imu(self, msg: Imu) -> None:
        self.last_imu = msg
        # Complementary filter on yaw: integrate omega_z, blend with odom yaw.
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_imu_t is not None and self.last_odom is not None:
            dt = max(0.0, now - self._last_imu_t)
            imu_pred = self.est_yaw + msg.angular_velocity.z * dt
            o = self.last_odom.pose.pose.orientation
            odom_yaw = quat_to_yaw(o.x, o.y, o.z, o.w)
            # alpha weights odom (trusted absolute), 1-alpha weights IMU drift.
            self.est_yaw = self.alpha * odom_yaw + (1.0 - self.alpha) * imu_pred
        self._last_imu_t = now

    def _on_us_front(self, msg: Range) -> None: self.last_us_f = msg
    def _on_us_rear(self,  msg: Range) -> None: self.last_us_r = msg

    def _on_odom(self, msg: Odometry) -> None:
        self.last_odom = msg
        # Positions: trust /odom directly (ground truth in sim, BLE-noisy real).
        self.est_x = msg.pose.pose.position.x
        self.est_y = msg.pose.pose.position.y
        # If no IMU yet, also seed yaw.
        if self.last_imu is None:
            o = msg.pose.pose.orientation
            self.est_yaw = quat_to_yaw(o.x, o.y, o.z, o.w)

    def _on_detections(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            self.last_detections = payload.get("detections", [])
            self._objects_in_map = len(self.last_detections)
        except Exception as e:
            self.get_logger().warn(f"bad detections JSON: {e}")

    # ====================================================================== #
    # Grid integration
    # ====================================================================== #
    def _world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        cx = int((x - self.origin_x) / self.res)
        cy = int((y - self.origin_y) / self.res)
        return cx, cy

    def _integrate_scan(self, scan: LaserScan) -> None:
        """Bresenham-ray-cast every scan ray into the occupancy grid."""
        # Sensor cell (assume LIDAR mounted near base_link; offset negligible).
        sx, sy = self._world_to_cell(self.est_x, self.est_y)
        if not (0 <= sx < self.N and 0 <= sy < self.N):
            return  # robot left the mapped area

        rmin, rmax = scan.range_min, scan.range_max
        angle = scan.angle_min
        for r in scan.ranges:
            if math.isnan(r) or math.isinf(r) or r < rmin:
                hit = False
                r_use = rmax
            elif r >= rmax:
                hit = False
                r_use = rmax
            else:
                hit = True
                r_use = r

            # Endpoint in WORLD frame (sensor yaw == robot yaw at z spin axis).
            wx = self.est_x + r_use * math.cos(self.est_yaw + angle)
            wy = self.est_y + r_use * math.sin(self.est_yaw + angle)
            ex, ey = self._world_to_cell(wx, wy)

            # Clip endpoint to grid bounds.
            ex_c = min(max(ex, 0), self.N - 1)
            ey_c = min(max(ey, 0), self.N - 1)

            # Walk the ray; mark free cells along the way.
            count = 0
            for cx, cy in bresenham(sx, sy, ex_c, ey_c):
                if 0 <= cx < self.N and 0 <= cy < self.N:
                    self.grid[cy, cx] = 0   # free
                count += 1
                if count > 2 * self.N:
                    break  # safety guard against pathological loops
            # Mark the endpoint occupied only if the ray actually hit something.
            if hit and 0 <= ex_c < self.N and 0 <= ey_c < self.N:
                self.grid[ey_c, ex_c] = 100

            angle += scan.angle_increment

    # ====================================================================== #
    # Publishers
    # ====================================================================== #
    def _publish_map(self) -> None:
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.grid_frame
        msg.info.resolution = self.res
        msg.info.width  = self.N
        msg.info.height = self.N
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        # OccupancyGrid.data is row-major from (0,0) at origin upward.
        msg.data = self.grid.flatten().tolist()
        self.pub_map.publish(msg)

    def _publish_pose(self) -> None:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.grid_frame
        msg.pose.position.x = self.est_x
        msg.pose.position.y = self.est_y
        msg.pose.position.z = 0.0
        half = 0.5 * self.est_yaw
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = math.sin(half)
        msg.pose.orientation.w = math.cos(half)
        self.pub_pose.publish(msg)

    def _publish_status(self) -> None:
        # Coverage = fraction of cells that are not -1 (unknown).
        known = int(np.count_nonzero(self.grid >= 0))
        cov_pct = 100.0 * known / (self.N * self.N)

        status = {
            "timestamp": self.get_clock().now().nanoseconds * 1e-9,
            "imu_active":   self.last_imu  is not None,
            "lidar_active": self.last_scan is not None,
            "odom_active":  self.last_odom is not None,
            "ultrasound_front_m": (
                round(float(self.last_us_f.range), 3)
                if self.last_us_f is not None else None
            ),
            "ultrasound_rear_m": (
                round(float(self.last_us_r.range), 3)
                if self.last_us_r is not None else None
            ),
            "robot_pose": {
                "x": round(self.est_x, 3),
                "y": round(self.est_y, 3),
                "yaw_deg": round(math.degrees(self.est_yaw), 2),
            },
            "objects_in_map": int(self._objects_in_map),
            "map_coverage_pct": round(cov_pct, 2),
        }
        self.pub_status.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
