#!/usr/bin/env python3
"""
Simulated 2D lidar, to test the navigation on the PC without the robot.

Publishes /scan (frame `laser`, 360 points, 10 Hz) by raycasting the walls of an imaginary
flat, from the position of the laser in the frame `odom`: with the simulated base
(use_mock_hardware:=true), the scan follows the moves of the robot, and slam_toolbox builds a
map of the flat. The robot starts at (0, 0) in a flat of 8 x 6 m: 3 rooms with doors, and a
piece of furniture.

    ros2 launch modelidar modelidar.launch.py use_mock_hardware:=true gui:=false
    ros2 run modelidar fake_lidar
    ros2 launch modelidar navigation.launch.py explore:=true

Not for the real robot: it would publish a second /scan next to the one of the lidar.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

# Walls (x1, y1, x2, y2) in odom (m)
WALLS = [
    (-1, -2, 7, -2), (7, -2, 7, 4), (7, 4, -1, 4), (-1, 4, -1, -2),   # outside
    (3, -2, 3, 0.5), (3, 1.5, 3, 4),                                   # wall with a door
    (3, 1.0, 5.0, 1.0), (6.0, 1.0, 7, 1.0),                            # second wall, door
    (1.0, 2.5, 1.6, 2.5), (1.6, 2.5, 1.6, 3.1),                        # furniture
    (1.6, 3.1, 1.0, 3.1), (1.0, 3.1, 1.0, 2.5),
]
POINTS = 360
RANGE_MIN = 0.15  # m
RANGE_MAX = 12.0  # m
NOISE = 0.01      # m, standard deviation


class FakeLidar(Node):
    """Raycast WALLS from the TF odom -> laser."""

    def __init__(self):
        super().__init__('fake_lidar')
        self.frame = self.declare_parameter('frame_id', 'laser').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.walls = np.array(WALLS, dtype=float)
        self.angles = -math.pi + np.arange(POINTS) * 2 * math.pi / POINTS
        self.create_timer(0.1, self.publish_scan)

    def publish_scan(self):
        try:
            t = self.tf_buffer.lookup_transform('odom', self.frame, Time())
        except TransformException:
            return  # base not started yet
        px, py = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        # Intersection of each ray (N) with each wall (M): ray distance t, position u on the wall
        dx, dy = np.cos(self.angles + yaw), np.sin(self.angles + yaw)   # (N,)
        x1, y1, x2, y2 = self.walls.T                                      # (M,)
        ex, ey = x2 - x1, y2 - y1
        den = dx[:, None] * ey[None] - dy[:, None] * ex[None]              # (N, M)
        wx, wy = x1[None] - px, y1[None] - py
        with np.errstate(divide='ignore', invalid='ignore'):
            dist = (wx * ey[None] - wy * ex[None]) / den
            u = (wx * dy[:, None] - wy * dx[:, None]) / den
        hit = (np.abs(den) > 1e-9) & (dist > 0) & (u >= 0) & (u <= 1)
        ranges = np.where(hit, dist, np.inf).min(axis=1)
        ranges = ranges + np.random.normal(0, NOISE, POINTS)
        ranges[ranges > RANGE_MAX] = np.inf

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.angle_min = -math.pi
        msg.angle_increment = 2 * math.pi / POINTS
        msg.angle_max = msg.angle_min + (POINTS - 1) * msg.angle_increment
        msg.range_min = RANGE_MIN
        msg.range_max = RANGE_MAX
        msg.scan_time = 0.1
        msg.ranges = ranges.astype(float).tolist()
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
