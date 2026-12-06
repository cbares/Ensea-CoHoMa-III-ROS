#!/usr/bin/env python3
"""
Hard iron calibration of the magnetometer (/imu/mag), for the Madgwick filter.

The motors, the battery and the metal parts of the robot add a constant field to the
Earth's one. When the robot turns on itself, the horizontal field it measures should
draw a circle centred on 0; this offset moves the circle. This node records /imu/mag
while the robot turns, fits a circle to the (x, y) points and prints its centre: the
mag_bias_x / mag_bias_y to put in config/imu_filter.yaml.

Robot flat, away from metal (desk legs, reinforced concrete floor...), the IMU running:

    ros2 run modelidar calibrate_magnetometer                       # turn the robot by hand
    ros2 run modelidar calibrate_magnetometer --ros-args -p rotate_speed:=0.5   # it turns itself

With rotate_speed, the node sends TwistStamped on /cmd_vel (through twist_mux): the robot
turns on the spot for `duration` seconds, at least two turns. /e_stop still stops it.

A ground robot only turns about z: mag_bias_z cannot be measured that way (it adds to the
vertical part of the Earth's field) and stays 0; it hardly changes the heading.
"""

import math

from geometry_msgs.msg import TwistStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import MagneticField

# Below this, the turns did not cover the circle: the fit is not reliable.
MIN_COVERAGE_DEG = 300.0
# Horizontal Earth field in France: about 21 µT.
EARTH_HORIZONTAL_FIELD = 21e-6


def fit_circle(x, y):
    """Least squares circle through (x, y): centre (cx, cy), radius, rms error."""
    # x² + y² = 2 cx x + 2 cy y + c, linear in (cx, cy, c)
    a = np.column_stack((2 * x, 2 * y, np.ones_like(x)))
    b = x * x + y * y
    (cx, cy, c), *_ = np.linalg.lstsq(a, b, rcond=None)
    radius = math.sqrt(max(c + cx * cx + cy * cy, 0.0))
    rms = float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - radius) ** 2)))
    return float(cx), float(cy), radius, rms


def coverage_deg(x, y, cx, cy):
    """Angle around the centre covered by the points, in degrees (360: whole circle)."""
    angles = np.sort(np.degrees(np.arctan2(y - cy, x - cx)))
    gaps = np.diff(np.concatenate((angles, [angles[0] + 360.0])))
    return 360.0 - float(gaps.max())


class MagnetometerCalibration(Node):
    """Record /imu/mag for `duration` seconds, optionally turning the robot."""

    def __init__(self):
        super().__init__('calibrate_magnetometer')
        self.duration = self.declare_parameter('duration', 60.0).value
        self.rotate_speed = self.declare_parameter('rotate_speed', 0.0).value  # rad/s, 0: by hand
        topic = self.declare_parameter('topic', '/imu/mag').value
        self.frame_id = self.declare_parameter('frame_id', 'base_footprint').value

        self.samples = []
        self.start = None
        self.done = False
        self.create_subscription(MagneticField, topic, self.on_field, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.on_timer)

        how = (f'the robot turns at {self.rotate_speed} rad/s' if self.rotate_speed
               else 'turn the robot on itself, slowly, at least two turns')
        self.get_logger().info(
            f'Waiting for {topic}... then {self.duration:.0f} s of recording: {how}.')

    def on_field(self, msg):
        if self.done:
            return
        if self.start is None:
            self.start = self.get_clock().now()
            self.get_logger().info('Recording.')
        self.samples.append((msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z))

    def elapsed(self):
        if self.start is None:
            return 0.0
        return (self.get_clock().now() - self.start).nanoseconds * 1e-9

    def send_rotation(self, speed):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self.frame_id
        cmd.twist.angular.z = speed
        self.cmd_pub.publish(cmd)

    def on_timer(self):
        if self.done or self.start is None:
            return
        if self.elapsed() < self.duration:
            if self.rotate_speed:
                self.send_rotation(self.rotate_speed)
            return
        self.done = True
        if self.rotate_speed:
            self.send_rotation(0.0)

    def stop(self):
        """Stop the robot (also on Ctrl-C)."""
        if self.rotate_speed:
            for _ in range(3):
                self.send_rotation(0.0)

    def report(self):
        if len(self.samples) < 20:
            self.get_logger().error(f'Only {len(self.samples)} samples: is /imu/mag published?')
            return
        data = np.array(self.samples)
        x, y, z = data[:, 0], data[:, 1], data[:, 2]
        cx, cy, radius, rms = fit_circle(x, y)
        coverage = coverage_deg(x, y, cx, cy)
        # Soft iron (not corrected by the Madgwick filter): the circle becomes an ellipse.
        r = np.hypot(x - cx, y - cy)
        ellipse = float(np.percentile(r, 95) / max(np.percentile(r, 5), 1e-12))

        log = self.get_logger()
        log.info(f'{len(self.samples)} samples, {coverage:.0f}° of the circle covered')
        log.info(f'Centre (hard iron): x = {cx * 1e6:.2f} µT, y = {cy * 1e6:.2f} µT')
        log.info(f'Horizontal field: {radius * 1e6:.2f} µT (France: about '
                 f'{EARTH_HORIZONTAL_FIELD * 1e6:.0f} µT), fit error {rms * 1e6:.2f} µT rms')
        log.info(f'Vertical field: {np.mean(z) * 1e6:.2f} µT (France: about -40 µT, '
                 'negative: it points down)')

        if coverage < MIN_COVERAGE_DEG:
            log.error(f'Only {coverage:.0f}° covered: turn at least one full turn, '
                      'and start again.')
            return
        if ellipse > 1.3:
            log.warn(f'The points draw an ellipse (ratio {ellipse:.2f}): strong soft iron, '
                     'the heading will stay a few degrees off. Move the IMU away from the '
                     'motors and the battery.')
        if rms > 0.1 * radius:
            log.warn('Scattered points: metal nearby, or the robot was not flat.')
        if not 0.5 < radius / EARTH_HORIZONTAL_FIELD < 2.0:
            log.warn('Horizontal field far from the Earth one: magnetic disturbance nearby?')

        print(f"""
# config/imu_filter.yaml, under ros__parameters:
    use_mag: true
    mag_bias_x: {cx:.4e}
    mag_bias_y: {cy:.4e}
    mag_bias_z: 0.0
""", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = MagnetometerCalibration()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.report()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
