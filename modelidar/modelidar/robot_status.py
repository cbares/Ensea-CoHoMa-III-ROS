#!/usr/bin/env python3
"""
State of the robot for status displays (robot-display, rqt_robot_monitor...).

    /diagnostics  diagnostic_msgs/DiagnosticArray, 1 Hz: one status per subsystem
                  lidar   /scan received, rate
                  motors  /joint_states received (board answering, hardware active)
                  imu     /imu/data_raw received, rate
                  camera  /camera/camera_info received, rate
    /robot_mode   std_msgs/String, 1 Hz and on change (12 characters at most):
                  E-STOP, NO BOARD, EXPLORE, RETURN, WAYPOINTS, TELEOP, AUTO, IDLE

Only the arrival of the messages is counted (raw subscriptions, not decoded): cheap even
for /scan. The battery is not measured on this robot: no /battery_state.
"""

import json
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import CameraInfo, Imu, JointState, LaserScan
from std_msgs.msg import Bool, String

# name, topic, type, minimal rate (Hz) below which the subsystem is in WARN
SENSORS = [
    ('lidar', '/scan', LaserScan, 5.0),
    ('motors', '/joint_states', JointState, 10.0),
    ('imu', '/imu/data_raw', Imu, 5.0),
    ('camera', '/camera/camera_info', CameraInfo, 5.0),
]
WINDOW = 2.0       # s: rate measured over this window; nothing in it: ERROR
TELEOP_RECENT = 1.0  # s: a teleop / navigation command younger than this sets the mode


class Rate:
    """Arrival times of a topic over the last WINDOW seconds."""

    def __init__(self):
        self.stamps = []

    def tick(self, _msg=None):
        self.stamps.append(time.monotonic())

    def rate(self, now):
        self.stamps = [t for t in self.stamps if now - t <= WINDOW]
        return len(self.stamps) / WINDOW


class RobotStatus(Node):
    """Publish /diagnostics and /robot_mode from the topics of the robot."""

    def __init__(self):
        super().__init__('robot_status')
        self.rates = {}
        for name, topic, msg_type, _ in SENSORS:
            self.rates[name] = Rate()
            self.create_subscription(
                msg_type, topic, self.rates[name].tick, qos_profile_sensor_data, raw=True)

        self.e_stop = False
        self.explore = ''
        self.waypoints = ''
        self.last_teleop = -1e9
        self.last_nav = -1e9
        self.create_subscription(Bool, '/e_stop', self.on_e_stop, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/explore/status', self.on_explore, latched)
        self.create_subscription(String, '/waypoints/status', self.on_waypoints, latched)
        for topic in ('/joy_teleop/cmd_vel', '/keyboard_teleop/cmd_vel'):
            self.create_subscription(TwistStamped, topic, self.on_teleop, 10, raw=True)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_nav, 10, raw=True)

        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.mode_pub = self.create_publisher(String, '/robot_mode', latched)
        self.mode = None
        self.create_timer(1.0, self.publish)

    # --- inputs ------------------------------------------------------------------------

    def on_e_stop(self, msg):
        self.e_stop = msg.data
        self.publish_mode()

    def on_explore(self, msg):
        self.explore = msg.data
        self.publish_mode()

    def on_waypoints(self, msg):
        try:
            self.waypoints = json.loads(msg.data).get('state', '')
        except ValueError:
            self.waypoints = ''
        self.publish_mode()

    def on_teleop(self, _msg):
        self.last_teleop = time.monotonic()

    def on_nav(self, _msg):
        self.last_nav = time.monotonic()

    # --- outputs -----------------------------------------------------------------------

    def current_mode(self, now):
        if self.e_stop:
            return 'E-STOP'
        if self.rates['motors'].rate(now) == 0:
            return 'NO BOARD'
        if self.explore == 'exploring':
            return 'EXPLORE'
        if self.explore == 'returning':
            return 'RETURN'
        if self.waypoints == 'running':
            return 'WAYPOINTS'
        if now - self.last_teleop < TELEOP_RECENT:
            return 'TELEOP'
        if now - self.last_nav < TELEOP_RECENT:
            return 'AUTO'
        return 'IDLE'

    def publish_mode(self):
        mode = self.current_mode(time.monotonic())
        if mode != self.mode:
            self.get_logger().info(f'Mode: {mode}')
        self.mode = mode
        self.mode_pub.publish(String(data=mode))

    def publish(self):
        now = time.monotonic()
        diag = DiagnosticArray()
        diag.header.stamp = self.get_clock().now().to_msg()
        for name, topic, _, min_rate in SENSORS:
            rate = self.rates[name].rate(now)
            status = DiagnosticStatus(name=name, hardware_id=topic)
            if rate == 0:
                status.level = DiagnosticStatus.ERROR
                status.message = f'no {topic}'
            elif rate < min_rate:
                status.level = DiagnosticStatus.WARN
                status.message = f'{rate:.1f} Hz (< {min_rate:.0f})'
            else:
                status.level = DiagnosticStatus.OK
                status.message = f'{rate:.1f} Hz'
            status.values = [KeyValue(key='rate_hz', value=f'{rate:.1f}')]
            diag.status.append(status)
        self.diag_pub.publish(diag)
        self.publish_mode()


def main(args=None):
    rclpy.init(args=args)
    node = RobotStatus()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
