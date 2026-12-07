#!/usr/bin/env python3
"""
Automatic mapping: frontier exploration with Nav2.

A frontier is the limit between the known free space and the unknown, in the map of
slam_toolbox (/map). This node sends the robot (NavigateToPose) to the nearest frontier
large enough, chooses again when it is reached, explored meanwhile or unreachable, and
stops when no frontier is left. Then it goes back to its start point and, with
`save_map`, saves the map.

    ros2 launch modelidar navigation.launch.py explore:=true save_map:=/home/theseus/maps/home
    ros2 run modelidar explore --ros-args -p save_map:=/home/theseus/maps/home

Status on /explore/status (std_msgs/String): exploring, returning, done, failed.
Pause / resume: ros2 topic pub --once /explore/resume std_msgs/msg/Bool "data: false"
"""

import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy import ndimage
from slam_toolbox.srv import SaveMap, SerializePoseGraph
from std_msgs.msg import Bool, String

FREE_MAX = 25  # occupancy (0-100) below which a cell is free; -1: unknown


def find_frontiers(grid, min_size):
    """
    Frontier clusters of an occupancy grid (rows = y, columns = x).

    Returns a list of (cells, size): cells is an (n, 2) array of (row, col), size n.
    """
    free = (grid >= 0) & (grid < FREE_MAX)
    unknown = grid < 0
    # Free cells with an unknown 4-neighbour
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]
    frontier = free & near_unknown
    labels, count = ndimage.label(frontier, structure=np.ones((3, 3), dtype=bool))
    if count == 0:
        return []
    # Cells grouped by label in one pass: a real map has hundreds of small frontier
    # fragments (lidar noise), and one scan of the whole grid per label was too slow.
    cells = np.argwhere(labels > 0)
    cell_labels = labels[cells[:, 0], cells[:, 1]]
    order = np.argsort(cell_labels, kind='stable')
    sizes = np.bincount(cell_labels, minlength=count + 1)[1:]
    groups = np.split(cells[order], np.cumsum(sizes)[:-1])
    return [(group, len(group)) for group in groups if len(group) >= min_size]


class Explorer(Node):
    """Send the robot to the frontiers of the map until there is none."""

    def __init__(self):
        super().__init__('explore')
        self.min_frontier_size = self.declare_parameter('min_frontier_size', 8).value  # cells
        self.replan_period = self.declare_parameter('replan_period', 3.0).value  # s
        self.goal_timeout = self.declare_parameter('goal_timeout', 90.0).value  # s
        self.blacklist_radius = self.declare_parameter('blacklist_radius', 0.5).value  # m
        self.min_goal_distance = self.declare_parameter('min_goal_distance', 0.3).value  # m
        self.return_home = self.declare_parameter('return_home', True).value
        self.save_map = self.declare_parameter('save_map', '').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        # /robot_pose older than this (s): position unknown
        self.pose_max_age = self.declare_parameter('pose_max_age', 2.0).value
        # Rounds without frontier before declaring the map complete (the map is updated
        # every 2 s: a frontier may come back)
        self.done_rounds = self.declare_parameter('done_rounds', 3).value

        # Position from robot_pose_publisher (TF map -> base_footprint): a Python TF
        # listener would decode every /tf message, a quarter of a core of the Pi.
        self.pose = None
        self.pose_at = None
        self.create_subscription(PoseStamped, '/robot_pose', self.on_pose, 1)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(Bool, '/explore/resume', self.on_resume, 10)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/explore/status', status_qos)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.serialize = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.save_image = self.create_client(SaveMap, '/slam_toolbox/save_map')

        self.map = None
        self.start_pose = None
        self.goal = None          # (x, y) of the current frontier goal
        self.goal_handle = None
        self.goal_sent_at = None
        self.sending = False
        self.blacklist = []       # (x, y) of unreachable goals
        self.empty_rounds = 0
        self.paused = False
        self.state = None
        self.set_state('waiting')
        self.timer = self.create_timer(self.replan_period, self.step)

    # --- state -------------------------------------------------------------------------

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.get_logger().info(f'Exploration: {state}')
            self.status_pub.publish(String(data=state))

    def on_map(self, msg):
        self.map = msg

    def on_resume(self, msg):
        self.paused = not msg.data
        if self.paused:
            self.cancel_goal()
            self.set_state('paused')
        elif self.state == 'paused':
            self.set_state('exploring')

    def on_pose(self, msg):
        self.pose = msg.pose
        self.pose_at = self.now()

    def robot_pose(self):
        if self.pose is None or self.now() - self.pose_at > self.pose_max_age:
            return None
        q = self.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return self.pose.position.x, self.pose.position.y, yaw

    # --- main loop ---------------------------------------------------------------------

    def step(self):
        if self.state in ('done', 'failed', 'returning') or self.paused or self.sending:
            return
        pose = self.robot_pose()
        if self.map is None or pose is None:
            self.set_state('waiting')  # for /map and /robot_pose
            return
        if not self.nav.server_is_ready():
            self.set_state('waiting')  # for Nav2
            return
        if self.start_pose is None:
            self.start_pose = pose
        self.set_state('exploring')

        if self.goal is not None:
            if self.now() - self.goal_sent_at > self.goal_timeout:
                self.get_logger().warn(f'Goal {self.fmt(self.goal)} too long: given up')
                self.give_up_goal()
            elif self.goal_still_frontier():
                return  # keep going
            else:
                self.get_logger().info('Goal explored on the way: next frontier')
                self.cancel_goal()

        target = self.choose_frontier(pose)
        if target is None:
            self.empty_rounds += 1
            if self.empty_rounds >= self.done_rounds:
                self.finish()
            return
        self.empty_rounds = 0
        self.send_goal(target, pose)

    def choose_frontier(self, pose):
        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        best, best_cost = None, math.inf
        for cells, size in find_frontiers(grid, self.min_frontier_size):
            # Goal: the frontier cell nearest to the centre of the cluster
            centre = cells.mean(axis=0)
            row, col = cells[np.argmin(np.sum((cells - centre) ** 2, axis=1))]
            x = info.origin.position.x + (col + 0.5) * info.resolution
            y = info.origin.position.y + (row + 0.5) * info.resolution
            distance = math.hypot(x - pose[0], y - pose[1])
            if distance < self.min_goal_distance or self.blacklisted(x, y):
                continue
            # Nearest first, large frontiers preferred (1 m of frontier ~ 1 m closer)
            cost = distance - size * info.resolution
            if cost < best_cost:
                best, best_cost = (x, y), cost
        return best

    def goal_still_frontier(self):
        """Tell whether the goal cell is still on a frontier (free, next to the unknown)."""
        info = self.map.info
        col = int((self.goal[0] - info.origin.position.x) / info.resolution)
        row = int((self.goal[1] - info.origin.position.y) / info.resolution)
        if not (1 <= row < info.height - 1 and 1 <= col < info.width - 1):
            return True
        grid = np.array(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        around = grid[row - 2:row + 3, col - 2:col + 3]
        return bool((around < 0).any())

    def blacklisted(self, x, y):
        return any(math.hypot(x - bx, y - by) < self.blacklist_radius for bx, by in self.blacklist)

    # --- Nav2 --------------------------------------------------------------------------

    def send_goal(self, target, pose, done_callback=None):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = target[0], target[1]
        # Given heading (start pose), or facing the frontier from where the robot is
        if len(target) > 2:
            yaw = target[2]
        else:
            yaw = math.atan2(target[1] - pose[1], target[0] - pose[0])
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.get_logger().info(f'Goal {self.fmt(target)}')
        self.goal = target[:2]
        self.goal_sent_at = self.now()
        self.sending = True
        future = self.nav.send_goal_async(goal)
        future.add_done_callback(lambda f: self.on_goal_accepted(f, done_callback))

    def on_goal_accepted(self, future, done_callback):
        self.sending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Goal refused by Nav2')
            if done_callback is not None:  # going home
                self.end()
            else:
                self.give_up_goal()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: (done_callback or self.on_goal_done)(handle, f))

    def on_goal_done(self, handle, future):
        if handle is not self.goal_handle:
            return  # result of a goal replaced since
        status = future.result().status
        self.goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.goal = None
        elif status != GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(f'Goal {self.fmt(self.goal)} not reached: given up')
            self.give_up_goal()

    def give_up_goal(self):
        if self.goal is not None:
            self.blacklist.append(self.goal)
        self.cancel_goal()

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.goal = None

    # --- end ---------------------------------------------------------------------------

    def finish(self):
        self.get_logger().info('No frontier left: the map is complete')
        if self.return_home and self.start_pose is not None:
            self.set_state('returning')
            self.send_goal(self.start_pose, self.start_pose, self.on_home)
        else:
            self.end()

    def on_home(self, handle, future):
        if future.result().status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warn('Could not go back to the start point')
        self.end()

    def end(self):
        self.goal = None
        if self.save_map:
            self.save()
        self.set_state('done')

    def save(self):
        """Pose graph (for slam_mode:=localization) and image (.pgm/.yaml) of the map."""
        if self.serialize.wait_for_service(timeout_sec=5.0):
            self.serialize.call_async(SerializePoseGraph.Request(filename=self.save_map))
            self.get_logger().info(f'Map saved: {self.save_map}.posegraph/.data')
        else:
            self.get_logger().error('slam_toolbox/serialize_map unavailable: map not saved')
        if self.save_image.wait_for_service(timeout_sec=5.0):
            request = SaveMap.Request()
            request.name.data = self.save_map
            self.save_image.call_async(request)

    # --- helpers -----------------------------------------------------------------------

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def fmt(goal):
        return f'({goal[0]:.2f}, {goal[1]:.2f})' if goal else '-'


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cancel_goal()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
