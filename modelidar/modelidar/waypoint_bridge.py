#!/usr/bin/env python3
"""
Waypoints through topics, for rosbridge clients (web interface): simpler than an action.

    /waypoints/goal    nav_msgs/Path      poses to visit in order (frame map). A new path
                                          replaces the current one.
    /waypoints/cancel  std_msgs/Empty     stops the robot
    /waypoints/status  std_msgs/String    JSON, latched:
                       {"state": "idle|running|succeeded|failed|canceled",
                        "current": index of the waypoint in progress, "total": count,
                        "missed": indexes of the skipped waypoints}

It calls the FollowWaypoints action of Nav2 (waypoint_follower). The position of the robot
for the web page is on /robot_pose (robot_pose_publisher). Example with roslibjs:

    new ROSLIB.Topic({ros, name: '/waypoints/goal', messageType: 'nav_msgs/Path'})
      .publish({header: {frame_id: 'map'}, poses: [
        {pose: {position: {x: 1.0, y: 0.5, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}},
        {pose: {position: {x: 2.0, y: -1.0, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}}]});
"""

import json

from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String

CANCEL_SETTLE = 1.0  # s, between the end of a canceled path and the next one

RESULT_STATES = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_CANCELED: 'canceled',
    GoalStatus.STATUS_ABORTED: 'failed',
}


class WaypointBridge(Node):
    """Topics /waypoints/* <-> action follow_waypoints."""

    def __init__(self):
        super().__init__('waypoint_bridge')
        self.frame_id = self.declare_parameter('frame_id', 'map').value  # if the path has none
        self.client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self.create_subscription(Path, '/waypoints/goal', self.on_path, 10)
        self.create_subscription(Empty, '/waypoints/cancel', self.on_cancel, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/waypoints/status', latched)
        self.goal_handle = None
        self.sending = False  # goal sent, not yet accepted or refused
        self.next_goal = None  # newer path, sent once the current goal has ended
        self.cancel_requested = False  # /waypoints/cancel while a goal was being sent
        self.status = {'state': 'idle', 'current': 0, 'total': 0, 'missed': []}
        self.publish_status()

    def publish_status(self, **changes):
        self.status.update(changes)
        self.status_pub.publish(String(data=json.dumps(self.status)))

    def on_path(self, path):
        if not path.poses:
            self.get_logger().warn('Empty path: nothing to do')
            return
        if not self.client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('follow_waypoints unavailable: is Nav2 running?')
            self.publish_status(state='failed', current=0, total=len(path.poses), missed=[])
            return
        goal = FollowWaypoints.Goal()
        for pose in path.poses:
            if not pose.header.frame_id:
                pose.header.frame_id = path.header.frame_id or self.frame_id
            goal.poses.append(pose)
        self.get_logger().info(f'{len(goal.poses)} waypoints')
        self.publish_status(state='running', current=0, total=len(goal.poses), missed=[])
        # No preemption in waypoint_follower: a goal replacing a running one can leave it
        # stuck (Jazzy), every later goal then aborted at once. Cancel the running goal and
        # send the new one when its result has arrived.
        self.next_goal = goal
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        elif not self.sending:
            self.send_next()

    def send_next(self):
        goal, self.next_goal = self.next_goal, None
        if goal is None:
            return
        self.sending = True
        self.cancel_requested = False
        self.client.send_goal_async(goal, feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        self.sending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Waypoints refused by Nav2')
            self.publish_status(state='failed')
            self.send_next()
            return
        self.goal_handle = handle
        if self.next_goal is not None or self.cancel_requested:  # replaced or canceled meanwhile
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda f: self.on_result(handle, f))

    def on_feedback(self, feedback):
        current = feedback.feedback.current_waypoint
        if current != self.status['current']:
            self.publish_status(current=current)

    def on_result(self, handle, future):
        if handle is not self.goal_handle:
            return
        self.goal_handle = None
        if self.next_goal is not None:  # canceled for a newer path
            # waypoint_follower returns at once from a cancel, the result of its navigation
            # goal comes later and would be taken for the first waypoint of the next path
            # ("Failed to process waypoint 0"): wait for it before sending
            self.sending = True
            timer = None

            def later():
                timer.cancel()
                self.destroy_timer(timer)
                self.sending = False
                if self.next_goal is None:  # /waypoints/cancel meanwhile
                    self.publish_status(state='canceled')
                self.send_next()
            timer = self.create_timer(CANCEL_SETTLE, later)
            return
        answer = future.result()
        missed = [w.index for w in answer.result.missed_waypoints]
        state = RESULT_STATES.get(answer.status, 'failed')
        if state == 'succeeded' and missed:
            state = 'failed' if len(missed) == self.status['total'] else 'succeeded'
        self.get_logger().info(f'Waypoints: {state}, missed {missed}')
        self.publish_status(state=state, missed=missed)

    def on_cancel(self, _msg):
        self.next_goal = None
        self.cancel_requested = self.sending
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.get_logger().info('Waypoints canceled')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
