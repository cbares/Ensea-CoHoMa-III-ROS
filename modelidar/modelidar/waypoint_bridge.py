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
    /robot_pose        geometry_msgs/PoseStamped  position of the robot in the map (TF
                                          map -> base_footprint, 5 Hz): a web page cannot
                                          follow /tf, too busy

It calls the FollowWaypoints action of Nav2 (waypoint_follower). Example with roslibjs:

    new ROSLIB.Topic({ros, name: '/waypoints/goal', messageType: 'nav_msgs/Path'})
      .publish({header: {frame_id: 'map'}, poses: [
        {pose: {position: {x: 1.0, y: 0.5, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}},
        {pose: {position: {x: 2.0, y: -1.0, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 1}}}]});
"""

import json

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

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
        self.status = {'state': 'idle', 'current': 0, 'total': 0, 'missed': []}
        self.publish_status()

        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 1)
        rate = self.declare_parameter('pose_rate', 5.0).value
        self.create_timer(1.0 / rate, self.publish_pose)

    def publish_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame_id, self.base_frame, Time())
        except TransformException:
            return  # no map yet
        msg = PoseStamped()
        msg.header = t.header
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = t.transform.translation.z
        msg.pose.orientation = t.transform.rotation
        self.pose_pub.publish(msg)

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
        # The new goal preempts the previous one in waypoint_follower
        self.client.send_goal_async(goal, feedback_callback=self.on_feedback) \
            .add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Waypoints refused by Nav2')
            self.publish_status(state='failed')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(handle, f))

    def on_feedback(self, feedback):
        current = feedback.feedback.current_waypoint
        if current != self.status['current']:
            self.publish_status(current=current)

    def on_result(self, handle, future):
        if handle is not self.goal_handle:
            return  # replaced by a newer path
        self.goal_handle = None
        answer = future.result()
        missed = [w.index for w in answer.result.missed_waypoints]
        state = RESULT_STATES.get(answer.status, 'failed')
        if state == 'succeeded' and missed:
            state = 'failed' if len(missed) == self.status['total'] else 'succeeded'
        self.get_logger().info(f'Waypoints: {state}, missed {missed}')
        self.publish_status(state=state, missed=missed)

    def on_cancel(self, _msg):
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
