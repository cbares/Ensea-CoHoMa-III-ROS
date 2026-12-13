"""
Mapping and navigation: slam_toolbox + Nav2 + waypoints for rosbridge (+ exploration).

On top of modelidar.launch.py (base, odometry /odometry/filtered) and the lidar (/scan):

    ros2 launch modelidar navigation.launch.py                    # new map, goals from RViz
    ros2 launch modelidar navigation.launch.py explore:=true      # new map, automatic
    ros2 launch modelidar navigation.launch.py slam_mode:=localization map:=/home/theseus/maps/home

Settings: config/slam_toolbox.yaml, config/nav2_params.yaml. Velocity commands go to
/cmd_vel (TwistStamped), through twist_mux.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare

package_name = 'modelidar'

# Started (configure, activate) in this order by the lifecycle manager.
nav2_nodes = [
    'controller_server',
    'smoother_server',
    'planner_server',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
    'bt_navigator',
    'waypoint_follower',
]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            'slam_mode', default_value='mapping', choices=['mapping', 'localization'],
            description='mapping: build a new map. localization: localize in the map `map`.'),
        DeclareLaunchArgument(
            'map', default_value='',
            description='Map saved by slam_toolbox (serialize_map), without extension: '
            'needed with slam_mode:=localization.'),
        DeclareLaunchArgument(
            'explore', default_value='false',
            description='Explore automatically (frontiers) until the map is complete.'),
        DeclareLaunchArgument(
            'save_map', default_value='',
            description='With explore:=true: file (without extension) where the map is saved '
            'at the end of the exploration.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true with Gazebo (launch/gazebo.launch.py): time of /clock.'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            choices=['debug', 'info', 'warn', 'error', 'fatal']),
    ]
    slam_mode = LaunchConfiguration('slam_mode')
    map_file = LaunchConfiguration('map')
    explore = LaunchConfiguration('explore')
    save_map = LaunchConfiguration('save_map')
    log_level = LaunchConfiguration('log_level')
    log_args = ['--ros-args', '--log-level', log_level]

    config = FindPackageShare(package_name)
    nav2_params = PathJoinSubstitution([config, 'config', 'nav2_params.yaml'])
    slam_params = PathJoinSubstitution([config, 'config', 'slam_toolbox.yaml'])

    slam_toolbox = Node(
        package='slam_toolbox',
        executable=PythonExpression([
            "'localization_slam_toolbox_node' if '", slam_mode,
            "' == 'localization' else 'async_slam_toolbox_node'"]),
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {
            'mode': slam_mode,
            'map_file_name': map_file,
            'use_lifecycle_manager': True,  # started by lifecycle_manager_navigation
        }],
        arguments=log_args,
    )

    def nav2_node(package, executable, remappings=()):
        return Node(
            package=package, executable=executable, name=executable, output='screen',
            parameters=[nav2_params], arguments=log_args, remappings=list(remappings))

    nodes = [
        slam_toolbox,
        nav2_node('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_smoother', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_collision_monitor', 'collision_monitor'),
        nav2_node('nav2_bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower'),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=log_args,
            # bond_timeout 0: no heartbeat watch of the nodes (see bond_heartbeat_period below)
            parameters=[{
                'autostart': True,
                'node_names': ['slam_toolbox'] + nav2_nodes,
                'bond_timeout': 0.0,
            }],
        ),
        # /robot_pose (TF map -> base_footprint, 5 Hz) for explore and the web page
        Node(
            package=package_name,
            executable='robot_pose_publisher',
            output='screen',
            arguments=log_args,
        ),
        # Waypoints from rosbridge clients (topics instead of the FollowWaypoints action)
        Node(
            package=package_name,
            executable='waypoint_bridge',
            output='screen',
            arguments=log_args,
        ),
        Node(
            package=package_name,
            executable='explore',
            output='screen',
            parameters=[{'save_map': save_map}],
            arguments=log_args,
            condition=IfCondition(explore),
        ),
    ]

    return LaunchDescription(declared_arguments + [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        SetParameter('use_sim_time', LaunchConfiguration('use_sim_time')),
        # twist_mux expects TwistStamped (config/twist-mux.yaml, use_stamped)
        SetParameter('enable_stamped_cmd_vel', True),
        # No bonds between the lifecycle manager and the nodes: every node publishes a
        # heartbeat at 10 Hz on the shared /bond topic and every node receives all of them,
        # a heavy load on the Pi (lifecycle_manager alone at 25 % CPU). Cost: a crashed Nav2
        # node is no longer detected by the lifecycle manager.
        SetParameter('bond_heartbeat_period', 0.0),
    ] + nodes)
