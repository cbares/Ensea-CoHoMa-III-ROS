# Simulation of the robot in Gazebo (gz sim): the same ROS nodes as modelidar.launch.py
# (controllers, twist_mux, IMU filter, EKF, robot_status), with the board, the lidar, the IMU
# and the camera simulated by Gazebo.
#   ros2 launch modelidar gazebo.launch.py                    # Gazebo window
#   ros2 launch modelidar gazebo.launch.py gui:=false         # without window (server only)
#   ros2 launch modelidar navigation.launch.py use_sim_time:=true explore:=true
# All the nodes use the simulated time (/clock).

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
    RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

package_name = 'modelidar'
controllers = ['joint_state_broadcaster', f'{package_name}_base_controller']


def generate_launch_description():
    share = FindPackageShare(package_name)
    declared_arguments = [
        DeclareLaunchArgument(
            'world', default_value=PathJoinSubstitution([share, 'worlds', 'appartement.sdf']),
            description='Gazebo world (SDF file).'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Gazebo window. false: server only (rendering of the sensors '
            'without a display).'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Start RViz (urdf/navigation.rviz).'),
        DeclareLaunchArgument('x', default_value='0.0', description='Start position (m).'),
        DeclareLaunchArgument('y', default_value='0.0', description='Start position (m).'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Start heading (rad).'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            choices=['debug', 'info', 'warn', 'error', 'fatal']),
    ]
    gui = LaunchConfiguration('gui')
    log_args = ['--ros-args', '--log-level', LaunchConfiguration('log_level')]

    robot_description = {'robot_description': ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([share, 'urdf', 'wild_thumper.urdf.xacro']), ' ',
        'use_gazebo:=true',
    ]), value_type=str)}

    # -r: run at once; -s --headless-rendering: no window, the sensors still render
    gazebo = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={
            'gz_args': [
                '-r -v 1 ',
                PythonExpression(["'' if '", gui, "'.lower() == 'true' "
                                  "else '-s --headless-rendering '"]),
                LaunchConfiguration('world'),
            ],
            'on_exit_shutdown': 'true',
        }.items(),
    )
    # The robot, from robot_description (robot_state_publisher)
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description', '-name', 'modelibot',
            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'), '-z', '0.005',
            '-Y', LaunchConfiguration('yaw'),
        ],
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': PathJoinSubstitution([share, 'config', 'gz_bridge.yaml'])}],
        arguments=log_args,
    )
    # /camera/image_raw/compressed, as the camera of the robot: stream of the web page
    # (web_video_server, type=ros_compressed) and lighter in RViz
    image_republisher = Node(
        package='image_transport',
        executable='republish',
        name='camera_compressor',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed'}],
        remappings=[('in', '/camera/image_raw'),
                    ('out/compressed', '/camera/image_raw/compressed')],
        arguments=log_args,
    )
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
        arguments=log_args,
    )
    # The controller_manager runs inside Gazebo (gz_ros2_control), once the robot is there:
    # the controllers are started active (no board_supervisor in simulation)
    robot_controllers = PathJoinSubstitution([share, 'config', 'modelidar_controllers.yaml'])
    controllers_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=controllers + ['--param-file', robot_controllers] + log_args,
    )
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        output='both',
        parameters=[PathJoinSubstitution([share, 'config', 'twist-mux.yaml'])],
        remappings=[('cmd_vel_out', f'/{package_name}_base_controller/cmd_vel')],
        arguments=log_args,
    )
    robot_status_node = Node(
        package=package_name, executable='robot_status', output='both', arguments=log_args)
    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='both',
        parameters=[PathJoinSubstitution([share, 'config', 'imu_filter.yaml'])],
        arguments=log_args,
    )
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='both',
        # reset_on_time_jump: a second Gazebo (or a restart) moves /clock back; without it the
        # EKF drops every measurement older than its last one, and publishes nothing more
        parameters=[PathJoinSubstitution([share, 'config', 'ekf.yaml']),
                    {'reset_on_time_jump': True}],
        arguments=log_args,
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', PathJoinSubstitution([share, 'urdf', 'navigation.rviz'])] + log_args,
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(declared_arguments + [
        # Meshes of the URDF (package://modelidar/...) for Gazebo
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.dirname(get_package_share_directory(package_name))),
        SetParameter('use_sim_time', True),
        gazebo,
        robot_state_pub_node,
        spawn,
        image_republisher,
        # The bridge once Gazebo is up (the robot is there): started together with it, its
        # subscription to the gz /clock was sometimes never served by Gazebo (no /clock in
        # ROS, "No clock received", nothing moves)
        RegisterEventHandler(
            OnProcessExit(target_action=spawn, on_exit=[bridge, controllers_spawner])),
        twist_mux_node,
        robot_status_node,
        imu_filter_node,
        ekf_node,
        rviz_node,
    ])
