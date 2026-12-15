#!/usr/bin/env python3
# ============================================================
# slam_bringup.launch.py — One-command SLAM bringup for IvastBot
#
# Launches the full mapping stack:
#   1. bringup.launch.py  → robot_state_publisher (TF), ros2_control
#                           (IDS830 motors + diff_drive), RPLidar (/scan_raw),
#                           scan_filter (/scan_raw → /scan), gamepad teleop
#   2. slam_toolbox       → builds the map from /scan
#   3. RViz (optional)    → live map visualization
#
# Pipeline:  RPLidar → /scan_raw → scan_filter → /scan → SLAM Toolbox → /map
#            Gamepad → /joy → gamepad_teleop → /cmd_vel → diff_drive
#
# Usage:
#   ros2 launch bringup slam_bringup.launch.py
#   ros2 launch bringup slam_bringup.launch.py lidar_serial_port:=/dev/ttyUSB0
#   ros2 launch bringup slam_bringup.launch.py rviz:=false
#   ros2 launch bringup slam_bringup.launch.py slam_async:=false   # sync SLAM
#   ros2 launch bringup slam_bringup.launch.py teleop:=false       # no gamepad
#   ros2 launch bringup slam_bringup.launch.py joy_device:=/dev/input/js1
#
# The gamepad is launched automatically. Drive around to build the map.
#
# Save the map when done:
#   ros2 run nav2_map_server map_saver_cli -f ~/ivastbot_map
# ============================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource, AnyLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    pkg_slam = get_package_share_directory('slam')
    pkg_gamepad = get_package_share_directory('gamepad')

    # ── Launch arguments ─────────────────────────────────────────────────────
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_async = LaunchConfiguration('slam_async')
    rviz = LaunchConfiguration('rviz')
    teleop = LaunchConfiguration('teleop')
    joy_device = LaunchConfiguration('joy_device')

    declare_lidar_port_cmd = DeclareLaunchArgument(
        'lidar_serial_port', default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar')

    declare_teleop_cmd = DeclareLaunchArgument(
        'teleop', default_value='true',
        description='Launch the gamepad teleop (joy_node + gamepad_teleop)')

    declare_joy_device_cmd = DeclareLaunchArgument(
        'joy_device', default_value='/dev/input/js0',
        description='Joystick device path for the gamepad')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock (false on real robot)')

    declare_slam_async_cmd = DeclareLaunchArgument(
        'slam_async', default_value='true',
        description='Use async SLAM Toolbox (true) or sync (false)')

    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz with the SLAM preset')

    # ── 1. Robot base (TF, ros2_control, lidar → /scan_raw) ──────────────────
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'lidar_serial_port': lidar_serial_port,
            'teleop': teleop,
            'joy_device': joy_device,
        }.items())

    # ── 2. SLAM Toolbox (delayed so TF + /scan are flowing first) ────────────
    slam_cmd = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    os.path.join(pkg_slam, 'launch', 'slam.launch.xml')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'async': slam_async,
                }.items())
        ],
    )

    # ── 3. RViz (optional) ───────────────────────────────────────────────────
    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_slam, 'rviz', 'slam.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        declare_lidar_port_cmd,
        declare_use_sim_time_cmd,
        declare_slam_async_cmd,
        declare_rviz_cmd,
        declare_teleop_cmd,
        declare_joy_device_cmd,
        bringup_cmd,
        slam_cmd,
        rviz_node,
    ])
