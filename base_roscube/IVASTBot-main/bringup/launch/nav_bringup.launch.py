#!/usr/bin/env python3
# ============================================================
# nav_bringup.launch.py — One-command navigation bringup for IvastBot
#
# Launches the full autonomous navigation stack:
#   1. bringup.launch.py  → robot_state_publisher (TF), ros2_control
#                           (IDS830 motors + diff_drive), RPLidar (/scan_raw),
#                           scan_filter (/scan_raw → /scan),
#                           gamepad teleop (optional)
#   2. navigation.launch.py (delayed) → AMCL localization + Nav2
#
# Pipeline:  RPLidar → /scan_raw → scan_filter → /scan → AMCL → Nav2
#            Gamepad → /joy → gamepad_teleop → /cmd_vel → diff_drive
#
# Usage:
#   ros2 launch bringup nav_bringup.launch.py map:=/home/roscube/ivastbot_map.yaml
#   ros2 launch bringup nav_bringup.launch.py map:=... initial_pose_x:=1.0 initial_pose_y:=0.5 initial_pose_yaw:=1.57
#   ros2 launch bringup nav_bringup.launch.py map:=... rviz:=false
#   ros2 launch bringup nav_bringup.launch.py map:=... teleop:=false
#   ros2 launch bringup nav_bringup.launch.py map:=... lidar_serial_port:=/dev/ttyUSB1
# ============================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    pkg_navigation = get_package_share_directory('navigation')
    pkg_gamepad = get_package_share_directory('gamepad')

    # ── Launch arguments ─────────────────────────────────────────────────────
    lidar_serial_port = LaunchConfiguration('lidar_serial_port')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')
    rviz = LaunchConfiguration('rviz')
    teleop = LaunchConfiguration('teleop')
    joy_device = LaunchConfiguration('joy_device')

    declare_lidar_port_cmd = DeclareLaunchArgument(
        'lidar_serial_port', default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock (false on real robot)')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(pkg_navigation, 'maps', 'best_map.yaml'),
        description='Full path to the saved map .yaml file')

    declare_initial_pose_x_cmd = DeclareLaunchArgument(
        'initial_pose_x', default_value='0.0',
        description='Initial X position on the map (metres)')

    declare_initial_pose_y_cmd = DeclareLaunchArgument(
        'initial_pose_y', default_value='0.0',
        description='Initial Y position on the map (metres)')

    declare_initial_pose_yaw_cmd = DeclareLaunchArgument(
        'initial_pose_yaw', default_value='0.0',
        description='Initial yaw on the map (radians)')

    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz with the navigation preset')

    declare_teleop_cmd = DeclareLaunchArgument(
        'teleop', default_value='false',
        description='Launch the gamepad teleop (joy_node + gamepad_teleop)')

    declare_joy_device_cmd = DeclareLaunchArgument(
        'joy_device', default_value='/dev/input/js0',
        description='Joystick device path for the gamepad')

    # ── 1. Robot base (TF, ros2_control, lidar → /scan_raw) ──────────────────
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'bringup.launch.py')),
        launch_arguments={
            'lidar_serial_port': lidar_serial_port,
            'teleop': teleop,
            'joy_device': joy_device,
        }.items())

    # ── 2. Navigation (delayed so TF + /scan are flowing first) ──────────────
    navigation_cmd = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_navigation, 'launch', 'navigation.launch.py')),
                launch_arguments={
                    'map': map_yaml_file,
                    'use_sim_time': use_sim_time,
                    'initial_pose_x': initial_pose_x,
                    'initial_pose_y': initial_pose_y,
                    'initial_pose_yaw': initial_pose_yaw,
                    'rviz': rviz,
                }.items())
        ],
    )

    return LaunchDescription([
        declare_lidar_port_cmd,
        declare_use_sim_time_cmd,
        declare_map_yaml_cmd,
        declare_initial_pose_x_cmd,
        declare_initial_pose_y_cmd,
        declare_initial_pose_yaw_cmd,
        declare_rviz_cmd,
        declare_teleop_cmd,
        declare_joy_device_cmd,
        bringup_cmd,
        navigation_cmd,
    ])
