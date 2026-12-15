#!/usr/bin/env python3
# ============================================================
# bringup.launch.py — Main launch for IvastBot
#
# Launches:
#   1. robot_state_publisher (URDF → TF)
#   2. ros2_control (controller_manager + diff_drive)
#   3. RPLidar A2M8 (/scan_raw)
#   4. scan_filter (/scan_raw → /scan)
# ============================================================

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    pkg_gamepad = get_package_share_directory('gamepad')
    xacro_file = os.path.join(pkg_bringup, 'urdf', 'ivastbot.urdf.xacro')
    controllers_file = os.path.join(pkg_bringup, 'config', 'controllers.yaml')

    # ============================================================
    # Launch arguments
    # ============================================================
    serial_port_arg = DeclareLaunchArgument(
        'lidar_serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar'
    )

    teleop_arg = DeclareLaunchArgument(
        'teleop',
        default_value='true',
        description='Launch the gamepad teleop (joy_node + gamepad_teleop)'
    )

    joy_device_arg = DeclareLaunchArgument(
        'joy_device',
        default_value='/dev/input/js0',
        description='Joystick device path for the gamepad'
    )

    # ============================================================
    # 1. Robot State Publisher (URDF → /robot_description, TF)
    # ============================================================
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    # ============================================================
    # 2. ros2_control — controller_manager + spawners
    # ============================================================
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{'robot_description': robot_description}, controllers_file],
        remappings=[
            ('/drivetrain_controller/cmd_vel_unstamped', '/cmd_vel'),
        ],
        output='screen',
    )

    # Spawners with delay to let controller_manager initialize
    delayed_spawners = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster'],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['drivetrain_controller'],
                output='screen',
            ),
        ],
    )

    # ============================================================
    # 3. RPLidar A3 (serial -> /scan_raw)
    # ============================================================
    rplidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': LaunchConfiguration('lidar_serial_port'),
            'serial_baudrate': 256000,
            'frame_id': 'laser',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Sensitivity',
        }],
        # Raw scan -> /scan_raw so scan_filter can clean it and republish /scan
        remappings=[('/scan', '/scan_raw')],
    )

    # ============================================================
    # 4. Scan filter (/scan_raw → /scan, self-scan removed)
    # ============================================================
    scan_filter_node = Node(
        package='scan_filter',
        executable='scan_filter_node',
        name='scan_filter_node',
        output='screen',
    )

    # ============================================================
    # 5. Gamepad teleop (joy_node + gamepad_teleop → /cmd_vel)
    # ============================================================
    gamepad_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gamepad, 'launch', 'gamepad_teleop.launch.py')),
        condition=IfCondition(LaunchConfiguration('teleop')),
        launch_arguments={
            'device': LaunchConfiguration('joy_device'),
            'linear_velocity': '0.1',
            'angular_velocity': '0.1',
        }.items()
    )

    return LaunchDescription([
        serial_port_arg,
        teleop_arg,
        joy_device_arg,
        robot_state_publisher,
        controller_manager,
        delayed_spawners,
        rplidar_node,
        scan_filter_node,
        gamepad_cmd,
    ])
