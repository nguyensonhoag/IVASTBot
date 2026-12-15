#!/usr/bin/env python3
# ============================================================
# gazebo_slam.launch.py — IvastBot in Gazebo Classic + SLAM
#
# Launches:
#   1. Gazebo Classic (empty world, headless gzserver + gzclient GUI)
#   2. robot_state_publisher (Gazebo URDF → /robot_description, TF)
#   3. spawn_entity (drops robot into Gazebo at origin)
#   4. joint_state_broadcaster + drivetrain_controller (via gazebo_ros2_control)
#   5. SLAM Toolbox (map from /scan, odom from diff_drive_controller)
#   6. RViz (optional)
#
# Pipeline:
#   Gazebo ray sensor → /scan_raw → scan_filter → /scan → SLAM Toolbox → /map
#   /cmd_vel → diff_drive_controller → wheel joints → odom→base_link TF
#
# Odom: diff_drive_controller integrates wheel joint velocities from Gazebo
# (see config/controllers_sim.yaml). RViz Fixed Frame is "map", so the robot
# pose = SLAM(map→odom) × wheel_odom(odom→base_link). Bad self-scans make SLAM
# shift map→odom backward — use scan_filter (same as real robot).
#
# Usage:
#   ros2 launch bringup gazebo_slam.launch.py
#   ros2 launch bringup gazebo_slam.launch.py rviz:=false
#   ros2 launch bringup gazebo_slam.launch.py slam_async:=false
#
# Drive with keyboard (separate terminal):
#   ros2 run bringup keyboard_teleop
#
# Save the map when done:
#   ros2 run nav2_map_server map_saver_cli -f ~/ivastbot_map
# ============================================================

import os
import re
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, TimerAction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource, AnyLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory('bringup')
    pkg_slam = get_package_share_directory('slam')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    xacro_file = os.path.join(pkg_bringup, 'urdf', 'ivastbot_gazebo.urdf.xacro')

    # ── Launch arguments ─────────────────────────────────────────────────────
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_async = LaunchConfiguration('slam_async')
    rviz = LaunchConfiguration('rviz')
    conversation_panel = LaunchConfiguration('conversation_panel')
    world = LaunchConfiguration('world')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use Gazebo simulation clock')

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_bringup, 'worlds', 'ivastbot_world.world'),
        description='Gazebo world file (default: walled room so the lidar has '
                    'obstacles to scan)')

    declare_slam_async = DeclareLaunchArgument(
        'slam_async', default_value='true',
        description='Async SLAM Toolbox (true) or sync (false)')

    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Open RViz with the SLAM preset')

    declare_conv_panel = DeclareLaunchArgument(
        'conversation_panel', default_value='true',
        description='Load the conversation panel alongside the SLAM view in RViz')

    # ── Robot description (Gazebo URDF) ──────────────────────────────────────
    # gazebo_ros2_control forwards robot_description to the spawned
    # controller_manager as a "--param" override. XML comments that contain a
    # colon followed by a space break rcl's parameter parser, so strip every
    # comment from the generated URDF. See ros-controls/gazebo_ros2_control#295.
    robot_description_xml = re.sub(
        r'<!--.*?-->', '',
        subprocess.check_output(['xacro', xacro_file]).decode('utf-8'),
        flags=re.DOTALL,
    )

    # ── 1. Gazebo Classic (empty world) ──────────────────────────────────────
    # Disable online model DB lookup — without this Gazebo hangs on
    # "Preparing your world..." trying to reach fuel.gazebosim.org.
    disable_model_db = SetEnvironmentVariable(
        name='GAZEBO_MODEL_DATABASE_URI', value='')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world,
            'verbose': 'false',
        }.items(),
    )

    # ── 2. Robot State Publisher ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_xml,
            'use_sim_time': use_sim_time,
        }],
    )

    # ── 3. Spawn robot into Gazebo ────────────────────────────────────────────
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'ivastbot',
            '-x', '0.0', '-y', '0.0', '-z', '0.10',
        ],
        output='screen',
    )

    # ── 4. Scan filter (/scan_raw → /scan, removes body self-scan) ───────────
    scan_filter_node = Node(
        package='scan_filter',
        executable='scan_filter_node',
        name='scan_filter_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ── 5. Controller spawners (delayed: Gazebo + gazebo_ros2_control must be up) ──
    delayed_spawners = TimerAction(
        period=4.0,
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

    slam_params_file = os.path.join(pkg_bringup, 'config', 'slam_sim.yaml')

    # ── 6. SLAM Toolbox (delayed: wait for /scan + odom TF to be flowing) ────
    slam_cmd = TimerAction(
        period=7.0,
        actions=[
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(
                    os.path.join(pkg_slam, 'launch', 'slam.launch.xml')),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'async': slam_async,
                    'slam_params_file': slam_params_file,
                }.items(),
            ),
        ],
    )

    # ── 7. RViz — slam_conversation.rviz when panel enabled, slam.rviz otherwise ─
    rviz_config = PythonExpression([
        '"', os.path.join(pkg_slam, 'rviz', 'slam_conversation.rviz'), '"'
        ' if "', conversation_panel, '" == "true" else '
        '"', os.path.join(pkg_slam, 'rviz', 'slam.rviz'), '"'
    ])
    rviz_node = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    return LaunchDescription([
        disable_model_db,
        declare_use_sim_time,
        declare_slam_async,
        declare_rviz,
        declare_conv_panel,
        declare_world,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        scan_filter_node,
        delayed_spawners,
        slam_cmd,
        rviz_node,
    ])
