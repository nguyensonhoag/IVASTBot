#!/usr/bin/env python3
# ============================================================
# navigation.launch.py — Nav2 stack for IvastBot
#
# Brings up:
#   1. Localization (AMCL + map_server) — loads a saved map
#   2. Navigation   (planner, controller, behaviors, BT, smoother)
#   3. RViz         (optional, navigation preset)
#   4. Initial pose publisher (sets AMCL start pose on the map)
#
# Prerequisite: robot base must already be running
#   ros2 launch bringup bringup.launch.py     (motors + lidar + TF)
#   ros2 run scan_filter scan_filter_node     (clean /scan)
#
# Usage:
#   ros2 launch navigation navigation.launch.py \
#       map:=/home/duyroscube/ivastbot/ivastbot_ws/maps/apartment.yaml
# ============================================================

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, GroupAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


_DEFAULT_X = '0.0'
_DEFAULT_Y = '0.0'
_DEFAULT_YAW = '0.0'


def generate_launch_description():
    navigation_dir = get_package_share_directory('navigation')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # Launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    map_subscribe_transient_local = LaunchConfiguration('map_subscribe_transient_local')
    initial_pose_x = LaunchConfiguration('initial_pose_x')
    initial_pose_y = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    # ── Declare launch arguments ─────────────────────────────────────────────
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='',
        description='Top-level namespace for the robot')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock if true (false on real robot)')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(navigation_dir, 'maps', 'best_map.yaml'),
        description='Full path to map yaml file to load')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(navigation_dir, 'config', 'nav2.yaml'),
        description='Full path to the Nav2 parameters file')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='False',
        description='Whether to use composed bringup')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='False',
        description='Whether to respawn a node if it crashes')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='Log level for nodes')

    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch RViz for visualization')

    declare_rviz_config_cmd = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(navigation_dir, 'rviz', 'navigation.rviz'),
        description='RViz configuration file')

    declare_map_subscribe_transient_local_cmd = DeclareLaunchArgument(
        'map_subscribe_transient_local', default_value='true',
        description='Use transient local QoS for map subscription')

    declare_initial_pose_x_cmd = DeclareLaunchArgument(
        'initial_pose_x', default_value=_DEFAULT_X,
        description='Initial X position of the robot on the map')
    declare_initial_pose_y_cmd = DeclareLaunchArgument(
        'initial_pose_y', default_value=_DEFAULT_Y,
        description='Initial Y position of the robot on the map')
    declare_initial_pose_yaw_cmd = DeclareLaunchArgument(
        'initial_pose_yaw', default_value=_DEFAULT_YAW,
        description='Initial yaw of the robot on the map (radians)')

    # ── Inject BT tùy chỉnh (không có recovery BackUp) vào params ───────────
    # nav2.yaml để default_nav_*_bt_xml = "" (placeholder); ở đây điền đường
    # dẫn tuyệt đối tới BT đã cài trong share/navigation/behavior_trees.
    # Robot không có lidar sau → BT bỏ BackUp để cấm mọi recovery đi lùi.
    bt_dir = os.path.join(navigation_dir, 'behavior_trees')
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'default_nav_to_pose_bt_xml':
                os.path.join(bt_dir, 'navigate_to_pose_no_backup.xml'),
            'default_nav_through_poses_bt_xml':
                os.path.join(bt_dir, 'navigate_through_poses_no_backup.xml'),
        },
        convert_types=True)

    # ── Nav2 container (composition mode) ────────────────────────────────────
    nav2_container = Node(
        condition=IfCondition(use_composition),
        name='nav2_container',
        package='rclcpp_components',
        executable='component_container_isolated',
        parameters=[configured_params, {'autostart': autostart}],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        output='screen')

    # ── Localization (AMCL + map_server) ─────────────────────────────────────
    localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': configured_params,
            'use_composition': use_composition,
            'use_respawn': use_respawn,
            'container_name': 'nav2_container',
            'log_level': log_level,
            'map_subscribe_transient_local': map_subscribe_transient_local,
            'initial_pose_x': initial_pose_x,
            'initial_pose_y': initial_pose_y,
            'initial_pose_yaw': initial_pose_yaw}.items())

    # ── Navigation (planner, controller, behaviors, BT, smoother) ────────────
    navigation_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': configured_params,
            'use_composition': use_composition,
            'use_respawn': use_respawn,
            'container_name': 'nav2_container',
            'log_level': log_level}.items())

    # ── RViz ─────────────────────────────────────────────────────────────────
    rviz_cmd = Node(
        condition=IfCondition(rviz),
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen')

    navigation_group = GroupAction([
        nav2_container,
        localization_cmd,
        navigation_cmd,
        rviz_cmd,
    ])

    ld = LaunchDescription()
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_cmd)
    ld.add_action(declare_map_subscribe_transient_local_cmd)
    ld.add_action(declare_initial_pose_x_cmd)
    ld.add_action(declare_initial_pose_y_cmd)
    ld.add_action(declare_initial_pose_yaw_cmd)
    ld.add_action(navigation_group)
    return ld
