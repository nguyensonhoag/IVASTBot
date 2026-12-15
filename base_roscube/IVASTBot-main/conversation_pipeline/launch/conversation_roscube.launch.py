"""conversation_roscube.launch.py — conversation back-end, runs on the ROSCUBE.

Runs on the robot (roscube) alongside nav_bringup.launch.py:
  - session_node : conversation FSM, status LED, guide dispatch
  - guide_node   : turns guide requests into Nav2 NavigateToPose goals
                   (action client only — never restarts Nav2 or AMCL)
  - tts_worker   : VieNeu-TTS → roscube speaker, only with tts:=true

Mic + STT + local LLM + TTS run on the Jetson AGX Orin
(jetson_ai_bridge ivastbot_voice) to keep CPU off the roscube. The Jetson
also speaks the LlmTokens from guide_node/session_node, so leave tts:=false
or every confirmation is heard twice.

Cross-machine networking (both machines):
  export ROS_DOMAIN_ID=<same number>
  export ROS_LOCALHOST_ONLY=0
  same RMW_IMPLEMENTATION on both, clock synced (chrony/NTP).

Usage:
  ros2 launch conversation_pipeline conversation_roscube.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    voice_preset = LaunchConfiguration('voice_preset')
    ref_audio_path = LaunchConfiguration('ref_audio_path')
    waypoints_file = LaunchConfiguration('waypoints_file')
    aliases_file = LaunchConfiguration('aliases_file')
    navigate_action = LaunchConfiguration('navigate_action')
    use_tts = LaunchConfiguration('tts')

    declare_args = [
        DeclareLaunchArgument(
            'tts', default_value='false',
            description='Run the VieNeu tts_worker here. Off by default: the '
                        'Jetson speaks through its own speaker.'),
        DeclareLaunchArgument(
            'voice_preset', default_value='',
            description='VieNeu preset voice id (empty = model default).'),
        DeclareLaunchArgument(
            'ref_audio_path', default_value='',
            description='3-5 s reference WAV for zero-shot voice cloning '
                        '(wins over voice_preset).'),
        DeclareLaunchArgument(
            'waypoints_file', default_value='',
            description='Override path to my_map_waypoints.yaml '
                        '(empty = resolve from navigation package share).'),
        DeclareLaunchArgument(
            'aliases_file', default_value='',
            description='Override path to waypoint_aliases.yaml '
                        '(empty = resolve from conversation_pipeline share).'),
        DeclareLaunchArgument(
            'navigate_action', default_value='/navigate_to_pose',
            description='Nav2 NavigateToPose action name.'),
    ]

    tts = Node(
        package='conversation_workers',
        executable='tts_worker',
        name='tts_worker',
        output='screen',
        condition=IfCondition(use_tts),
        parameters=[{
            'voice_preset': voice_preset,
            'ref_audio_path': ref_audio_path,
        }],
    )

    session = Node(
        package='conversation_pipeline',
        executable='session_node',
        name='session_node',
        output='screen',
    )

    guide = Node(
        package='conversation_pipeline',
        executable='guide_node',
        name='guide_node',
        output='screen',
        parameters=[{
            'waypoints_file': waypoints_file,
            'aliases_file': aliases_file,
            'navigate_action': navigate_action,
        }],
    )

    return LaunchDescription(declare_args + [tts, session, guide])
