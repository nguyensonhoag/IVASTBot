"""conversation_laptop.launch.py — mic + STT front-end, runs on the LAPTOP (legacy).

Superseded by the Jetson AGX Orin (jetson_ai_bridge ivastbot_voice), which does
mic + STT + local LLM + TTS. Kept for running the Blink500 + PhoWhisper path;
the LLM role must then still come from the Jetson node.

Offloads CPU from the roscube so Nav2's controller_server / amcl keep their
lifecycle heartbeats (a full-CPU roscube was killing those nodes). On the laptop
this launches:
  - blink500_node : Saramonic Blink500 USB wireless mic → /vad, /doa_raw, /speech_audio
  - stt_worker    : PhoWhisper STT → /conversation/stt/final

The Blink500 receiver must be plugged into the LAPTOP, so mic capture + STT stay
local and no raw audio is streamed over the network. session_node and guide_node
run on the roscube (see conversation_pipeline conversation_roscube.launch.py).

Cross-machine networking (both machines):
  export ROS_DOMAIN_ID=<same number>
  export ROS_LOCALHOST_ONLY=0
  same RMW_IMPLEMENTATION on both, clock synced (chrony/NTP).

Usage:
  ros2 launch conversation_workers conversation_laptop.launch.py \
      mic_device:='USB' ws_root:=~/ivastbot_ws
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mic_device = LaunchConfiguration('mic_device')
    energy_threshold = LaunchConfiguration('energy_threshold')
    capture_rate = LaunchConfiguration('capture_rate')
    mic_channel = LaunchConfiguration('mic_channel')
    whisper_model = LaunchConfiguration('whisper_model')
    ws_root = LaunchConfiguration('ws_root')

    declare_args = [
        DeclareLaunchArgument(
            'mic_device', default_value='',
            description='Substring of the Blink500 input device name '
                        '(empty = auto-detect first USB mic).'),
        DeclareLaunchArgument(
            'energy_threshold', default_value='2000.0',
            description='RMS VAD threshold for the mic (int16 scale). '
                        'Lower = more sensitive.'),
        DeclareLaunchArgument(
            'capture_rate', default_value='48000',
            description='Mic capture rate. The Blink500B2+ only supports 48 kHz '
                        '(opening at 16 kHz raises ALSA "Invalid sample rate"); '
                        'the node resamples down to 16 kHz for STT.'),
        DeclareLaunchArgument(
            'mic_channel', default_value='0',
            description='Blink500 receiver channel (0=TX1, 1=TX2).'),
        DeclareLaunchArgument(
            'whisper_model', default_value='vinai/PhoWhisper-medium',
            description='HuggingFace STT model id. Runs on the laptop GPU in fp16 '
                        '(cuda:0) when CUDA torch is available. Bump to '
                        '-small/-medium/-large for more accuracy (needs download).'),
        DeclareLaunchArgument(
            'ws_root', default_value=os.path.expanduser('~/Documents/ivastbot_ws'),
            description='Workspace root. stt_worker uses it for audio dumps.'),
    ]

    set_ws_root_env = SetEnvironmentVariable('WS_ROOT', ws_root)

    blink500 = Node(
        package='blink500_ros',
        executable='blink500_node',
        name='blink500_node',
        output='screen',
        parameters=[{
            'device': mic_device,
            'energy_threshold': ParameterValue(energy_threshold, value_type=float),
            'capture_rate': ParameterValue(capture_rate, value_type=int),
            'channel': ParameterValue(mic_channel, value_type=int),
        }],
    )

    stt = Node(
        package='conversation_workers',
        executable='stt_worker',
        name='stt_worker',
        output='screen',
        parameters=[{
            'whisper_model': whisper_model,
            'ws_root': ws_root,
        }],
    )

    return LaunchDescription(declare_args + [set_ws_root_env, blink500, stt])
