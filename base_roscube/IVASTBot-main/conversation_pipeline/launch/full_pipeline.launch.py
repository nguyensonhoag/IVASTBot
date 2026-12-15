"""Bring up the full iVASTBot conversation pipeline + guide bridge.

Starts the conversation FSM, the STT/TTS workers, the Blink500 microphone
driver, and the guide_node that bridges spoken intents to Nav2.
Nav2 itself is launched separately (see navigation/launch/navigation.launch.py)
because it depends on bringup + lidar already running.

There is no cloud LLM: the reply role (/conversation/llm/*) comes from the
Jetson's local AI (jetson_ai_bridge ivastbot_voice). session_node waits for
/conversation/llm/ready, so start that node too.

GPU configuration (RTX 4060, 8 GB VRAM):
  * stt_worker — auto-detects CUDA and uses float16; no parameter needed.
  * tts_worker — tts_mode='standard' switches VieNeu from the CPU GGUF/ONNX
    backend to the full GPU backend.
  * Both workers share GPU 0; PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True
    reduces fragmentation when they run concurrently.

Other env vars:
  * TRANSFORMERS_OFFLINE / HF_DATASETS_OFFLINE — use cached HF models offline
"""

import os

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    ws_root = os.environ.get(
        'WS_ROOT', os.path.expanduser('~/Documents/ivastbot_ws')
    )

    return LaunchDescription([
        # ── Environment ────────────────────────────────────────────────────────
        SetEnvironmentVariable('WS_ROOT', ws_root),
        # Pin both workers to the first GPU (RTX 4060).
        SetEnvironmentVariable('CUDA_VISIBLE_DEVICES', '0'),
        # Reduce VRAM fragmentation when STT and TTS share the same 8 GB card.
        SetEnvironmentVariable('PYTORCH_CUDA_ALLOC_CONF', 'expandable_segments:True'),

        # ── Nodes ──────────────────────────────────────────────────────────────
        Node(
            package='blink500_ros',
            executable='blink500_node',
            name='blink500_node',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'device': 'Blink500',
                'capture_rate': 48000,
            }],
        ),
        Node(
            package='conversation_pipeline',
            executable='session_node',
            name='session_node',
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='conversation_pipeline',
            executable='guide_node',
            name='guide_node',
            output='screen',
            emulate_tty=True,
        ),
        # STT: auto-detects cuda:0 and runs float16 — no extra parameters needed.
        Node(
            package='conversation_workers',
            executable='stt_worker',
            name='stt_worker',
            output='screen',
            emulate_tty=True,
        ),
        Node(
            package='conversation_workers',
            executable='tts_worker',
            name='tts_worker',
            output='screen',
            emulate_tty=True,
        ),
    ])
