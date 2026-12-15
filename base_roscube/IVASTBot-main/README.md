# iVASTBot

ROS 2 Humble reception robot for VAST: SLAM + Nav2 navigation and a Vietnamese speech pipeline (STT → LLM → TTS).

No cloud chat API: the conversation (mic, STT, LLM, TTS) runs fully offline on the **Jetson AGX Orin**
(node `ivastbot_voice` in `~/ros2_ws/src/jetson_ai_bridge`, local Qwen3 + Whisper + Piper). The ROSCUBE
keeps `session_node` + `guide_node` + Nav2. See "Conversation" below.

## Install

```bash
sudo apt install ros-humble-desktop ros-humble-nav2-bringup ros-humble-navigation2 \
    ros-humble-slam-toolbox ros-humble-ros2-control ros-humble-ros2-controllers \
    ros-humble-joy python3-colcon-common-extensions python3-rosdep

cd ~/Documents/ivastbot_ws
rosdep install --from-paths src --ignore-src -r -y

pip install sounddevice soundfile numpy scipy pyyaml \
    transformers torch PyQt5
# VieNeu-TTS: install per its own README

sudo usermod -aG dialout $USER   # serial access, re-login after this
```

## Build

```bash
cd ~/Documents/ivastbot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-skip urdf2
source install/setup.bash
```

Single package: `colcon build --symlink-install --packages-select <pkg>`

## Env (conversation only)

```bash
export WS_ROOT=~/Documents/ivastbot_ws     # stt_worker audio dumps (laptop/legacy path only)
export TRANSFORMERS_OFFLINE=1
export HF_DATASETS_OFFLINE=1
```

## Microphone setup (Blink500)

```bash
# 1. Plug in the receiver, list devices
python3 -m sounddevice
arecord -l

# 2. Record 5 s to check the hardware works (48 kHz only on the Blink500B2+)
arecord -D plughw:<card>,0 -f S16_LE -r 48000 -c 1 -d 5 /tmp/mic.wav && aplay /tmp/mic.wav

# 3. Input gain if too quiet
alsamixer   # F6 pick the card, F4 capture, raise the level

# 4. Run the node and check VAD flips true while speaking
ros2 run blink500_ros blink500_node --ros-args \
    -p device:=Blink500 -p capture_rate:=48000 -p channel:=0 -p energy_threshold:=2000.0
ros2 topic echo /vad
```

- `capture_rate` must be `48000` — 16 kHz raises `ALSA: Invalid sample rate`.
- `device` = substring of the device name; leave empty to auto-pick the first match of
  `usb / saramonic / blink / pnp / wireless`. The node logs all input devices at startup.
- `channel`: `0` = TX1, `1` = TX2.
- `energy_threshold`: `/vad` never true → lower it; stuck true → raise it.
- TTS output device: pick from `python3 -m sounddevice`, set in `tts_worker_node.py`.

## Run

Source `/opt/ros/humble/setup.bash` + `install/setup.bash` in every terminal.

### Robot base

```bash
ros2 launch bringup bringup.launch.py lidar_serial_port:=/dev/ttyUSB0
```

### SLAM

```bash
ros2 launch bringup slam_bringup.launch.py lidar_serial_port:=/dev/ttyUSB0 rviz:=true teleop:=true
ros2 run nav2_map_server map_saver_cli -f ~/ivastbot_map
```

### Navigation (after robot base)

```bash
ros2 launch bringup nav_bringup.launch.py map:=/home/roscube/ivastbot_map.yaml rviz:=true
```

### Conversation (ROSCUBE + Jetson)

```bash
# ROSCUBE (after nav_bringup): session_node + guide_node. VieNeu tts_worker is OFF by default
# because the Jetson speaks (tts:=true would make every guide confirmation play twice).
ros2 launch conversation_pipeline conversation_roscube.launch.py

# Jetson: services robot-ai (STT/LLM/TTS server), robot-mic (ReSpeaker push-to-talk) and
# robot-ivastbot (ROS node ivastbot_voice; install once from ~/ai/robot/systemd/robot-ivastbot.service)
# start at boot. Manual run:
#   ros2 run jetson_ai_bridge ivastbot_voice
# Both machines: same ROS_DOMAIN_ID (0), ROS_LOCALHOST_ONLY=0, RMW_IMPLEMENTATION=rmw_fastrtps_cpp.
# Jetson end0 = 192.168.58.2/24, ROSCUBE enp89s0 = 192.168.58.100.
```

Pressing the robot button starts a session by itself (the Jetson calls `/conversation/session/start`).
`ivastbot_voice` takes the stt/llm/tts roles: it publishes `/conversation/{stt,llm,tts}/ready`,
`/conversation/stt/final`, `/conversation/llm/tokens|final`, `/conversation/tts/status`, answers
`/conversation/stt/filtered_final` with the local LLM, and speaks the one-token lines from
`guide_node`/`session_node`. "Dẫn tôi đến phòng X" (guide verb + an alias from
`conversation_pipeline/config/waypoint_aliases.yaml`) calls `/conversation/guide/start` directly,
without the LLM. If `session_node` is unreachable the Jetson still answers locally.

### Conversation — single machine, legacy (2 terminals)

```bash
# T1 (STT/TTS workers + FSM; the LLM role still has to come from the Jetson node)
ros2 launch conversation_pipeline full_pipeline.launch.py

# T2 — wait for "All workers ready — pipeline online."
ros2 service call /conversation/session/start conversation_msgs/srv/StartSession
ros2 service call /conversation/session/stop  conversation_msgs/srv/StopSession
# or: ros2 run conversation_pipeline chatbot_ui
```

### Conversation — manual (5 terminals, in this order)

```bash
# T1
ros2 run conversation_pipeline session_node
# T2
ros2 run conversation_workers stt_worker
# T3
ros2 run conversation_workers tts_worker
# T4 (LLM role: Jetson, local AI)
ros2 run jetson_ai_bridge ivastbot_voice
# T5
ros2 run blink500_ros blink500_node --ros-args -p device:=Blink500 -p capture_rate:=48000
```

Then start the session as above.

## Useful commands

```bash
ros2 topic echo /conversation/pipeline/ready --once   # data: true when all workers loaded
ros2 topic echo /conversation/stt/final               # what the robot heard
ros2 topic echo /conversation/llm/final               # user_text + bot_text
ros2 topic echo /conversation/tts/status              # speaking / idle
ros2 topic echo /vad                                  # mic voice activity
python3 -m sounddevice                                # list audio devices
```

## Common node parameters

```bash
ros2 run conversation_workers stt_worker --ros-args -p whisper_model:=vinai/PhoWhisper-medium
ros2 run conversation_workers tts_worker --ros-args -p tts_mode:=standard -p voice_preset:=<id>
ros2 run blink500_ros blink500_node --ros-args -p energy_threshold:=2000.0 -p channel:=0
```

## Hardware

| Device | Port |
| :--- | :--- |
| RPLidar A2M8 | `/dev/ttyUSB0` |
| SLCAN CAN adapter | `/dev/ttyACM0` |
| Gamepad | `/dev/input/js0` |
| Blink500 mic | USB (48 kHz) |
| IDS830 motors | CAN ID 1 (left), 2 (right) |

Maintainer: **ngoManhDuy** (`ngomanhduy098@gmail.com`).
