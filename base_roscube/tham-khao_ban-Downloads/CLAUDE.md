# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

The `src/` tree of a ROS 2 Humble workspace for **iVASTBot**, a Vietnamese-speaking reception robot at VAST. Two loosely-coupled stacks share one robot:

- **Mobility**: `ros2_control` diff-drive over CAN → SLAM Toolbox → Nav2/AMCL.
- **Conversation**: mic → PhoWhisper STT → OpenAI LLM → VieNeu TTS, with an FSM that can hand navigation goals to Nav2.

This directory is meant to be cloned/symlinked as `<ws>/src`. Most code assumes the workspace root is `~/ivastbot_ws`.

## Build & run

```bash
source /opt/ros/humble/setup.bash
cd ~/ivastbot_ws

# urdf2 MUST be skipped — it is a stale CAD-export package under ivastbot_urdf/
colcon build --symlink-install --packages-skip urdf2
colcon build --symlink-install --packages-select conversation_pipeline   # single package
source install/setup.bash
```

`--symlink-install` matters: without it, edits to Python nodes require a rebuild. `docs/` carries a `COLCON_IGNORE`, so it is never built.

**There is no real test suite.** The only `colcon test` targets are the boilerplate ament linters in `flydigi` (`test_flake8`, `test_pep257`, `test_copyright`). Verification in this project is done by running the stack on hardware and by the rosbag analysis scripts in `docs/eval_scripts/` (`analyze_nav_bags.py`, `analyze_slam_bags.py`, `analyze_odom_bags.py`, `analyze_amcl_bag.py`, `analyze_conversation_bags.py`, `lidar_crosscheck.py`). Those read recorded bags and emit the plots/metrics under `docs/eval_plots/`; results are written up in `docs/eval_results_*.md`. `docs/eval_scripts/fake_nav2_server.py` stubs a NavigateToPose server so `guide_node` can be exercised without a robot.

### Launching

```bash
# Base only: ros2_control + TF + lidar + scan_filter + gamepad
ros2 launch bringup bringup.launch.py lidar_serial_port:=/dev/ttyUSB0 teleop:=true

# Mapping
ros2 launch bringup slam_bringup.launch.py rviz:=true teleop:=true
ros2 run nav2_map_server map_saver_cli -f ~/ivastbot_map

# Navigation (map defaults to navigation/maps/best_map.yaml)
ros2 launch bringup nav_bringup.launch.py map:=/path/to/map.yaml \
    initial_pose_x:=0.0 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

## The two-machine split (important)

The conversation stack is **deliberately split across two hosts**, because a saturated roscube CPU starved Nav2's `controller_server`/`amcl` lifecycle heartbeats and killed them.

| Host | Launch file | Nodes |
| :--- | :--- | :--- |
| Laptop (has GPU + Blink500 receiver) | `conversation_workers/launch/conversation_laptop.launch.py` | `blink500_node`, `stt_worker`, `llm_worker` |
| Roscube (has the speaker + Nav2) | `conversation_pipeline/launch/conversation_roscube.launch.py` | `tts_worker`, `session_node`, `guide_node` |

Both hosts need the same `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY=0`, matching `RMW_IMPLEMENTATION`, and synced clocks. Raw audio never crosses the network — capture and STT stay on the laptop.

`conversation_pipeline/launch/full_pipeline.launch.py` is the single-machine alternative (all six nodes on one GPU box).

When editing a conversation node, check which launch file owns it — parameters are set there, not in a config YAML.

## Conversation architecture

Nodes talk only over topics/services; no node imports another's implementation except `waypoint_matcher`, which is shared on purpose so `session_node` and `guide_node` can never disagree about what counts as a known room.

```
blink500_node ──/vad, /doa_raw, /speech_audio──▶ stt_worker
stt_worker ──/conversation/stt/final──▶ session_node
session_node ──/conversation/stt/filtered_final──▶ llm_worker
llm_worker ──/conversation/llm/tokens (streaming deltas)──▶ tts_worker
                    └─ tool call navigate_to_room ──▶ /conversation/guide/start (service)
guide_node ──NavigateToPose action──▶ Nav2
guide_node ──/conversation/guide/state──▶ session_node   (drives the session FSM)
```

### Two FSMs, coupled one way

`session_node` holds `INACTIVE / LISTENING / NAVIGATING / AT_DESTINATION / RETURNING`. `guide_node` holds `IDLE / NAVIGATING / ARRIVED / RETURNING / FAILED / CANCELLED`. **`guide_node` is the source of truth for motion state** — `session_node` transitions only in reaction to `/conversation/guide/state`, never on its own. Don't add a path where `session_node` sets a navigation state directly.

### Who owns speech

`guide_node` emits its own confirmations ("Mình sẽ dẫn bạn đến…", "Đã đến…") by publishing a single `LlmToken` with `is_first=is_last=True` on `/conversation/llm/tokens` — the same path LLM text takes, so TTS needs no special case. Consequently `llm_worker` **suppresses its own reply text when the model emits a tool call**, otherwise the guest hears the confirmation twice. `session_node._speak_shortcut()` uses the same one-token trick for greeting/farewell.

### Intent routing is split three ways — know which layer to edit

1. **Keyword shortcuts in `session_node`**: exit phrases (`tạm biệt`…) and cancel phrases (`dừng lại`, `thôi`, `hủy`…). Cancel is a keyword rather than a tool call because the LLM is bypassed entirely while `NAVIGATING`/`RETURNING`.
2. **LLM tool call**: `navigate_to_room` with an `enum` of waypoint keys, built at startup from `navigation/maps/my_map_waypoints.yaml`. The room list is not hard-coded — adding a waypoint to that YAML extends the tool schema automatically, but you must also add a description to `_ROOM_DESCRIPTIONS` in `llm_worker_node.py` and spoken aliases to `conversation_pipeline/config/waypoint_aliases.yaml`.
3. **`WaypointMatcher`**: substring match over aliases, longest alias wins, falling back to the raw key.

### Startup gating and echo suppression

Every worker publishes a latched `Bool` on `/conversation/{stt,llm,tts,guide}/ready` (TRANSIENT_LOCAL). `session_node` refuses to activate until all are true; a `StartSession` call that arrives early is queued (`_pending_start`) and auto-fires on the last ready. LED is amber while loading. A 2 s heartbeat re-publishes session state because TRANSIENT_LOCAL caches are unreliable across DDS hosts.

While TTS is speaking, `session_node` publishes `/conversation/stt/mute` so the robot does not transcribe itself; unmute is delayed 1.5 s after TTS goes idle.

### Threading rules

Every conversation node runs a `MultiThreadedExecutor` with a `ReentrantCallbackGroup`. Two hard constraints:

- `tts_worker` does inference and `sd.wait()` on a **dedicated playback thread** fed by a `queue.Queue`. Blocking playback inside a ROS callback stalls the executor.
- `stt_worker` and `llm_worker` guard their heavy path with `lock.acquire(blocking=False)` and drop the request if busy, rather than queueing.

`llm_worker` reads the robot's pose **from TF on demand** (`map`→`base_link`), not from `/amcl_pose`, because AMCL only republishes while the robot moves. It is strictly read-only about pose — it must never publish TF or `/initialpose`.

### LED convention (`/status_led`, `ColorRGBA`)

amber = loading, green = listening, blue = LLM thinking, magenta = speaking, cyan = navigating, red = inactive.

## Mobility stack notes

- **`ids830_hw`** is a `ros2_control` `SystemInterface` plugin speaking a proprietary IDS830 CAN protocol (**not CANopen**) over an SLCAN serial adapter on `/dev/ttyACM0`. Frame layout, register map (`0x00` enable, `0x06` speed, `0xE8/0xE9` encoder, `0x36` PC/PLC control) and the `value = (RPM/3000)*8192` speed formula are documented at the top of `src/ids830_hw.cpp` and in the header constants.
- The IDS830 **relocks to PLC mode on every power cycle**; `motor_unlock_pc_mode()` clears the bit in register `0x36` at activation. This is undocumented by the vendor — don't remove it. Encoder reads are throttled to every other 100 Hz cycle to keep CAN bus load down.
- **Odometry calibration lives in `bringup/config/controllers.yaml`** and the Vietnamese comments there are the real documentation: `wheel_separation_multiplier: 1.028` and `wheel_radius_multiplier: 1.122`, both calibrated 2026-06-11 against lidar cross-checks (see `docs/eval_results_odometry_2026-06-11.md` and `docs/odometry_tuning.md`). The two are interdependent — re-calibrate both together if wheels, tyres or floor change. The comment notes the root cause is likely a wrong `gear_ratio`/`encoder_ppr` in `bringup/urdf/ids830.ros2_control.xacro`.
- **`scan_filter`** rewrites `/scan_raw` → `/scan`, dropping returns inside the chassis footprint box. The lidar is mounted **backwards** (`lidar_yaw: pi`) at `x=0.235, y=-0.0187`; those are node parameters, not URDF-derived.

### Topic plumbing is done by remapping, not by node defaults

Neither `/scan_raw` nor `/cmd_vel` is a node's native topic name — both are created in `bringup/launch/bringup.launch.py`:

- `sllidar_node` publishes `/scan`, remapped to **`/scan_raw`**, so `scan_filter` is the only publisher of the real `/scan`. Bypassing `scan_filter` silently feeds SLAM/Nav2 the robot's own chassis.
- `ros2_control_node` remaps `/drivetrain_controller/cmd_vel_unstamped` → **`/cmd_vel`**, paired with `use_stamped_vel: false` in `controllers.yaml`. Publishers therefore send plain `Twist`, not `TwistStamped`.

### Nav2 behavior trees are injected at launch

`navigation/config/nav2.yaml` deliberately leaves `default_nav_to_pose_bt_xml` and `default_nav_through_poses_bt_xml` as **empty-string placeholders**. `navigation/launch/navigation.launch.py` fills them in via `RewrittenYaml` with the package-relative paths to `navigation/behavior_trees/`. Setting a real path in the YAML is pointless — it gets overwritten at launch.

Those trees (`navigate_to_pose_no_backup.xml`, `navigate_through_poses_no_backup.xml`) **remove the `BackUp` recovery**, because the robot has no rear sensing and must never reverse. The corresponding recovery is also stripped from the `nav2.yaml` behavior server list; keep the two in sync.

### SLAM vs localization

`slam/config/slam.yaml` is checked in with `mode: mapping`. Switching to `localization` is a manual edit of that file, not a launch argument.

### Gamepad teleop

`gamepad_teleop` is **fully parameterized — never recompile to fix a mapping.** Every axis and button index is a ROS parameter, and the checked-in defaults are tuned for a DragonRise Inc. "TGZ Controller" (USB `0079:181c`), *not* a stock XInput pad (there, `X`/`Y` sit at indices 2/3 rather than 3/4). Confirm indices with `ros2 topic echo /joy` or `jstest /dev/input/js0` and override via launch args.

Safety behaviour is intentional: caps start at **0.1 m/s / 0.1 rad/s** (raised in `velocity_step` increments up to `max_linear_velocity` 1.5 / `max_angular_velocity` 3.0), `input_timeout` 0.5 s auto-stops on joy dropout, L2+R2 together is E-stop, and `linear.y` is never published because the base cannot strafe.

## Operator surfaces

Two independent front-ends exist; both are pure consumers of the conversation topics/services above, so neither needs touching to change pipeline behaviour.

- `conversation_pipeline/chatbot_ui_node.py` (`ros2 run conversation_pipeline chatbot_ui`) — PyQt5 kiosk UI that streams tokens ChatGPT-style and calls the start/stop services. Needs `PyQt5`.
- `ivastbot_rviz_panel` — C++ RViz plugin (`pluginlib`, Qt) doing the same job docked in RViz. It polls until `session_node`'s services appear, then optimistically assumes the pipeline is ready, because TRANSIENT_LOCAL cache delivery to in-process subscribers is unreliable.

Both mirror the same status-colour convention as the physical LED.

## Gotchas

- **README.md is partly stale.** It predates `guide_node`, and it disagrees with the code on: the LLM model (README says GPT-4o; `llm_worker_node.py` uses `model='gpt-5'` with `reasoning_effort='minimal'`), the wheel radius multiplier (README says `0.545`; config says `1.122`), the STT model (launch default is `PhoWhisper-medium`, not `-base`), and the microphone (the shipped launch files use the Blink500, not the ReSpeaker). Trust the code and `docs/`.
- **`audio_common/`, `respeaker_ros/` and `markitdown/` are empty directories** in this tree. `stt_worker` imports `audio_common_msgs.msg.AudioData`, so `audio_common_msgs` must be installed from apt or vendored back in before the conversation stack builds.
- **`bringup/setup.py` declares a `scan_filter_node = bringup.scan_filter_node:main` entry point that does not exist** — the real node lives in the separate `scan_filter` package. The stale script is installed but broken.
- **`flydigi/` contains a nested duplicate of itself** (`flydigi/flydigi/package.xml`, `flydigi/flydigi/flydigi/`). Edit the top-level copy.
- `llm_worker` reads `OPENAI_API_KEY` from `$WS_ROOT/.env` via `python-dotenv`, defaulting `WS_ROOT` to `~/Documents/conversation_ws`. The laptop launch file exports `WS_ROOT` from its `ws_root` argument; running the node bare requires exporting it yourself.
- The LLM system prompt (`_SYSTEM_PROMPT` in `llm_worker_node.py`) is long, in Vietnamese, and load-bearing: it forbids the model from inventing turn-by-turn directions (the robot has no route graph), caps replies at 1–2 sentences, and forces comma-heavy punctuation so TTS prosody sounds natural. Non-`[.,]` punctuation is additionally stripped from streamed deltas by `_PUNCT_RE`. Treat prompt edits as behavioural changes, not cosmetics.
- `ConversationMemory` keeps the last 10 turns in process only and is cleared on every session deactivation — nothing is persisted between guests.
