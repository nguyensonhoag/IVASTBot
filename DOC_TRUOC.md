# IVASTBot 2.0 – gói code tổng hợp (03/12/2026)

Robot lễ tân – dẫn đường, Viện Vật lý (VAST), nhóm TS. Ngô Mạnh Tiến.
Gói chỉ chứa **mã nguồn + cấu hình** (không model, không log, không build). Lấy từ Jetson AGX Orin (`jetson-ai`, user `iop`).
Thay cho gói cũ `IVASTBot_transfer_20261006.zip` (thiếu tích hợp 26/10, face, `ivastbot.sh`, motion, fix DDS 3/11).

## Cấu trúc

| Thư mục | Nội dung | Vị trí gốc |
|---|---|---|
| `jetson_ai/robot/` | AI chính: `ai_server.py` (:8000 /stt /chat /tts /converse…), `guard.py`, `prompt.py`, `rag.py`, `mic_loop.py` (bấm để nói, :8003), `vision*.py`, `pronounce.py`, `models.yaml`/`guard.yaml`/`mic.yaml`/`pronounce.yaml`/`stt_hints.yaml`, `knowledge.md`, test/eval, **`ivastbot.sh`** (khởi động 1 lệnh: prod/teleop/motion/stop/status/logs/setup), `fastdds_lan_peers.xml`, `systemd/` (robot-ivastbot, end0-watchdog) | `~/ai/robot/` (`~/ivastbot.sh` là symlink) |
| `jetson_ai/face/` | Mặt robot: `face_server.py` (:8010) + `face.html` | `~/ai/face/` |
| `jetson_ai/phone/` | Trang nút bấm + transcript (HTTPS :8443) | `~/ai/phone/` |
| `jetson_ai/knowledge/` | Vault kiến thức (Obsidian, nạp vào system prompt) | `~/ai/knowledge/` |
| `jetson_ai/portable/ivastbot-lite/` | Bộ chạy thử laptop (đã bỏ `models/` – giọng Piper nằm trong `ivastbot-lite.zip` gốc hoặc tải lại) | `~/ai/portable/` |
| `jetson_ai/bin/` | Lệnh tắt: aistart/aistop/aimic/aieval/aiguard-test/aipipe/aisay… | `~/.local/bin/` |
| `jetson_ros/jetson_ai_bridge/` | ROS 2 Jazzy trên Jetson: `ivastbot_voice.py` (vai stt/llm/tts của conversation_msgs), `motion_cmd.py` (lệnh di chuyển tiếng Việt, đánh dấu vị trí) + test | `~/ros2_ws/src/` |
| `base_roscube/IVASTBot-main/` | Code base ROSCUBE (Humble): bringup, ids830_hw, navigation, slam, sllidar, urdf, conversation_msgs/pipeline/workers… | `~/IVASTBot-main/` (bản mới nhất trên Jetson) |
| `base_roscube/roscube_bundle/` | `robot_mode.sh` (scp sang ROSCUBE mỗi lần chạy) + `ivastbot_roscube/` (setup.sh, test.sh, run.sh, src conversation_*) | `~/ai/roscube_bundle/` |
| `base_roscube/tham-khao_ban-Downloads/` | CLAUDE.md, docs, best_map từ bản IVASTBot-main cũ hơn trong `~/Downloads` | `~/Downloads/IVASTBot-main/` |
| `system/` | Unit systemd đang cài trên Jetson (robot-ai/mic/phone/tts/vision, ros-ai-bridge, end0-watchdog, jetson-clocks, override ollama) + `jetson_bashrc` | `/etc/systemd/system/`, `~/.bashrc` |
| `claude-memory/` | Ghi chú bối cảnh dự án (các quyết định đã chốt, bài học) | `~/.claude/projects/-home-iop/memory/` |

## Lưu ý
- **Chưa có** bản `~/ivastbot_ws` / `~/ivastbot_roscube` đang chạy trên ROSCUBE (192.168.58.1 không kết nối được lúc đóng gói). Bản trong `base_roscube/roscube_bundle/ivastbot_roscube/` là bản nguồn đã đẩy sang ROSCUBE.
- Model không kèm: Ollama `qwen3:4b-instruct-2507-q4_K_M`, `qwen3:1.7b`; Whisper large-v3-turbo; Piper `vi_VN-vais1000-medium`, `en_US-amy-medium`; InsightFace buffalo_s; bge-m3. Tên/tham số ở `jetson_ai/robot/models.yaml`.
- Mạng: Jetson end0 192.168.58.2/24 ↔ ROSCUBE eno1 192.168.58.1; ROS_DOMAIN_ID=1; Fast DDS initialPeersList (`fastdds_lan_peers.xml`) vì ROSCUBE không có route multicast.
