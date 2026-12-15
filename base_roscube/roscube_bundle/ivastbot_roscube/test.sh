#!/usr/bin/env bash
# test.sh — kiểm tra conversation trên ROSCUBE và đường nối với Jetson.
#
#   ./test.sh                 kiểm tra nhanh: build, waypoint/alias, mạng, DDS thấy Jetson, Nav2. Không chạy node nào.
#   ./test.sh fake            chạy session_node + guide_node với Nav2 GIẢ rồi test cả chuỗi
#                             nói -> Jetson -> dẫn đường -> goal. Robot KHÔNG di chuyển.
#                             (tắt run.sh trước; Nav2 thật bật hay không đều được)
#   ./test.sh fake --local    như trên nhưng chỉ phần trên ROSCUBE, không cần Jetson
#   ./test.sh move "phòng PLC"   robot ĐI THẬT tới phòng đó (cần nav_bringup + run.sh đang chạy)
set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$HOME/ivastbot_ws}"
JETSON_IP="${JETSON_IP:-192.168.58.2}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# ROSCUBE không có default route -> multicast hỏng -> unicast peers (file do ivastbot.sh trên Jetson sinh ra)
[ -f "$HERE/fastdds_lan_peers.xml" ] && export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$HERE/fastdds_lan_peers.xml}"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$WS/install/setup.bash" 2>/dev/null || { echo "Chưa build: chạy ./setup.sh trước"; exit 1; }

FAILS=0
ok()   { echo -e "  \e[32m✔\e[0m $*"; }
warn() { echo -e "  \e[33m!\e[0m $*"; }
bad()  { echo -e "  \e[31m✘\e[0m $*"; FAILS=$((FAILS+1)); }

nodes() { ros2 node list --no-daemon --spin-time 5 2>/dev/null; }

check() {
    echo "== 1. Gói & môi trường"
    for p in conversation_msgs conversation_pipeline conversation_workers; do
        ros2 pkg prefix "$p" >/dev/null 2>&1 && ok "$p đã cài" || bad "$p chưa cài (chạy ./setup.sh)"
    done
    [ -z "$(ros2 pkg executables conversation_workers 2>/dev/null | grep llm_worker)" ] \
        && ok "llm_worker (OpenAI) đã bỏ" || bad "vẫn còn llm_worker — chạy lại ./setup.sh"
    ok "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  RMW=$RMW_IMPLEMENTATION  ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY (Jetson: 1 / fastrtps)"

    echo "== 2. Waypoint & tên gọi"
    python3 - <<'EOF' || FAILS=$((FAILS+1))
import sys
from conversation_pipeline.waypoint_matcher import WaypointMatcher, resolve_aliases_path, resolve_waypoints_path
wp, al = resolve_waypoints_path(''), resolve_aliases_path('')
m = WaypointMatcher.from_files(wp, al)
print(f'  waypoints: {wp}')
for k, v in m.waypoints.items():
    print(f'    {k:16s} x={v["x"]:9.4f} y={v["y"]:8.4f}')
bad = 0
missing = set(m.aliases) - set(m.waypoints)
if missing:
    print(f'  \033[31m✘\033[0m alias trỏ tới waypoint không có: {sorted(missing)}'); bad += 1
cases = {'dẫn tôi đến phòng thực hành': 'phong_robot', 'đưa tôi tới phòng PLC': 'phong_plc',
         'cho tôi đi phòng thầy Tiến': 'phong_thay_tien', 'tôi muốn đi nhà vệ sinh': 'nha_ve_sinh',
         'về sảnh': 'diem_don_khach', 'dẫn tôi đến phòng hóa sinh': None}
for text, want in cases.items():
    got = m.find(text)
    if got == want: print(f'  \033[32m✔\033[0m "{text}" -> {got}')
    else: print(f'  \033[31m✘\033[0m "{text}" -> {got} (cần {want})'); bad += 1
sys.exit(1 if bad else 0)
EOF

    echo "== 3. Mạng tới Jetson ($JETSON_IP)"
    ping -c2 -W1 "$JETSON_IP" >/dev/null && ok "ping OK" || bad "không ping được Jetson — kiểm tra dây LAN / IP 192.168.58.x"
    N="$(nodes)"
    # Humble không liệt kê được node Jazzy (ros_discovery_info tách partition) -> kiểm tra bằng topic của ivastbot_voice
    if timeout 10 ros2 topic echo --once /conversation/llm/ready std_msgs/msg/Bool 2>/dev/null | grep -q "data: true"; then
        ok "nhận được /conversation/llm/ready=true từ Jetson (ivastbot_voice + AI Jetson sẵn sàng)"
    else
        bad "không nhận được /conversation/llm/ready=true từ Jetson"
        echo "      - Trên Jetson đã chạy ./ivastbot.sh chưa? (nó bật ivastbot_voice và sinh $HERE/fastdds_lan_peers.xml)"
        echo "      - ROS_DOMAIN_ID 2 máy giống nhau? tường lửa (sudo ufw status)?"
    fi

    echo "== 4. Nav2 trên ROSCUBE"
    if ros2 action list 2>/dev/null | grep -qx /navigate_to_pose; then
        ok "có action /navigate_to_pose (Nav2 đang chạy)"
    else
        warn "chưa có /navigate_to_pose — bật nav_bringup.launch.py trước khi chạy thật (test.sh fake không cần)"
    fi
    grep -qx /guide_node <<<"$N" && ok "guide_node đang chạy" || warn "guide_node chưa chạy (./run.sh)"
    grep -qx /session_node <<<"$N" && ok "session_node đang chạy" || warn "session_node chưa chạy (./run.sh)"
}

fake() {
    N="$(nodes)"
    if grep -qxE '/guide_node|/session_node' <<<"$N"; then
        echo "guide_node/session_node đang chạy — tắt run.sh (Ctrl+C) rồi chạy lại test.sh fake"; exit 1
    fi
    LOG="$(mktemp -d /tmp/ivastbot_test.XXXX)"
    echo "== Launch session_node + guide_node với Nav2 giả (/fake_navigate_to_pose). Log: $LOG"
    # nhóm tiến trình riêng để lúc xong tắt được cả launch lẫn các node con
    setsid ros2 launch conversation_pipeline conversation_roscube.launch.py \
        navigate_action:=/fake_navigate_to_pose > "$LOG/launch.log" 2>&1 &
    LPID=$!
    trap 'kill -TERM -- -$LPID 2>/dev/null; sleep 3; kill -KILL -- -$LPID 2>/dev/null' EXIT
    sleep 4
    python3 "$HERE/tools/pipeline_test.py" "$@"
    RC=$?
    if [ $RC -ne 0 ]; then
        echo; echo "-- 30 dòng cuối log launch:"; tail -30 "$LOG/launch.log"
    fi
    exit $RC
}

move() {
    ROOM="$1"
    [ -n "$ROOM" ] || { echo 'cách dùng: ./test.sh move "phòng PLC"'; exit 1; }
    ros2 action list 2>/dev/null | grep -qx /navigate_to_pose || { echo "Nav2 chưa chạy (nav_bringup)"; exit 1; }
    grep -qx /guide_node <<<"$(nodes)" || { echo "guide_node chưa chạy (./run.sh)"; exit 1; }
    read -r -p "Robot sẽ ĐI THẬT tới \"$ROOM\". Đường đi trống, có người trông? [y/N] " a
    [ "$a" = y ] || [ "$a" = Y ] || exit 0
    ros2 service call /conversation/guide/start conversation_msgs/srv/StartGuide "{room_name: '$ROOM'}"
    echo "Dừng khẩn: ros2 service call /conversation/guide/cancel std_srvs/srv/Trigger"
}

case "${1:-check}" in
    check) check; echo; [ $FAILS -eq 0 ] && echo "== OK hết" || echo "== $FAILS lỗi"; exit $FAILS ;;
    fake)  shift; fake "$@" ;;
    move)  shift; move "$1" ;;
    *)     sed -n 2,11p "$0"; exit 1 ;;
esac
