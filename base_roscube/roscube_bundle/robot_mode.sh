#!/usr/bin/env bash
# robot_mode.sh — phần ROSCUBE của ivastbot.sh (Jetson đẩy file này sang ~/ivastbot_roscube/ mỗi lần chạy).
# Không cần gọi tay; nếu muốn:
#   ./robot_mode.sh start prod|teleop|motion     bật base (+Nav2 nếu prod) + session_node/guide_node trong tmux "ivastbot"
#   ./robot_mode.sh stop                         dừng robot (Twist 0) rồi tắt hết
#   ./robot_mode.sh status | logs base|conv | setup
set -o pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$HOME/ivastbot_ws}"
LOGDIR="$HOME/.ros/ivastbot"; mkdir -p "$LOGDIR"
PROFILE="$HERE/fastdds_lan_peers.xml"
ENV="export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-1} ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=$PROFILE"
SRC="source /opt/ros/humble/setup.bash && source $WS/install/setup.bash"
eval "$ENV"; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash" 2>/dev/null || { echo "✘ chưa build $WS"; exit 1; }

say() { echo "[roscube] $*"; }

setup() {
    # 1 lần: biến môi trường ROS LAN vào ~/.bashrc (gõ ros2 tay cũng thấy Jetson) + tắt mặt robot cũ (đã chuyển sang Jetson)
    if ! grep -q "# >>> ivastbot dds >>>" ~/.bashrc; then
        printf '\n# >>> ivastbot dds >>>  (ROSCUBE không có default route -> multicast hỏng -> dùng unicast peers)\nexport FASTRTPS_DEFAULT_PROFILES_FILE=%s\n# <<< ivastbot dds <<<\n' "$PROFILE" >> ~/.bashrc
        say "đã thêm FASTRTPS_DEFAULT_PROFILES_FILE vào ~/.bashrc"
    fi
    if [ -f ~/.config/autostart/face.desktop ]; then
        mv ~/.config/autostart/face.desktop ~/.config/autostart/face.desktop.disabled
        say "đã tắt autostart mặt cũ (face.desktop -> face.desktop.disabled)"
    fi
}

zero() {  # dừng bánh xe nếu controller đang chạy
    timeout 4 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1 || true
}

stop() {
    if tmux has-session -t ivastbot 2>/dev/null || tmux has-session -t base 2>/dev/null; then zero; fi
    for s in ivastbot base; do tmux kill-session -t "$s" 2>/dev/null && say "đã tắt tmux $s"; done
    # launch con còn sót (Ctrl+C không tới)
    pkill -INT -f "ros2 launch (bringup|conversation_pipeline)" 2>/dev/null; sleep 2
    pkill -KILL -f "ros2 launch (bringup|conversation_pipeline)" 2>/dev/null
    pkill -f "ros2_control_node|sllidar_node|scan_filter_node|session_node|guide_node|joy_node|gamepad_teleop" 2>/dev/null
    true
}

win() {  # win <tên> <lệnh>: cửa sổ tmux chạy lệnh, log ra ~/.ros/ivastbot/<tên>.log
    local name="$1"; shift
    local cmd="$ENV && $SRC && $* 2>&1 | tee $LOGDIR/$name.log"
    if tmux has-session -t ivastbot 2>/dev/null; then tmux new-window -t ivastbot -n "$name" "bash -c '$cmd; echo; echo [đã dừng]; sleep 1d'"
    else tmux new-session -d -s ivastbot -n "$name" "bash -c '$cmd; echo; echo [đã dừng]; sleep 1d'"; fi
}

wait_for() {  # wait_for <mô tả> <giây> <lệnh kiểm tra>
    local what="$1" t="$2"; shift 2
    for _ in $(seq 1 "$t"); do eval "$*" >/dev/null 2>&1 && { say "✔ $what"; return 0; }; sleep 1; done
    say "✘ quá ${t}s chưa thấy: $what"; return 1
}

start() {
    local mode="$1"
    case "$mode" in prod|teleop|motion) ;; *) echo "mode phải là prod|teleop|motion"; exit 2;; esac
    stop >/dev/null
    # mặt cũ (Chromium kiosk robot_face.html, autostart) đã chuyển sang Jetson -> tắt mỗi lần chạy (không sửa autostart)
    pkill -f "chromium.*robot_face.html|chrome.*robot_face.html" 2>/dev/null && say "đã tắt mặt cũ (Chromium) trên ROSCUBE"
    ros2 daemon stop >/dev/null 2>&1; ros2 daemon start >/dev/null 2>&1   # daemon cũ không có profile -> không thấy gì
    [ -e /dev/ttyACM0 ] || say "! không thấy /dev/ttyACM0 (CAN motor)"
    [ -e /dev/ttyUSB0 ] || say "! không thấy /dev/ttyUSB0 (lidar)"
    case "$mode" in
        prod)   win base "ros2 launch bringup nav_bringup.launch.py rviz:=false teleop:=false"
                wait_for "Nav2 /navigate_to_pose" 120 "ros2 action list | grep -qx /navigate_to_pose" || true ;;
        teleop) [ -e /dev/input/js0 ] || say "! không thấy tay cầm (/dev/input/js0) — cắm receiver vào ROSCUBE"
                win base "ros2 launch bringup bringup.launch.py teleop:=true" ;;
        motion) win base "ros2 launch bringup bringup.launch.py teleop:=false" ;;
    esac
    wait_for "drivetrain_controller (motor)" 40 "grep -q 'Configured and activated .*drivetrain_controller' $LOGDIR/base.log" || true
    win conv "ros2 launch conversation_pipeline conversation_roscube.launch.py"
    wait_for "session_node + guide_node" 30 "ros2 node list | grep -qx /guide_node && ros2 node list | grep -qx /session_node" || true
}

status() {
    tmux list-windows -t ivastbot 2>/dev/null | sed 's/^/  tmux: /' || say "tmux ivastbot không chạy"
    ros2 node list --no-daemon --spin-time 3 2>/dev/null | tr '\n' ' '; echo
}

case "${1:-}" in
    setup)  setup ;;
    start)  start "${2:-}" ;;
    stop)   stop ;;
    zero)   zero ;;
    status) status ;;
    logs)   tail -n "${3:-60}" "$LOGDIR/${2:-base}.log" ;;
    *)      sed -n 2,7p "$0"; exit 1 ;;
esac
