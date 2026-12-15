#!/usr/bin/env bash
# ivastbot.sh — BẬT CẢ ROBOT BẰNG 1 LỆNH (chạy trên Jetson, sau khi bật nguồn: ssh vào Jetson rồi ./ivastbot.sh)
#
#   ./ivastbot.sh                    menu chọn mode
#   ./ivastbot.sh prod               chạy thật: Nav2 + dẫn đường + hội thoại + mặt robot
#   ./ivastbot.sh teleop             debug: lái bằng tay cầm (cắm ở ROSCUBE) + hội thoại + mặt
#   ./ivastbot.sh motion             debug: chat/nói "tiến 10 cm", "lùi 5 cm", "quay trái 30 độ", "dừng",
#                                    nhiều lệnh 1 câu, lưu ≤5 điểm tạm ("lưu vị trí là cửa" … "về cửa")
#   ./ivastbot.sh stop               dừng bánh xe, tắt hết (ROSCUBE + Jetson), đóng mặt
#   ./ivastbot.sh status             bảng kiểm tra ✔/✘
#   ./ivastbot.sh logs voice|face|kiosk|base|conv
#   ./ivastbot.sh setup              (1 lần) ghi biến DDS vào ~/.bashrc hai máy + tắt mặt cũ trên ROSCUBE
#
# Jetson: dịch vụ systemd ollama, robot-ai, robot-mic, robot-phone (tự bật lúc khởi động) + script này chạy
#         ivastbot_voice (ROS 2 Jazzy), mặt robot (~/ai/face, :8010) và Firefox kiosk.
# ROSCUBE (192.168.58.1, ssh bằng key): ~/ivastbot_roscube/robot_mode.sh (đẩy sang từ ~/ai/roscube_bundle).
# DDS: ROSCUBE không có default route -> multicast hỏng -> cả hai máy dùng Fast DDS unicast peers (file XML sinh ra bên dưới).
set -o pipefail
ROBOT="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"     # ~/ai/robot
AI="$(dirname "$ROBOT")"                                                   # ~/ai
ROSCUBE_IPS="${ROSCUBE_IP:-192.168.58.1 192.168.58.100}"   # IP ROSCUBE đổi theo cổng LAN cắm (eno1 .1 / enp89s0 .100)
ROSCUBE_IP="${ROSCUBE_IPS%% *}"; JETSON_IP="${JETSON_IP:-192.168.58.2}"; ROSCUBE="roscube@$ROSCUBE_IP"
RDIR="ivastbot_roscube"                                                    # thư mục trên ROSCUBE (~/)
LOG="$AI/logs/ivastbot"; mkdir -p "$LOG"
PROFILE="$ROBOT/fastdds_lan_peers.xml"
FACE_PORT=8010; FACE_PROFILE="$HOME/snap/firefox/common/ivastbot-face"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 "$ROSCUBE")
pick_roscube() {  # chọn IP ROSCUBE nào đang trả lời
    local ip; for ip in $ROSCUBE_IPS; do ping -c1 -W1 "$ip" >/dev/null 2>&1 && { ROSCUBE_IP=$ip; break; }; done
    ROSCUBE="roscube@$ROSCUBE_IP"; SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5 "$ROSCUBE")
}
DOMAIN="${IVASTBOT_DOMAIN:-1}"   # ROS_DOMAIN_ID của robot này (đổi 0 -> 1 ngày 3/11: robot nhóm khác dùng domain 0)
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE="$PROFILE"
export XAUTHORITY="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
export DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-unix:path=/run/user/$(id -u)/bus}"

G=$'\e[32m'; R=$'\e[31m'; Y=$'\e[33m'; B=$'\e[1m'; N=$'\e[0m'; FAILS=0
ok()   { echo "  ${G}✔${N} $*"; }
warn() { echo "  ${Y}!${N} $*"; }
bad()  { echo "  ${R}✘${N} $*"; FAILS=$((FAILS+1)); }
step() { echo; echo "${B}== $*${N}"; }
die()  { bad "$*"; exit 1; }
ros()  { ( set +u; source /opt/ros/jazzy/setup.bash; source "$HOME/ros2_ws/install/setup.bash"; "$@" ); }

gen_profile() {  # gen_profile <file> <ip máy bên kia> <partition>: peers = localhost + máy kia, 48 participant mỗi bên
    # cổng metatraffic unicast của participant i = 7400 + 250*domain + 10 + 2*i (chuẩn RTPS)
    # ros_discovery_info để trong partition riêng mỗi distro: Humble (ROSCUBE) đọc gói này của Jazzy (Jetson) bị lỗi
    # "Fast CDR / Bad alloc" và phình RAM tới khi bị OOM kill (ros2_control_node 15 GB, 3/11/2026). Topic/service thường không ảnh hưởng.
    python3 - "$1" "$2" "$3" "$DOMAIN" <<'EOF'
import sys
f, other, part, dom = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
qos = f"<qos><partition><names><name>{part}</name></names></partition></qos>"
loc = "\n".join(f"          <locator><udpv4><address>{a}</address><port>{7400 + 250 * dom + 10 + 2 * i}</port></udpv4></locator>"
                for a in ("127.0.0.1", other) for i in range(48))
open(f, "w").write(f"""<?xml version="1.0" encoding="UTF-8" ?>
<!-- sinh bởi ivastbot.sh: ROSCUBE không có default route nên multicast discovery hỏng -> tìm nhau bằng unicast -->
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <participant profile_name="ivastbot_lan" is_default_profile="true">
    <rtps><builtin><initialPeersList>
{loc}
    </initialPeersList></builtin></rtps>
  </participant>
  <data_writer profile_name="ros_discovery_info">{qos}</data_writer>
  <data_reader profile_name="ros_discovery_info">{qos}</data_reader>
</profiles>
""")
EOF
}

# ---------------------------------------------------------------- các bước
net() {
    step "1. Mạng Jetson ↔ ROSCUBE"
    # Cổng 10G (MGBE) của Jetson hay KẸT sau khi ROSCUBE khởi động lại: ROSCUBE báo link Up nhưng Jetson carrier=0 mãi.
    # Down/up end0 là lên lại (3/11/2026) -> tự làm khi 10 s không có link hoặc 30 s không ping được ROSCUBE.
    local t0 c bounced=0
    t0=$(date +%s)
    while true; do
        c=$(cat /sys/class/net/end0/carrier 2>/dev/null || echo 0)
        if [ "$c" = 1 ] && ip -4 addr show end0 | grep -q "$JETSON_IP/"; then
            pick_roscube; ping -c1 -W1 "$ROSCUBE_IP" >/dev/null 2>&1 && break
        fi
        local waited=$(( $(date +%s) - t0 ))
        if [ $bounced -lt 3 ] && { { [ "$c" != 1 ] && [ $waited -ge 10 ]; } || [ $waited -ge 30 ]; }; then
            warn "LAN tới ROSCUBE không lên (carrier=$c) -> reset cổng end0 (sudo, có thể hỏi mật khẩu)"
            sudo ip link set end0 down; sleep 2; sudo ip link set end0 up
            bounced=$((bounced + 1)); t0=$(date +%s); sleep 8; continue
        fi
        [ $bounced -ge 3 ] && [ $waited -ge 30 ] && break
        [ $waited = 0 ] && echo "    chờ link LAN / ROSCUBE khởi động…"
        sleep 2
    done
    ip -4 addr show end0 2>/dev/null | grep -q "$JETSON_IP/" && ok "end0 có $JETSON_IP (link $(cat /sys/class/net/end0/speed 2>/dev/null) Mb/s)" \
        || die "end0 chưa có link/IP $JETSON_IP sau 3 lần reset — kiểm tra dây LAN, đèn cổng, ROSCUBE đã bật chưa"
    ping -c1 -W1 "$ROSCUBE_IP" >/dev/null 2>&1 && ok "ping ROSCUBE $ROSCUBE_IP" || die "không ping được ROSCUBE $ROSCUBE_IP"
    for i in $(seq 1 15); do "${SSH[@]}" true 2>/dev/null && break; sleep 2; done
    "${SSH[@]}" true 2>/dev/null && ok "ssh $ROSCUBE (key)" || die "ssh $ROSCUBE lỗi — ssh-copy-id $ROSCUBE"
}

dds() {
    step "2. DDS (unicast peers)"
    gen_profile "$PROFILE" "$ROSCUBE_IP" ivastbot_jazzy
    gen_profile "$LOG/roscube_peers.xml" "$JETSON_IP" ivastbot_humble
    "${SSH[@]}" "mkdir -p ~/$RDIR" && scp -q -o BatchMode=yes "$LOG/roscube_peers.xml" "$ROSCUBE:$RDIR/fastdds_lan_peers.xml" \
        && scp -q -o BatchMode=yes "$AI/roscube_bundle/robot_mode.sh" "$ROSCUBE:$RDIR/robot_mode.sh" \
        && "${SSH[@]}" "chmod +x ~/$RDIR/robot_mode.sh" \
        && ok "profile + robot_mode.sh đã đẩy sang ROSCUBE" || die "không chép được sang ROSCUBE"
    grep -q "# >>> ivastbot dds >>>" ~/.bashrc || warn "terminal gõ ros2 tay chưa thấy ROSCUBE — chạy 1 lần: ./ivastbot.sh setup"
    ros ros2 daemon stop >/dev/null 2>&1; ros ros2 daemon start >/dev/null 2>&1
}

services() {
    step "3. Dịch vụ AI trên Jetson"
    local need=()
    for s in ollama robot-ai robot-mic robot-phone; do systemctl is-active --quiet "$s" || need+=("$s"); done
    if [ ${#need[@]} -gt 0 ]; then warn "chưa chạy: ${need[*]} -> sudo systemctl start (có thể hỏi mật khẩu)"; sudo systemctl start "${need[@]}"; fi
    for s in ollama robot-ai robot-mic robot-phone; do systemctl is-active --quiet "$s" && ok "$s" || bad "$s không chạy"; done
    # ReSpeaker cắm sau khi robot-mic đã mở thiết bị (hoặc USB nhận lại) -> luồng loa chết, PCM 'closed' -> không ra tiếng
    local rc; rc="$(aplay -l 2>/dev/null | grep -i respeaker | head -1 | sed -E 's/card ([0-9]+).*/\1/')"
    if [ -n "$rc" ]; then
        if ! curl -s -m 1 localhost:8003/state >/dev/null || grep -q closed "/proc/asound/card$rc/pcm0p/sub0/status" 2>/dev/null; then
            warn "ReSpeaker có cắm nhưng robot-mic chưa mở loa -> restart robot-mic"; sudo systemctl restart robot-mic
            for i in $(seq 1 15); do curl -s -m 1 localhost:8003/state >/dev/null && break; sleep 1; done
        fi
        grep -q closed "/proc/asound/card$rc/pcm0p/sub0/status" 2>/dev/null && bad "loa ReSpeaker chưa mở được" || ok "ReSpeaker: mic + loa đã mở (card $rc)"
    else
        warn "chưa cắm ReSpeaker (USB 2886:0018) -> robot chưa nghe/nói được, vẫn chat chữ được"
    fi
    echo -n "    chờ robot-ai nạp model"
    for i in $(seq 1 90); do curl -s -m 2 localhost:8000/health | grep -q '"warm": *true' && break; echo -n .; sleep 2; done; echo
    curl -s -m 2 localhost:8000/health | grep -q '"warm": *true' && ok "robot-ai sẵn sàng (LLM đã nạp)" || bad "robot-ai chưa sẵn sàng (journalctl -u robot-ai)"
    systemctl is-active --quiet robot-vision && ok "robot-vision (camera)" || warn "robot-vision không chạy (chưa cắm camera?) — mặt vẫn chạy, không nhìn theo người"
}

roscube() {
    step "4. ROSCUBE: base$( [ "$1" = prod ] && echo " + Nav2") + session/guide (mode $1)"
    "${SSH[@]}" "ROS_DOMAIN_ID=$DOMAIN ~/$RDIR/robot_mode.sh start $1" 2>&1 | sed 's/^/    /'
}

jetson_nodes() {
    step "5. Jetson: ivastbot_voice + mặt robot"
    tmux kill-session -t ivastbot-jetson 2>/dev/null
    tmux new-session -d -s ivastbot-jetson -n face \
        "IVASTBOT_MODE=$1 $AI/bin/python $AI/face/face_server.py --port $FACE_PORT 2>&1 | tee $LOG/face.log; sleep 1d"
    tmux new-window -t ivastbot-jetson -n voice "bash -c 'source /opt/ros/jazzy/setup.bash && source $HOME/ros2_ws/install/setup.bash && \
        ros2 run jetson_ai_bridge ivastbot_voice --ros-args -p mode:=$1 2>&1 | tee $LOG/voice.log; sleep 1d'"
    for i in $(seq 1 20); do curl -s -m 1 "localhost:$FACE_PORT/state" >/dev/null && break; sleep 0.5; done
    curl -s -m 1 "localhost:$FACE_PORT/state" >/dev/null && ok "mặt robot http://$JETSON_IP:$FACE_PORT/" || bad "face_server lỗi (./ivastbot.sh logs face)"
    for i in $(seq 1 30); do grep -q "IVASTBot voice ready" "$LOG/voice.log" 2>/dev/null && break; sleep 0.5; done
    grep -q "IVASTBot voice ready" "$LOG/voice.log" && ok "ivastbot_voice (mode=$1)" || bad "ivastbot_voice chưa lên (./ivastbot.sh logs voice)"
    kiosk
}

find_display() {  # qua ssh không có DISPLAY: thử từng X server đang chạy (GDM thường cho phiên người dùng là :1)
    [ -n "${DISPLAY:-}" ] && xset q >/dev/null 2>&1 && return 0
    local x; for x in /tmp/.X11-unix/X*; do
        [ -e "$x" ] || continue; DISPLAY=":${x##*/X}" xset q >/dev/null 2>&1 && { export DISPLAY=":${x##*/X}"; return 0; }
    done; return 1
}

kiosk() {
    pkill -f -- "--profile $FACE_PROFILE" 2>/dev/null; sleep 1
    if ! loginctl list-sessions --no-legend 2>/dev/null | grep -q "$(id -un).*seat0" || ! find_display; then
        warn "chưa có ai đăng nhập desktop Jetson -> chưa mở được mặt trên màn (đăng nhập rồi chạy: ./ivastbot.sh face)"; return
    fi
    mkdir -p "$FACE_PROFILE"
    cat > "$FACE_PROFILE/user.js" <<'EOF'
user_pref("browser.shell.checkDefaultBrowser", false);
user_pref("browser.sessionstore.resume_from_crash", false);
user_pref("browser.startup.homepage_override.mstone", "ignore");
user_pref("browser.aboutwelcome.enabled", false);
user_pref("datareporting.policy.dataSubmissionEnabled", false);
user_pref("toolkit.telemetry.reportingpolicy.firstRun", false);
user_pref("full-screen-api.warning.timeout", 0);
user_pref("browser.tabs.warnOnClose", false);
user_pref("dom.disable_open_during_load", false);
EOF
    gsettings set org.gnome.desktop.session idle-delay 0 2>/dev/null
    gsettings set org.gnome.desktop.screensaver lock-enabled false 2>/dev/null
    gsettings set org.gnome.desktop.screensaver idle-activation-enabled false 2>/dev/null
    xset s off -dpms 2>/dev/null
    setsid nohup firefox --new-instance --profile "$FACE_PROFILE" --kiosk "http://localhost:$FACE_PORT/" \
        >"$LOG/kiosk.log" 2>&1 </dev/null &
    sleep 4; pgrep -f -- "--profile $FACE_PROFILE" >/dev/null && ok "mặt robot đang hiện toàn màn hình (Firefox kiosk)" \
        || bad "Firefox kiosk không mở được (./ivastbot.sh logs kiosk)"
}

# ---------------------------------------------------------------- kiểm tra
check() {
    local mode="$1"; step "6. Kiểm tra cả hệ thống"
    # Humble <-> Jazzy không thấy node của nhau (ros_discovery_info tách partition, xem gen_profile) -> hỏi từng máy
    local JN RN; JN="$(ros ros2 node list --no-daemon --spin-time 4 2>/dev/null)"
    RN="$("${SSH[@]}" "source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
        FASTRTPS_DEFAULT_PROFILES_FILE=~/$RDIR/fastdds_lan_peers.xml; ros2 node list --no-daemon --spin-time 4" 2>/dev/null)"
    grep -qx /ivastbot_voice <<<"$JN" && ok "Jetson: node /ivastbot_voice" || bad "Jetson: không thấy /ivastbot_voice"
    for n in /session_node /guide_node /controller_manager; do
        grep -qx "$n" <<<"$RN" && ok "ROSCUBE: node $n" || bad "ROSCUBE: không thấy node $n"
    done
    local MEM; MEM="$("${SSH[@]}" "free | awk '/Mem:/{printf \"%d\", \$3*100/\$2}'" 2>/dev/null)"
    [ -n "$MEM" ] && { [ "$MEM" -lt 70 ] && ok "RAM ROSCUBE ${MEM}%" || bad "RAM ROSCUBE ${MEM}% — có node phình bộ nhớ? (./ivastbot.sh logs base)"; }
    timeout 8 bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo --once /drivetrain_controller/odom nav_msgs/msg/Odometry" >/dev/null 2>&1 \
        && ok "odom bánh xe có dữ liệu" || bad "không có odom (/drivetrain_controller/odom)"
    timeout 8 bash -c "source /opt/ros/jazzy/setup.bash; ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --qos-reliability best_effort" >/dev/null 2>&1 \
        && ok "lidar /scan có dữ liệu" || bad "không có /scan (lidar)"
    if [ "$mode" = prod ]; then
        ros ros2 action list 2>/dev/null | grep -qx /navigate_to_pose && ok "Nav2 /navigate_to_pose sẵn sàng" || bad "chưa có Nav2 /navigate_to_pose"
    fi
    "${SSH[@]}" "source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=~/$RDIR/fastdds_lan_peers.xml; \
        timeout 10 ros2 topic echo --once /conversation/llm/ready std_msgs/msg/Bool" 2>/dev/null | grep -q "data: true" \
        && ok "ROSCUBE nhận được 'AI Jetson sẵn sàng' (/conversation/llm/ready)" || bad "ROSCUBE chưa thấy /conversation/llm/ready từ Jetson"
    curl -s -m 2 "localhost:$FACE_PORT/state" >/dev/null && ok "mặt robot :$FACE_PORT" || bad "mặt robot không trả lời"
    curl -s -m 1 localhost:8003/state >/dev/null && ok "mic ReSpeaker + loa (robot-mic :8003)" \
        || warn "robot-mic chưa mở cổng: chưa cắm ReSpeaker -> chưa nói/nghe được, vẫn chat chữ được (trang :8443 hoặc phím T trên mặt)"
}

summary() {
    echo
    if [ $FAILS -eq 0 ]; then echo "${G}${B}== IVASTBOT 2.0 đã chạy — mode $1${N}"; else echo "${R}${B}== Có $FAILS lỗi ở trên — mode $1${N}"; fi
    echo "   Chat/nút nói:  https://$(hostname -I | awk '{print $1}'):8443/   ·   Mặt robot: http://$JETSON_IP:$FACE_PORT/"
    case "$1" in
        prod)   echo "   Robot dẫn đường thật. Dừng khẩn: ./ivastbot.sh stop" ;;
        teleop) echo "   Lái bằng tay cầm (cắm receiver vào ROSCUBE). Dừng: ./ivastbot.sh stop" ;;
        motion) echo "   Chat/nói: \"tiến 10 cm\", \"lùi 5 cm\", \"quay trái 30 độ\", \"dừng\" (tiến ≤50 cm, lùi ≤20 cm, quay ≤180°)."
                echo "   Nhiều lệnh 1 câu: \"lên 10 cm, xoay trái 15 độ và tiến tiếp 20 cm\"."
                echo "   Điểm tạm (≤5, theo odom): \"lưu vị trí là cửa\" … \"về cửa\" · \"các điểm đã lưu\" · \"xóa điểm cửa\" / \"xóa hết điểm\"." ;;
    esac
    echo "   Log: ./ivastbot.sh logs voice|face|base|conv     Tắt: ./ivastbot.sh stop"
}

start() {
    local mode="$1"
    echo "${B}IVASTBOT 2.0 — khởi động mode ${mode^^}${N}"
    if [ "$mode" = prod ]; then
        read -r -p "Robot đã đặt ở ĐIỂM ĐÓN KHÁCH, đúng hướng như lúc làm bản đồ? [y/N] " a
        [[ "$a" =~ ^[yY]$ ]] || { echo "Đặt robot về điểm đón khách rồi chạy lại."; exit 1; }
    fi
    net; dds; services; roscube "$mode"; jetson_nodes "$mode"; check "$mode"; summary "$mode"
}

stop_all() {
    echo "${B}Dừng IVASTBOT${N}"
    "${SSH[@]}" "ROS_DOMAIN_ID=$DOMAIN ~/$RDIR/robot_mode.sh stop" 2>&1 | sed 's/^/    /' || warn "không ssh được ROSCUBE"
    tmux kill-session -t ivastbot-jetson 2>/dev/null && ok "đã tắt ivastbot_voice + mặt robot"
    pkill -f -- "--profile $FACE_PROFILE" 2>/dev/null && ok "đã đóng Firefox kiosk"
    pkill -f "lib/jetson_ai_bridge/ivastbot_voic[e]" 2>/dev/null
    ok "xong (dịch vụ AI systemd vẫn chạy, không cần tắt)"
}

setup_once() {
    # 1 lần, do người dùng tự chạy: ghi FASTRTPS_DEFAULT_PROFILES_FILE vào ~/.bashrc hai máy (gõ ros2 tay cũng thấy nhau)
    # + tắt autostart mặt cũ trên ROSCUBE (mặt đã chuyển sang Jetson)
    echo "${B}Cài 1 lần${N}"; gen_profile "$PROFILE" "$ROSCUBE_IP" ivastbot_jazzy
    if ! grep -q "# >>> ivastbot dds >>>" ~/.bashrc; then
        printf '\n# >>> ivastbot dds >>>  (ROSCUBE không có default route -> multicast hỏng -> dùng unicast peers)\nexport FASTRTPS_DEFAULT_PROFILES_FILE=%s\n# <<< ivastbot dds <<<\n' "$PROFILE" >> ~/.bashrc
        ok "Jetson ~/.bashrc: đã thêm FASTRTPS_DEFAULT_PROFILES_FILE"
    else ok "Jetson ~/.bashrc đã có"; fi
    dds >/dev/null && "${SSH[@]}" "ROS_DOMAIN_ID=$DOMAIN ~/$RDIR/robot_mode.sh setup" | sed 's/^/    /'
}

menu() {
    echo "${B}IVASTBOT 2.0${N} — chọn mode:"
    echo "  1) prod    chạy thật: Nav2 + dẫn đường + hội thoại + mặt"
    echo "  2) teleop  debug: lái bằng tay cầm"
    echo "  3) motion  debug: chat/nói tiến-lùi-xoay"
    echo "  4) stop    tắt hết"
    read -r -p "Chọn [1-4]: " c
    case "$c" in 1) start prod;; 2) start teleop;; 3) start motion;; 4) stop_all;; *) echo "?"; exit 1;; esac
}

pick_roscube
case "${1:-}" in
    "")                 menu ;;
    prod|teleop|motion) start "$1" ;;
    stop)               stop_all ;;
    status)             MODE="$(grep -o 'mode=[a-z]*' "$LOG/voice.log" 2>/dev/null | head -1 | cut -d= -f2)"
                        "${SSH[@]}" "ROS_DOMAIN_ID=$DOMAIN ~/$RDIR/robot_mode.sh status" 2>&1 | sed 's/^/    /'; check "${MODE:-motion}"; summary "${MODE:-?}" ;;
    face)               kiosk ;;
    setup)              setup_once ;;
    logs)               case "${2:-voice}" in
                            base|conv) "${SSH[@]}" "ROS_DOMAIN_ID=$DOMAIN ~/$RDIR/robot_mode.sh logs $2 ${3:-80}" ;;
                            *)         tail -n "${3:-80}" "$LOG/${2:-voice}.log" ;;
                        esac ;;
    *)                  sed -n 2,12p "$0"; exit 1 ;;
esac
