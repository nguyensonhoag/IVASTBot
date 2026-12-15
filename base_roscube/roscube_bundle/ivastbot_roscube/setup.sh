#!/usr/bin/env bash
# setup.sh — cài bản conversation mới (đã bỏ OpenAI, LLM chạy trên Jetson) lên ROSCUBE.
#
#   ./setup.sh                      # workspace mặc định ~/Documents/ivastbot_ws
#   WS=~/ivastbot_ws ./setup.sh     # workspace khác
#
# Việc script làm:
#   1. tìm 3 gói conversation_* đang có trong workspace, nén lại làm backup
#   2. thay bằng bản mới trong src/ của bundle này
#   3. colcon build 3 gói đó (Humble)
#   4. thêm biến môi trường ROS mạng LAN vào ~/.bashrc (domain 0, fastrtps, không localhost-only)
# Không đụng tới Nav2, map, driver hay gói nào khác. Chạy lại nhiều lần không sao.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$HOME/Documents/ivastbot_ws}"
PKGS=(conversation_msgs conversation_pipeline conversation_workers)
DOMAIN="${ROS_DOMAIN:-1}"
JETSON_IP="${JETSON_IP:-192.168.58.2}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"

ok()   { echo -e "  \e[32m✔\e[0m $*"; }
warn() { echo -e "  \e[33m!\e[0m $*"; }
die()  { echo -e "  \e[31m✘\e[0m $*"; exit 1; }

echo "== 0. Kiểm tra"
[ -f "$ROS_SETUP" ] || die "Không thấy $ROS_SETUP — script này dành cho ROSCUBE (Humble)."
[ -d "$WS/src" ] || die "Không thấy workspace $WS/src (đặt WS=... nếu ở chỗ khác)."
command -v colcon >/dev/null || die "Thiếu colcon: sudo apt install python3-colcon-common-extensions"
ok "workspace: $WS"

echo "== 1. Backup bản cũ"
STAMP="$(date +%Y%m%d-%H%M%S)"
BK="$WS/backup_conversation_$STAMP.tgz"
declare -A DEST
OLD=()
for p in "${PKGS[@]}"; do
    # gói có thể nằm thẳng trong src/ hoặc trong 1 thư mục con (vd src/IVASTBot-main/)
    found="$(find "$WS/src" -maxdepth 3 -type f -name package.xml -path "*/$p/package.xml" 2>/dev/null | head -1)"
    if [ -n "$found" ]; then
        d="$(dirname "$found")"; DEST[$p]="$d"; OLD+=("${d#"$WS"/}")
    else
        DEST[$p]="$WS/src/$p"
    fi
done
if [ ${#OLD[@]} -gt 0 ]; then
    tar -czf "$BK" -C "$WS" "${OLD[@]}"
    ok "đã backup: $BK"
    ok "khôi phục:  tar -xzf $BK -C $WS && (cd $WS && colcon build --symlink-install --packages-select ${PKGS[*]})"
else
    warn "chưa có gói conversation_* nào trong workspace — cài mới"
fi

echo "== 2. Chép bản mới"
for p in "${PKGS[@]}"; do
    d="${DEST[$p]}"
    mkdir -p "$d"
    # --delete để xoá file đã bỏ (llm_worker_node.py, conversation_memory.py)
    if command -v rsync >/dev/null; then
        rsync -a --delete --exclude __pycache__ "$HERE/src/$p/" "$d/"
    else
        rm -rf "${d:?}" && cp -a "$HERE/src/$p" "$d"
    fi
    ok "$p -> ${d#"$WS"/}"
done
# entry point cũ của llm_worker còn sót trong install/ thì xoá
rm -f "$WS/install/conversation_workers/lib/conversation_workers/llm_worker"
# waypoint trên ROSCUBE khác bản Jetson đang dùng thì báo (Jetson cũng đọc file này để nhận câu dẫn đường)
WP="$(find "$WS/src" -maxdepth 4 -path '*navigation/maps/my_map_waypoints.yaml' | head -1)"
if [ -n "$WP" ]; then
    if diff -q "$WP" "$HERE/ref/my_map_waypoints.jetson.yaml" >/dev/null; then
        ok "my_map_waypoints.yaml giống bản trên Jetson"
    else
        warn "my_map_waypoints.yaml trên ROSCUBE KHÁC bản Jetson — chép bản ROSCUBE sang Jetson (~/IVASTBot-main/navigation/maps/):"
        diff "$HERE/ref/my_map_waypoints.jetson.yaml" "$WP" | sed 's/^/      /' | head -30 || true
    fi
else
    warn "không tìm thấy navigation/maps/my_map_waypoints.yaml trong $WS/src"
fi

echo "== 3. Build"
set +u; source "$ROS_SETUP"; set -u
cd "$WS"
if ! colcon build --symlink-install --packages-select "${PKGS[@]}" > "$WS/log_ivastbot_build.txt" 2>&1; then
    tail -20 "$WS/log_ivastbot_build.txt"; die "build lỗi — log đầy đủ: $WS/log_ivastbot_build.txt"
fi
tail -3 "$WS/log_ivastbot_build.txt"
ok "build xong"

echo "== 4. Biến môi trường ROS (LAN với Jetson)"
RC="$HOME/.bashrc"
if grep -q '# >>> ivastbot ros lan >>>' "$RC" 2>/dev/null; then
    ok "~/.bashrc đã có khối ivastbot ros lan"
else
    cat >> "$RC" <<EOF

# >>> ivastbot ros lan >>>   (thêm bởi ivastbot_roscube/setup.sh — phải khớp với Jetson)
export ROS_DOMAIN_ID=$DOMAIN
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# <<< ivastbot ros lan <<<
EOF
    ok "đã thêm ROS_DOMAIN_ID=$DOMAIN, ROS_LOCALHOST_ONLY=0, RMW=fastrtps vào ~/.bashrc"
fi
# dòng nào khác trong bashrc đặt giá trị ngược lại thì cảnh báo (dòng sau thắng)
grep -nE '^\s*export (ROS_DOMAIN_ID|ROS_LOCALHOST_ONLY|RMW_IMPLEMENTATION|FASTRTPS_DEFAULT_PROFILES_FILE)=' "$RC" \
    | grep -vE "ROS_DOMAIN_ID=$DOMAIN\$|ROS_LOCALHOST_ONLY=0\$|RMW_IMPLEMENTATION=rmw_fastrtps_cpp\$" \
    | sed 's/^/  ! ~\/.bashrc dòng /' || true
if command -v ufw >/dev/null && sudo -n ufw status 2>/dev/null | grep -q "Status: active"; then
    warn "ufw đang bật — DDS cần UDP 7400-7600 từ Jetson: sudo ufw allow from $JETSON_IP"
fi
ping -c1 -W1 "$JETSON_IP" >/dev/null && ok "ping Jetson $JETSON_IP OK" || warn "không ping được Jetson $JETSON_IP"

echo
echo "Xong. Mở terminal mới (hoặc: source ~/.bashrc && source $WS/install/setup.bash), rồi:"
echo "  $HERE/test.sh            # kiểm tra, không chạy robot"
echo "  $HERE/test.sh fake       # chạy cả pipeline với Nav2 giả — robot KHÔNG di chuyển"
echo "  $HERE/run.sh             # chạy thật (sau khi đã bật nav_bringup)"
