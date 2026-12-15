#!/bin/bash
# end0-watchdog — cổng LAN 10G (MGBE, nvethernet) của Jetson AGX Orin hay KẸT sau khi ROSCUBE khởi động lại:
# ROSCUBE (e1000e) báo link Up nhưng Jetson carrier=0 mãi (3/11/2026). Down/up cổng là lên lại.
# Mỗi 5 s: carrier=0 liên tục >= 15 s -> down/up end0 (tối đa 1 lần / 30 s). ROSCUBE tắt thì chỉ reset định kỳ, vô hại.
IF=${1:-end0}; down_since=0; last_fix=0
while true; do
    now=$(date +%s); c=$(cat /sys/class/net/$IF/carrier 2>/dev/null || echo 0)
    if [ "$c" = 1 ]; then down_since=0
    else
        [ $down_since = 0 ] && down_since=$now
        if [ $((now - down_since)) -ge 15 ] && [ $((now - last_fix)) -ge 30 ]; then
            echo "$IF không có link $((now - down_since)) s -> down/up"
            ip link set "$IF" down; sleep 2; ip link set "$IF" up; last_fix=$(date +%s)
        fi
    fi
    sleep 5
done
