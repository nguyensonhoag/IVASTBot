#!/usr/bin/env bash
# run.sh — chạy conversation back-end thật trên ROSCUBE (session_node + guide_node).
# Bật nav_bringup.launch.py trước (Nav2 + AMCL), robot đặt đúng điểm đón khách.
# Jetson phải đang chạy ivastbot_voice (service robot-ivastbot hoặc ros2 run jetson_ai_bridge ivastbot_voice).
set -eo pipefail
WS="${WS:-$HOME/Documents/ivastbot_ws}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source "$WS/install/setup.bash"
exec ros2 launch conversation_pipeline conversation_roscube.launch.py "$@"
