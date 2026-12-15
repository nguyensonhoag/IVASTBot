IVASTBot — bản cập nhật conversation cho ROSCUBE (bỏ OpenAI, AI chạy trên Jetson)
================================================================================

Có gì trong này
  src/conversation_msgs       msg/srv giữa ROSCUBE và Jetson (không đổi, kèm cho đủ bộ)
  src/conversation_pipeline   session_node + guide_node + launch + waypoint_aliases.yaml
                              (câu chào IVASTBOT 2.0, sửa lỗi "xin chào" nuốt câu hỏi,
                               phòng thực hành / phòng thầy Tiến / phòng PLC, launch mặc định tts:=false)
  src/conversation_workers    chỉ còn stt_worker, tts_worker (đã xoá llm_worker OpenAI)
  ref/                        my_map_waypoints.yaml bản Jetson đang dùng, để so sánh
  setup.sh                    backup + cài + build + đặt biến môi trường ROS LAN
  test.sh                     kiểm tra (xem bên dưới)
  run.sh                      chạy thật
  tools/pipeline_test.py      test tự động, có Nav2 giả (test.sh fake gọi)

Các bước (trên ROSCUBE)
  1. Chép zip sang ROSCUBE, giải nén:
       unzip ivastbot_roscube_update.zip -d ~ && cd ~/ivastbot_roscube
  2. Cài:
       ./setup.sh                    (workspace khác: WS=~/duong/dan/ws ./setup.sh)
     Bản cũ được backup thành ~/Documents/ivastbot_ws/backup_conversation_<ngày>.tgz
  3. Mở terminal mới, kiểm tra nhanh (không chạy gì):
       ./test.sh
  4. Test cả chuỗi mà robot KHÔNG di chuyển (Nav2 giả):
       ./test.sh fake
     Cần Jetson đang chạy ivastbot_voice. Chỉ test phía ROSCUBE: ./test.sh fake --local
  5. Chạy thật:
       terminal 1: ros2 launch bringup nav_bringup.launch.py      (robot đặt đúng điểm đón khách, đúng hướng)
       terminal 2: ./run.sh
     Thử đi thật 1 phòng không cần nói:  ./test.sh move "phòng PLC"
     Dừng khẩn:  ros2 service call /conversation/guide/cancel std_srvs/srv/Trigger

Phía Jetson (192.168.58.2) phải chạy
  - robot-ai (cổng 8000) và mic_loop
  - ivastbot_voice: sudo systemctl start robot-ivastbot
    (chưa cài service thì: ros2 run jetson_ai_bridge ivastbot_voice)
  Hai máy: ROS_DOMAIN_ID=1 (đổi 3/11: robot nhóm khác dùng 0), RMW_IMPLEMENTATION=rmw_fastrtps_cpp. setup.sh đã ghi vào ~/.bashrc.

Lỗi hay gặp
  - test.sh báo "KHÔNG thấy /ivastbot_voice": Jetson chưa chạy node, khác domain,
    hoặc tường lửa chặn UDP (sudo ufw allow from 192.168.58.2).
  - setup.sh báo waypoint khác bản Jetson: chép my_map_waypoints.yaml của ROSCUBE
    sang Jetson ~/IVASTBot-main/navigation/maps/ để 2 bên nhận tên phòng giống nhau.
  - Muốn quay về bản cũ: lệnh khôi phục được in ra ở bước 1 của setup.sh.
