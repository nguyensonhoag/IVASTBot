# Nói chuyện với robot (mic chính ReSpeaker + loa của robot)

Bật máy là chạy sẵn. Nếu đã tắt: `aistart`.

1. Loa cắm vào **jack 3,5 mm trên ReSpeaker**.
2. Mở nút bấm trên điện thoại / laptop / màn hình robot (cùng mạng): **https://192.168.50.98:8443/**
   (lần đầu báo chứng chỉ không tin cậy → Nâng cao → Tiếp tục).
3. **Bấm nút** → nghe "bíp" → nói vào mic của robot → im ~0,7 s là robot trả lời ra loa của robot.
   - **Giữ nút** trong lúc nói, **thả ra** là gửi ngay (không phải chờ im).
   - Bấm lúc robot đang nói → robot im ngay và nghe câu mới.
   - Không bấm thì robot không nghe ai.
4. Không cần trang web: trên Jetson `curl -X POST localhost:8003/toggle` (= bấm nút), hoặc
   `sudo systemctl stop robot-mic && aimic` rồi bấm **Enter** để nói.

Xem robot nghe gì / trả lời gì: `journalctl -u robot-mic -f`. Chỉnh: `~/ai/robot/mic.yaml`.
