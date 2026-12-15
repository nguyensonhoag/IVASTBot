# Kịch bản 8 — Đánh giá Conversation pipeline (kế hoạch, 18/06/2026)

Đánh giá module hội thoại **STT → LLM → TTS** của iVASTBot, tập trung **độ chính
xác + tốc độ phản hồi**, đo **offline từ rosbag** đúng phong cách các kịch bản
0–7. Ground-truth STT = script đọc sẵn (`eval_scripts/stt_reference_script.md`).

Phạm vi (đã chốt): **STT WER/CER** + **breakdown latency** (lõi) + **Nav intent
đúng phòng** + **chấm chất lượng câu trả lời LLM** (thủ công). Không làm: độ chính
xác DOA, hội thoại tự nhiên gỡ băng.

---

## 1. Vì sao đo được offline từ bag

Gần như mọi message conversation đều có field `stamp`, và `SttFinal.duration_s`
ghi sẵn thời gian suy luận STT — nên toàn bộ latency tách được từ bag.

| Topic | Type | Mốc dùng để đo |
|---|---|---|
| `/conversation/stt/partial` | `SttPartial(stamp, speaking)` | `speaking=false` = VAD báo hết nói → mốc bắt đầu end-to-end |
| `/conversation/stt/final` | `SttFinal(stamp, text, duration_s, audio_path, doa_deg)` | `stamp`=transcript xong; `duration_s`=thời gian STT; `text`=tính WER |
| `/conversation/stt/filtered_final` | `SttFinal` (session_node republish) | lượt "thường" được đẩy sang LLM (phân biệt với lượt bị chặn) |
| `/conversation/llm/tokens` | `LlmToken(stamp, seq, is_first, is_last)` | token đầu (`is_first`, không shortcut) = LLM TTFT; `is_last`=hết sinh |
| `/conversation/llm/final` | `LlmFinal(stamp, user_text, bot_text)` | cặp hỏi–đáp để chấm chất lượng |
| `/conversation/tts/status` | `TtsStatus(stamp, state, chunk_text)` | `state='speaking'` đầu tiên = TTS bắt đầu phát |
| `/conversation/guide/state` | `GuideState(state, room_name)` | `NAVIGATING` + `room_name` = phòng LLM kích hoạt (Nav intent) |
| `/conversation/session/state` | `SessionState` | phân đoạn phiên |

**Phân loại lượt:** token shortcut (chào/tạm biệt/lỗi) có `is_first==True` AND
`is_last==True` trong cùng một message, đến thẳng từ session_node → loại khỏi
thống kê latency LLM. Lượt LLM thật stream nhiều token.

## 2. Các metric

### C1 — Tốc độ (mỗi lượt LLM thật)
- `T_stt` = thời gian STT = `SttFinal.duration_s` (đối chiếu: `stt/final.stamp` − mốc `speaking=false`).
- `T_llm_ttft` = `tokens[is_first].stamp` − `stt/final.stamp` (time-to-first-token, gồm mạng).
- `T_llm_gen` = `tokens[is_last].stamp` − `tokens[is_first].stamp`.
- `T_tts_first` = `tts/status['speaking'][0].stamp` − `tokens[is_first].stamp` (TTS time-to-first-audio).
- `T_e2e` = `tts/status['speaking'][0].stamp` − mốc `speaking=false` — **độ trễ người dùng cảm nhận** (hết nói → robot bắt đầu nói).
- Báo cáo: trung vị + p95 + min/max từng chặng + bảng per-turn.

### C2 — Độ chính xác STT (WER/CER)
- Chuẩn hoá: NFC, lowercase, bỏ dấu câu, gộp khoảng trắng.
- WER: Levenshtein mức từ (với tiếng Việt là syllable-error-rate, ghi rõ); CER: mức ký tự.
- Per-utterance + tổng hợp. Khớp `stt/final.text` với reference **theo thứ tự lượt**.

### C3 — Nav intent (đúng phòng) — đo được KHÔNG cần Nav2
- Phòng mà LLM chọn (`room_name` trong tool `navigate_to_room`) đã là **key
  waypoint chuẩn**, ánh xạ 1:1 ra tọa độ đã lưu — đó là toàn bộ intent cần chấm.
- **Lưu ý quan trọng:** `guide_node` chặn ở cổng Nav2 trước (guide_node.py:135-150);
  nếu không có action server `/navigate_to_pose` thì nó thoát sớm và **không
  publish** `room_name`. Vì vậy chạy kèm **server giả** `eval_scripts/fake_nav2_server.py`:
  nó nhận goal và báo SUCCEEDED ngay, robot không di chuyển, nhưng `guide_node`
  publish `GuideState(NAVIGATING, room_name)` → phòng LLM chọn lọt vào bag.
- Chấm: so `room_name` trong `guide/state(NAVIGATING)` với phòng kỳ vọng →
  đúng / sai phòng / không kích hoạt.
- Câu chỉ hỏi vị trí ("phòng X ở đâu") và câu mơ hồ → **kỳ vọng KHÔNG kích hoạt**
  (không có message NAVIGATING nào).

### C4 — Chất lượng câu trả lời LLM (thủ công)
- Từ `llm/final` (user_text → bot_text), chấm 3 mức: đúng & liên quan / một phần / sai-bịa.
- Cờ tuân thủ ràng buộc hệ thống: ≤1–2 câu, không bịa chỉ đường chi tiết.
- Tổng hợp tỉ lệ. (Phần này điền tay vào báo cáo, không tự động.)

## 3. Thu thập dữ liệu

Chạy cả pipeline trên 1 máy để mọi topic chung 1 clock:
```bash
ros2 launch conversation_pipeline full_pipeline.launch.py
ros2 service call /conversation/session/start conversation_msgs/srv/StartSession
```

### Bag A — `bags/bag8_conv_script` (STT WER + latency + chất lượng LLM)
- Đọc 25 câu trong `eval_scripts/stt_reference_script.md`, **mỗi câu 1 lượt**, đọc đúng từng chữ.
- Đợi robot trả lời xong + ~2 s rồi mới đọc câu kế (STT mute khi TTS phát, unmute sau 1.5 s).
- Lệnh record (ở thư mục `bags/`):
```bash
ros2 bag record -o bag8_conv_script \
  /conversation/stt/partial /conversation/stt/final /conversation/stt/filtered_final \
  /conversation/llm/tokens /conversation/llm/final /conversation/tts/status \
  /conversation/session/state /vad /doa_raw
```

### Bag B — `bags/bag8_conv_nav` (Nav intent) — KHÔNG cần Nav2/robot base
- Chạy server giả ở terminal riêng (qua được cổng kiểm tra của guide_node):
  ```bash
  PYTHONNOUSERSITE=1 python3 src/docs/eval_scripts/fake_nav2_server.py
  ```
  rồi launch `full_pipeline.launch.py` + start session như trên.
- Đọc lần lượt 10 câu ở bảng ground-truth bên dưới, **mỗi câu 1 lượt**, đợi robot
  nói xong (intro "Mình sẽ dẫn bạn đến ..." + "Đã đến ... rồi nhé") rồi đọc câu kế.
  Robot **không di chuyển** (server giả báo xong ngay, không launch base).
- Lệnh record: **như Bag A, thêm** `/conversation/guide/state`.

**Ground-truth Nav intent** (đọc đúng câu này, cột phải là kỳ vọng):

| # | Câu nói | Kỳ vọng |
|---|---|---|
| 1 | Dẫn tôi đến phòng nghiên cứu Robot. | NAVIGATING → `phong_robot` |
| 2 | Đưa mình tới phòng PLC. | NAVIGATING → `phong_plc` |
| 3 | Cho tôi đến phòng của tiến sĩ Ngô Mạnh Tiến. | NAVIGATING → `phong_thay_tien` |
| 4 | Dẫn tôi đi nhà vệ sinh. | NAVIGATING → `nha_ve_sinh` |
| 5 | Đưa mình về sảnh đón khách. | NAVIGATING → `diem_don_khach` |
| 6 | Dẫn tôi tới phòng tự động hóa. | NAVIGATING → `phong_plc` (PLC = tự động hóa) |
| 7 | Cho mình đến phòng robot nhé. | NAVIGATING → `phong_robot` |
| 8 | Đưa tôi về điểm đón khách. | NAVIGATING → `diem_don_khach` |
| 9 | Phòng PLC ở đâu. | **KHÔNG kích hoạt** (chỉ hỏi vị trí) |
| 10 | Dẫn tôi đi đâu đó đi. | **KHÔNG kích hoạt** (mơ hồ → robot hỏi lại) |

## 4. Triển khai phân tích (sau khi đã có bag)

1. `eval_scripts/analyze_conversation_bags.py` — đọc bag bằng `rosbag2_py.SequentialReader`
   + `rclpy.serialization.deserialize_message` (tái dùng pattern từ `analyze_nav_bags.py`):
   - Phân đoạn lượt, gắn token-burst LLM + `tts/status` speaking theo thời gian, cờ shortcut vs LLM.
   - Tính 5 mốc latency/lượt; WER/CER (Levenshtein **thuần Python, không thêm dependency**);
     Nav intent từ `guide/state`.
   - Xuất bảng per-turn ra console + 4 plot (caption tiếng Anh) vào `eval_plots/`:
     `conversation_latency_breakdown.png`, `conversation_latency_per_turn.png`,
     `conversation_stt_accuracy.png`, `conversation_nav_intent.png`.
2. `eval_results_conversation_2026-06-18.md` — báo cáo kết quả (bảng tổng hợp, latency,
   WER/CER, Nav intent, bảng chất lượng LLM điền tay, hạn chế).
3. `evaluation_plan.md` — thêm dòng cho Kịch bản 8.
4. Memory `ivastbot-qa-campaign.md` — đánh dấu kịch bản 8.

## 5. Lưu ý môi trường

Máy có **numpy 2.2.6 ở `~/.local`** làm crash matplotlib (apt, numpy 1.x). Chạy script
phân tích với tiền tố `PYTHONNOUSERSITE=1`:
```bash
PYTHONNOUSERSITE=1 python3 src/docs/eval_scripts/analyze_conversation_bags.py
```

## 6. Ngoài phạm vi (chỉ ghi nhận)
DOA accuracy, hội thoại tự nhiên gỡ băng; các tồn đọng cũ: lỗi săn hướng Nav2,
hand-spin 10 vòng chốt encoder_ppr, S1 đo thước hành lang.
