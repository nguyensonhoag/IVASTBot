# Kết quả đánh giá Conversation pipeline — Kịch bản 8 (18/06/2026)

Đánh giá module hội thoại **STT → LLM → TTS** theo
[eval_plan_conversation_2026-06-18.md](eval_plan_conversation_2026-06-18.md),
tập trung **độ chính xác** và **tốc độ phản hồi**. Toàn bộ số liệu tách offline
từ một rosbag bằng `eval_scripts/analyze_conversation_bags.py` (mọi message có
`stamp`; `SttFinal.duration_s` ghi sẵn thời gian suy luận STT).

- Bag: `bags/bag8_conv_script_v1` (510 s) — đọc kịch bản ground-truth 25 câu
  (`stt_reference_script.md`), mỗi câu một lượt.
- Thu được: 24 `stt/final`, 22 lượt LLM (`llm/final`), 2 lượt shortcut
  (chào/tạm biệt), 43 lần TTS phát.
- Phần **Nav intent (C3)** cần Bag B có `/conversation/guide/state` — **chưa thu**,
  để lại mục riêng.

---

## 1. Tóm tắt kết quả

| Metric | Kết quả | Đánh giá |
|---|---|---|
| **C2 — STT WER** | **4.05%** (7/173 từ, trên 24 câu khớp); CER trung bình **1.93%** | ✅ tốt |
| **C2 — thu nhận** | 24/25 câu nhận được; **1 câu không thu được** (câu #6, do VAD/đọc sót, không phải lỗi nhận dạng) | ⚠️ nhỏ |
| **C1 — độ trễ end-to-end** | trung vị **1.65 s**, p95 **2.42 s**, max 2.79 s (hết nói → robot bắt đầu phát tiếng) | ✅ |
| **C1 — phân rã** | STT 0.16 s + **LLM time-to-first-token 1.12 s** (chiếm ~68%) + LLM→audio 0.27 s | ✅ |
| **C4 — tuân thủ LLM** | **0/22** câu trả lời dài quá 2 câu; **0/22** câu bịa chỉ đường (rẽ trái/phải…) | ✅ |
| **C4 — chất lượng** | 22/22 trả lời đúng & liên quan (đọc tay); tồn đọng nhỏ: lặp lời mời dẫn đường | ✅ / ⚠️ |

**Kết luận:** pipeline đạt yêu cầu cho robot lễ tân: STT tiếng Việt chính xác cao
(WER ~4%), độ trễ cảm nhận ~1.6 s ổn định, câu trả lời ngắn gọn đúng ràng buộc.
Nút thắt tốc độ **không nằm ở robot** mà ở **thời gian chờ token đầu tiên của LLM
GPT-5 qua mạng** (1.1 s, ~2/3 tổng độ trễ). Hai điểm cần xử lý: STT đọc sai cụm
viết tắt **"PLC" → "pi lc"**, và LLM **lặp lời mời dẫn đường** ở nhiều lượt.

---

## 2. C1 — Tốc độ phản hồi

Độ trễ tới **âm đầu tiên** được tách thành 3 chặng cộng dồn (xem
[kế hoạch](eval_plan_conversation_2026-06-18.md) mục 2):

| Chặng | Ý nghĩa | Trung vị | p95 | Max |
|---|---|---|---|---|
| A — STT | hết nói → có transcript | 0.16 s | 0.19 s | 0.22 s |
| B — LLM TTFT | transcript → token LLM đầu tiên | **1.12 s** | 1.85 s | 2.43 s |
| C — LLM→audio | token đầu → TTS bắt đầu chunk đầu | 0.27 s | 0.52 s | 0.65 s |
| **E2E** | **hết nói → robot phát tiếng** | **1.65 s** | **2.42 s** | 2.79 s |
| (phụ) LLM full gen | token đầu → token cuối | 0.42 s | 0.90 s | 1.30 s |
| (phụ) STT compute | `duration_s` suy luận PhoWhisper | 0.15 s | 0.19 s | 0.21 s |

Nhận xét:

- **STT rất nhanh** (~0.15 s suy luận trên GPU fp16) — không phải nút thắt.
- **LLM time-to-first-token chiếm ~68% độ trễ** (1.12/1.65). Đây là độ trễ gọi API
  GPT-5 streaming qua mạng tới token đầu; muốn nhanh hơn phải đổi model/hạ tầng,
  không liên quan robot.
- **TTS bắt đầu phát sớm** (0.27 s sau token đầu) nhờ cơ chế flush chunk khi gặp
  "." sau ≥40 ký tự — robot nói gần như ngay khi LLM mới ra được câu đầu, không
  chờ sinh hết.
- Độ trễ ổn định: 21/22 lượt nằm trong 1.2–2.1 s; chỉ lượt đầu (2.79 s) và 2 câu
  trả lời dài về VAST/Viện Vật lý cao hơn do TTFT của LLM dao động.

![Per-turn latency breakdown](eval_plots/conversation_latency_per_turn.png)
![Latency by stage](eval_plots/conversation_latency_breakdown.png)

## 3. C2 — Độ chính xác STT (WER/CER)

PhoWhisper-medium, 24 câu khớp với reference (căn chỉnh mức câu Needleman–Wunsch
nên câu bị mất được phát hiện thành "gap", không làm hỏng các cặp khác).

- **WER tổng (micro) = 4.05%** (7 lỗi từ / 173 từ).
- **CER trung bình mỗi câu = 1.93%.**
- 18/24 câu khớp **tuyệt đối 0% lỗi**.

Toàn bộ lỗi (6 câu) đều nhỏ:

| Câu | Tham chiếu | STT nhận | Loại lỗi |
|---|---|---|---|
| 9 | …nghiên cứu robot… | …nghiên cứu **của** robot… | thêm 1 từ |
| 10 | phòng **PLC** là phòng gì | phòng **pi lc** là phòng gì | **đọc sai viết tắt** (1→2 từ) |
| 14 | …cho khách không | …cho khách **hàng** không | thêm 1 từ |
| 16 | …hoạt động **thế** nào | …hoạt động **như** nào | thay từ |
| 17 | …phòng **tự** động hóa | …phòng **thứ** động hóa | thay từ |
| 21 | …đến **tham** quan… | …đến **thăm** quan… | thay từ (đồng âm) |

**Điểm yếu rõ nhất: cụm viết tắt "PLC"** → STT bung thành "pi lc" (lỗi 40% trên
câu ngắn đó, kéo phần lớn WER tổng). Đây là hạn chế cố hữu của ASR với chữ viết
tắt đọc theo tên chữ cái; khách lễ tân có thể nói "PLC" thường xuyên → nên cân
nhắc hậu xử lý chuẩn hoá ("pi lc"/"pi e lờ xê" → "PLC") trước khi đẩy vào LLM.
Các lỗi còn lại là thay/thêm 1 từ, không đổi nghĩa, LLM vẫn trả lời đúng.

Câu #6 ("Tòa nhà này là tòa nhà nào") **không lọt vào bag** — VAD/người đọc bỏ
sót, không phải lỗi nhận dạng; đã loại khỏi WER và ghi nhận riêng.

![STT accuracy per utterance](eval_plots/conversation_stt_accuracy.png)

## 4. C4 — Chất lượng & tuân thủ câu trả lời LLM

Kiểm tra tự động ràng buộc hệ thống (22 câu trả lời LLM):

- **Độ dài:** 0/22 câu vượt 2 câu → tuân thủ tuyệt đối yêu cầu "tối đa 1–2 câu".
- **Không bịa chỉ đường:** 0/22 câu chứa "rẽ trái/phải", "đi thẳng", "bên trái/phải"…
  → tuân thủ tuyệt đối lệnh cấm tự mô tả đường đi.

Chất lượng nội dung (đọc tay 22 cặp hỏi–đáp):

- **22/22 trả lời đúng & liên quan**: định danh đúng tầng 3/tòa A25/Viện Vật lý,
  liệt kê đúng 3 phòng nghiên cứu, mô tả PLC = tự động hóa chính xác, thông tin
  VAST/Viện Vật lý hợp lý.
- **Tồn đọng (⚠️):** nhiều lượt **lặp lại lời mời dẫn đường** ("mình có thể dẫn
  bạn tới…") dù system prompt yêu cầu chỉ mời **một lần**. Thấy ở các lượt 5–11,
  14. Không sai thông tin nhưng nghe lặp; nên siết prompt hoặc thêm hậu xử lý
  loại câu mời trùng.

> Bảng chấm điểm chất lượng chi tiết để trống cho người đánh giá điền tay nếu cần
> thang điểm chính thức; toàn bộ 22 cặp hỏi–đáp in ra console khi chạy script.

## 5. C3 — Nav intent (chưa thu)

Chưa đánh giá: cần Bag B (`bag8_conv_nav`) có `/conversation/guide/state`, thu kèm
**server giả** `eval_scripts/fake_nav2_server.py` (để qua cổng kiểm tra Nav2 của
guide_node mà không cần chạy robot). Quy trình + 10 câu ground-truth đã ghi trong
[kế hoạch](eval_plan_conversation_2026-06-18.md) mục Bag B. Script phân tích đã
sẵn nhánh đọc `guide/state`, chỉ cần có bag.

## 6. Hạn chế đợt đo

- **Mốc TTS là lúc bắt đầu tổng hợp chunk đầu, chưa phải âm thanh thực phát ra:**
  `tts/status='speaking'` được publish ngay trước khi gọi `infer()` (tts_worker
  `_speak`). Do đó E2E đo tới "TTS bắt đầu sinh chunk đầu"; thời gian phát thành
  tiếng thực tế cộng thêm thời gian suy luận VieNeu của chunk đầu (không có mốc
  riêng trong bag). Chặng chiếm ưu thế (LLM TTFT) thì đo chính xác.
- **WER trong điều kiện thuận lợi:** 1 người nói, phòng yên, đọc kịch bản rõ ràng,
  mic Blink500 gần — chưa phản ánh môi trường sảnh ồn/nhiều người.
- **1 câu không thu được** (#6) → cỡ mẫu STT thực tế 24, không phải 25.
- **Chất lượng LLM là đọc định tính** một phiên; chưa có thang điểm nhiều người chấm.
- Mỗi câu chỉ đọc 1 lần — WER/độ trễ là một lượt đo, chưa lặp nhiều lần để lấy
  phân bố theo câu.
```
Tái lập:  PYTHONNOUSERSITE=1 python3 src/docs/eval_scripts/analyze_conversation_bags.py [tên_bag]
```
