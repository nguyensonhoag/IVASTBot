# Kết quả đánh giá AMCL — Kịch bản 5 (12/06/2026)

Đánh giá theo [evaluation_plan.md](evaluation_plan.md) mục L1–L4 trên
`bags/bag5_amcl_run1` (684 s, **55 m** teleop, map tĩnh từ lượt khép vòng
`bag4_for5`). Lộ trình thực tế: gốc → P1 → P2 → P3 → P2 → P1 → gốc, lặp 2
vòng, dừng tại mỗi điểm (5–16 s, không cố định). Script tái lập:
`eval_scripts/analyze_amcl_bag.py` — tự phát hiện 13 lần dừng từ
cmd_vel + odom và gom đúng thành 4 waypoint (gốc ×3, P1 ×4, P2 ×4, P3 ×2).

---

## 1. Tóm tắt kết quả

| Metric | Ngưỡng plan | Kết quả | Đánh giá |
|---|---|---|---|
| **L1** — độ lặp lại pose tại waypoint | σ < 5 cm | P3: **2.5 cm** ✅; gốc: 8.9 cm; P2: 11.1 cm; P1: **19.1 cm** | ⚠️ Chỉ đạt ở điểm sát tường chắn ngang — xem mục 2 |
| **L2** — covariance | càng nhỏ càng tốt | trục lớn median **27.5 cm** (max 43 cm), trục nhỏ median 9.6 cm, yaw σ 8.1° | ⚠️ Phình dọc hành lang đúng như dự đoán |
| **L3** — nhảy pose >10 cm / >5° | càng ít càng tốt | **70** bước nhảy >10 cm (max 26.7 cm); **0** bước nhảy >5° (max 4.7°) | ⚠️ Vị trí trượt dọc; hướng rất ổn định ✅ |
| **L4** — drift odom AMCL hấp thụ | tham khảo | 2.40 m / 55 m = **4.4%** | Nhất quán với 5–8% đo ở kịch bản 4 (SLAM) |

**Kết luận:** AMCL **bám map ổn định suốt 55 m, không lạc, hướng giữ <5°**,
nhưng vị trí dọc trục hành lang dao động ±10–20 cm ở đoạn giữa — đây là
**suy biến hình học của môi trường** (hai tường song song không ràng buộc
phương dọc), không phải lỗi cấu hình: bằng chứng là P3 sát tường cuối đạt
2.5 cm, và mọi phương sai đều lệch dọc trục x (mục 2). Với hành lang này,
sai số định vị thực tế khi nav nên dự trù **±20 cm dọc hành lang, ±5 cm
ngang, ±5° hướng**.

---

## 2. L1 — Độ lặp lại tại 4 waypoint

| Waypoint | Lượt thăm | σ tổng | σ dọc hành lang (x) | σ ngang (y) |
|---|---|---|---|---|
| gốc | 3 | 8.9 cm | 7.7 cm | 4.5 cm |
| P1 (giữa hành lang) | 4 | 19.1 cm | **17.1 cm** | 8.6 cm |
| P2 | 4 | 11.1 cm | **10.5 cm** | 3.6 cm |
| P3 (sát tường cuối) | 2 | **2.5 cm** | 2.4 cm | 1.0 cm |

Hai điểm đáng chú ý:

- **Phương sai gần như toàn bộ nằm dọc trục hành lang** (x gấp 2–3 lần y ở
  mọi điểm) — chữ ký rõ ràng của suy biến hành lang, khớp dự đoán từ kịch
  bản 4.
- **P3 chỉ 2.5 cm** vì tường chắn ngang cuối hành lang "khóa" phương dọc —
  chứng minh phần cứng + thuật toán đủ tốt khi hình học cho phép.

Con số L1 ở đây **gộp cả sai số đỗ xe bằng tay** (cận trên của lỗi AMCL
thuần). Tuy nhiên tính dị hướng dọc/ngang và hình dạng covariance (mục 3)
cho thấy phần chủ đạo là AMCL trượt dọc, không phải do đỗ lệch vạch.

![Trajectory + stops](eval_plots/scenario5_amcl_trajectory.png)
![Waypoint repeatability](eval_plots/scenario5_waypoint_repeatability.png)

## 3. L2 + L3 — Covariance và bước nhảy hiệu chỉnh

- Trục lớn ellipse 1σ dao động 13→43 cm: **phình khi chạy giữa hành lang,
  co lại mỗi lần robot nhìn thấy tường cuối / hốc cửa** (các đáy của đường
  đỏ trong hình trùng các lần quay đầu ở gốc và P3). Trục nhỏ ổn định
  ~7–15 cm.
- 70 bước nhảy map→odom >10 cm, max 26.7 cm — toàn bộ là trượt **vị trí**
  khi AMCL bắt lại đặc trưng dọc; **không có bước nhảy hướng nào >5°**
  (max 4.7°), tức robot không bao giờ "lạc hướng".
- L4 = 2.40 m hiệu chỉnh ròng trên 55 m (4.4%) — mức drift odom AMCL phải
  hấp thụ, nhất quán với đo đạc kịch bản 4.

![Covariance + jumps](eval_plots/scenario5_covariance_jumps.png)

## 4. Hệ quả cho Nav2 (kịch bản 6)

1. `xy_goal_tolerance: 0.15` trong `navigation/config/nav2.yaml` là **chặt
   hơn độ lặp lại định vị thực tế ở giữa hành lang** (σ≈17 cm dọc trục) —
   goal đặt giữa hành lang có nguy cơ robot "săn goal" (dao động tới/lui
   quanh đích) hoặc báo fail dù đã đến nơi. Phương án: goal quan trọng đặt
   gần góc/tường chắn; hoặc nới `xy_goal_tolerance` lên 0.20–0.25 khi test
   hành lang.
2. Hướng rất đáng tin (σ 8°, không nhảy >5°) — `yaw_goal_tolerance: 0.5`
   (≈28.6°) là quá rộng so với năng lực thực, có thể siết nếu cần.
3. Môi trường thật (sảnh lễ tân) nhiều đồ đạc/cột hơn hành lang trống này —
   kỳ vọng L1 thực tế tốt hơn; hành lang là **worst case**.

## 5. Hạn chế đợt đo

- 2 vòng (P3 chỉ 2 lượt thăm) thay vì 5 vòng như plan — std từ 2–4 mẫu chỉ
  là ước lượng thô.
- Chưa tách được sai số đỗ xe tay khỏi sai số AMCL (không có lidar referee
  cho từng lần dừng); con số L1 là cận trên.
- Không ghi `/particle_cloud` chi tiết vào phân tích (chỉ dùng covariance
  từ `/amcl_pose`) — đủ cho L2 mức đơn giản.
- Chỉ 1 run; chưa kiểm tra tính lặp lại giữa các lần khởi động AMCL khác
  nhau (initial pose khác nhau).
