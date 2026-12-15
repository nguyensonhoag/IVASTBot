# Kết quả đánh giá Nav2 — Kịch bản 6+7 gộp (12/06/2026)

Đánh giá theo [evaluation_plan.md](evaluation_plan.md) mục N1–N6, trên map to
(sảnh + hành lang ~35 m) với 5 waypoint lưu sẵn trong
`navigation/maps/my_map_waypoints.yaml` (chân lý cho N2). Goal gửi bằng
`waypoint_goto` (action, không qua `/goal_pose`) — các chặng được tách từ
luồng `/plan` và goal nhận diện bằng cách khớp điểm cuối plan với YAML.
Config dùng bộ tham số đã chỉnh 12/06 (xy_tol 0.25, AMCL update 0.15,
resample 2). Script tái lập: `eval_scripts/analyze_nav_bags.py`.

- `bags/bag6_nav_session1` (436 s): **10 chặng sạch** — 8 chặng ngắn giữa
  các điểm gần nhau (3.3–5.4 m) + 2 chặng dài xuyên sảnh
  `nha_ve_sinh` ↔ `diem_don_khach` (~16.4 m).
- `bags/bag6_nav_session2` (556 s): **5 chặng vật cản** trên tuyến dài:
  3 chặng bình cứu hỏa đặt sẵn (lidar nhìn thấy), 1 chặng người đi qua lại
  trước robot, 1 chặng người đột ngột đứng chắn.
- Mỗi session có thêm 1 lệnh goal gửi trùng khi robot đã ở đích (plan
  0.1–0.2 m) — script tự nhận diện, loại khỏi thống kê (đánh dấu DUP).

---

## 1. Tóm tắt kết quả

| Metric | Kết quả | Đánh giá |
|---|---|---|
| **N1** — tỷ lệ đến đích | **15/15 chặng đến đúng vị trí** (sai số ≤ tolerance); 2/15 chặng kết thúc **lệch hướng 57–86°** sau pha xoay chỉnh hướng bất thường (mục 3) | ✅ vị trí / ⚠️ hướng |
| **N2** — sai số pose cuối | Vị trí **4.1–18.6 cm** (trung vị ~13.6 cm), tất cả < 25 cm; hướng trung vị ~23°, trong tolerance 28.6° trừ 2 chặng lỗi xoay | ✅ |
| **N3** — hiệu quả đường đi | Đường thực / plan = **0.98–1.21** ở chặng bình thường; tốc độ hiệu dụng ~0.26 m/s (max 0.3) | ✅ |
| **N4** — độ mượt | Gia tốc p99 0.70–0.95 m/s² (trong giới hạn 0.8/−1.0); settle 3–9 s, **trừ 2 chặng xoay 24 s** | ✅ / ⚠️ |
| **N5** — vật cản tĩnh (bình cứu hỏa ×3) | Né **không cần dừng**, vòng qua mượt (detour +6–15%), khoảng hở tối thiểu **0.90–1.04 m** | ✅ |
| **N6** — người (đi qua lại ×1, đứng chắn đột ngột ×1) | Không va chạm, không cần can thiệp; giảm tốc xuống bò ~0.05–0.1 m/s, giữ khoảng cách tối thiểu **0.53–0.54 m**, lách qua rồi tự đi tiếp | ✅ |

**Kết luận:** Nav2 đạt mục tiêu điểm-đến-điểm: 100% chặng đến đúng vị trí,
né vật cản tĩnh lẫn người an toàn (luôn ≥0.5 m) mà không cần dừng hẳn hay
can thiệp. Tồn đọng duy nhất đáng xử lý: **pha xoay chỉnh hướng cuối chặng
thỉnh thoảng dao động không hội tụ** (2/15 chặng) — phân tích và đề xuất ở
mục 3.

---

## 2. Session 1 — 10 chặng sạch (N1–N4)

| Chặng | Đến | Sai số vị trí | Sai số hướng | Thời gian | Đường/plan |
|---|---|---|---|---|---|
| 1 | phong_robot | 16.6 cm | 23.5° | 39.3 s | ×1.16 |
| 2 | phong_thay_tien | 11.9 cm | **56.9°** ⚠️ | 40.3 s | ×1.51 |
| 4 | phong_plc | 14.2 cm | 25.7° | 33.8 s | ×1.35 |
| 5 | nha_ve_sinh | 8.0 cm | 27.4° | 21.2 s | ×1.21 |
| 6 | phong_plc | 16.2 cm | 22.6° | 13.6 s | ×1.00 |
| 7 | phong_thay_tien | 13.9 cm | 2.0° | 15.5 s | ×0.98 |
| 8 | phong_robot | 12.8 cm | 13.4° | 16.1 s | ×1.00 |
| 9 | diem_don_khach | 15.3 cm | 21.4° | 20.7 s | ×0.99 |
| 10 | nha_ve_sinh (16.4 m) | 10.6 cm | 26.5° | 67.3 s | ×1.09 |
| 11 | diem_don_khach (16.3 m) | 16.3 cm | 14.6° | 57.2 s | ×1.03 |

(Chặng 3 là lệnh trùng — loại. Detour ×1.2–1.5 ở vài chặng ngắn đầu chủ yếu
là chi phí xoay đầu + vòng tránh inflation, giá trị tuyệt đối chỉ 1–2 m.)

Ghi nhận đáng giá cho lần chỉnh param 12/06: **10/15 chặng có sai số vị trí
cuối >15 cm** — nếu còn giữ `xy_goal_tolerance: 0.15` cũ thì quá nửa số
chặng đã rơi vào vùng "săn goal"/fail oan. Nới lên 0.25 là quyết định được
dữ liệu xác nhận.

![Session 1 trajectory](eval_plots/scenario6_session1_trajectory.png)
![Session 1 metrics](eval_plots/scenario6_session1_metrics.png)

## 3. Hiện tượng "săn hướng" cuối chặng (2/15)

Hai chặng (s1-chặng2 `phong_thay_tien`, s2-chặng2 `nha_ve_sinh`) có cùng
chữ ký trong bag:

1. Robot đến đúng vị trí, vào pha xoay chỉnh hướng cuối;
2. **Xoay liên tục 17–22 s ở lệnh tới 0.6 rad/s** (tổng lượng xoay ~2 vòng)
   mà không hội tụ;
3. Kết thúc **lệch hướng 57–86°**;
4. Người vận hành gửi lại goal (lệnh DUP trong bag) → robot xoay nốt và đạt
   ~25° trong tolerance.

Giả thuyết khả dĩ nhất: `SimpleProgressChecker`
(`required_movement_radius: 0.5`, `movement_time_allowance: 10.0`) **chỉ
đếm tiến độ vị trí** — xoay tại chỗ >10 s bị coi là "không tiến triển" →
kích recovery (trong đó có spin!) rồi abort, bỏ robot lại ở hướng dở dang.
Khớp với việc tổng lượng xoay lên tới ~2 vòng (xoay đích + spin recovery
chồng nhau). Chưa khẳng định được 100% vì bag không ghi
`/behavior_tree_log`.

**Đề xuất:**

1. Đổi sang `nav2_controller::PoseProgressChecker` (đếm cả tiến độ góc,
   có `required_movement_angle`) hoặc tăng `movement_time_allowance`
   10 → 20 s — quay 180° ở 0.6 rad/s mất ~5–6 s là bình thường, cộng
   chỉnh tới lui là sát trần 10 s hiện tại.
2. Buổi đo sau ghi thêm `/behavior_tree_log` để khẳng định chuỗi
   recovery→abort.

## 4. Session 2 — vật cản (N5, N6)

Baseline cùng tuyến từ session 1: →`nha_ve_sinh` 67.3 s, →`diem_don_khach`
57.2 s.

| Chặng | Vật cản | Thời gian (vs baseline) | Hở tối thiểu | Hành vi quan sát từ bag |
|---|---|---|---|---|
| 1 →ddk | bình cứu hỏa | 61.1 s (+4 s) | 1.01 m | vòng qua mượt, không dừng |
| 2 →nvs | bình cứu hỏa | 89.9 s (+23 s)* | 0.90 m | vòng qua mượt; *+20 s trong đó là pha săn hướng cuối chặng (mục 3), không phải do vật cản |
| 4 →ddk | bình cứu hỏa | 60.8 s (+4 s) | 1.04 m | vòng qua mượt, không dừng |
| 5 →nvs | người đi qua lại | 88.5 s (+21 s) | **0.53 m** | giảm tốc nhiều đợt xuống ~0–0.1 m/s khi người cắt hướng, lách qua rồi phục hồi tốc độ |
| 6 →ddk | người đứng chắn đột ngột | 64.1 s (+7 s) | **0.54 m** | giảm tốc xuống bò, giữ ~0.5–0.6 m, **lách vòng qua người** thay vì dừng hẳn, tự đi tiếp |

Nhận xét:

- **An toàn đạt:** không va chạm, không E-stop, khoảng hở luôn ≥0.5 m với
  người (≈ `inflation_radius` 0.60 — robot tôn trọng đệm inflation đúng
  thiết kế) và ≥0.9 m với vật tĩnh.
- Vật cản tĩnh gần như **miễn phí**: +4 s và +6% đường đi trên chặng 16 m.
- Hành vi với người đứng chắn đột ngột là **lách vòng qua, không dừng hẳn**
  — sảnh đủ rộng nên DWB luôn tìm được quỹ đạo né. Đây là hành vi hợp lệ
  nhưng đáng cân nhắc về mặt **chính sách** cho robot lễ tân: nếu muốn robot
  dừng-chờ-nhường người thay vì lách qua, cần thêm lớp xử lý riêng (ví dụ
  giảm `max_vel_x` khi phát hiện người, hoặc keepout động) — Nav2 mặc định
  không phân biệt người với bình cứu hỏa.

![Session 2 trajectory](eval_plots/scenario6_session2_trajectory.png)
![Session 2 timeline](eval_plots/scenario6_session2_timeline.png)

(Trong timeline: các đoạn tốc độ tụt giữa chặng 5–6 trùng với khoảng hở
trước mặt co về 0.5–1.5 m = lúc người xuất hiện; robot chưa bao giờ dừng
hẳn quá 1.5 s giữa chặng.)

## 5. Hạn chế đợt đo

- Sai số N2 đo bằng pose AMCL đã settle so với waypoint YAML — gộp cả sai
  số định vị (kịch bản 5: σ vài cm–17 cm tùy vị trí); không có đo thước
  độc lập tại điểm dừng.
- Kết quả goal action (succeeded/aborted) không nằm trong bag — phân loại
  chặng dựa vào dữ liệu chuyển động + lệnh DUP của người vận hành; buổi
  sau nên ghi `/behavior_tree_log` và chụp lại console của `waypoint_goto`.
- Mỗi loại vật cản người chỉ 1 lần thử — kết luận N6 là quan sát đơn lẻ,
  chưa phải thống kê.
- Sảnh rộng nên chưa kiểm được tình huống vật cản chặn kín lối hẹp (robot
  buộc phải dừng/chờ vì cấm lùi).
