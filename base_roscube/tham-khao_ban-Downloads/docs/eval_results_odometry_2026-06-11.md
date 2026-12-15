# Kết quả đánh giá Odometry — Kịch bản 0/1/2 (11/06/2026)

Đánh giá theo [evaluation_plan.md](evaluation_plan.md), kịch bản 0–2 (kịch bản 3
hoãn do hành lang hẹp). Dữ liệu: 6 rosbag trong `bags/`, thu ngày 11/06/2026,
firmware/config tại commit `3556f9f` (sau calib `a8bd771` ngày 10/06).

**Khác với kế hoạch gốc:** không có số đo thước per-run trong field log, nên
ground truth lấy từ **lidar `/scan` làm trọng tài độc lập** (so khớp scan
đầu/cuối — phương pháp ở mục 5). Lidar độc lập hoàn toàn với encoder nên đây là
cross-check hợp lệ, sai số ước lượng ±3–5 cm trên 4 m (±1%).

Script tái lập: `eval_scripts/analyze_odom_bags.py` (metrics + plot),
`eval_scripts/lidar_crosscheck.py` (ground truth từ lidar).

---

## 1. Tóm tắt kết quả

| Metric | Kết quả | Ngưỡng | Đánh giá |
|---|---|---|---|
| **O4** — nhiễu odom đứng yên | dịch chuyển ≈ 0.0007 mm / 99 s | ≈ 0 | ✅ **ĐẠT** |
| **O1** — sai số tỉ lệ tịnh tiến | **−9.8%** (odom 3.62 m / thực tế ~4.0 m) | < 2% | ❌ **KHÔNG ĐẠT** |
| **O2** — sai số tỉ lệ góc xoay | **+2.5%** (≈ +9°/vòng) | < 2°/vòng (~0.6%) | ❌ **KHÔNG ĐẠT** |
| Độ thẳng khi đi 4 m | lệch ngang 12–13 mm, Δyaw ≤ 0.13° | — | ✅ Rất tốt |
| Đối xứng trái/phải | ΔφL = ΔφR tới 0.01 rad; CW/CCW đối xứng | — | ✅ Rất tốt |
| Toàn vẹn dữ liệu | odom 100.0 Hz đều, không rớt frame | — | ✅ Tốt |

**Kết luận:** chất lượng *tín hiệu* odom xuất sắc (không nhiễu, không bất đối
xứng, không trượt ngẫu nhiên) nhưng **cả hai hệ số tỉ lệ (tịnh tiến + góc) đang
sai hệ thống** — đây là lỗi calib thuần túy, sửa bằng tham số. Theo điều kiện
dừng trong evaluation_plan.md: **phải calib lại và đo xác nhận trước khi sang
buổi SLAM (kịch bản 4).**

---

## 2. Toàn vẹn dữ liệu (mọi bag)

| Bag | Odom msgs | Odom rate | Max gap odom | Scan rate | Max gap scan |
|---|---|---|---|---|---|
| bag0 | 9 904 | 100.0 Hz | 13 ms | 11.9 Hz | 169 ms |
| bag1_0.2 | 4 360 | 100.0 Hz | 12 ms | 12.1 Hz | 89 ms |
| bag1_0.4 | 2 454 | 100.0 Hz | 11 ms | 12.2 Hz | 88 ms |
| bag1_0.6 | 2 173 | 100.0 Hz | 11 ms | 12.1 Hz | 90 ms |
| bag2_ccw | 7 923 | 100.0 Hz | 13 ms | 12.3 Hz | 167 ms |
| bag2_cw | 8 025 | 100.0 Hz | 13 ms | 12.3 Hz | 89 ms |

Odom đạt đúng 100 Hz cấu hình, gap lớn nhất 13 ms (≈ 1 chu kỳ) → không mất
frame CAN nào trong suốt các lượt đo. Scan ~12 Hz, gap 167–169 ms ở 2 bag
tương đương rớt 1 scan đơn lẻ — không đáng kể.

---

## 3. Kịch bản 0 — Đứng yên (O4)

99 s đứng yên, trong đó có người đi lại xung quanh.

| Đại lượng | Giá trị |
|---|---|
| Dịch chuyển vị trí lớn nhất | 0.0007 mm |
| Lệch yaw lớn nhất | 0.00024° |
| Vận tốc dài lớn nhất odom báo | 6.9 × 10⁻⁶ m/s |
| Vận tốc góc lớn nhất odom báo | 4.2 × 10⁻⁵ rad/s |

**ĐẠT tuyệt đối.** Encoder không nhiễu khi đứng yên; người đi lại không ảnh
hưởng odom (đúng kỳ vọng — odom thuần encoder). Không có hiện tượng rò vị trí
do rớt frame CAN.

![Scenario 0](eval_plots/scenario0_stationary_drift.png)

## 4. Kịch bản 1 — Đi thẳng ~4 m, 3 mức tốc độ (O1)

| Tốc độ đặt | Odom D | Lidar D (thực tế) | Sai số tỉ lệ | Lệch ngang | Δyaw | Cruise (odom) |
|---|---|---|---|---|---|---|
| 0.2 m/s | 3.605 m | 3.99 m | **−9.7%** | +12 mm | −0.02° | 0.201 m/s |
| 0.4 m/s | 3.615 m | 3.99 m | **−9.4%** | +12 mm | −0.13° | 0.402 m/s |
| 0.6 m/s | 3.634 m | 4.05 m | **−10.3%** | +13 mm | −0.12° | 0.604 m/s |

- Sai số **gần như hằng số theo tốc độ** → lỗi tỉ lệ thuần (hằng số chuyển đổi
  encoder→quãng đường), **không phải trượt bánh** (trượt sẽ tăng theo tốc độ và
  làm odom đọc *thừa*, ở đây odom đọc *thiếu*).
- Đi cực thẳng: lệch ngang 12 mm / 4 m (0.3%), hai bánh quay giống hệt nhau
  (ΔφL − ΔφR < 0.01 rad) → không có bất đối xứng trái/phải.
- Lidar D khớp với vạch 4.0 m bạn dán → số đo danh nghĩa 4 m là đáng tin.

**Hệ quả phụ cần lưu ý:** vì cmd_vel khép vòng theo encoder, **tốc độ thật của
robot cao hơn tốc độ đặt ~10.8%** (đặt 0.6 → thật ~0.66 m/s). Giới hạn
`linear.x.max_velocity: 0.65` hiện tương đương ~0.72 m/s thật.

![Scenario 1 trajectories](eval_plots/scenario1_trajectories.png)
![Scenario 1 velocity](eval_plots/scenario1_velocity_profiles.png)
![Scenario 1 lidar cross-check](eval_plots/scenario1_lidar_crosscheck.png)

## 5. Kịch bản 2 — Xoay tại chỗ 5 vòng, 0.5 rad/s (O2)

Góc thực tế đo bằng tương quan vòng (circular correlation) giữa scan đầu và
scan cuối: vì bạn dừng theo vạch nên góc thực = 5 vòng ± phần dư; phần dư đọc
được từ scan với độ phân giải 0.5°. Chiều mounting lidar đã xác minh từ
tf_static (úp đứng, quay 180° quanh z) nên dấu của phép đo là chắc chắn.

| Chiều | Odom tổng | Thực tế (lidar) | Phần dư dừng lệch vạch | Tỉ lệ odom/thực | Sai số |
|---|---|---|---|---|---|
| CCW | +1853.9° | +1810.5° | +10.5° | 1.0240 | **+8.7°/vòng** |
| CW | −1851.7° | −1805.0° | −5.0° | 1.0259 | **+9.3°/vòng** |

- Odom **đọc thừa góc xoay ~+2.5%**, giống hệt nhau ở 2 chiều → sai số hệ
  thống của track hiệu dụng (`wheel_separation × multiplier`), không phải bất
  đối xứng bánh.
- Tâm xoay odom báo trôi tối đa 1 mm — bánh trái/phải quay đối xứng hoàn hảo
  (|ΔφL| = |ΔφR| = 88.0 rad).
- Phần dư +10.5°/−5.0° là độ chính xác căn vạch bằng mắt của người lái — không
  phải lỗi robot.

![Scenario 2 yaw](eval_plots/scenario2_rotation_yaw.png)
![Scenario 2 lidar cross-check](eval_plots/scenario2_lidar_crosscheck.png)
![Scenario 2 center drift](eval_plots/scenario2_rotation_center_drift.png)

---

## 6. Truy nguyên nhân

Chuỗi kiểm tra chéo đã thực hiện:

1. **Odom vs joint_states:** tích phân lại quãng đường từ góc bánh thô trong
   `/joint_states` với đúng tham số config (r = 0.060 × 1.012) cho ra **trùng
   khớp tuyệt đối** với odom (3.604 vs 3.605 m...). → `diff_drive_controller`
   tính đúng, tham số calib 10/06 **đang được áp dụng đúng** trên robot.
2. **Joint_states vs lidar:** bánh xe được báo quay 59.36 rad cho quãng đường
   thật 3.99 m → thiếu ~9.8%. → Lỗi nằm ở **tầng `ids830_hw`: hằng số chuyển
   đổi encoder counts → góc bánh (gear_ratio × encoder_ppr)**.
3. Số counts/vòng bánh hiệu dụng thật ≈ 280 000 × 0.902 ≈ **252 600**, trong
   khi config là `gear_ratio 28 × encoder_ppr 10 000 = 280 000` (lệch ~10.8%,
   tương đương gear hiệu dụng ≈ 25.3 thay vì 28).

**Mâu thuẫn cần làm rõ:** comment calib 10/06 ghi "odom 3.953 m / thực tế
4.0 m" (lệch chỉ −1.2%) với cùng gear 28 — không khớp với −9.8% đo hôm nay.
Hoặc số đo 10/06 có vấn đề (đo khi chưa dừng hẳn, vạch sai), hoặc hành vi báo
encoder thay đổi giữa 2 ngày. **Bài test phân xử (5 phút, không cần chạy
robot):** đánh dấu bánh, xoay tay đúng 10 vòng bánh, đọc Δposition trong
`/joint_states` — phải ra 62.83 rad; nếu ra ~56.7 rad thì xác nhận hằng số hw
sai đúng 10.8% và ổn định.

## 7. Khuyến nghị calib (làm trước buổi SLAM)

**Phương án nhanh** (sửa `bringup/config/controllers.yaml`, dựa hoàn toàn trên
số liệu hôm nay):

```yaml
# 1.012 × (1 / 0.9022) — lidar cross-check 11/06/2026
left_wheel_radius_multiplier: 1.122
right_wheel_radius_multiplier: 1.122
# 0.905 × 1.0250 × (1 / 0.9022) — track hiệu dụng ≈ 0.375 m
wheel_separation_multiplier: 1.028
```

(Lưu ý 2 tham số phụ thuộc nhau: sửa radius multiplier làm odom góc thay đổi
theo, nên separation multiplier phải nhân cả hai hệ số — đã gộp ở trên.)

**Phương án gốc rễ** (sạch hơn): chạy bài xoay tay 10 vòng ở mục 6, chốt số
counts/vòng thực, sửa `gear_ratio`/`encoder_ppr` trong
`bringup/urdf/ids830.ros2_control.xacro`, rồi đưa 2 multiplier về ≈ 1.0 và
calib tinh lại.

**Sau khi sửa:** chạy lại kịch bản 1 (1 lượt, 0.4 m/s) + kịch bản 2 (1 lượt
mỗi chiều) để xác nhận O1 < 2% và O2 < 2°/vòng trước khi thu data SLAM.

## 8. Xác nhận sau calib (cùng ngày 11/06)

Áp dụng khuyến nghị mục 7 (radius multiplier 1.012 → 1.122, separation
multiplier 0.905 → 1.028), đo lại với cùng vạch và cùng quy trình. Bag:
`bag1_0.4_aftertune`, `bag1_0.6_aftertune`, `bag2_cw_aftertune`,
`bag2_ccw_aftertune` (bỏ mức 0.2 m/s vì sai số trước calib gần như không phụ
thuộc tốc độ).

| Metric | Trước calib | Sau calib | Ngưỡng | Đánh giá |
|---|---|---|---|---|
| O1 — tịnh tiến, 0.4 m/s | −9.4% | **−0.40%** (odom 4.014 m / lidar 4.030 m) | < 2% | ✅ **ĐẠT** |
| O1 — tịnh tiến, 0.6 m/s | −10.3% | **−0.83%** (odom 4.036 m / lidar 4.070 m) | < 2% | ✅ **ĐẠT** |
| O2 — xoay 5 vòng CW | +9.3°/vòng | **−0.99°/vòng** (odom −1801.9° / thực −1797.0°) | < 2°/vòng | ✅ **ĐẠT** |
| O2 — xoay 5 vòng CCW | +8.7°/vòng | **+0.05°/vòng** (odom +1802.7° / thực +1802.5°) | < 2°/vòng | ✅ **ĐẠT** |
| Độ thẳng | 12 mm / 4 m | 13 mm / 4 m, Δyaw −0.10° (cả 2 mức tốc độ) | — | ✅ Giữ nguyên |

Tổng hợp trước/sau:

![Before/after calibration](eval_plots/recalib_before_after.png)

Minh chứng chi tiết sau calib (cùng phương pháp với mục 4–5; trong các plot
cross-check, vạch odom và lidar gần như trùng nhau):

![Scenario 1 after-tune trajectories](eval_plots/scenario1_trajectories_aftertune.png)
![Scenario 1 after-tune velocity](eval_plots/scenario1_velocity_profiles_aftertune.png)
![Scenario 1 after-tune lidar cross-check](eval_plots/scenario1_lidar_crosscheck_aftertune.png)
![Scenario 2 after-tune yaw](eval_plots/scenario2_rotation_yaw_aftertune.png)
![Scenario 2 after-tune lidar cross-check](eval_plots/scenario2_lidar_crosscheck_aftertune.png)

**Kết luận: odometry ĐẠT toàn bộ O1/O2/O4, đủ điều kiện sang buổi 2 (SLAM,
kịch bản 4).** Việc còn nợ duy nhất (không chặn buổi SLAM): bài xoay tay 10
vòng để chốt gốc rễ gear_ratio/encoder_ppr (mục 6), sau đó đưa multiplier về
≈ 1.0 cho sạch.

## 9. Hạn chế của đợt đo này

- Mỗi điều kiện chỉ 1 lượt chạy — chưa có thống kê độ lặp lại (chấp nhận được
  vì các sai số tìm thấy đều là hệ thống và lớn hơn nhiều mức nhiễu).
- Không có số đo thước per-run; ground truth dựa vào lidar (±3–5 cm trên 4 m).
  Hai cụm tường độc lập trong scan cho cùng đáp số nên độ tin cậy cao.
- Kịch bản 3 (UMBmark hình vuông) chưa thực hiện — sai số khép vòng tổng hợp
  sẽ đánh giá sau khi calib lại, có thể gộp vào buổi SLAM.
