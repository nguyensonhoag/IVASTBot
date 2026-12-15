# Kế hoạch đánh giá Odometry + SLAM + Nav2 — iVASTBot

Tài liệu này định nghĩa bộ metrics và kịch bản thí nghiệm để đánh giá chất lượng
hệ thống di chuyển tự hành (odometry → SLAM → localization → navigation) của
iVASTBot **không cần thiết bị ground-truth đắt tiền** (mocap, bản đồ chuẩn).

Ba nguồn "sự thật" thay thế:

1. **Thước dây + băng dính đánh dấu sàn** — ground truth tuyệt đối cho các phép
   đo ngắn (4–10 m).
2. **Tính nhất quán nội tại** — robot quay về đúng điểm xuất phát thì sai số
   khép vòng đo được bằng thước; bản đồ quét 3 lần phải giống nhau.
3. **Chéo kiểm giữa các tầng** — lidar/scan-matching làm trọng tài cho odom
   (độ lớn hiệu chỉnh map→odom chính là drift của odom).

Liên quan: [odometry_tuning.md](odometry_tuning.md) (lịch sử calib odom),
`bringup/config/controllers.yaml` (multiplier hiện tại, calib 10/6/2026).

---

## 1. Bộ metrics

### A. Odometry (encoder + diff_drive_controller)

| #  | Metric | Cách đo | Ngưỡng tham khảo (robot indoor) |
|----|--------|---------|----------------------------------|
| O1 | Sai số tỉ lệ tịnh tiến (%) | Đi thẳng 4 m đo thước, so với quãng đường odom tích phân | < 1% tốt, < 2% chấp nhận |
| O2 | Sai số tỉ lệ góc quay (°/vòng) | Xoay tại chỗ đúng N vòng (đánh dấu sàn), so yaw odom | < 2°/vòng tốt, < 5° chấp nhận |
| O3 | Sai số khép vòng hình vuông (m) | Đi hình vuông 3×3 m × 3 vòng liên tục, đo thước điểm dừng ↔ điểm xuất phát | < ~1 m sau 3 vòng (≈ 3% chu vi tổng 36 m) |
| O4 | Nhiễu odom khi đứng yên | Robot đứng im 60 s, đo max dịch chuyển & velocity spike trong odom | ≈ 0 (nhảy → rớt frame CAN / nhiễu encoder) |
| O5 | Tính đối xứng trái/phải | So tâm cụm sai số O3 giữa chiều CW và CCW | Lệch lớn giữa 2 chiều → sai số hệ thống (bánh không đều, wheel_separation sai) |

O3 + O5 là biến thể UMBmark rút gọn: tách **sai số hệ thống** (đường kính 2 bánh
lệch nhau, track sai) khỏi sai số ngẫu nhiên — đúng phần mà 2 multiplier trong
`controllers.yaml` đang bù.

### B. SLAM (chất lượng bản đồ — SLAM Toolbox)

| #  | Metric | Cách đo |
|----|--------|---------|
| S1 | Sai số kích thước bản đồ (%) | 5–8 khoảng cách thật đo bằng thước (bề rộng hành lang, khoảng cách 2 cột, bề rộng cửa...) so với đo trên map (RViz Measure hoặc đếm pixel × resolution 0.05 m). Báo cáo sai số trung bình + lớn nhất |
| S2 | Sai số khép vòng SLAM (m, °) | Chạy 1 vòng kín về đúng vạch xuất phát; so pose map→base_link lúc kết thúc vs lúc bắt đầu (lý thuyết phải trùng) |
| S3 | Chất lượng tường | Trên map đã lưu: độ dày tường (tốt: 1–2 cell ≈ 5–10 cm), có tường đôi/ghost không, tường hành lang có thẳng không |
| S4 | Độ lặp lại | Quét cùng khu vực 3 lần độc lập → đo lại bộ khoảng cách S1 trên cả 3 map → độ lệch chuẩn giữa các lần |

### C. Localization (AMCL)

| #  | Metric | Cách đo |
|----|--------|---------|
| L1 | Độ lặp lại pose tại waypoint (m, °) | Căn robot đúng vạch dán sàn, ghi `/amcl_pose`, lặp 5 lần/vạch → std dev vị trí & hướng. Tốt: σ < 5 cm, < 3° |
| L2 | Độ phân tán particle / covariance | Trung bình & max covariance trong `/amcl_pose` dọc tuyến — phình to ở đâu = đoạn đó nghèo đặc trưng lidar |
| L3 | Số lần nhảy pose | Đếm bước nhảy gián đoạn > 10 cm hoặc > 5° của TF map→odom trong 1 lượt (phân tích từ rosbag) |
| L4 | Drift odom đo gián tiếp (%) | Tổng độ lớn hiệu chỉnh map→odom tích lũy ÷ quãng đường đi — cách đo drift odom trong môi trường thật không cần mocap |

### D. Navigation (Nav2)

Goal tolerance hiện tại trong `navigation/config/nav2.yaml`:
`xy_goal_tolerance: 0.15`, `yaw_goal_tolerance: 0.5`.

| #  | Metric | Cách đo |
|----|--------|---------|
| N1 | Tỉ lệ thành công (%) | ≥ 10–20 lượt goal; thành công = đến goal không cần can thiệp, không va chạm |
| N2 | Sai số dừng tại goal (m, °) | Goal đặt trùng vạch dán sàn → đo thước từ điểm robot dừng đến vạch; so với tolerance 0.15 m |
| N3 | Thời gian & hiệu suất đường đi | Thời gian đến goal; tỉ số (đường thực đi ÷ đường planner vẽ ban đầu) — gần 1.0 tốt, > 1.3 là đi vòng/dao động |
| N4 | Độ mượt | Số lần recovery (spin/backup), số lần lắc trái-phải, số lần đảo dấu vận tốc góc trong `/cmd_vel` |
| N5 | Né vật cản tĩnh | Thùng đặt giữa đường đã plan → phải né được; khoảng hở nhỏ nhất (min range `/scan` phía vật cản). Tốt: hở > 20 cm |
| N6 | Phản ứng vật cản động | Người cắt ngang → giảm tốc/dừng/né, không va chạm, và **tiếp tục** hành trình sau đó |

---

## 2. Chuẩn bị chung (làm một lần)

- Băng dính giấy + bút: dán **vạch xuất phát hình chữ T** (vạch ngang = mép
  trước robot, vạch dọc = hướng). Dán tương tự cho các waypoint và goal.
- Thước dây ≥ 5 m; thước đo góc (hoặc in vòng tròn chia độ dán sàn cho bài xoay).
- Đo và ghi **bộ khoảng cách tham chiếu** cho S1 (bề rộng hành lang tại 2–3 vị
  trí, khoảng cách 2 cột, bề rộng cửa...) kèm vị trí đo.
- Pin > 50% và đồng đều giữa các lượt (pin yếu → motor đáp ứng khác).
- Mỗi lượt ghi **field log** (mẫu ở mục 5).

### Lệnh ghi rosbag

`bringup.launch.py` đã bao gồm scan_filter — một lệnh launch là đủ topic.

```bash
# Kịch bản 0–3 (odom):
ros2 bag record -o <ten_bag> \
  /tf /tf_static /drivetrain_controller/odom /joint_states /cmd_vel \
  /scan_raw /scan

# Kịch bản 4 (SLAM): thêm
  /map /pose /slam_toolbox/graph_visualization

# Kịch bản 5–7 (AMCL + Nav2): thêm
  /amcl_pose /particle_cloud /plan /goal_pose \
  /local_costmap/costmap /global_costmap/costmap /behavior_tree_log
```

Hai topic costmap khá nặng — nếu bag phình to thì bỏ, các metric vẫn tính được.

Lưu ý odom nằm ở `/drivetrain_controller/odom` (không có `/odom` trần).

### Quy ước đặt tên bag

`<kichban>_<mota>_run<N>` — ví dụ: `o1_straight_v04_run2`, `o3_square_ccw_run1`,
`s4_slam_map_run3`, `n6_goals_session1`.

---

## 3. Kịch bản thí nghiệm

### Kịch bản 0 — Đứng yên (baseline) → O4

1. Đặt robot lên vạch, chạy `bringup.launch.py`, không chạm tay cầm.
2. Ghi bag: 60 s robot hoàn toàn đứng yên, sau đó 60 s có người đi lại xung
   quanh (kiểm tra scan không được ảnh hưởng odom).
3. 1 lượt là đủ.

### Kịch bản 1 — Đi thẳng 4 m → O1

1. Dán vạch START và END cách nhau **đúng 4.00 m** (căng dây cho thẳng).
2. Teleop đi thẳng START → END, dừng hẳn, **đo thước quãng đường thật** robot
   đã đi (robot không dừng đúng 4 m cũng được — lấy số đo thật ghi log).
3. Chạy 3 mức tốc độ: ~0.2 / ~0.4 / ~0.6 m/s, mỗi mức **3 lượt** (9 bag).
   Tốc độ cao là nơi lộ trượt bánh.
4. Mỗi lượt 1 bag riêng. Tốc độ thực khi phân tích lấy từ odom trong bag,
   không tin con số đặt — chỉ cần gạt cần đều tay.

### Kịch bản 2 — Xoay tại chỗ → O2

1. Dán mũi tên hướng trên sàn + dán mẩu băng dính trên chassis làm kim chỉ.
2. Teleop xoay tại chỗ **đúng 5 vòng** (đếm mắt theo mũi tên, dừng khi kim
   trùng vạch); nếu dừng lệch, ước lượng góc dư bằng thước đo góc, ghi log.
3. 3 lượt CCW + 3 lượt CW, ở vận tốc góc ~0.5 và ~1.0 rad/s.

### Kịch bản 3 — Hình vuông multi-lap (UMBmark rút gọn) → O3, O5

1. Dán 4 góc hình vuông **3×3 m** (đo cả 2 đường chéo = 4.243 m để vuông chuẩn).
2. Căn robot đúng vạch START **một lần duy nhất lúc đầu**.
3. Mỗi lượt = **3 vòng liên tục**: đi thẳng 3 m → dừng hẳn → xoay tại chỗ 90°
   → dừng hẳn → đi tiếp... hết 4 cạnh là 1 vòng, đi luôn vòng tiếp theo.
4. **KHÔNG sửa tay giữa chừng** — vạch 4 góc chỉ để ước lượng điểm dừng/xoay,
   tuyệt đối không căn lại robot theo vạch (sửa tay = xóa sai số = đo vô nghĩa).
5. Sau vòng 3, dừng hẳn, **đo thước**: khoảng cách điểm dừng → vạch START theo
   2 trục vạch sàn (Δx, Δy) + góc lệch hướng ước lượng. Ghi log.
6. Số lượt: **2 lượt CCW + 2 lượt CW** (tối thiểu; 3+3 càng tốt), tốc độ vừa
   ~0.3 m/s.

Vì sao 3 vòng liên tục: sai số hệ thống khuếch đại ~3 lần → đo thước dễ và
chính xác hơn. Vì sao bắt buộc cả 2 chiều: sai số "2 bánh khác đường kính" và
sai số "wheel_separation sai" thể hiện **ngược nhau giữa CW và CCW** — chỉ chạy
1 chiều thì chúng có thể triệt tiêu nhau giả tạo, kết luận nhầm odom tốt.

### Kịch bản 4 — SLAM mapping → S1–S4

1. Khởi động từ vạch START, chạy `slam_bringup.launch.py`.
2. Teleop chậm (~0.3 m/s) đi **một vòng kín** qua hành lang/sảnh, tổng đường đi
   ≥ 30–50 m, có ít nhất 1 vòng lặp để loop closure kích hoạt.
3. Quy tắc lái: đi chậm, xoay chậm ở góc cua, dừng 2–3 s tại các góc phòng.
4. Kết thúc: quay về **căn đúng vạch START** rồi mới dừng bag (để tính S2).
5. Lưu map: `ros2 run nav2_map_server map_saver_cli -f <ten_map>`.
6. **Lặp toàn bộ 3 lần** (3 bag + 3 map, cùng điều kiện, ít người qua lại) → S4.

### Kịch bản 5 — AMCL repeatability → L1–L4

1. Dùng map tốt nhất từ kịch bản 4, chạy `nav_bringup.launch.py` với
   `teleop:=true`, set initial pose tại vạch START.
2. Dán 4 vạch waypoint A→B→C→D dọc tuyến: chọn cả chỗ giàu đặc trưng (góc
   phòng) lẫn chỗ nghèo (giữa hành lang trống).
3. **Teleop** (không dùng Nav2 — để tách lỗi localization khỏi lỗi điều khiển)
   đi A→B→C→D→A; tại mỗi vạch dừng, căn đúng vạch, đứng yên 5 s.
4. Lặp **5 vòng liên tục trong cùng 1 bag** — std dev của `/amcl_pose` tại các
   lần dừng cùng vạch chính là L1.

### Kịch bản 6+7 (gộp, chốt 12/06/2026) — Nav2 + vật cản → N1–N6

Map to đầy đủ với 4 điểm lưu sẵn; **1 chặng = 1 lệnh goal từ điểm này sang
điểm kia** (gửi qua RViz "2D Goal Pose" để goal được ghi vào `/goal_pose`).
Robot xuất phát tại điểm gốc, chạy 2 vòng khứ hồi qua 4 điểm trong cùng 1 bag:

1. **Vòng 1 — sạch (6 chặng, baseline N1–N4):** gốc → P1 → P2 → P3 → P2 →
   P1 → gốc, không vật cản. Vòng này kiêm luôn bài L1 thu gọn cho map mới:
   robot dừng tại mỗi điểm vài giây trước khi nhận goal kế.
2. **Vòng 2 — tiêm vật cản (≥4 chặng, N5–N6):** cùng lộ trình, bố trí:
   - 1–2 chặng có **vật cản tĩnh** (bình cứu hỏa) đặt giữa đường;
   - 1 chặng **người đứng chắn** (kỳ vọng: dừng an toàn, chờ/replan);
   - 1 chặng **người cắt ngang** cách ~2 m, tốc độ đi bộ thường (kỳ vọng:
     dừng kịp ở 0.3 m/s, tự đi tiếp khi đường thoáng — đo thời gian hồi phục
     từ bag).

**Bắt buộc trước khi chạy:** đặt bình cứu hỏa trước robot, mở RViz kiểm tra
`/scan` có thấy nó không — bình thấp hơn mặt phẳng quét lidar là robot mù
hoàn toàn và sẽ đâm thẳng. Không thấy thì đổi vật cao hơn (thùng carton, ghế).

**Field log từng chặng** (quyết định bag có phân tích được hay không):

| chặng | từ→đến | vật cản (không/bình/người-đứng/người-cắt) | kết quả | ghi chú |

**An toàn:** người thử luôn sẵn sàng tránh; có người cầm gamepad / E-stop
(L2+R2). Robot không có lidar sau + BT đã cấm lùi — không chặn nó vào góc
cụt buộc phải lùi mới thoát (sẽ kẹt theo thiết kế).

Lệnh record: bộ topic kịch bản 5 **thêm `/plan /goal_pose`** (bỏ costmap
cho bag gọn — `/scan` đủ dựng lại robot đã "thấy" gì):

```bash
ros2 bag record -o bag6_nav_session1 \
  /tf /tf_static /drivetrain_controller/odom /joint_states /cmd_vel \
  /scan_raw /scan /amcl_pose /particle_cloud /map /plan /goal_pose
```

---

## 4. Thứ tự thực hiện

| Buổi | Nội dung | Điều kiện dừng |
|------|----------|----------------|
| 1 | Kịch bản 0 → 1 → 2 → 3 (odom) | Nếu O1/O2/O3 tệ → **dừng, calib lại** trước khi đo tiếp — odom tồi làm bẩn mọi kết quả phía sau (alpha của AMCL cũng đang tin odom đã calib) |
| 2 | Kịch bản 4 ×3 lần (SLAM), lưu map | Map có tường đôi/ghost nặng → chỉnh SLAM trước khi sang buổi 3 |
| 3 | Kịch bản 5 → 6+7 gộp (AMCL + Nav2 + vật cản) | — |

Ước lượng mỗi buổi 1.5–2.5 giờ kể cả dán vạch và đo thước.

---

## 5. Mẫu field log

Mỗi lượt chạy một dòng (ghi sổ hoặc bảng tính):

| Trường | Ví dụ |
|--------|-------|
| Tên bag | `o3_square_ccw_run1` |
| Ngày giờ | 2026-06-12 09:30 |
| Pin (%) | 78 |
| Loại sàn | gạch men sảnh tầng 1 |
| Tốc độ đặt | 0.3 m/s |
| Số đo thước | Δx=0.42 m, Δy=−0.18 m, lệch hướng ~6° |
| Người/vật xung quanh | không |
| Ghi chú bất thường | bánh trái kêu lạch cạch ở vòng 2 |

Các số đo thước là dữ liệu ground-truth — **không có nó thì bag vô dụng**,
ghi ngay tại chỗ, đừng để cuối buổi.

---

## 6. Sau khi thu data

Phân tích offline từ rosbag (script Python — viết sau khi có bag):

- O1/O2: tích phân odom trong bag so với số đo thước trong field log.
- O3/O5: vẽ quỹ đạo odom, tâm cụm sai số CW vs CCW.
- O4: histogram dịch chuyển odom khi đứng yên.
- L3/L4: tách TF map→odom theo thời gian, đếm bước nhảy, tích lũy hiệu chỉnh.
- N3/N4: so `/plan` ban đầu với quỹ đạo thực; đếm đảo dấu `/cmd_vel`.
- S1/S3: đo trên file map đã lưu (pixel × 0.05 m).
