# Kết quả đánh giá SLAM — Kịch bản 4 (11/06/2026, bổ sung 12/06)

Đánh giá theo [evaluation_plan.md](evaluation_plan.md) mục S1–S4, trên 3 lượt
quét độc lập cùng đoạn hành lang: `bags/bag4_slam_1..3` (~150 s, quãng đường
10.8–12.4 m mỗi lượt). Odometry đã calib đạt chuẩn trước đó
([eval_results_odometry_2026-06-11.md](eval_results_odometry_2026-06-11.md)).

**Bổ sung 12/06:** lượt thứ 4 `bags/bag4_for5` đi **vòng khép kín quay về vị
trí xuất phát** → đo được **S2** (mục 8). Map của lượt này sẽ dùng cho kịch
bản 5 (AMCL).

**Lưu ý điều kiện đo:** người lái đi tự do không theo lộ trình chuẩn, không
quay về vạch xuất phát, và chưa có số đo thước tham chiếu. Do đó:

- **S2** (khép vòng về vạch START) — *không đo được lượt này*.
- **S1 tuyệt đối** (so kích thước map với thước) — thay bằng proxy *bề rộng
  hành lang đo trên map*, cần 1 số đo thước để chốt.
- Bù lại, **S4** (độ lặp lại giữa 3 lần quét) đo được đầy đủ và là metric
  mạnh nhất của đợt này.

Script tái lập: `eval_scripts/analyze_slam_bags.py`. Map cuối của cả 3 lượt đã
trích từ bag và xuất ra `maps_from_slam_bags/` dạng PGM+YAML (lấy lại được map
run 2 bị quên lưu) — dùng được ngay cho `nav_bringup.launch.py`.

---

## 1. Tóm tắt kết quả

| Metric | Kết quả | Đánh giá |
|---|---|---|
| **S4** — độ lặp lại 3 map | median lệch tường **2.4–2.5 cm** (≈ ½ cell); 83% điểm tường trùng trong 5 cm, 94% trong 10 cm | ✅ **Rất tốt** |
| **S1 proxy** — bề rộng hành lang trên map | 2.51 / 2.71 / 2.63 m — chênh giữa các lần **19.6 cm (~7%)**, một phần do ghế chặn bị xê dịch giữa các lượt | ⚠️ Cần 1 số đo thước để chốt tuyệt đối |
| **S3** — chất lượng tường | Tường chủ yếu 1–2 cell, biên sắc nét; vật thể trong lòng hành lang là **ghế chặn do người vận hành đặt** (không phải lỗi map); có vệt tia xuyên kính/phản xạ ngoài hành lang | ✅ **Tốt** — chỉ cần dọn ghế + vệt kính trên map nav |
| **L4** — drift odom thực địa (NET hiệu chỉnh map→odom) | 5.0–6.6% vị trí; 0.06–0.78°/m hướng | ⚠️ Xem mục 4 — chứa cả snap của scan-matcher, là cận trên |
| Bước nhảy hiệu chỉnh > 5 cm | 5–14 lần/lượt, lớn nhất **28.6 cm** | ⚠️ Suy biến hành lang — cảnh báo cho AMCL |
| **S2** — khép vòng (đo 12/06, `bag4_for5`) | SLAM end-start **2.3 cm** ≈ độ lệch đỗ xe thực 2.2 cm (lidar ICP) → sai số bản đồ thuần **~0.1 cm**; odom thuần lệch 158 cm | ✅ **Rất tốt** — xem mục 8 |

**Kết luận:** bản đồ **nhất quán giữa các lần quét ở mức 2–3 cm**, khép vòng
gần như hoàn hảo — đủ tốt để chọn 1 map làm map điều hướng. Hai việc cần làm
trước buổi nav: (1) đo thước bề rộng hành lang tại 1–2 vị trí để chốt scale
tuyệt đối, (2) xóa các vệt tia xuyên kính trên map được chọn.

---

## 2. Số liệu từng lượt

| Lượt | Thời lượng | Quãng đường | Diện tích quét | Net drift vị trí | Net drift hướng | Nhảy >5cm (max) |
|---|---|---|---|---|---|---|
| run 1 | 153 s | 12.4 m | 33.0 m² | 0.63 m (5.1%) | 8.3° (0.67°/m) | 5 (28.6 cm) |
| run 2 | 160 s | 10.8 m | 36.7 m² | 0.72 m (6.6%) | 8.4° (0.78°/m) | 14 (24.7 cm) |
| run 3 | 146 s | 11.4 m | 32.5 m² | 0.59 m (5.2%) | 0.7° (0.06°/m) | 10 (15.3 cm) |

Toàn vẹn dữ liệu: odom đủ 100 Hz, scan ~12.6 Hz ở cả 3 bag, không mất frame.

![Maps + trajectories](eval_plots/scenario4_maps_trajectories.png)

Trong hình trên: đường cam (odom thuần) và đường xanh (SLAM) tách dần theo
quãng đường — phần tách chính là drift odom được SLAM bù.

## 3. S4 — Độ lặp lại giữa 3 lần quét

3 map được đưa về cùng hệ quy chiếu bằng căn chỉnh toàn cục (quét góc 360° +
tương quan FFT, tinh chỉnh ICP — cần thiết vì 3 lượt xuất phát với hướng khác
nhau và ICP thuần bị trượt dọc hành lang):

| So sánh | Median lệch tường | Trùng trong 5 cm | Trùng trong 10 cm |
|---|---|---|---|
| run 2 vs run 1 | 2.4 cm | 83.3% | 94.3% |
| run 3 vs run 1 | 2.5 cm | 82.3% | 94.2% |

Median 2.4–2.5 cm ≈ một nửa resolution map (5 cm) — tức **các bức tường tái
lập gần như ở giới hạn phân giải của bản đồ**. Phần ~6% điểm lệch >10 cm chủ
yếu là: (1) **ghế chặn hành lang bị xê dịch giữa các lượt** (các cụm điểm nằm
trong lòng hành lang ở hình overlay — không phải lỗi map), (2) vùng rìa chỉ
1 lượt quét thấy, (3) vệt artifact kính. Nếu loại ghế ra thì độ trùng tường
thực tế còn cao hơn con số báo cáo.

![Map overlay](eval_plots/scenario4_map_overlay.png)

## 4. L4 — Drift odom thực địa & suy biến hành lang

SLAM khởi động với map ≡ odom, nên độ lớn TF map→odom tại thời điểm cuối =
tổng drift odom mà SLAM phải bù (metric L4 trong kế hoạch):

- **Vị trí:** 0.59–0.72 m trên ~11–12 m đường đi (5–6.6%). Cao hơn nhiều mức
  <1% đo ở bài đi thẳng — vì lộ trình có nhiều cua gắt trong hành lang hẹp
  (sai số hướng chiếm chủ đạo, mỗi 0.5° lệch hướng ≈ 9 mm/m lệch vị trí), và
  vì con số này **chứa cả các cú snap dọc hành lang của chính scan-matcher**
  (hành lang song song ràng buộc kém phương dọc — thấy rõ qua 5–14 bước nhảy
  >5 cm, lớn nhất 28.6 cm). Nên đọc là **cận trên** của drift odom thật.
- **Hướng:** 0.06–0.78°/m. Run 3 chỉ 0.06°/m cho thấy phần hướng có thể rất
  tốt; biến động giữa các lượt phản ánh kiểu lái (cua gắt nhiều hay ít).

![Odom correction](eval_plots/scenario4_odom_correction.png)

**Hệ quả cho buổi nav (kịch bản 5):** đoạn giữa hành lang nghèo đặc trưng dọc
trục → kỳ vọng covariance AMCL phình theo phương dọc hành lang và có thể nhảy
pose. Đây chính là chỗ metric L2/L3 cần soi kỹ; nên đặt waypoint đo lặp lại ở
cả giữa hành lang lẫn gần góc/cửa để so sánh.

## 5. S3 — Chất lượng tường & artifact

- Tường phần lớn mỏng 1–2 cell (5–10 cm), biên sắc nét, không có tường đôi —
  **đạt**. 11–17.5% cell thuộc mảng dày ≥3 cell tập trung ở hốc cửa và vùng
  quét lặp nhiều hướng, mức bình thường.
- Vật thể trong lòng hành lang (các cụm điểm giữa hành lang trong hình
  overlay) là **ghế người vận hành đặt để chặn lối** — không phải lỗi map.
  Vị trí ghế hơi khác nhau giữa 3 lượt nên nó đóng góp vào phần điểm lệch
  >10 cm và độ chênh bề rộng hành lang.
- Cả 3 map có **vệt tia trắng/điểm chiếm dụng lẻ vượt ra ngoài hành lang**
  (góc dưới-trái map run 1, các điểm rời rạc x < −5 m trong hình overlay) —
  đặc trưng tia xuyên kính/phản xạ gương.
- **Trước khi dùng map cho AMCL:** xóa cả ghế lẫn vệt kính (GIMP: tô xám
  unknown #cdcdcd) — ghế là vật tạm thời, để lại trên map tĩnh sẽ thành
  "tường ảo" làm AMCL/costmap lệch khi ghế không còn ở đó.

## 6. Việc cần làm trước buổi nav

1. **Chốt S1 tuyệt đối (10 phút):** đo thước bề rộng hành lang tại 2 vị trí +
   1 đoạn chiều dài (ví dụ giữa 2 mép cửa). So với map đo bằng RViz Measure —
   gửi số cho tôi để thêm vào báo cáo. Spread 19.6 cm giữa 3 lần hiện chưa rõ
   do map sai hay do hốc cửa lọt vào lát cắt khác nhau.
2. **Chọn map nav:** dùng map của lượt khép vòng **`bag4_for5`** (S2 ~0,
   ràng buộc vòng kín giúp map tự nhất quán hơn 3 lượt hở) — đã xuất
   `maps_from_slam_bags/bag4_for5.{pgm,yaml}` (người vận hành cũng tự lưu
   `bags/bag4_for5/map4_for5.pgm`); xóa artifact kính + ghế trước khi dùng.
3. ~~(Nếu thu lại SLAM) đi vòng kín để đo S2~~ — **đã làm 12/06**, xem mục 8.

## 7. Hạn chế đợt đo

- Không có số đo thước → chưa kết luận được scale tuyệt đối của map (S1).
- ~~Không có vòng kín → S2 chưa kiểm tra~~ — **đã bổ sung 12/06 (mục 8)**.
- Quãng đường ngắn (~11–20 m/lượt, khuyến nghị ≥30 m) và chỉ 1 khu vực hành
  lang — chưa đại diện cho sảnh rộng nơi robot sẽ hoạt động thật.

## 8. Bổ sung 12/06 — Lượt khép vòng `bag4_for5` (S2)

Lượt thứ 4: 255 s, quãng đường **20.4 m** (dài nhất đợt), đi vòng khép kín
và đỗ lại đúng vị trí xuất phát. Script: `eval_scripts/analyze_slam_loop.py`.

| Đại lượng | Giá trị | Ghi chú |
|---|---|---|
| Sai số khép vòng **odom thuần** | **1.58 m** (7.7% quãng đường), 16.5° | drift cộng dồn qua nhiều cua trong hành lang hẹp |
| Sai số khép vòng **SLAM** | **2.3 cm** (0.11%) | |
| Độ lệch đỗ xe **thực** (lidar ICP scan đầu/cuối) | **2.2 cm**, 0.1° | residual ICP median 0.3 cm |
| → Sai số bản đồ thuần (SLAM − thực) | **~0.1 cm** | S2 đạt ở giới hạn đo |
| NET drift odom (L4) | 1.60 m (7.8%), 0.81°/m | nhất quán với 3 lượt trước |
| Bước nhảy hiệu chỉnh >5 cm | 12 lần, max **46.7 cm** | cú snap lớn ở ~140 s và ~220 s = loop-closure kéo pose về đúng |
| Độ trùng tường vs run 1 cũ (S4) | median **2.8 cm**, 89% trong 10 cm | thấp hơn 94% của cặp cũ một chút — đường đi dài hơn quét thêm vùng rìa mà run 1 không thấy |

**Cách đọc:** SLAM báo robot kết thúc cách điểm xuất phát 2.3 cm, trong khi
lidar đo robot *thực sự* đỗ lệch vạch 2.2 cm — tức phần sai số do bản đồ chỉ
~1 mm. Khung tham chiếu map ổn định gần như tuyệt đối sau 20 m đường đi có
nhiều cua, dù odom thuần đã trôi tới 1.58 m. Đây là bằng chứng trực tiếp
loop-closure của SLAM Toolbox hoạt động đúng (các bước nhảy lớn cuối lượt
trong hình correction chính là lúc nó kéo pose về).

![Loop map + trajectory](eval_plots/scenario4_loop_map_trajectory.png)
![Loop closure evidence](eval_plots/scenario4_loop_closure.png)
![Loop odom correction](eval_plots/scenario4_loop_odom_correction.png)
![Loop map vs run 1](eval_plots/scenario4_loop_overlay.png)

**Map cho kịch bản 5:** dùng map lượt này
(`maps_from_slam_bags/bag4_for5.{pgm,yaml}` hoặc bản tự lưu
`bags/bag4_for5/map4_for5.pgm` — hai bản tương đương vì cùng trích từ
`/map` cuối). Trước khi chạy AMCL: xóa ghế chặn (nếu có trong map) và vệt
tia kính bằng GIMP (tô xám unknown #cdcdcd).
