# Tune Odometry cho iVASTBot — Giải thích chi tiết

> Tài liệu hoá đợt calib odometry ngày **10/6/2026**, dựa trên rosbag tại
> `~/Documents/ivastbot_ws/bags` (đi thẳng 4.0 m @ 0.3 m/s → xoay tại chỗ
> đúng 10 vòng → đi một vòng hành lang về điểm xuất phát → đứng im 30 s).

---

## 1. Odometry là gì và tại sao nó quan trọng

`/odom` (trên robot này là topic **`/drivetrain_controller/odom`**) là ước lượng
vị trí robot **chỉ từ encoder bánh xe** — robot "đếm" bánh quay được bao nhiêu
rồi suy ra mình đã đi đâu. Đây là phép **dead reckoning** (tính cộng dồn):

- Mỗi chu kỳ điều khiển, robot tính quãng đường mỗi bánh đi được rồi **cộng
  dồn** vào pose hiện tại.
- Vì cộng dồn, **mọi sai số đều tích luỹ** — sai 1% trên 4 m chỉ là 4 cm,
  nhưng sau 100 m là 1 m, và sai số góc còn tệ hơn (lệch 1° hướng đi → sau
  10 m đã lệch ngang 17 cm).

SLAM Toolbox và AMCL đều dùng odom làm "phỏng đoán ban đầu" giữa hai lần quét
lidar. Odom trôi nhiều → SLAM vẽ map méo, AMCL phải "đoán" nhiều hơn → định vị
nhảy lung tung. Đó chính là triệu chứng ban đầu của robot.

---

## 2. Chuỗi tính toán: từ xung encoder đến pose

### 2.1. Xung encoder → góc quay bánh (trong `ids830_hw`)

Encoder gắn ở **trục động cơ**, không phải trục bánh. Mỗi vòng động cơ encoder
phát `encoder_ppr = 10000` xung; động cơ phải quay `gear_ratio` vòng thì bánh
mới quay 1 vòng. Vậy góc bánh xe (radian):

```
φ_bánh = ticks × 2π / (encoder_ppr × gear_ratio)
       = ticks × 2π / (10000 × 28)
```

### 2.2. Góc bánh → quãng đường bánh lăn

```
d_bánh = φ_bánh × r_hiệu_dụng

r_hiệu_dụng = wheel_radius × wheel_radius_multiplier
            = 0.060 × 1.012 = 0.06072 m
```

### 2.3. Hai bánh → chuyển động thân robot (mô hình diff-drive)

Trong một khoảng thời gian ngắn, bánh trái đi `d_L`, bánh phải đi `d_R`:

```
Δd = (d_R + d_L) / 2                  # quãng đường tâm robot
Δθ = (d_R − d_L) / W_hiệu_dụng        # góc xoay thân

W_hiệu_dụng = wheel_separation × wheel_separation_multiplier
            = 0.365 × 0.905 ≈ 0.330 m
```

Trực giác: hai bánh đi bằng nhau → `Δθ = 0`, đi thẳng. Bánh phải đi nhiều hơn
bánh trái → robot xoay trái. `W` càng nhỏ thì cùng một chênh lệch `d_R − d_L`
sinh ra góc xoay càng lớn.

### 2.4. Tích phân pose

`diff_drive_controller` cộng dồn vào pose `(x, y, θ)` (xấp xỉ Runge-Kutta bậc 2):

```
x ← x + Δd × cos(θ + Δθ/2)
y ← y + Δd × sin(θ + Δθ/2)
θ ← θ + Δθ
```

Kết quả publish lên `/drivetrain_controller/odom` và TF `odom → base_footprint`.

**Tóm lại, ba "núm vặn" quyết định odom đúng hay sai:**

| Tham số | Ảnh hưởng |
|---|---|
| `gear_ratio` × `encoder_ppr` | Thang đo gốc: ticks → góc bánh |
| `wheel_radius` × multiplier | Thang đo **tịnh tiến** (đi thẳng đúng cự ly không) |
| `wheel_separation` × multiplier | Thang đo **góc xoay** (xoay đúng số độ không) |

---

## 3. Bốn lỗi đã tìm ra và cách sửa

### Lỗi 1 — `gear_ratio` sai gấp đôi: 14 → **28** (lỗi gốc rễ)

**File:** `bringup/urdf/ids830.ros2_control.xacro`

Phân tích rosbag đoạn đi thẳng 4.0 m cho thấy `joint_states` báo bánh quay
**gấp ~2 lần** số vòng thực tế (với r = 6 cm, 4 m ↔ bánh quay ~10.6 vòng,
nhưng hệ báo ~21 vòng). Tức là với `gear_ratio = 14`, công thức §2.1 chia
thiếu một hệ số 2 — tỉ số truyền hiệu dụng thực là **28** (hoặc encoder đếm
quadrature ×2; về toán học quy đổi như nhau).

Trước đây lỗi này bị **che giấu** bằng hệ số "ma" `0.545` nhét vào
`wheel_separation_multiplier` trong `controllers.yaml` — gần bằng ½ nên odom
"trông tạm ổn", nhưng thực chất lệch ~9% và làm cả thang tịnh tiến lẫn thang
góc sai theo những cách khác nhau. **Bài học: sửa sai ở đúng tầng vật lý của
nó, đừng vá bằng hệ số bù ở tầng khác.**

### Lỗi 2 — Tích phân odom từ vận tốc stale: `position_feedback: false → true`

**File:** `bringup/config/controllers.yaml`

`diff_drive_controller` có 2 chế độ:

- `position_feedback: false` — tích phân từ **vận tốc** bánh: `d = v × Δt`.
- `position_feedback: true` — lấy **hiệu vị trí** encoder: `d = φ(t) − φ(t−1)`.

Controller chạy 100 Hz, nhưng encoder chỉ được đọc qua CAN **mỗi 2 chu kỳ
(50 Hz)** để giảm nghẽn bus, và khi rớt frame CAN thì giá trị vận tốc cũ bị
**giữ nguyên (stale)**. Tích phân vận tốc stale ở 100 Hz → mỗi frame rớt là
một mẩu quãng đường "ảo" được cộng vào → **trôi cộng dồn liên tục**, kể cả
khi robot đứng yên gần điểm dừng.

Chuyển sang `position_feedback: true` thì sai số **không cộng dồn**: vị trí
encoder là số đếm tuyệt đối, frame sau đến muộn thì hiệu vị trí tự bù lại đủ.
Rosbag đoạn đứng im 30 s sau khi sửa: **drift = 0**.

### Lỗi 3 — Frame ACK trên CAN đè mất dữ liệu encoder

**File:** `ids830_hw/src/ids830_hw.cpp` (hàm `rx_loop`)

Buffer nhận CAN chỉ có **1 ô cho mỗi CAN ID**. Driver IDS830 trả về trên cùng
một ID cả frame **phản hồi đọc encoder** (byte chức năng `0x2B`) lẫn frame
**ACK lệnh ghi tốc độ**. Khi ACK về sau, nó **đè mất** dữ liệu encoder đang
chờ parse → lần đọc đó thất bại → vận tốc/vị trí stale (khuếch đại Lỗi 2).

Sửa: trong `rx_loop()` chỉ buffer frame có `data[1] == FUNC_READ_RESP (0x2B)`,
bỏ qua các frame khác.

### Lỗi 4 — Không giới hạn vận tốc/gia tốc → trượt bánh

**File:** `bringup/config/controllers.yaml`

Giới hạn cũ (15 m/s, 20 rad/s) thực chất là không giới hạn → `cmd_vel` giật
mạnh làm **bánh trượt trên sàn**. Encoder chỉ thấy bánh quay, không thấy phần
trượt → mọi cú trượt đều thành sai số odom mà không công thức nào bù được.

Sửa theo trần vật lý của hệ truyền động (3000 RPM / gear 28 → ~0.68 m/s tại
bánh):

```yaml
linear.x.max_velocity: 0.65      # m/s
linear.x.max_acceleration: 0.8   # m/s²  (min: -1.2 — phanh được mạnh hơn ga)
angular.z.max_velocity: 1.5      # rad/s
angular.z.max_acceleration: 1.5  # (min: -2.0)
```

---

## 4. Calib hai multiplier từ rosbag — công thức cụ thể

Nguyên tắc: **tách riêng hai thang đo**, mỗi thang một thí nghiệm có "đáp án
thật" đo độc lập (thước dây, đếm vòng bằng mắt).

### 4.1. Thang tịnh tiến — đi thẳng 4.0 m đo thước

Khi đi thẳng, `Δθ ≈ 0` nên quãng đường odom **chỉ phụ thuộc bán kính bánh**,
không dính gì đến `wheel_separation`. Sau khi sửa `gear_ratio = 28`, tích phân
lại từ `joint_states` trong bag:

```
odom báo:        3.953 m
thước dây đo:    4.000 m

wheel_radius_multiplier = thực tế / odom = 4.000 / 3.953 ≈ 1.012
```

→ bán kính hiệu dụng 60.72 mm (bánh hơi "cao" hơn 60 mm danh định — lốp đàn
hồi, tải robot — hoàn toàn bình thường). Hai bánh trái/phải chênh nhau chỉ
0.005% nên dùng chung một hệ số.

### 4.2. Thang góc — xoay tại chỗ đúng 10 vòng

Khi xoay tại chỗ, `d_R = −d_L` nên góc odom phụ thuộc **tỉ số r/W**. Bán kính
đã chốt ở bước 4.1, vậy sai lệch góc còn lại đổ hết cho `W`:

```
Góc thật:        10 vòng × 2π = 62.832 rad
Góc odom báo:    θ_odom (unwrap yaw từ bag, với W danh định 0.365 m)

W_hiệu_dụng = W_danh_định × (θ_odom / θ_thật)
wheel_separation_multiplier = θ_odom / θ_thật ≈ 0.905
→ W_hiệu_dụng = 0.365 × 0.905 ≈ 0.330 m
```

**Tại sao track hiệu dụng < track đo thước?** Lốp rộng 62.5 mm; khi xoay tại
chỗ, điểm tiếp xúc thực không nằm ở tâm lốp mà xê dịch về **mép trong** (mép
trong lăn, phần còn lại miết). Track đo thước tâm-tới-tâm là 0.365 m
((40 + 33)/2 cm), nhưng "track mà vật lý nhìn thấy" chỉ ~0.330 m. Hệ số này
**phụ thuộc mặt sàn** — đổi sàn (gạch ↔ thảm) thì phải calib lại.

### 4.3. Nghịch lý loop-closure — vì sao bộ số cũ "trông không tệ"

Đoạn đi vòng về điểm xuất phát cho kết quả tưởng như ngược đời: tham số **cũ**
khép vòng 0.605 m, tham số **mới** 0.888 m. Bóc tách 2×2 (thang tịnh tiến ×
thang góc) cho thấy: bộ cũ sai tịnh tiến **+7.7%** và sai góc **−2.5%**, hai
sai số **ngược dấu bù trừ nhau** trên đúng hình dạng quỹ đạo đó. Đó là may
mắn của một đường đi cụ thể, không phải độ chính xác — trên quỹ đạo khác chúng
sẽ cộng hưởng thay vì bù. Hai phép thử có đáp án tuyệt đối (thước dây, đếm
vòng) mới là trọng tài:

| Phép thử | Bộ cũ | Bộ mới |
|---|---|---|
| Đi thẳng 4.000 m | lệch +7.7% | **4.00 m (đúng)** |
| Xoay 10 vòng (62.832 rad) | lệch −2.5% | **sai 0.2%** |
| Đứng im 30 s | trôi | **0 trôi** |

> **Bài học chung:** loop-closure là phép thử *tổng hợp* — nó chỉ nói "có sai
> ở đâu đó", không nói sai ở thang nào. Calib phải dùng thí nghiệm *cô lập
> từng thang đo một*.

---

## 5. Tổng hợp giá trị cuối cùng

### `bringup/urdf/ids830.ros2_control.xacro`
| Tham số | Cũ | Mới |
|---|---|---|
| `gear_ratio` | 14 | **28** |
| `encoder_ppr` | 10000 | 10000 (giữ) |

### `bringup/config/controllers.yaml`
| Tham số | Cũ | Mới |
|---|---|---|
| `position_feedback` | false | **true** |
| `wheel_separation_multiplier` | 0.545 (hệ số "ma") | **0.905** |
| `left/right_wheel_radius_multiplier` | 1.0 | **1.012** |
| `linear.x.max_velocity` | 15.0 | **0.65** |
| `angular.z.max_velocity` | 20.0 | **1.5** |

### `ids830_hw/src/ids830_hw.cpp`
- `rx_loop()` chỉ nhận frame `FUNC_READ_RESP (0x2B)`, bỏ ACK ghi tốc độ.

### Con số vật lý hiệu dụng cuối cùng

```
1 tick encoder  = 2π / (10000 × 28)            = 2.244e-5 rad bánh
                ↔ × 0.06072 m                  ≈ 1.363 µm đường đi
r hiệu dụng     = 0.060 × 1.012                = 0.06072 m
W hiệu dụng     = 0.365 × 0.905                = 0.3303 m
v max tại bánh  = 3000 RPM / 28 / 60 × 2π × r  ≈ 0.68 m/s (đặt trần 0.65)
```

---

## 6. Quy trình calib lại (khi thay bánh / đổi mặt sàn)

1. Ghi bag: `ros2 bag record /joint_states /drivetrain_controller/odom /cmd_vel`
2. **Tịnh tiến:** đi thẳng ≥ 4 m theo thước dây, tốc độ vừa (~0.3 m/s).
   `mult_mới = mult_cũ × (khoảng_cách_thước / khoảng_cách_odom)`
3. **Góc:** xoay tại chỗ đúng N vòng (đánh dấu hướng bằng băng dính, N ≥ 5).
   `sep_mult_mới = sep_mult_cũ × (yaw_odom / (N × 2π))`
   ⚠️ Làm bước 2 **trước** bước 3 — thang góc phụ thuộc bán kính.
4. **Kiểm tra trôi:** đứng im 30 s, pose không được nhúc nhích.
5. Rebuild rồi kiểm chứng: `colcon build --symlink-install --packages-select bringup`
   (sửa `ids830_hw.cpp` thì phải build thêm `ids830_hw`; sửa xacro/yaml trong
   `bringup` thì chỉ cần build `bringup` vì xacro được nạp lúc launch).

Mục tiêu chấp nhận: đi thẳng 4 m sai ≤ ±1 cm, xoay 10 vòng sai ≤ ±2°.
