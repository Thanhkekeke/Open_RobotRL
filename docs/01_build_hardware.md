# 01 — Build phần cứng (in 3D → lắp → đấu dây → kiểm nguồn)

> Mục tiêu: có một con Robot8 lắp xong, servo & bánh quay đúng chiều, IMU đọc được, sẵn sàng cho calib (`docs/04_wireless_calib.md`).
> Linh kiện: xem `hardware/BOM.md`. Sơ đồ chân: `hardware/wiring_pinout.md` (đọc từ `Robot8_ESP32_RL.ino`).

## 1. In 3D
- File CAD: `hardware/cad_3d/` (SolidWorks gốc) + `hardware/cad_3d/stl_for_3d/` (STL in) + `hardware/urdf_export/meshes/` (mesh chuẩn Robot8 đã export).
- Các chi tiết chính: `base_link` (thân), `upper_link`, `lower_thigh_left/right`, `shin` (chân 4-bar), `wheel / wheel2` (bánh, R = 0.04 m), các pin/box.
- Gợi ý in: PLA/PETG, layer 0.2 mm, infill 30–50 % cho thân/thanh chân; **chú ý hướng in** cho thanh 4-bar (chịu lực dọc) & lỗ bi F685ZZ (5 mm) phải tròn — mũi khoan/ream nhẹ nếu cần.
- Lắp khớp 4-bar: bi F685ZZ + trục/pin (`Box_PIN`), xiết vừa đủ — khớp phải quay êm tay, **không rơ**, không kẹt. Lắp 2 bộ chân đối xứng L/R + 2 servo DS3225MG vào thân (horn 25T).

## 2. Lắp khung
1. Gắn 2 stepper NEMA14 + bánh (bánh lắp trực tiếp lên trục stepper; kiểm tra bánh quay không cọ khung).
2. Gắn 2 servo vào thân, lắp horn → thanh dẫn động 4-bar (upper_link → lower_thigh → shin). Kiểm tra chân co/duỗi được cả hành trình.
3. Gắn ESP32-S3, 2 module A4988, GY-6500 (gần mũi tên trục vẽ trên board!), BEC, công tắc/cầu chì, pin 3S ở vị trí thấp & giữa để trọng tâm thấp.
4. **Khối lượng thực tế ~1.3 kg** (tổng body trong mô phỏng 1.316 kg). Kiểm tra trọng tâm gần trục bánh.

## 3. Hành trình servo (tránh chạm cơ khí) — làm TRƯỚC khi cấp 3S quay bánh
Firmware quy ước chân là biến `leg ∈ [0.20, 0.80]` theo `h` (mặc định 0.50):

| | leg = 0 | leg = 1 | Trong code |
|---|---|---|---|
| Servo trái | 105° | 50° | `SERVO_L_LOW_DEG = 105`, `LEG_SPAN_DEG = 55` |
| Servo phải | 70° | 125° | `SERVO_R_LOW_DEG = 70` |

- H = 0.20–0.80; tốc độ nâng hạ tối đa `LEG_RATE_MAX = 0.30 /s`; chênh 2 chân (dh) giới hạn `dh_max = 0.30`; dh_rate `0.80 /s`; h_rate 0.30 /s.
- **Cách kiểm tra**: nạp `calibration/Calib_Robot8/Calib_Robot8.ino` (calib chế độ không cân bằng, servo chỉ chạy theo lệnh), dùng `calib_pc.py` (hoặc lệnh UDP `H 0.20` / `H 0.80` / `LEG ...` / `TRIM ...`) để cho chân chạy chậm hết hành trình.
  - Cấp nguồn servo **trước** (BEC 5V/6V); giữ xe trên tay/giá khi mới chạy.
  - Nếu chân chạm cơ khí ở 2 đầu: **giảm hành trình** bằng `SERVO_L_TRIM` / `SERVO_R_TRIM` (trim độ, lệnh `TRIM L/R <delta_deg>`) hoặc giới hạn `H_MIN/H_MAX` — đừng để servo kêu rít/khựng ở điểm cứng (dễ cháy servo).
  - Chân L/R phải đối xứng: cùng `H` cho 2 chân thì thân nằm ngang (sau khi `ZEROROLL`).

## 4. Đấu dây
- Theo bảng `hardware/wiring_pinout.md` (GPIO đọc từ firmware):
  - STEP/DIR: L = 5/4, R = 7/6 → A4988 trái/phải.
  - SPI IMU: CS 10, MOSI 11, SCK 12, MISO 13.
  - Servo: L 14, R 15.
- **A4988**: VMOT = 3S (thêm tụ lọc ~100 µF sát chân), VDD = 3V3/5V logic; EN→GND (luôn bật); RESET–SLEEP nối nhau lên VDD; **MS1=H, MS2=H, MS3=L** cho microstep 8 (khớp `MICROSTEP 8` / `STEPS_PER_RAD 254.6479`; nếu bạn đổi microstep, sửa `robot_config.h` cho khớp: `STEPS_PER_RAD = 200 × MICROSTEP / (2π)`).
- **Chung GND** giữa ESP32, A4988, BEC, servo.
- **GY-6500**: gắn cố định lên thân (không rung), mũi tên trục X của board hướng **ra trước** (trục dọc thân) — nếu lỡ xoay, dùng lệnh `IMUSWAP`/`GYS`/`ACS` ở bước 1 calib để sửa dấu.

## 5. Chỉnh dòng Vref A4988 (làm trước khi quay bánh bằng pin)
- Công thức thông dụng của module A4988: `I_trip_max = Vref / (8 × R_sense)`. Phần lớn module A4988 có `R_sense = 0.1 Ω` (in trên điện trở R100) → `I ≈ Vref / 0.8` (Vref tính bằng V, I tính bằng A).
- **Cách đo**: cấp logic 3.3/5V cho VDD (chưa cần VMOT), đồng hồ đo DC giữa chân **Vref** (hoặc cạnh chỉnh chiết áp) và **GND**; xoay chiết áp đến Vref mong muốn.
- Đặt theo **dòng định mức của NEMA14** bạn dùng (thường 0.8–1.0 A → Vref ≈ 0.64–0.80 V nếu R_sense 0.1 Ω). **Không có động cơ cụ thể trong repo** — hãy đọc nhãn/datasheet motor của bạn & bắt đầu thấp (0.5 A/Vref ~0.4 V) rồi tăng dần.
- Với firmware: `MAX_ACCEL_STEPS = 30000`, `w_cmd` giới hạn ±19.635 rad/s (`WHEEL_VEL_MAX`). Nếu bánh "trượt bước" (mất tiếng/xuỷ) khi giật mạnh trên 3S: kiểm tra dòng Vref đủ theo motor, chân MS đúng microstep, tụ lọc VMOT, và xem `docs/06_troubleshooting.md`.

## 6. Kiểm tra nguồn 3S + BEC 5V/6V
1. Pin 3S (11.1 V danh định / 12.6 V đầy). Đo từng cell (~3.7 V), kiểm cực tính, **lắp cầu chì** & công tắc nguồn.
2. BEC: đo ra 5.0 V (hoặc 6.0 V nếu servo cần) **trước khi** nối vào ESP32/servo. BEC phải chịu dòng 2 servo DS3225MG khi khựng (chọn ≥ 5 A an toàn hơn).
3. Quy trình bật: cắm USB (nguồn logic) → xem Serial 115200 → mở công tắc 3S → điều khiển servo/nhẹ → cuối cùng mới cho bánh chạy.
4. Khi **calib** (docs/04): **rút cáp USB**, chỉ dùng 3S + BEC — tránh dây USB kéo lệch trọng tâm & lực cơ khí.

## Lỗi cơ khí thường gặp & cách tránh
- Chân chạm đất/lệch khi nhấc hết cỡ (`shin` quẹt sàn khi roll lớn): chừa khe hở ≥ 2–3 mm ở `h` max; firmware mặc định giới hạn `h ∈ [0.20, 0.80]` & roll cmd bị clamp ±10°. Xem thêm `docs/06`.
- Bánh cọ khung/cánh servo: kiểm tra khoảng cách & vặn chặt horn đúng rãnh (25T).
- Servo nóng/rít: giảm hành trình/tránh điểm cứng, kiểm BEC đủ dòng.
