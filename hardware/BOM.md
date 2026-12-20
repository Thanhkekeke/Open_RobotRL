# BOM — Danh sách linh kiện Robot8

> Khối lượng thực tế ~**1.3 kg**. Tổng khối lượng mô hình mô phỏng (các body trong `sim/models_xml/*.xml`)
> = 1.316 kg (base_link 0.5 + shin×2 0.304 + upper×2 0.03 + lower_thigh×2 0.03 + wheel×2 0.044).

| # | Linh kiện | SL | Ghi chú (từ firmware / CAD) |
|---|---|---|---|
| 1 | ESP32-S3 dev board (ESP32-S3-WROOM, USB-C) | 1 | Firmware dùng `WiFi`, `SPI` (IMU), `LEDC` (servo), `FastAccelStepper`. Board mẫu trong lib CAD: YD-ESP32-S3 v34 |
| 2 | Driver step A4988 (hoặc DRV8825) | 2 | 1 driver / 1 bánh; firmware chạy **microstep 8** (`MICROSTEP 8`, `STEPS_PER_RAD 254.6479`) |
| 3 | Stepper NEMA 14 (2 pha, 40 mm) | 2 | Quay 2 bánh; điều khiển bằng xung STEP/DIR từ ESP32 |
| 4 | Servo DS3225MG 25 kg | 2 | Nâng/hạ 2 chân 4-bar + tạo roll; PWM 50 Hz, 500–2500 µs |
| 5 | IMU 6 trục GY-6500 (MPU-6500) | 1 | Đọc qua **SPI** (CS 10, SPI 11–13); calib bias & dấu trục bước 1 (`docs/04`) |
| 6 | Bánh xe (in 3D) | 2 | Bán kính **0.04 m** (`WHEEL_R = 0.04`), `wheel.SLDPRT` / `wheel2.SLDPRT` |
| 7 | Chân 4-bar 4 thanh (in 3D) | 2 bộ | `upper_link`, `lower_thigh_left/right`, `shin`; khớp kép kiểu 4-bar |
| 8 | Horn nhôm 25T cho servo | 2 | Lắp cánh tay servo |
| 9 | Ổ bi F685ZZ (5 mm) + trục/pin | n | Khớp quay 4-bar (`Box_PIN`, `Pin` trong CAD) |
| 10 | Pin LiPo **3S** | 1 | Xem `docs/01_build_hardware.md` (nạp/kiểm pin trước khi dùng) |
| 11 | BEC hạ áp 5V (hoặc 5V/6V chọn được) | 1 | Cấp logic 5V cho ESP32-S3 + servo yếu/IMU (xem wiring) |
| 12 | Cầu đảm bảo / công tắc nguồn | 1–2 | An toàn khi thao tác, đảm bảo dễ ngắt nguồn động cơ |
| 13 | Bảng mạch / dây DuPont / hàn | n | Đấu dây theo `wiring_pinout.md` |
| 14 | TB3/6/8 keo, bu lông M2/M3, dây điện | n | Liên kết cơ khí |

## Thiết kế 3D (xem `cad_3d/README.txt`)
- **CAD gốc:** `cad_3d/*.SLDPRT`, `cad_3d/*.SLDASM` (SolidWorks): `robot.SLDASM` (tổng lắp), `base_link`, `upper_link`, `lower_thigh_left/right`, `shin`, `wheel`, `wheel2`.
- **STL in 3D:** `cad_3d/stl_for_3d/*.STL` (+ `*.3mf`), `hardware/urdf_export/meshes/*.STL` (dùng cho mô phỏng & URDF).

## Lưu ý nguồn
- **Không cấp 3S trực tiếp vào board logic**: ESP32-S3 chịu 5V qua cổng USB/VIN, servo DS3225MG cần nguồn 5–7.4V riêng; dùng **BEC** cho logic & chân GND chung.
- Kiểm cầu chì / cực tính trước khi cắm pin 3S. Nạp Arduino qua USB là an toàn (USB không cấp cho motor).
- Vref A4988 phải chỉnh trước khi cắm pin để quay bánh (công thức & cách đo ở `docs/01_build_hardware.md`).
