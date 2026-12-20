# Sơ đồ chân GPIO — ESP32-S3 (đọc từ firmware)

Nguồn dữ liệu: `firmware/Robot8_ESP32_RL/Robot8_ESP32_RL.ino` (mục 0. PINOUT) và
`calibration/Calib_Robot8/Calib_Robot8.ino` — **hai file dùng cùng bảng chân**.

| Chức năng | Tên trong code | GPIO | Người nhận / chiều | Ghi chú |
|---|---|---|---|---|
| Bánh trái — DIR | `DIR_PIN_L` | **4** | → A4988 trái (DIR) | Đảo chiều bằng `INVERT_WHEEL_L` (calib bước 2) |
| Bánh trái — STEP | `STEP_PIN_L` | **5** | → A4988 trái (STEP) | Xung step từ FastAccelStepper |
| Bánh phải — DIR | `DIR_PIN_R` | **6** | → A4988 phải (DIR) | Đảo chiều bằng `INVERT_WHEEL_R` |
| Bánh phải — STEP | `STEP_PIN_R` | **7** | → A4988 phải (STEP) | |
| IMU — CS | `IMU_CS_PIN` | **10** | → GY-6500 CS | SPI (chọn chip) |
| IMU — MOSI | `IMU_MOSI_PIN` | **11** | → GY-6500 SDA/SDI/MOSI | |
| IMU — SCK | `IMU_SCK_PIN` | **12** | → GY-6500 SCL/SCK | |
| IMU — MISO | `IMU_MISO_PIN` | **13** | ← GY-6500 ADO/MISO | |
| Servo chân L | `SERVO_PIN_L` | **14** | → DS3225MG trái (tín hiệu PWM) | LEDC 50 Hz, 14-bit, 500–2500 µs |
| Servo chân R | `SERVO_PIN_R` | **15** | → DS3225MG phải | LEDC 50 Hz, 14-bit, 500–2500 µs |

## Ghi chú đấu dây
- **Nguồn servo**: DS3225MG cấp từ **BEC 5V/6V** (đỏ = +, nâu/đen = GND), **GND chung** với ESP32-S3 & driver step. Không lấy nguồn servo nuôi từ chân 3V3 của ESP32.
- **A4988**: STEP/DIR như bảng trên; `VMOT` = **3S LiPo** (có tụ lọc ~100 µF đặt gần chân VMOT–GND); `VDD` logic 3.3V/5V; `EN` thường nối GND (luôn bật), `RESET`–`SLEEP` nối vào nhau lên VDD; MS1/MS2/MS3 đặt đúng **microstep 8** (MS1=H, MS2=H, MS3=L với A4988 — kiểm theo module; khớp `MICROSTEP 8` trong `robot_config.h`).
- **GY-6500 (SPI)**: CS→GPIO10, SCL→GPIO12, SDA→GPIO11, ADO→GPIO13, VCC 3.3V, GND. (GY-6500 là module MPU-6500; firmware đọc thanh ghi WHO_AM_I 0x75.)
- **ESP32-S3** nhận nguồn 5V qua USB hoặc VIN/5V pin (tùy board); **KHÔNG cấp 3S (12.6V) trực tiếp** vào chân logic 3V3.
- **PWM servo**: `SERVO_PWM_FREQ 50 Hz`, `SERVO_PWM_RES 14 bit`, biên độ `500–2500 µs`.
- **Đèn báo / nút**: firmware thiết kế không dùng đèn/nút cứng nào cho điều khiển (bật/tắt qua Web UI/PC UI).
- **USB**: dùng để nạp firmware & xem Serial 115200 (log `[WIFI]`, `[TASK]`, `[HTTP]`). Khi **calib** phải **rút cáp USB** (xem `docs/04_wireless_calib.md`) để trọng tâm không bị lệch.

## Quy ước dấu nhanh
- `pitch` + = chúi mũi xuống; `gy` + = cùng chiều pitch.
- `roll` + = nghiêng phải; `gx` + = nghiêng phải.
- `wL_std`, `wR_std` > 0 = bánh tiến.
- `legL > legR` (dh > 0) → roll +.

`calibration/Calib_Robot8/Calib_Robot8.ino` có thể sinh IP/log qua Serial 115200 và nghe UDP 4210 (telemetry 20 Hz).
