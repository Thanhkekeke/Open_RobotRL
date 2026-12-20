# 04 — Calib không dây qua Wi-Fi (5 bước) + ý nghĩa `robot_config.h`

> Mục tiêu: đo các hằng số riêng của xe bạn (bias IMU, chiều bánh, trim servo, offset roll, K_ff, 3 điểm pitch cân bằng)
> rồi sinh ra `robot_config.h`. **Làm đúng thứ tự 1 → 5**, không bỏ bước.

## Vì sao PHẢI rút cáp USB khi calib?
- Cáp USB kéo thân xe về một phía → **lệch trọng tâm**, mọi số đo (bias, K_ff, pitch cân bằng…) bị sai.
- Vì vậy: nạp `Calib_Robot8.ino` qua USB → **rút cáp** → nguồn xe bằng **pin 3S + BEC** → calib qua **Wi-Fi UDP**.
- Ghi chú: `Calib_Robot8.ino` dùng **Wi-Fi nhà** (STA). Mở file, sửa `WIFI_SSID` / `WIFI_PASS` đầu file cho Wi-Fi của bạn; ESP32 & PC phải cùng mạng LAN. (Firmware chính `Robot8_ESP32_RL.ino` thì dùng AP riêng `Robot8_RL` — khác nhau, đừng nhầm.)
- PC chạy `python calibration/calib_pc.py` (bind UDP **4211** để nghe `HELLO,<ip>`; gửi lệnh tới ESP32: **4210**). Serial 115200 chỉ để xem IP/log.
- An toàn: **giữ xe trên tay / đặt lên sàn chắc** khi chân/ bánh chạy lần đầu; lệnh **`STOP`** (nút "DỪNG KHẨN"/Space hoặc gõ `x` ở Serial Monitor) dừng tức thì 2 stepper.

## Bước 1 — IMU: bias & kiểm tra dấu 5 trục
- Đặt xe **yên** (đứng trên bánh hoặc kê cố định, không chạm tay), chạy `IMUBIAS` → PC hiển thị `GYRO_BIAS_*` đo được (rad/s).
- **Kiểm tra dấu**: nghiêng xe về trước (mũi chúi xuống) → `pitch` phải **tăng**; nghiêng sang phải → `roll` phải **tăng**; xoay quanh đứng → `gz` dấu đúng chiều.
  - Nếu gyro X/Y/Z đảo: `GYS x y z` (±1); accel: `ACS x y z`; nếu trục X/Y đổi chỗ: `IMUSWAP 0|1`.
- Ghi lại các giá trị để điền `GYRO_BIAS_X/Y/Z`, `IMU_SWAP_XY`, `IMU_GYRO_SIGN_*`, `IMU_ACC_SIGN_*`.

## Bước 2 — 2 bánh stepper: chiều quay, vi bước, 360°, ramp 3S
- `INV L` / `INV R` để đảo chiều từng bánh; cho bánh tiến nhẹ (`WHEEL BOTH 2` rad/s) để kiểm vận tốc thực `wL/wR`.
- `MICRO 4|8|16` — **phải khớp chân MS trên A4988**; bản chuẩn dùng **8** (`STEPS_PER_RAD = 200×8/(2π)=254.6479`).
- `SPIN360` — mỗi bánh quay đúng 1 vòng (2π·STEPS_PER_RAD xung) để kiểm số xung.
- `RAMP` — ramp ±12 rad/s với 45 rad/s², đổi chiều mỗi 1.5 s: kiểm bánh không trượt bước trên pin 3S (nếu trượt → xem Vref/dòng ở `docs/01`).
- Kết quả: `INVERT_WHEEL_L/R`, `MICROSTEP`, `STEPS_PER_RAD`.

## Bước 3 — Servo chân, trim, Zero Roll, đo K_ff
- `H <h>` (0.20–0.80) cho cả 2 chân; `LEG <legL> <legR>` khi muốn chênh; `TRIM L|R <delta_deg>` / `TRIMSET <L> <R>` chỉnh trim cho 2 chân cùng `H` thì thân ngang.
- `ZEROROLL` — đặt xe **yên phẳng**, trung bình 2 s → `ROLL_OFFSET_RAD`.
- `KFF` — firmware đặt `legL=0.65, legR=0.35`, đo góc roll ổn định, tính `K_FF = 0.15 / roll(rad)` rồi trả về `0.50/0.50`. Ghi `K_FF_REAL`.
  - Firmware dùng `KFF_USE = K_FF_REAL` nếu nằm trong [0.30, 1.20], ngược lại fallback **0.71**.
- Kết quả: `SERVO_L_TRIM`, `SERVO_R_TRIM`, `ROLL_OFFSET_RAD`, `K_FF_REAL`.

## Bước 4 — 3 điểm cân bằng PITCH (h = 0.20 / 0.50 / 0.80)
- Với mỗi `h`: `PITCHLEVEL 0.20` → chờ servo tới vị trí → giữ xe thăng bằng (để firmware đọc pitch) → `PITCHCAP` (trung bình 2 s) → ghi `PITCH_REAL_EQ_LOW_*`; lặp lại với `0.50` (MID) và `0.80` (HIGH).
- 3 điểm này cho bảng `pitch_eq(h)` thật của xe — firmware dùng để tính `pitch_rl`:
  `pitch_rl = pitch_raw + (pitch_sim_eq(h) − pitch_real_eq(h))`
  với `pitch_sim_eq(h)` là nội suy của `PITCH_SIM_LOW/MID/HIGH_DEG = 11.575/9.897/9.492` (giá trị mô phỏng cố định trong firmware).

## Bước 5 — Xuất `robot_config.h`
- Nút **[Ghi robot_config.h]** trong `calib_pc.py` (hoặc đối chiếu `GETCONFIG` in block `#define` ra Serial) → file `robot_config.h` ghi vào `firmware/Robot8_ESP32_RL/robot_config.h` (trong repo này; đường dẫn được `calib_pc.py` trỏ sẵn).
- **Sau khi calib xong**: nạp lại firmware chính `Robot8_ESP32_RL.ino` (nó include `robot_config.h` vừa ghi) — xem `docs/05_flash_and_drive.md`.
- (Nếu chưa calib mà muốn thử: `robot_config.example.h` là mẫu; copy thành `robot_config.h`.)

## Ý nghĩa từng hằng số trong `robot_config.h`
| Hằng số | Ý nghĩa | Nơi dùng |
|---|---|---|
| `GYRO_BIAS_X/Y/Z` (rad/s) | bias gyro trừ mỗi mẫu | `readIMU250()` (raw = raw − bias) |
| `IMU_SWAP_XY` | đổi trục X/Y của IMU | `readIMU250()` |
| `IMU_GYRO_SIGN_X/Y/Z`, `IMU_ACC_SIGN_X/Y/Z` (±1) | đảo dấu từng trục | `readIMU250()` |
| `INVERT_WHEEL_L/R` | đảo chiều bánh L/R | `setWheel()`, `syncMeasurementBaseline()` |
| `MICROSTEP` (4/8/16) | vi bước — phải khớp MS1..MS3 | quy đổi `STEPS_PER_RAD` |
| `STEPS_PER_RAD` | xung mỗi rad bánh = 200·MICROSTEP/(2π) | mọi phép đo tốc độ bánh |
| `SERVO_L/R_TRIM` (độ) | trim vị trí chân | `legToDegL/R()` |
| `ROLL_OFFSET_RAD` (rad) | offset roll (từ `ZEROROLL`) | `rollMeas = rollRaw − ROLL_OFFSET_RAD` |
| `K_FF_REAL` | hệ số liên hệ leg-roll (từ `KFF`) | `legCtrl.init(KFF_USE)`, `KFF_USE` fallback 0.71 |
| `PITCH_REAL_EQ_LOW/MID/HIGH_*` (rad/deg) | 3 điểm pitch cân bằng thật | `pitchRl = pitchRaw + (peqSim − peqReal)`, `pitchErr` |

## Lệnh UDP của `Calib_Robot8.ino` (đầy đủ)
```
PING                              IMUSWAP <0|1>        GYS <x> <y> <z>       ACS <x> <y> <z>
IMUBIAS                           H <h>                LEG <legL> <legR>     TRIM <L|R> <delta_deg>
TRIMSET <L> <R>                   MICRO <4|8|16>       WHEEL <L|R|BOTH|TURN|STOP> [rad/s]
INV <L|R>                         SPIN360              RAMP                  ZEROROLL
KFF                               PITCHLEVEL <h>       PITCHCAP              GETCONFIG
STOP
```
Telemetry 20 Hz dạng `T,<37 field>` gồm: `pitch,roll,gx,gy,gz,legL,legR,wL,wR,state,wheelTest,tgtLegL,tgtLegR,trimL,trimR,rollOff,kff,eqLow,eqMid,eqHigh,swap,gySx,gySy,gySz,acSx,acSy,acSz,invL,invR,micro,stepsPerRad,imuOk,biasX,biasY,biasZ,calibState`.
