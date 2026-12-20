# 05 — Nạp firmware, test an toàn 4 tầng & kết nối điện thoại / PC UI

## 1. Cài Arduino IDE + thư viện
1. Cài **Arduino IDE 2.x** (arduino.cc). Mở **Boards Manager** → cài **`esp32` by Espressif** — phiên bản repo dùng: **3.3.12**.
2. **Library Manager** → cài **`FastAccelStepper`** (gyro/imu là code SPI tự viết trong `.ino`, không cần thư viện khác).
3. Mở sketch `firmware/Robot8_ESP32_RL/Robot8_ESP32_RL.ino` (các file `ws_mini.h`, `web_ui.h`, `rl_weights.h`, `robot_config.h` phải nằm cạnh `.ino`).
4. Chọn board: **ESP32S3 Dev Module** với đúng options (khớp FQBN trong `flash_esp32s3.bat`):

| Option | Giá trị |
|---|---|
| USB Mode | **Hardware CDC and JTAG** (`USBMode=hwcdc`) |
| CDC On Boot | default |
| Upload Speed | **921600** |
| CPU Frequency | 240 MHz |
| Flash Mode | QIO |
| Flash Size | 4 MB |
| Partition Scheme | default |
| PSRAM | disabled |
| Loop Core / Events Core | 1 / 1 |

## 2. Nạp firmware
**Cách A (Arduino IDE):** chọn cổng COM → bấm **Upload** → chờ "Hard resetting via RTS pin…".

**Cách B (nhanh, không cần mở IDE — `arduino-cli`):**
```powershell
cd C:\My_Projects\Robot8_OpenSource\firmware\Robot8_ESP32_RL
.\flash_esp32s3.bat COM7           # nạp ngay từ build_bin\ (repo đã kèm sẵn bin, không compile lại)
.\flash_esp32s3.bat COM7 build     # muốn compile lại (ra build_bin\) rồi nạp
.\flash_esp32s3.bat                # không tham số: hiện danh sách COM + gõ COM / Enter tự nhận diện
```
- Bat tự tìm `arduino-cli` (PATH hoặc bản đóng trong Arduino IDE 2.x), tự thêm `--libraries` nếu thấy `FastAccelStepper`.
- Muốn chạy tay hoàn toàn:
```powershell
arduino-cli compile --fqbn "esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=default,MSCOnBoot=default,DFUOnBoot=default,UploadMode=default,CPUFreq=240,FlashMode=qio,FlashSize=4M,PartitionScheme=default,DebugLevel=none,PSRAM=disabled,LoopCore=1,EventsCore=1,EraseFlash=none,JTAGAdapter=default,ZigbeeMode=default" --libraries "C:\Arduino\libraries" --output-dir build_bin .
arduino-cli upload -p COM7 --fqbn "esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=default,MSCOnBoot=default,DFUOnBoot=default,UploadMode=default,CPUFreq=240,FlashMode=qio,FlashSize=4M,PartitionScheme=default,DebugLevel=none,PSRAM=disabled,LoopCore=1,EventsCore=1,EraseFlash=none,JTAGAdapter=default,ZigbeeMode=default" --input-dir build_bin
```
**Sau khi nạp** — Serial Monitor 115200 sẽ in:
```
[BOOT] IMU=OK | K_FF_REAL=... use=... | STEPS_PER_RAD=254.6479
[WIFI] AP Robot8_RL IP=192.168.4.1 | UDP 4210 (lenh) / 4211 (hello) | Web http://192.168.4.1/ WS :81
[TASK] net=OK (core0 prio1 12288B)
[TASK] ctrl=OK (core1 prio4 8192B)
```
(Task `net`/`ctrl` phải OK — xem `docs/06` nếu thiếu.)

## 3. Kết nối từ điện thoại
1. Bật Wi-Fi điện thoại → chọn **`Robot8_RL`**, mật khẩu **`12345678`**.
2. Mở trình duyệt → **http://192.168.4.1/** (xoay ngang). Có thể thử **http://192.168.4.1/ping** → phải hiện `pong`.
3. Chờ dòng `WS 1xHz` (WebSocket 15–20 Hz) → HUD có số liệu.
4. Điều khiển: **ARM** (xanh) — vào chế độ cân bằng; **STOP** (đỏ, lớn) — dừng khẩn (DISARM, wheel soft-stop); joystick trái (v dọc ±0.25 m/s mặc định, wz ngang ±1.0 rad/s); Height `0.20–0.80` + nút Low/Mid/High; Roll `−7…+7°` + nút `0°`; **Roll Leveling** mặc định TẮT; ngăn **⚙ Tune** (max_pitch 4.0–11.5°, kp_v 0.10–0.45, ki_v_drive 0.0–0.40, v_max 0.10–0.35, wz_max 0.5–1.8; `DRY RUN`; `Re-zero Gyro` — hai mục cuối chỉ khi DISARMED).
5. **Watchdog 0.4 s**: mất lệnh (thoát tab / rớt Wi-Fi) → xe tự về `v=0, wz=0` giữ thăng bằng tại chỗ.
6. Giao thức WS (tham khảo): gửi 20 Hz `C,v,wz,h,roll_deg,roll_en`; lệnh rời (ARM, STOP, TUNE, DRY 1|0, ZERO) gửi ngay; nhận telemetry `T,state,pitch,roll,cmdP,iP,gate,loop_us,v,h,roll_cmd,dry,v_user,wz_user` (~16 Hz).

## 4. PC UI (kênh UDP cũ vẫn hoạt động song song)
- Kết nối laptop vào Wi-Fi `Robot8_RL` (nhận IP 192.168.4.2).
- Chạy: `python pc_ui/ui_real_robot8.py`.
  - UDP: PC gửi lệnh tới **192.168.4.1:4210** (hoặc theo HELLO robot phát broadcast 4211); nhận telemetry `R,...` 20 Hz + `MSG,...`.
  - Chế độ **MUJOCO**: mở `pc_ui/sim_bridge_robot8.py` (dùng `firmware/rl_weights.npz` + `pretrained/best_inner_s4*`) → mô phỏng phản hồi y như xe thật để thử UI.
  - Tay cầm Xbox (tùy chọn): `pc_ui/xbox_ctrl.py` + `xbox_config.json`; nút "Hiệu chuẩn tay cầm" mở `xbox_calib.py`.

## 5. Test an toàn 4 tầng (LÀM ĐÚNG THỨ TỰ — cầm sẵn xe hoặc đặt gần)
> Trước khi ARM: `robot_config.h` phải là bản đã calib cho xe này (docs/04). Nếu chưa, chạy `DRY RUN` & kiểm phản ứng trước.

**Tầng 0 — nguồn & boot**: pin 3S đầy, BEC 5V/6V, Serial thấy `IMU=OK`, `[TASK] net=OK ctrl=OK`, AP lên.

**Tầng 1 — `DRY RUN` (bánh khoá, chỉ kiểm chiều RL & cảm biến)**
- Trên UI: bật `DRY RUN` trong Tune (chỉ khi DISARMED) → ARM → robot vào **DRY_RUN** (wheels bị khoá).
- Nghiêng thân nhẹ tay: HUD `Pitch/Roll` phải phản ánh đúng chiều (chúi → Pitch tăng), `cmdP` thay đổi theo vòng ngoài (giữ tay cho khỏi ngã), `i_P`/`Gate` hoạt động.
- Ngã / `TILT_STOP`? → STOP, kiểm lại chiều IMU/calib. Tắt DRY RUN.

**Tầng 2 — kê bánh lơ lửng**
- Treo/kê xe sao cho 2 bánh không chạm đất (hoặc sát trên tay). ARM (không DRY).
- Bánh bắt đầu quay/bù liên tục (robot cố "giữ thăng bằng" dù không có đất) — **bình thường**; kiểm tra `loop_us` ~ (mục tiêu 100–400 µs/tick), `max|tau|` không chạm trần liên tục, không có shin quẹt sàn.
- STOP.

**Tầng 3 — tự đứng trên sàn phẳng**
- Đặt xe giữa sàn, vuông góc (pitch/roll ~ cân bằng), **hai tay sẵn sàng**. Roll Leveling: TẮT.
- Bấm ARM → xe tự lấy thăng bằng; **không đẩy joystick** vài giây. Nếu lắc/ngã → STOP, xem `docs/06`.
- Thử nhẹ: `h` 0.50 → 0.60 → 0.50; đẩy joystick tới/lui rất nhẹ (±0.05 m/s); Roll 0° → ±3°.

**Tầng 4 — nâng cao**
- Bật **Roll Leveling** → thử Roll ±5…7° (giới hạn UI ±7°) — roll ±8° có thể sát gầm shin, chỉ làm khi đã chắc.
- Thử dốc/ramp (chân đặt vào dốc nhẹ nhàng), tăng dần; `max_pitch` giữ mặc định 6.0° trên UI (Tune) nếu bạn muốn an toàn — firmware cho phép tới 11.5°; nhắc: dốc 10° cần `i_pitch_max ≥ 7.0°` (firmware đặt 10.0°).
- Khi ngã: **STOP** lập tức (hoặc buông joystick — watchdog 0.4 s sẽ tự về v=0 nhưng xe vẫn đứng nếu còn trong ngưỡng).

## 6. Các đèn/giá trị nên nhớ
- `loop_us`: thời gian 1 tick (mục tiêu < 1000 µs; bình thường vài trăm µs). `loop_max` ~ tương tự.
- `Gate`: 1.0 = vòng ngoài hoạt động đầy đủ; 0 = khoá i_pitch do pitch tracking lệch quá 8°.
- `i_P` (i_pitch): tích phân giữa dốc (đơn vị độ); `max_pitch`/Tune giới hạn nó.
- `TILT_STOP`: `|pitch_err| > 35°` hoặc `|roll − cmd_roll| > 35°` → wheels hard-stop & state red; bấm **STOP** để DISARM rồi ARM lại.
