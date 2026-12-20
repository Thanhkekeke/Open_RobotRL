# AGENTS.md — Rule & Blueprint cho AI Coding Harness (Robot8)

> Đọc file này TRƯỚC khi sửa bất kỳ dòng code nào. Dự án đã chạy thật; phần lớn "sửa" sai sẽ làm hỏng Sim-to-Real.
> Ngôn ngữ code/comment: Việt không dấu (ASCII) trong `.py/.ino/.h`; tài liệu tiếng Việt có dấu trong `docs/`.

## 1. Bản đồ file & vai trò

| File | Vai trò | Bất biến chính |
|---|---|---|
| `sim/controllers_robot8.py` | 3 vòng ngoài: `BalanceFirstDriveController`, `RollPriorityLegController`, `YawController` (giữ `PositionHoldController` cũ, KHÔNG dùng) | **Phải khớp 1:1** với struct trong `.ino`; test `test_ctrl_port.py` |
| `sim/robot8_inner_env.py` | Gymnasium env 14 obs / 2 action, 100 Hz; DR; terrain 4 loại; gravity-tilt; `_align_gravity_pitch` | Obs/action/dấu/termination khớp firmware; XML path relative |
| `sim/models_xml/*.xml` + `meshes/` | Model MuJoCo S3 (`robot8_inner.xml`) & S4 (`robot8_inner_s4.xml`, ramp 7/8/9° + 4 bumps) | `meshdir="meshes"`; không đổi công thức địa hình/đơn vị |
| `sim/train_robot8_inner*.py` | S1, S2, S3, S4-v2 (2 pha) | Save vào `pretrained/`; resume đúng chuỗi S1→S2→S3→S4 |
| `sim/train_pipeline.py` | Chạy xuyên suốt `--stage all|s1|s2|s3|s4` | Chỉ gọi subprocess các stage |
| `sim/eval_benchmark.py` | 13 kịch bản × 15 s × {Clean, DR} | Không đổi tên kịch bản (score/README dựa vào) |
| `sim/export_to_esp32.py` | Xuất `firmware/Robot8_ESP32_RL/rl_weights.h` + `firmware/rl_weights.npz` | Verify `max|act_cpp-act_sb3| < 1e-5` |
| `sim/finalize_s4.py` | Eval + gate + tự export | Ngưỡng: Clean ≥12/13, DR ≥10/13, ramp x_end ≥1.45, slope_up ≥+0.18, slope_hold ≤0.05 |
| `sim/ui_sim_3d.py` | Mô phỏng 3D + UI (Tk + MuJoCo viewer) | Không reset theo `truncated`; `Last Reset` + checkbox auto-reset |
| `sim/tests/*` | test_balance_first, test_ctrl_port, test_roll_ramp, ui_sim_inner_reset_test, test_ws_mini | Phải chạy được từ repo mới (đường dẫn tương đối) |
| `pretrained/best_inner_s4.zip` + `_vec.pkl` | Model tốt nhất (nguồn cho export & ui_sim_3d) | Không ghi đè bằng bản kém (finalize/polish đã seed best) |
| `firmware/Robot8_ESP32_RL/Robot8_ESP32_RL.ino` | Firmware: 2 nhân FreeRTOS; Core1 100 Hz; Core0 HTTP/WS/UDP; 5 lớp an toàn | **Khớp 1:1 controller**; không Serial/mạng trong Core1 |
| `firmware/Robot8_ESP32_RL/ws_mini.h` | WebSocket server RFC6455 mini (port 81, 0 lib ngoài) | Non-blocking; `setTimeout(1)`; payload < 256 |
| `firmware/Robot8_ESP32_RL/web_ui.h` | HTML/JS UI 1 file (PROGMEM) + `WEB_UI_GZ[]` (gzip) | Sửa UI → chạy lại `sim/tests/make_gz.py` để cập nhật gzip |
| `firmware/Robot8_ESP32_RL/robot_config.h` | Hằng số calib của xe | **KHÔNG tự sửa khi refactor**; chỉ calib (docs/04) ghi |
| `firmware/Robot8_ESP32_RL/rl_weights.h` | Trọng số RL | Chỉ sinh từ `export_to_esp32.py` |
| `firmware/Robot8_ESP32_RL/flash_esp32s3.bat` | Nạp từ `build_bin/` (không compile lại) | FQBN cố định; tự tìm arduino-cli |
| `firmware/rl_weights.npz` | Policy numpy cho `sim_bridge_robot8.py` | Do export sinh ra |
| `calibration/Calib_Robot8/Calib_Robot8.ino` + `calib_pc.py` | Calib 5 bước qua Wi-Fi UDP (STA) | Không phải firmware chạy chính |
| `pc_ui/ui_real_robot8.py` + `sim_bridge_robot8.py` | UI PC (UDP cũ) + cầu mô phỏng | Giữ tương thích giao thức UDP cũ |
| `hardware/*` | CAD, URDF, BOM, pinout | Pinout đọc từ `.ino` |

## 2. Bất biến vật lý & quy ước dấu (Sign Conventions)

### Hệ quy chiếu
- Bánh: bán kính `WHEEL_R = 0.04 m`; vận tốc chuẩn hoá `WHEEL_VEL_MAX = 19.635 rad/s`; `ACC_CMD_MAX = 45 rad/s²`.
- `wL_std > 0`, `wR_std > 0` = **bánh tiến** (trong code `wR_std = -qvel_R`).
- `leg` ∈ [0.20, 0.80] (code hoá chiều cao chân): servo L 105°→50° (leg 0→1), R 70°→125°; `h = 0.5*(legL+legR)`; `dh = h`-asym = `legL − legR` (nửa chênh).
- `pitch`: **+ = chúi mũi xuống (nose down)**; `roll`: **+ = nghiêng phải**; `gz/gyro_z`: **+ = yaw trái**. `legL > legR` ⇔ roll +.
- `gy` cùng dấu pitch; `gx` cùng dấu roll; `gz` yaw.

### 5 trục IMU (calib bước 1)
| Trục | Ý nghĩa | Dấu + |
|---|---|---|
| `pitch` (từ accel/CF) | nghiêng trước-sau | chúi mũi xuống |
| `roll` (từ accel/CF) | nghiêng trái-phải | nghiêng phải |
| `gx` | tốc độ roll | roll + |
| `gy` | tốc độ pitch | pitch + |
| `gz` | tốc độ yaw | yaw trái |

`pitch_raw`, `roll_raw` là hướng-trọng-lực (IMU thật). Trong env tilt: dùng `_gravity_pitch_roll(R)` — **pitch IMU = p − α** (α là góc dốc gravity) để khớp firmware.

### Công thức pitch đưa về hệ mô phỏng
```
pitch_rl = pitch_raw + (pitch_sim_eq(h) - pitch_real_eq(h))
```
- `pitch_sim_eq(h)` = nội suy 3 điểm `PITCH_SIM_LOW/MID/HIGH_DEG = 11.575 / 9.897 / 9.492` (hằng số firmware).
- `pitch_real_eq(h)` = nội suy 3 điểm từ `robot_config.h` (`PITCH_REAL_EQ_*_RAD`, đo khi calib).
- `pitchErr = pitch_rl - pitch_sim_eq(h)` (= `pitch_raw - pitch_real_eq(h)` — độ lệch khỏi cân bằng thật).
- **Gate thăng bằng dùng tracking error:** env `pitchErrGate = pitch − (pitch_eq + cmd_pitch)`; firmware `mPitchErr − cmdPitchCur`. **KHÔNG dùng `pitchErr` trực tiếp làm gate** (sẽ khoá i_pitch trên dốc).

### 14 chiều observation (thứ tự CHÍNH XÁC, giống nhau env & firmware)
`[0] pitch_rl, [1] roll_meas, [2] gx, [3] gy, [4] gz, [5] wL/WHEEL_VEL_MAX, [6] wR/WHEEL_VEL_MAX, [7] legL, [8] legR, [9] prevA0, [10] prevA1, [11] cmdPitchCur, [12] cmdRoll, [13] cmdWzCur`

Action: `w_cmd[i] = clip(w_cmd[i] + a[i]·45·0.01, ±19.635)`, `a ∈ [-1,1]` clip.

### Termination / episode (env)
`|pitch − pitch_eq| > 40°` OR `|roll − cmd_roll| > 35°` OR `_bad_floor()` (chạm sàn bởi geom KHÔNG thuộc body bánh wheel_L/wheel_R; geom tĩnh ramp/bumps không tạo contact với floor vì mocap) OR `ep_steps ≥ 3000` (30 s, `truncated`).
Reward: `r_alive=1.0; r_pitch=3.0·exp(-(e_pitch/0.05)²); r_wz=1.5·exp(-((gz-cmd_wz)/0.30)²); r_smooth=-0.03·a_rate-0.015·a_jerk-(0.10·min(gy²,10) nếu steady)-4·Σ over²; reward=max(sum, -2.0)`.

## 3. Các bài học & "Vùng cấm" Sim-to-Real (HARD INVARIANTS)

1. **Giữ đồng bộ 1:1 `controllers_robot8.py` ↔ `Robot8_ESP32_RL.ino`.** Sửa một bên phải sửa bên kia cùng ngày. Bắt buộc:
   - `BalanceFirstDriveController`: gate theo **tracking error**; **đóng băng i_pitch** khi đang ramp (`|v_drive−v_user|>0.01`) và `|v_err|≤0.10`; **xả 2.0×** khi `i_pitch·v_err<0` và (`|v_err|>0.10` hoặc `|v_drive−v_user|≤0.01`); anti-windup; `kp_v_stand=0.28, ki_v_stand=0.14, kp_v_drive=0.30, ki_v_drive=0.22`; `pitch_max=11.5°`, `i_pitch_max=10.0°`.
   - `RollPriorityLegController`: `k_ff=0.71, kp_roll=0.15, ki_roll=2.0, kd_roll=0.02, deadband=0.8°, dh_max=0.30, h_rate=0.30/s, dh_rate=0.80/s`, **`roll_cmd_ramp` 25°/s**, `gyro_lpf_alpha=0.30`.
   - `YawController`: `kp_yaw=1.0, wz_accel=3.0, wz_max=2.0` (TUNE `wz_max` 0.5–1.8).
2. **KHÔNG hạ `max_pitch`/`i_pitch_max` quá thấp** (đo thực tế cần `Δpitch_eq` cho dốc: 4.21°/5.61°/7.01°/8.40° ở 6°/8°/10°/12°, h=0.50) và **KHÔNG dùng lại Position PID** (`PositionHoldController` giữ lại chỉ để tham khảo).
3. **KHÔNG gộp/đổi kiến trúc 2 tầng** (RL chỉ 14→2, vòng ngoài toán học lo lái/leo/roll). Không thêm obs/action mà không retrain + export + verify.
4. **Giữ nguyên tách 2 nhân ESP32-S3:**
   - Core 1 (`controlTask`, prio 4, busy-loop): IMU 250 Hz + 100 Hz tick (`readIMU250`, 3 vòng ngoài, `rl_infer`, stepper, `loop_us`). **Cấm** mọi mạng/Serial/blocking trong đây; `sendMsg` chỉ đẩy ring.
   - Core 0 (`netTask`, prio 1, stack **≥ 12288 B**, `vTaskDelay(pdMS_TO_TICKS(5))`): `WebServer` 80, `ws.poll()` 81, UDP 4210/4211, telemetry 50 ms UDP / 60 ms WS, HELLO 2 s.
   - **Thứ tự tạo task: `netTask` TRƯỚC, `controlTask` SAU CÙNG + `vTaskDelay(50 ms)` đầu `controlTask`.** Nếu đảo lại: `setup()` bị preempt, `netTask` không tạo → **HTTP treo** (đã xảy ra thật).
   - **`WiFi.mode(WIFI_AP)` thuần** (không `WIFI_AP_STA`/`WiFi.begin` nền — quét STA làm nhiễu AP), `setSleep(false)`, `softAPConfig(192.168.4.1)` **trước** `softAP("Robot8_RL","12345678")`, rồi mới `webServer.begin()` + `ws.begin()`.
   - Đồng bộ: `SharedCmd`/`SharedTel` + `portMUX_TYPE g_mux` — chỉ `taskENTER_CRITICAL/EXIT` copy ngắn; transition (ARM/DISARM/DRY/REZERO/TUNE) chạy trên Core 1 (pending flags), không gọi `enterArmed()` từ netTask.
5. **KHÔNG bao giờ ghi đè `robot_config.h` khi refactor code** — chỉ `calib_pc.py` được ghi (docs/04). `K_FF_REAL=0` ⇒ firmware fallback 0.71 (cố ý).
6. **Không sửa `rl_weights.h` bằng tay** — chỉ `sim/export_to_esp32.py`; verify `max|act_cpp − act_sb3| < 1e-5`.
7. **Không xoá/đổi `_bad_floor` cho shin** trong env (nguồn TERM_FLOOR thật), trừ khi có yêu cầu rõ & re-eval toàn bộ.
8. **Giữ 5 lớp an toàn:** (1) watchdog 0.4 s (`PC_WATCHDOG_MS=400`) → `v_user=0, wz_user=0`; (2) gate thăng bằng; (3) `TILT_STOP` `|pitch_err|>35°`/`|roll−cmd|>35°` (wheel hard-stop, state=3); (4) ARM checks (IMU OK, tick≥50, `|pitch_err|≤8°`, `|roll|≤12°`); (5) DRY_RUN khoá bánh. Không nới các ngưỡng này khi chưa có lý do an toàn.
9. **Giao thức UDP cũ phải giữ tương thích:** lệnh `PING`, `C,v,wz,h,roll_rad,hold_pos,roll_en` (7 token), `TUNE,mp,kp,ki[,vmax,wzmax]`, `DRY 0|1`, `ARM`, `DISARM`/`STOP`, `REZERO`; telemetry `R,...` 34 trường 20 Hz; `HELLO,<ip>` broadcast; port 4210/4211.
10. **Portable:** mọi `.py/.xml/.bat` dùng đường dẫn tương đối (`Path(__file__)`); `meshdir="meshes"`; không hardcode `C:\...` cá nhân.

## 4. Checklist kiểm chứng bắt buộc (chạy SAU mỗi lần sửa)

```powershell
# từ thư mục gốc repo, đã activate venv
python sim/tests/test_balance_first.py          # (a)(b) PASS
python sim/tests/test_ctrl_port.py              # Python <-> C++ port: max diff < 2e-3 (thực tế ~1e-6..1e-9)
python sim/tests/test_roll_ramp.py              # roll ±8°: max|roll|~8.8°, min z_shin > 0, không TERM_FLOOR
python sim/eval_benchmark.py                    # 13 ca Clean x DR; đọc fell/surv/perr + slope_up / ramp
python sim/export_to_esp32.py                   # verify max|act_cpp - act_sb3| < 1e-5; ghi rl_weights.h
python sim/tests/make_gz.py                     # nếu sửa web_ui.h -> cap nhat WEB_UI_GZ
python sim/tests/extract_webui.py               # node --check JS + check thanh phan UI
# build firmware (0 loi):
arduino-cli compile --fqbn "esp32:esp32:esp32s3:UploadSpeed=921600,USBMode=hwcdc,CDCOnBoot=default,MSCOnBoot=default,DFUOnBoot=default,UploadMode=default,CPUFreq=240,FlashMode=qio,FlashSize=4M,PartitionScheme=default,DebugLevel=none,PSRAM=disabled,LoopCore=1,EventsCore=1,EraseFlash=none,JTAGAdapter=default,ZigbeeMode=default" --output-dir firmware/Robot8_ESP32_RL/build_bin firmware/Robot8_ESP32_RL
```
- `test_ctrl_port.py` cần `zig` (PATH hoặc `ziglang` trong venv) & stubs ở `sim/tests/stubs_arduino/` (đã kèm theo repo).
- `test_ws_mini.cpp` (host, zig c++): `zig c++ -O1 -std=c++17 -I sim/tests/stubs_ws -I firmware/Robot8_ESP32_RL sim/tests/test_ws_mini.cpp -o test_ws_mini.exe && test_ws_mini.exe` — cần PASS 0 fail (RFC6455 accept key, masked text, ping→pong, multi-frame, thay client cũ).
- Sau khi nạp firmware, xác nhận Serial có `[BOOT] IMU=OK`, `[WIFI] AP Robot8_RL IP=192.168.4.1`, `[TASK] net=OK`, `[TASK] ctrl=OK`; mở `http://192.168.4.1/ping` → `pong`; Serial có `[HTTP] GET /ping`.

## 5. Hướng dẫn mở rộng an toàn (giữ nguyên vòng 100 Hz)

- **Self-Righting:** thêm pha vào `runTick` **trong Core 1** (đọc cùng IMU); dùng lại `TILT_STOP` để phát hiện ngã; không gọi mạng. Thêm 1 vòng ngoài mới vào `controllers_robot8.py` + struct tương ứng `.ino` + test port.
- **App Android UDP:** giữ nguyên UDP 4210/4211 (đã chuẩn hoá); app chỉ gửi `C,...`/`ARM`/`STOP` + nhận `R,...`; không cần sửa firmware.
- **Active Suspension:** mở rộng `RollPriorityLegController`/thêm controller (vd. `LegHeightController`) nhưng phải **cập nhật cả Python & C++**, giữ trần `h ∈ [0.20,0.80]`, `dh_max`, ramp; Re-train/eval lại nếu ảnh hưởng obs.
- **Camera tracking:** đặt pipeline camera trên **Core 0** (hoặc core khác nếu có), chỉ ghi kết quả vào `SharedCmd` (tốc độ/yaw mục tiêu) — không chèn vào Core 1; nếu cần vòng kín mới hãy thêm như vòng ngoài mới + test.
- Thêm obs/action: phải sửa env (obs/action space) + `.ino` (mảng obs + `rl_infer`) + retrain + export + verify; cập nhật README/docs/AGENTS & 13 ca eval.

## 6. Nguyên tắc làm việc cho agent
- Sửa tối thiểu, đúng phạm vi; **không đổi tên** các file/kịch bản mà docs/tests đang tham chiếu.
- Trước khi kết luận "xong": chạy checklist mục 4 & dán kết quả thật.
- Nếu không chắc 1 hành vi do RL, **tách 2 tầng để chẩn đoán**: cửa sổ obs/cmd/action + vòng ngoài; kiểm tra `gate`, `i_pitch`, `cmd_pitch` trước khi đổ lỗi policy.
- Mọi thay đổi controller phải cập nhật cả `sim/controllers_robot8.py` và `.ino` — không lệch.
- Tránh thêm thư viện Arduino ngoài core ESP32 (repo chỉ dùng WiFi/WebServer/mbedtls + FastAccelStepper).
