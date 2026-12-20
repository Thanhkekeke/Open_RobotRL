# 06 — Troubleshooting: các lỗi thực tế đã gặp & cách xử lý

> Đây là tổng kết các vấn đề **đã gặp thật** trong quá trình làm Robot8 (cả sim lẫn xe thật). Mỗi mục: triệu chứng → nguyên nhân → cách sửa.

## 1. Xe đứng bị lắc tới/lui, không chịu đứng yên
- **Nguyên nhân:** dùng PositionHold PID bậc 3 (ghim vị trí `x_ref` + kd_x) → trên sàn khớp lỏng/ma sát lệch, vòng ngoài giành với RL; `ki_v_stand` quá nhỏ (0.06) → bù chậm, `i_pitch` trôi.
- **Sửa:** thay bằng **`BalanceFirstDriveController`** (chỉ PI vận tốc + ưu tiên thăng bằng): `kp_v_stand=0.28, ki_v_stand=0.14` (overdamped ζ≈1.17), `kp_v_drive=0.30, ki_v_drive=0.22`. **Không quay lại Position PID** (xem `AGENTS.md`).

## 2. Không leo được dốc / tụt lại khi vào dốc
Có 3 lỗi chồng nhau đã gặp:
1. **Gate khoá i_pitch trên dốc:** cổng thăng bằng so `pitch_err` trực tiếp với `pitch_eq` → trên dốc `pitch_err` luôn ~+7° (vì cần chúi để leo) → gate=0 → i_pitch không bao giờ dồn. **Sửa:** gate theo **tracking error**: `pitch − (pitch_eq + cmd_pitch)` (env) / `mPitchErr − cmdPitchCur` (firmware) — trừ góc lệnh hiện tại.
2. **Trần quá thấp:** `i_pitch_max=7°` không đủ cho dốc 10° (cần `Δpitch_eq ≈ 7.01°` đo thực tế ở h=0.50; 12° dốc cần 8.40°). **Sửa:** `i_pitch_max = 10.0°`, `pitch_max = 11.5°` (cả Python & firmware; giữ đồng bộ).
3. **Cú sốc `t=0` trên tập dốc:** reset dốc ở h ngẫu nhiên & `i_pitch=0` → vòng ngoài nhảy tức thời ~+12° → RL mất ổn định. **Sửa:** khởi tạo `i_pitch = clip(Δpitch_eq, ±i_pitch_max)` sau khi align gravity; dốc eval khởi tạo `h0=0.50`; env align gravity đúng (scan 2 phía) & zero yaw để hướng dốc đúng trục X.

## 3. Dừng giữa dốc bị tụt, hoặc vừa qua đỉnh lại chồm
- **Nguyên nhân:** `i_pitch` vẫn tích/xả khi bánh đang ramp ga/phanh; trên đỉnh phẳng RL chồm.
- **Sửa (BalanceFirst):** **đóng băng i_pitch** khi `|v_drive − v_user| > 0.01` và `|v_err| ≤ 0.10`; **xả nhanh 2.0×** khi `i_pitch·v_err < 0` và (`|v_err| > 0.10` hoặc `|v_drive − v_user| ≤ 0.01`). Anti-windup khi sat.

## 4. Bánh "trượt bước" (mất tiếng xuỷ) trên pin 3S
- Kiểm **Vref A4988** đủ dòng theo motor (docs/01), chân **MS** đúng `MICROSTEP 8`, tụ lọc VMOT sát chân, GND chung.
- Firmware giới hạn hợp lý: `WHEEL_VEL_MAX 19.635 rad/s`, `ACC_CMD_MAX 45 rad/s²`, `MAX_ACCEL_STEPS 30000` — đừng nới vô tội vạ.
- `STEPS_PER_RAD` phải khớp microstep: `200 × 8 / 2π = 254.6479`.

## 5. Quẹt ống chân `shin` xuống sàn khi nghiêng roll
- Đo thực tế (mô phỏng): ở `h=0.50`, gầm shin tĩnh chỉ còn **~0.5 cm (đo chuẩn: 0.50 mm z-mesh)**; cmd roll ±8° vọt ~8.8° → shin chạm sàn (`_bad_floor`/TERM_FLOOR); ±10° chạm chắc.
- **Nguyên nhân:** gain roll quá gắt (bản cũ 0.9/1.2/0.06) + command nhảy bậc → overshoot; độ cao `h` thấp.
- **Sửa:** env & firmware dùng đúng gain **0.15/2.0/0.02**, `dh_rate_max = 0.80`, và **ramp `roll_cmd` 25°/s** (`roll_cmd_ramp`) → ±8° không còn quẹt; đừng cấp roll cmd > ±8.5° (UI giới hạn ±7°).
- Lưu ý: vẫn nên giữ `h` cao khi tập roll lớn; thiết kế CAD cần chừa khe shin ≥ 2–3 mm nếu in lại.

## 6. Mô phỏng tự reset sau 30 s dù xe chưa ngã
- Trong `sim/ui_sim_3d.py`: env có `max_steps=3000` (30 s) → `truncated=True`; code cũ reset khi `term or trunc`. **Sửa:** chỉ auto-reset khi **term** (ngã), `trunc` chỉ cảnh báo 1 lần rồi tiếp tục lái; thêm checkbox `Auto-reset khi ngã` + dòng đỏ `Last Reset: ...` (lý do: TERM_PITCH/ROLL/FLOOR/TRUNCATED_TIME_LIMIT + cặp geom chạm sàn).

## 7. Điện thoại không mở được Web UI (HTTP treo dù ping thông)
Đã gặp **2 nguyên nhân thật**:
1. **`netTask` không bao giờ được tạo:** trong `setup()`, `controlTask` (prio 4, core 1, busy-loop) được tạo **trước** `netTask` → chiếm ngay core 1 & preempt `setup()` (loopTask prio 1) → `netTask` không tạo; WebServer có listen socket (TCP vẫn nhận) nhưng `handleClient()` không chạy → HTTP treo, ping vẫn thông (lwIP chạy riêng). **Bằng chứng:** Serial thiếu dòng `[TASK]`.
   **Sửa:** tạo **`netTask` trước, `controlTask` sau cùng**, và `controlTask` mở đầu bằng `vTaskDelay(50 ms)` để `setup()` chạy hết. Serial sau khi nạp phải có:
   `[TASK] net=OK (core0 prio1 12288B)` và `[TASK] ctrl=OK (core1 prio4 8192B)`.
2. **Wi-Fi quét nền + response HTML lớn:** `WIFI_AP_STA` + `WiFi.begin()` mỗi 5 s làm nhiễu radio AP; HTML 13.8 KB gửi bằng `send(const char*)` tạo String 13.8 KB & 1 lần `write(13813)` có thể partial → response cụt, browser chờ mãi.
   **Sửa:** `WiFi.mode(WIFI_AP)` thuần (bỏ STA/scan), `softAPConfig` **trước** `softAP`, **gzip HTML** (~4.8 KB) + `send_P(200,"text/html",WEB_UI_GZ,WEB_UI_GZ_LEN)`, thêm `/ping` + `/favicon.ico` 204, `netTask` stack 12288 + `vTaskDelay(pdMS_TO_TICKS(5))`, `ws_mini` non-blocking (`setTimeout(1)`).
- Kiểm nhanh: mở `http://192.168.4.1/ping` → phải ra `pong`; Serial có `[HTTP] GET /ping`, `[HTTP] GET /`.

## 8. `ARM` bị từ chối
- `ARM` chỉ nhận khi: IMU OK, đã đủ 50 tick, `|pitch_err| ≤ 8°`, `|roll| ≤ 12°`. Nguyên nhân hay gặp: xe chưa giữ thăng bằng / đang rung / IMU lỗi SPI / calib sai dấu.
- Trên UI/Serial sẽ có `MSG: ARM TU CHOI: ...`. Xử lý: giữ xe đứng yên ở tư thế cân bằng (hoặc dùng DRY RUN trước).

## 9. Ngã khi bị đẩy mạnh / dốc DR
- Bản cũ dùng cú đẩy 3.0 N (eval) — quá sức với stepper 45 rad/s² & trần vận tốc. **Sửa:** DR & `push_recover` dùng **0.8–1.8 N** (eval 1.8 N +X, 0.15 s).
- Còn 2 ca DR ngã (model S4-v2 hiện tại): `stand_h050` DR (đẩy ~4.9 s) và `slope_hold_10deg` DR (dốc + bias/trễ/lọc). Nếu cần DR 13/13: train thêm Pha B/polish (xem `AGENTS.md` hướng mở rộng) hoặc nới DR cho phù hợp thực tế (giảm latency 4→2 bước).

## 10. IMU/ trục sai chiều
- `robot_config.h` có `IMU_SWAP_XY`, `IMU_GYRO_SIGN_*`, `IMU_ACC_SIGN_*` — sửa bằng calib bước 1 (`docs/04`), **không sửa code đọc IMU**. Dấu đúng: chúi mũi → pitch ↑; nghiêng phải → roll ↑.

## 11. `K_FF_REAL = 0` → robot chạy fallback 0.71
- Boot log in `K_FF_REAL=0.000 use=0.710 (FALLBACK 0.71)` — nghĩa là **chưa calib K_ff** trên xe này. Chạy calib bước 3 (`KFF`) rồi ghi `robot_config.h`; khi giá trị ngoài [0.30, 1.20] firmware vẫn fallback 0.71 (hành vi cố ý).

## 12. Số liệu robot trong sim khác xe thật (pitch lệch)
- Sim dùng gravity-tilt: env đọc pitch/roll **theo hướng trọng lực thật** (`_gravity_pitch_roll`) để khớp IMU; firmware dùng `pitch_rl = pitch_raw + (pitch_sim_eq − pitch_real_eq)`. Nếu bạn sửa trọng lực/địa hình trong XML, phải giữ nguyên nguyên tắc này, nếu không policy sẽ hiểu sai tư thế.

## 13. Train không lên / model kém
- Kiểm thứ tự: S1(clean) → S2 → S3 → S4(A→B); xem `docs/03`.
- Không sửa `robot8_inner_env.py`/`controllers_robot8.py` một bên mà quên file kia (Python↔C++ phải khớp 1:1) — chạy `sim/tests/test_ctrl_port.py`.
- Model tệ sau khi train lại → đặt lại `max_pitch/i_pitch_max` & `roll` gain như `docs/02`/`AGENTS.md` trước khi đổ lỗi cho RL.

## 14. Nạp lỗi / không vào bootloader
- COM đúng chưa (board list), driver CP210x/CH340/USB-JTAG, cáp USB dữ liệu (không chỉ sạc), giữ BOOT + bấm RST nếu cần để ép bootloader.
- `flash_esp32s3.bat` cần `build_bin\` (hoặc thêm `build`): `flash_esp32s3.bat COM7 build`.
