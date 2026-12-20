# Robot8 — Robot tự cân bằng 2 bánh có chân nâng hạ (Sim-to-Real RL)

Robot8 là robot tự cân bằng kiểu **inverted pendulum** đứng trên **2 bánh xe stepper**, có **4-bar legs** (2 servo DS3225MG) để nâng/hạ thân và cân bằng ngang (roll). Bộ não là **mạng RL nhỏ 14 obs → 2 action (MLP 128-128)** chạy **onboard 100 Hz** trên **ESP32-S3**, bọc ngoài bởi **3 vòng điều khiển toán học** lo lái, leo dốc và cân bằng ngang. Xe có **Web UI** trên điện thoại (AP `Robot8_RL`), UI PC (`ui_real_robot8.py`) và mô phỏng 3D MuJoCo.

> Dự án đã chạy thực tế thành công. Model tốt nhất (`pretrained/best_inner_s4.zip`) đạt **Clean 13/13, DR 11/13** kịch bản kiểm thử 15 s trong mô phỏng.

## Cấu trúc thư mục

```
Robot8_OpenSource/
├─ README.md                      # file này
├─ AGENTS.md                      # rule & blueprint cho AI coding agent
├─ requirements.txt               # Python packages (bản đã chạy ổn định)
├─ hardware/
│  ├─ BOM.md                      # danh sách linh kiện, khối lượng ~1.3 kg, pin 3S
│  ├─ wiring_pinout.md            # bảng chân GPIO ESP32-S3 (đọc từ firmware/Calib)
│  ├─ cad_3d/                     # CAD SolidWorks Robot8 (SLDPRT/SLDASM) + stl_for_3d/
│  └─ urdf_export/                # URDF robot8 (cho ROS/Gazebo) + meshes/
├─ sim/
│  ├─ models_xml/                 # robot8_inner.xml (S3), robot8_inner_s4.xml (S4, dốc+gờ) + meshes/
│  ├─ controllers_robot8.py       # 3 vòng ngoài (BalanceFirst / RollPriorityLeg / Yaw)
│  ├─ robot8_inner_env.py         # Gymnasium env 14 obs / 2 action, 100 Hz, DR, terrain
│  ├─ robot8_eq_table.npz         # cache bảng cân bằng pitch_eq(legL, legR)
│  ├─ train_robot8_inner.py       # S1: train cơ bản (clean)
│  ├─ train_robot8_inner_s2.py    # S2: xoay + gờ + DR
│  ├─ train_robot8_inner_s3.py    # S3: fine-tune + yaw random + DR
│  ├─ train_robot8_inner_s4_v2.py # S4-v2: 2 pha (Clean terrain → DR terrain)
│  ├─ train_pipeline.py           # chạy xuyên suốt: --stage all|s1|s2|s3|s4
│  ├─ eval_benchmark.py           # 13 kịch bản Clean + 13 DR, in bảng điểm
│  ├─ export_to_esp32.py          # xuất rl_weights.h + rl_weights.npz, verify < 1e-5
│  ├─ finalize_s4.py              # chốt: eval 13×2, gate & tự xuất nếu đạt chuẩn
│  ├─ ui_sim_3d.py                # mô phỏng MuJoCo 3D + UI điều khiển
│  └─ tests/                      # unit test (controller, port C++, roll ramp, reset, WebSocket)
├─ pretrained/
│  ├─ best_inner_s4.zip           # model RL tốt nhất (S4-v2)
│  └─ best_inner_s4_vec.pkl       # vec normalize tương ứng
├─ calibration/
│  ├─ Calib_Robot8/Calib_Robot8.ino  # firmware calib qua Wi-Fi UDP (không dây)
│  └─ calib_pc.py                 # PC hướng dẫn 5 bước calib
├─ firmware/Robot8_ESP32_RL/
│  ├─ Robot8_ESP32_RL.ino         # firmware chính (2 nhân: Core1 100 Hz, Core0 mạng)
│  ├─ rl_weights.h                # trọng số RL đã nạp sẵn (S4-v2)
│  ├─ robot_config.h              # hằng số calib (bản đang dùng)
│  ├─ robot_config.example.h      # mẫu sạch để tạo config mới
│  ├─ ws_mini.h                   # WebSocket server RFC6455 mini (port 81, 0 thư viện ngoài)
│  ├─ web_ui.h                    # Web UI 1 file (PROGMEM, gzip, không CDN)
│  └─ flash_esp32s3.bat           # nạp nhanh từ build_bin (không cần compile lại)
├─ firmware/rl_weights.npz        # weights cho sim_bridge_robot8.py (numpy policy)
└─ pc_ui/
   ├─ ui_real_robot8.py           # UI điều khiển xe thật / mô phỏng qua UDP (+ tay cầm Xbox)
   ├─ sim_bridge_robot8.py        # cầu UDP ↔ MuJoCo cho chế độ MUJOCO của UI
   ├─ xbox_ctrl.py, xbox_config.json, xbox_calib.py  # hỗ trợ tay cầm Xbox
└─ docs/                          # hướng dẫn A→Z (01..06)
```

## 2 lối đi nhanh

### Lối A — Muốn nạp chạy thử ngay (dùng model có sẵn, ~10 phút)
1. Cài Arduino IDE + core `esp32:esp32` 3.3.12 + thư viện `FastAccelStepper` (xem `docs/05_flash_and_drive.md`).
2. Nạp firmware: mở `firmware/Robot8_ESP32_RL/Robot8_ESP32_RL.ino` và Upload, **hoặc** chạy sẵn `firmware/Robot8_ESP32_RL/flash_esp32s3.bat COM7` (repo đã kèm `build_bin\` — không cần compile lại).
3. Trên điện thoại: Wi-Fi **`Robot8_RL`** / mật khẩu **`12345678`** → mở **http://192.168.4.1/**.
4. Chờ `WS 1xHz` → bấm `ARM` → chạy thử theo quy trình an toàn 4 tầng trong `docs/05_flash_and_drive.md`.
   - Model RL đã có sẵn trong `rl_weights.h`. `robot_config.h` đi kèm là bản của xe gốc — **nếu xe bạn là bản khác hãy calib lại** (`docs/04_wireless_calib.md`).

### Lối B — Muốn tự build & tự train từ A–Z (người mới, ~3–5 giờ)
1. Đọc `docs/02_rl_explained.md` để hiểu RL là gì và vì sao kiến trúc 2 tầng này chạy được.
2. Làm theo `docs/01_build_hardware.md` → `docs/04_wireless_calib.md` (in 3D, lắp, đấu dây, calib không dây).
3. `python -m venv .venv` → `pip install -r requirements.txt`.
4. `python sim/ui_sim_3d.py` — xem robot trong mô phỏng 3D với model có sẵn.
5. `python sim/train_pipeline.py --stage all` — train S1→S4 từ đầu (hoặc từng stage) — xem `docs/03_train_from_scratch.md`.
6. `python sim/eval_benchmark.py` → xem bảng 13 kịch bản; khi đạt → `python sim/export_to_esp32.py` để xuất `rl_weights.h` mới → nạp lại.

## Cách chạy nhanh (đã có Python env)

```powershell
# Mô phỏng 3D với model có sẵn
python sim/ui_sim_3d.py

# Đánh giá 13 kịch bản Clean + DR
python sim/eval_benchmark.py

# Train lại từ đầu (S1 -> S2 -> S3 -> S4)
python sim/train_pipeline.py --stage all

# Xuất model tốt nhất ra firmware/Robot8_ESP32_RL/rl_weights.h
python sim/export_to_esp32.py

# Unit test
python sim/tests/test_balance_first.py
python sim/tests/test_ctrl_port.py
```

## Các hằng số quan trọng (thực tế từ code)

| Thành phần | Giá trị |
|---|---|
| Tần số điều khiển | **100 Hz** (`RL_DT = 0.01 s`, `RL_DT_US = 10000`) |
| Observation | **14** chiều (pitch_rl, roll, gx, gy, gz, wL/vmax, wR/vmax, legL, legR, aL, aR, cmdPitch, cmdRoll, cmdWz) |
| Action | **2** (gia tốc 2 bánh, clip ±1 → `w_cmd += a·45·dt`, giới hạn ±19.635 rad/s) |
| Bán kính bánh | 0.04 m; `STEPS_PER_RAD = 254.6479` (microstep 8) |
| Chiều cao chân | `h` ∈ [0.20, 0.80] leg-normalized, mặc định 0.50 |
| Servo chân | L: leg 0→105°, leg 1→50°; R: leg 0→70°, leg 1→125°; PWM 50 Hz |
| Khối lượng | ~1.3 kg (tổng trong mô phỏng 1.316 kg) |
| Pin | 3S LiPo + BEC 5V/6V (xem `hardware/BOM.md`) |
| Firmware | ESP32-S3, 2 nhân: Core 1 điều khiển 100 Hz, Core 0 mạng (HTTP/WS/UDP) |
| Wi-Fi | AP `Robot8_RL` / `12345678`, IP `192.168.4.1` (HTTP 80, WS 81) |
| Link UDP cũ | ESP32 nghe 4210, PC nghe 4211 (HELLO), telemetry 20 Hz |

## Tài liệu chi tiết
- `docs/01_build_hardware.md` — in 3D, lắp ráp, hành trình servo, đấu dây, Vref A4988, kiểm nguồn.
- `docs/02_rl_explained.md` — RL là gì, kiến trúc 2 tầng, Domain Randomization.
- `docs/03_train_from_scratch.md` — cài Python, mô phỏng 3D, train S1→S4, đọc bảng eval, xuất `rl_weights.h`.
- `docs/04_wireless_calib.md` — calib 5 bước qua Wi-Fi, ý nghĩa từng hằng số `robot_config.h`.
- `docs/05_flash_and_drive.md` — nạp firmware, test an toàn 4 tầng, kết nối điện thoại & UI PC.
- `docs/06_troubleshooting.md` — lỗi thực tế đã gặp và cách xử lý.
- `AGENTS.md` — rule cho AI agent (bất biến vật lý, vùng cấm, checklist kiểm chứng).
