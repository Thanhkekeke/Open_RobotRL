# 03 — Tự train lại từ đầu (S1 → S2 → S3 → S4) và xuất `rl_weights.h`

> Dành cho người mới. Chạy trên **CPU** là đủ (mạng 128–128 rất nhẹ). Sau khi làm xong bạn có model của riêng mình.

## 1. Cài môi trường Python
```powershell
cd C:\My_Projects\Robot8_OpenSource
py -3.11 -m venv .venv          # hoặc: python -m venv .venv
.\.venv\Scripts\activate
pip install -r requirements.txt
```
(Trên Linux: `python3 -m venv .venv && source .venv/bin/activate`.)
Kiểm tra: `python -c "import mujoco, gymnasium, stable_baselines3, torch; print(mujoco.__version__, gymnasium.__version__, stable_baselines3.__version__, torch.__version__)"`.
Ghi chú: `torch` bản CPU là đủ; `ziglang` chỉ cần cho test Python↔C++/verify C++ (không bắt buộc).

## 2. Mở mô phỏng 3D
```powershell
python sim/ui_sim_3d.py
```
- Nó tự nạp `pretrained/best_inner_s4.zip` (nếu có) → cửa sổ MuJoCo + UI điều khiển (W/S/A/D, slider h/roll, nút Push, checkbox Ramp + Multi-Bump, HUD `Last Reset`...).
- Cửa sổ `Last Reset: ...` hiển thị lý do reset (`TERM_PITCH/ROLL/FLOOR`, `TRUNCATED_TIME_LIMIT`) — hết 30 s không còn tự reset nữa (chỉ cảnh báo), có checkbox **Auto-reset khi ngã**.
- Thử nhanh: xem robot đứng, đẩy joystick, bật Ramp+Bump, nghiêng roll — hiểu cảm giác trước khi train.

## 3. Chạy pipeline từ đầu
```powershell
python sim/train_pipeline.py --stage all
```
Thứ tự & ý nghĩa:

| Stage | Script | Env | Model vào | Model ra (`pretrained/`) |
|---|---|---|---|---|
| **S1** (~2M bước) | `train_robot8_inner.py` | sàn phẳng, clean, `enable_bumps=False, enable_dr=False` | (mới tinh) | `best_inner_s1.zip` + `ppo_inner_s1_final.zip` |
| **S2** (~2M) | `train_robot8_inner_s2.py` | thêm gờ + DR + xoay | `ppo_inner_s1_final` | `best_inner_s2.zip` + `ppo_inner_s2_final.zip` |
| **S3** (~2M) | `train_robot8_inner_s3.py` | gờ + DR + yaw random | `ppo_inner_s2_final` | `best_inner_s3.zip` + `ppo_inner_s3_final.zip` |
| **S4** (Pha A 1.0M + Pha B 1.5M) | `train_robot8_inner_s4_v2.py --phase all` | terrain (4 loại địa hình) A clean → B DR | `best_inner_s3` | `best_inner_s4.zip` + `ppo_inner_s4_final.zip` |

- Chạy riêng từng stage: `--stage s1|s2|s3|s4`. Đổi số bước: `--steps 500000` (S1–S3) / `--steps-a ... --steps-b ...` (S4).
- Trong lúc train: log ở console + `logs/` (được tạo tự động), mỗi 100k bước có dòng `[EVALCB]` (13 ca Clean + 13 ca DR) — theo dõi `clean fell=... DR fell=...`.
- **Thời gian tham khảo** (máy CPU thường, 10 env song song ~900–1200 step/s): 1M bước ≈ 15–20 phút + eval; cả pipeline S1→S4 (2+2+2+2.5 = 8.5M) ≈ 2.5–4 giờ. Bạn có thể giảm bước để thử nhanh (model sẽ yếu hơn).
- Mẹo nhanh: đóng bớt app, không chạy GPU thiếu driver; giữ `--envs 10` (quá nhiều env CPU dễ chậm).

## 4. Đọc bảng eval 13 kịch bản — biết model đạt chưa
```powershell
python sim/eval_benchmark.py            # best_inner_s4 (mặc định)
python sim/eval_benchmark.py --model ppo_inner_s4_final
```
13 kịch bản (mỗi cái 15 s): `stand_h020, stand_h050, stand_h080, drive_p025, drive_m025, turn_p10, roll_p8, roll_m8, push_recover, slope_up_10deg, slope_hold_10deg, ramp_crest_stop, rough_multi_bump` — chạy **2 lần**: CLEAN (không ngẫu nhiên) và DR (đầy đủ DR).

Đọc bảng:
- `fell=N/13` — số ca ngã; `OK` = sống hết 15 s.
- `perr` — lỗi pitch trung bình (mức bám `pitch_eq + cmd_pitch`), càng nhỏ càng tốt.
- `slope_up_10deg v_mean` — tốc độ leo trung bình trên dốc 10° (lệnh +0.25 m/s).
- `slope_hold_10deg v_mean` — vận tốc trôi khi giữ yên trên dốc (lý tưởng ≈ 0, |v| ≤ 0.05).
- `ramp_crest_stop x_end` — quãng đường (odometry) sau khi dừng trên dốc (đỉnh phẳng ở ~1.34 m; đạt ≥ 1.45).
- `push_recover v_peak / v_final / flips` — đẩy 1.8 N +X 0.15 s rồi phục hồi.

**Ngưỡng chốt** (trong `sim/finalize_s4.py`, dùng tự động): **Clean ≥ 12/13 (fell ≤1)**, **DR ≥ 10/13 (fell ≤3)**, `ramp x_end ≥ 1.45`, `slope_up v_mean ≥ +0.18`, `slope_hold |v_mean| ≤ 0.05`.
→ `python sim/finalize_s4.py` chạy eval; đủ điều kiện thì nó **tự gọi** `export_to_esp32.py` (và in `DU DIEU KIEN -> XUAT`). Chưa đủ → model giữ nguyên, in `KHONG DU DIEU KIEN`.
> Model S4-v2 hiện có (trong repo) đạt: Clean **13/13**, DR **11/13** (ngã: stand_h050 DR, slope_hold_10deg DR), ramp x_end 1.93, slope_up +0.251, slope_hold 0.016.

## 5. Xuất `rl_weights.h` để nạp ESP32
```powershell
python sim/export_to_esp32.py
```
Nó làm gì:
1. Load `pretrained/best_inner_s4.zip` + vec normalize; xuất trọng số thành C++ (float nhỏ embed) vào
   `firmware/Robot8_ESP32_RL/rl_weights.h` (và `firmware/rl_weights.npz` cho `sim_bridge_robot8.py`).
2. **Kiểm chứng**: 100 mẫu obs ngẫu nhiên — so `act_cpp` (biên dịch zig c++ nếu có) với `act_sb3`;
   in `max|act_cpp - act_sb3|` — cần **< 1e-5** (bản chéo: thường ~1e-7). Có thêm kiểm tra float32 numpy.
3. Nếu có zig: không thì in cảnh báo & vẫn ghi file (fallback float32 numpy).

Sau khi xuất: mở Arduino IDE nạp lại firmware (hoặc `firmware/Robot8_ESP32_RL/flash_esp32s3.bat COM7 build`).

## 6. Những lỗi hay gặp khi train
| Triệu chứng | Nguyên nhân & xử lý |
|---|---|
| Model không tiến bộ, `ep_len` thấp | reward/bước quá khó (DR mạnh ngay từ S1) → làm đúng thứ tự S1→S4; đừng nhảy cóc |
| `clean` tốt nhưng `DR` tệ | thiếu DR / S4 Pha B chưa đủ lâu → chạy tiếp Pha B, tăng bước |
| Dốc leo yếu | kiểm tra `max_pitch/i_pitch_max` & gate tracking-error trong `controllers_robot8.py` (xem `docs/02`, `docs/06`) |
| Thiếu `pretrained/ppo_inner_s1_final.zip` khi chạy S2 | S1 chưa chạy xong / bị ngắt giữa chừng → chạy lại S1 |
| Lỗi `FileNotFoundError ... models_xml` | thiếu `sim/models_xml/` hoặc `meshes/` → copy lại nguyên thư mục `sim/` |
| Eval chậm | giảm số vòng eval (`--eval-freq 200000`) hoặc `--steps` nhỏ để thử |

## 7. Tóm tắt lệnh nhanh
```powershell
python sim/train_pipeline.py --stage all
python sim/eval_benchmark.py
python sim/finalize_s4.py
```
