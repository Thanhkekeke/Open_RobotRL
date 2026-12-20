# 02 — RL là gì? Vì sao Robot8 dùng kiến trúc 2 tầng?

> Dành cho người **chưa biết gì về RL**. Đọc xong bạn hiểu được vì sao mạng chỉ có 14+2 mà robot vẫn đứng, lái, leo dốc… và vì sao phải có Domain Randomization.

## 1. RL (Reinforcement Learning) trong 1 phút
Thay vì lập trình quy tắc "nếu pitch > 3° thì lùi bánh…", ta cho **agent** (mạng neural) tự học bằng **thử & sai**:
- **Môi trường (env)** = mô phỏng MuJoCo của Robot8. Mỗi 0.01 s (100 Hz) nó trả về **observation** (trạng thái robot) và nhận **action** từ agent.
- **Observation (obs)** = 14 số (góc nghiêng, vận tốc, chiều cao chân, lệnh…). **Action** = 2 số ∈ [−1, +1] → gia tốc 2 bánh.
- **Reward**: điểm mỗi bước — thưởng sống (+1), thưởng giữ đúng pitch, giữ đúng tốc độ xoay, phạt giật (smoothness)… Agent học sao cho tổng điểm cao.
- **Episode**: một lần chơi từ reset đến khi ngã hoặc hết 30 s. Học xong = policy (mạng đã huấn luyện).
- Thuật toán dùng: **PPO** (Stable-Baselines3). Mạng **MLP 128–128–tanh** (chỉ ~40k tham số — nhỏ để nhét vừa ESP32).

**Vì sao RL?** Cơ thể này là hệ bất định, phi tuyến, khớp ma sát/rơ… Lập trình PID thuần cho phần "giữ thăng bằng khi bánh hơi lệch/đang leo" rất khó & dễ vỡ. RL học "cảm giác lái" từ dữ liệu mô phỏng, còn phần logic rõ ràng (lái, leo dốc, cân bằng ngang) để vòng điều khiển toán học.

## 2. Kiến trúc 2 tầng của Robot8 (điểm cốt lõi!)
Bot chạy **100 Hz**. Mỗi tick, thứ tự là:

```
IMU + encoder → [3 vòng điều khiển toán học] → cmd_pitch, cmd_wz, legL/legR → [RL] → w_cmd → stepper
```

**Tầng ngoài (3 vòng điều khiển, viết tay):**
1. **`BalanceFirstDriveController`** — "ưu tiên thăng bằng #1". Nhận **v_user** (lái tới/lùi) + **v_step** (tốc độ bánh) + **pitch_err** → xuất **cmd_pitch** (góc chúi mong muốn cho RL). Có:
   - PI vận tốc: `kp_v_stand=0.28, ki_v_stand=0.14` (đứng), `kp_v_drive=0.30, ki_v_drive=0.22` (lái).
   - **Gate thăng bằng** theo **tracking error** `pitch_err − cmd_pitch` (không phải theo pitch trần): `|tracking| > 3.5°` → khoá i_pitch; > 8° → gate=0.
   - **Đóng băng i_pitch** khi đang ramp ga/phanh & |v_err| ≤ 0.10 → dừng giữa dốc không tụt.
   - **Xả nhanh 2.0×** i_pitch khi i_pitch·v_err < 0 & (|v_err| > 0.10 hoặc đã hết ramp) → triệt tiêu chồm khi vừa qua đỉnh dốc.
   - Trần: `pitch_max = 11.5°`, `i_pitch_max = 10.0°`; `pitch_max` chỉnh live được 4.0–11.5°.
2. **`RollPriorityLegController`** — cân bằng NGANG (roll) bằng cách nâng/hạ 2 chân. `dh = clamp(0.71·roll_cmd + i_roll + 0.15·e_db − 0.02·roll_rate, ±0.30)`, `kp_roll=0.15, ki_roll=2.0, kd_roll=0.02`, deadband 0.8°, ramp `dh_rate_max=0.80/s`, h_rate 0.30/s, **`roll_cmd_ramp` 25°/s** (tránh giật làm chân shin quẹt sàn). `k_ff=0.71` (trong env) / `K_FF_REAL` (trên xe, nếu ngoài [0.3,1.2] dùng 0.71).
3. **`YawController`** — xoay ngang (yaw) theo `wz_user`: `kp_yaw=1.0, wz_accel=3.0, wz_max=2.0`.

**Tầng trong (mạng RL 14→2):** nó chỉ còn nhiệm vụ "giữ thăng bằng & bám đúng cmd_pitch/cmd_wz" — **không** phải học cách lái hay leo dốc. Nhờ vậy:
- Mạng **nhỏ** (chạy được 100 Hz trên ESP32).
- Hành vi **ổn định, dễ chẩn đoán** (vòng ngoài là code rõ ràng).
- Đổi `max_pitch`, `kp_v`, `ki_v`, `v_max`, `wz_max` live qua Web UI **không cần train lại** (mạng chỉ là "cơ bắp" giữ thăng bằng).
- Vòng ngoài lo phần giao tiếp người-robot; RL lo phần "thăng bằng tinh tế" mà PID thuần khó làm.

### 14 chiều observation (đúng thứ tự trong env & firmware)
| # | obs | Ý nghĩa |
|---|---|---|
| 0 | `pitch_rl` | góc pitch đưa về hệ mô phỏng: `pitch_rl = pitch_raw + (pitch_sim_eq(h) − pitch_real_eq(h))` |
| 1 | `roll_meas` | roll đã trừ offset (`ROLL_OFFSET_RAD`) |
| 2 | `gx` | gyro trục X (roll rate) |
| 3 | `gy` | gyro trục Y (pitch rate) |
| 4 | `gz` | gyro trục Z (yaw rate) |
| 5 | `wL / WHEEL_VEL_MAX` | tốc độ bánh trái chuẩn hoá (19.635 rad/s) |
| 6 | `wR / WHEEL_VEL_MAX` | tốc độ bánh phải |
| 7 | `legL` | chiều cao chân trái (0.20–0.80) |
| 8 | `legR` | chiều cao chân phải |
| 9 | `prevA[0]` | action bánh trái trước đó |
| 10 | `prevA[1]` | action bánh phải trước đó |
| 11 | `cmdPitchCur` | cmd_pitch hiện tại (từ vòng ngoài) |
| 12 | `cmdRoll` | roll cmd (cho chân) |
| 13 | `cmdWzCur` | cmd_wz hiện tại |

Action 2 chiều: `w_cmd[i] += a[i] × 45 × 0.01`, mỗi bánh giới hạn ±19.635 rad/s; `a` clip ±1.

### Reward & điều kiện kết thúc (đọc từ `sim/robot8_inner_env.py`)
- `r_alive = 1.0`
- `r_pitch = 3.0·exp(−(e_pitch/0.05)²)` với `e_pitch = pitch − (pitch_eq(legL,legR) + cmd_pitch)` (đơn vị rad ≈ 2.86°)
- `r_wz = 1.5·exp(−((gz − cmd_wz)/0.30)²)`
- `r_smooth = −(0.03·a_rate + 0.015·a_jerk + 0.10·min(gy²,10) + 4.0·Σ over²)` (over: phần vượt 80 % tốc độ tối đa; phạt gyro khi tín hiệu lệnh chắc chắn)
- `reward = max(r_alive + r_pitch + r_wz + r_smooth, −2.0)`
- Kết thúc episode: `|pitch − pitch_eq| > 40°` hoặc `|roll − cmd_roll| > 35°` hoặc chân/toán khác chạm sàn (`_bad_floor`) hoặc hết **30 s** (3000 tick).

## 3. Domain Randomization (DR) — vì sao chạy sim mà ra xe thật được?
Mô phỏng không giống thực tế (khối lượng, ma sát, bias cảm biến, trễ). **DR** = mỗi episode train, ta **ngẫu nhiên hoá** các thông số trong biên độ thực tế:
- khối lượng thân ×0.85–1.15; trọng tâm lệch ±0.008 m; ma sát sàn 0.5–1.3;
- bias IMU ±0.015 rad (pitch/roll), gyro bias ±0.02 rad/s, nhiễu gyro; trễ obs 1–4 bước (10–40 ms);
- LPF (lọc làm mượt) obs chọn α ∈ [0.75, 1.0] (mô phỏng bộ lọc trên xe); hệ số gia tốc bánh 0.88–1.0;
- nhiễu pitch ±1.5° mỗi 0.2–0.6 s; yaw ban đầu ngẫu nhiên;
- **cú đẩy** 0.8–1.8 N trong 0.15 s mỗi 4–7 s.

Nhờ học trong "thế giới xấu" đó, policy chịu được sai lệch khi đem ra xe thật. **Bài học xương máu:** đừng bao giờ train clean mà bỏ DR cho bản cuối — sim-to-real sẽ vỡ.

## 4. Địa hình & bước tiến của 4 giai đoạn (S1→S4)
- **S1**: chỉ đứng/đi trên sàn phẳng, clean → học "cảm giác" cân bằng cơ bản.
- **S2/S3**: thêm **tín hiệu xoay** (wz), **gờ** (bumps), **DR** → bền bỉ hơn.
- **S4** (`enable_terrain=True`): 4 loại địa hình (mỗi loại 25 %):
  0. sàn phẳng + đẩy; 1. dốc **gravity** (dọc ±10°, ngang ±5°); 2. **dốc vật lý** 7/8/9° (có đỉnh phẳng 0.7 m); 3. **chuỗi 4 gờ** cao 10–22 mm.
  + DR đầy đủ (như trên).
- S4-v2 chạy **2 pha**: Pha A Clean Terrain (1.0M) → Pha B DR Terrain (1.5M), nhờ đó model cuối đạt Clean 13/13, DR 11/13.

## 5. Cách biết model "đạt chuẩn" (tư duy benchmark)
`sim/eval_benchmark.py` chạy **13 kịch bản × 15 s**, mỗi kịch bản chạy **2 lần**: Clean (không DR) và DR (đầy đủ ngẫu nhiên). Bảng điểm gồm 13 dòng & tóm tắt: `fell=N/13`, `surv=…%`, `perr` (lỗi pitch tracking), và 3 chỉ số leo:
- `slope_up_10deg v_mean` (tốc độ leo trung bình, lệnh +0.25 m/s; cần ≥ +0.18),
- `slope_hold_10deg |v_mean|` (trôi khi giữ trên dốc; cần ≤ 0.05),
- `ramp_crest_stop x_end` (quãng đường sau khi dừng trên dốc; cần ≥ 1.45 m).
Ngưỡng chốt (trong `sim/finalize_s4.py`): **Clean ≥ 12/13, DR ≥ 10/13**, cả 3 chỉ số trên đạt → xuất `rl_weights.h`.

Đây là lý do các con số trong README quan trọng: **đừng nhìn 1 ca đẹp mà tin** — luôn đọc cả bảng Clean + DR.

## 6. Vì sao cuối cùng chọn mốc S4-v2 (và những gì đã học được)
- Position PID bậc 3 (giữ vị trí cứng) dễ lắc/overshoot & kẹt trên dốc → bỏ, thay bằng **BalanceFirst** (PI vận tốc + gate tracking + đóng băng/xả nhanh i_pitch).
- `max_pitch`/`i_pitch_max` quá thấp → không đủ góc `+7.0°` cần cho dốc 10° → tăng lên 11.5°/10.0°.
- Nâng `i_pitch` không cho vòng ngoài bị khoá trên dốc: gate phải so theo **tracking error** `pitch − (pitch_eq + cmd_pitch)`, không phải `pitch − pitch_eq`.
- Roll gain lớn (0.9/1.2/0.06) → overshoot làm **shin quẹt sàn**; hạ về đúng firmware 0.15/2.0/0.02 + ramp cmd 25°/s.
- Vòng ngoài **cần khớp 1:1 giữa Python & C++** — nếu lệch, sim tốt mà xe thật vỡ.
