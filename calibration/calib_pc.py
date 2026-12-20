"""calib_pc.py — PC (Tkinter) hướng dẫn calib từng bước cho Calib_Robot8.ino (ESP32-S3, Wi-Fi UDP).

Chạy:  python calibration/calib_pc.py  (từ thư mục gốc repo)

Cấu trúc giao diện:
  • Thanh trên: kết nối ESP32 (Tìm ESP32 / nhập IP) + nút ĐỪNG KHẨN (Space/X).
  • Khung LIVE luôn hiển thị: pitch, roll, gyro, chân, bánh, trims, K_ff, bias...
  • Cột trái: 5 BƯỚC theo đúng thứ tự cần làm.
  • Khung phải: hướng dẫn + nút bấm của bước đang chọn.
  • Thanh dưới: "← Bước trước" / "Bước tiếp →" + thông báo.

Thứ tự calib: 1) IMU bias & dấu 5 trục → 2) 2 bánh xe → 3) Servo chân & Roll/K_ff
              → 4) 3 điểm cân bằng pitch → 5) Xuất robot_config.h
"""
import os
import socket
import time
import tkinter as tk
from tkinter import ttk

BASE = os.path.dirname(os.path.abspath(__file__))
CFG_PATH = os.path.normpath(os.path.join(BASE, "..", "firmware", "Robot8_ESP32_RL", "robot_config.h"))
CMD_PORT = 4210
LISTEN_PORT = 4211
RAD2DEG = 57.29577951308232

# Thứ tự field của telemetry "T,<field1>,<field2>,...":
TEL_NAMES = [
    "pitch", "roll", "gx", "gy", "gz",
    "legL", "legR", "wL", "wR", "state",
    "state2", "tgtLegL", "tgtLegR", "trimL", "trimR",
    "rollOff", "kff", "eqLow", "eqMid", "eqHigh",
    "swap", "gySx", "gySy", "gySz", "acSx", "acSy", "acSz",
    "invL", "invR", "micro", "spr", "imuOk",
    "bx", "by", "bz", "pitchDup", "calibState",
]

STATE_NAMES = {
    0: "dừng",
    1: "BÁNH L +3 rad/s",
    2: "BÁNH R +3 rad/s",
    3: "CẢ 2 +3 rad/s",
    4: "XOAY TRÁI (L-3, R+3)",
    5: "test 360°",
    6: "test RAMP ±12",
}
CS_NAMES = {
    0: "rảnh",
    1: "đang lấy GYRO_BIAS (3 s)",
    2: "đang Zero Roll (2 s)",
    3: "đang đo K_ff",
    4: "đang lấy TB pitch (2 s)",
}

BG = "#ececec"
WHITE = "#ffffff"
F_TITLE = ("Segoe UI", 14, "bold")
F_H = ("Segoe UI", 11, "bold")
F_N = ("Segoe UI", 10)
F_MONO = ("Consolas", 10)
F_BIG = ("Consolas", 18, "bold")


class App:
    def __init__(self, root):
        self.root = root
        root.title("Calib Robot8 — hướng dẫn từng bước (Wi-Fi UDP)")
        root.geometry("1280x800")
        root.minsize(1080, 700)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

        self.closed = False
        self.esp_ip = None
        self.tel = {}
        self.last_rx = 0.0
        self._last_hb = 0.0
        self._discover_until = 0.0
        self.waiting = None          # "bias" / "zero_roll" / "kff" / "pitch"
        self.waiting_since = 0.0
        self.waiting_seen = False
        self.pcap_phase = 0          # 0 = không, 1 = đang đếm ngược 2 s trước khi gửi PITCHCAP
        self.pcap_t0 = 0.0
        self.bias_done = False
        self.zero_done = False
        self.kff_done = False
        self.pitch_done = [False, False, False]
        self.step = 0
        self.sign_btns = {}

        # UDP socket: nhận telemetry/HELLO ở 4211, gửi lệnh tới ESP32:4210
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            self.sock.bind(("", LISTEN_PORT))
        except OSError as exc:
            print("Khong bind duoc UDP", LISTEN_PORT, exc)
        self.sock.setblocking(False)

        self._build_ui()
        self._show_step(0)
        root.bind("<space>", lambda e: self._emergency())
        root.bind("<KeyPress-x>", lambda e: self._emergency())
        root.bind("<KeyPress-X>", lambda e: self._emergency())
        # Space khi focus ở Button/Entry vẫn phải là DỪNG KHẨN (không kích nút/không gõ space)
        root.bind_class("Button", "<space>", lambda e: (self._emergency(), "break")[1])
        root.bind_class("Entry", "<space>", lambda e: (self._emergency(), "break")[1])
        root.after(50, self._poll)
        root.after(900, self._discover)

    # ============================================================= UI ======
    def _mkbtn(self, parent, text, cmd, bold=False, bg=None, fg=None, font_size=10):
        kw = dict(text=text, command=cmd, font=("Segoe UI", font_size, "bold" if bold else "normal"),
                  padx=8, pady=3)
        if bg:
            kw["bg"] = bg
        if fg:
            kw["fg"] = fg
        return tk.Button(parent, **kw)

    def _hint(self, parent, text, color="#222222", bold=False):
        lab = tk.Label(parent, text=text, bg=WHITE, fg=color, justify="left", anchor="w",
                       font=("Segoe UI", 10, "bold" if bold else "normal"), wraplength=940)
        lab.pack(fill="x", padx=12, pady=2)
        return lab

    def _build_ui(self):
        root = self.root
        # ---------------- thanh trên ----------------
        top = tk.Frame(root, bg=BG)
        top.pack(fill="x", padx=8, pady=6)
        r1 = tk.Frame(top, bg=BG)
        r1.pack(fill="x")
        tk.Label(r1, text="CALIB ROBOT8", bg=BG, font=("Segoe UI", 13, "bold")).pack(side="left")
        tk.Label(r1, text="  ESP32 IP:", bg=BG, font=F_H).pack(side="left", padx=(14, 0))
        self.ip_var = tk.StringVar(value="")
        ent = tk.Entry(r1, textvariable=self.ip_var, width=20, font=("Consolas", 11))
        ent.pack(side="left", padx=4)
        ent.bind("<Return>", lambda e: self._connect())
        self._mkbtn(r1, "Kết nối", self._connect).pack(side="left", padx=2)
        self._mkbtn(r1, "Tìm ESP32", self._discover).pack(side="left", padx=2)
        tk.Button(r1, text="■ DỪNG KHẨN  (Space / X)", bg="#d32f2f", fg="white",
                  activebackground="#b71c1c", font=("Segoe UI", 12, "bold"),
                  command=self._emergency).pack(side="right")
        self.lbl_status = tk.Label(top, text="Chưa kết nối", bg=BG, fg="#555",
                                   font=("Segoe UI", 10), anchor="w")
        self.lbl_status.pack(fill="x")

        # ---------------- khung LIVE ----------------
        live = tk.Frame(root, bg=WHITE, relief="groove", bd=2)
        live.pack(fill="x", padx=8, pady=3)
        big = tk.Frame(live, bg=WHITE)
        big.pack(fill="x", padx=8, pady=(4, 0))

        def block(parent, title, font):
            f = tk.Frame(parent, bg=WHITE)
            f.pack(side="left", padx=10)
            tk.Label(f, text=title, bg=WHITE, fg="#666", font=("Segoe UI", 9)).pack(anchor="w")
            v = tk.Label(f, text="--", bg=WHITE, fg="#000", font=font)
            v.pack(anchor="w")
            return v

        self.lv_pitch = block(big, "PITCH (chúi trước +)", F_BIG)
        self.lv_roll = block(big, "ROLL (nghiêng phải +)", F_BIG)
        self.lv_rolladj = block(big, "ROLL hiệu chỉnh", F_BIG)
        self.lv_gyro = block(big, "GYRO body (rad/s): gx / gy / gz", ("Consolas", 12, "bold"))

        self.lv_bottom = tk.Label(live, text="", bg=WHITE, fg="#222", justify="left",
                                  anchor="w", font=F_MONO)
        self.lv_bottom.pack(fill="x", padx=8, pady=(2, 4))

        # ---------------- thân: cột trái 5 bước + nội dung ----------------
        body = tk.Frame(root, bg=BG)
        body.pack(fill="both", expand=True, padx=8, pady=2)
        self.nav = tk.Frame(body, bg=BG, width=230)
        self.nav.pack(side="left", fill="y")
        self.content = tk.Frame(body, bg=WHITE, relief="groove", bd=2)
        self.content.pack(side="left", fill="both", expand=True, padx=(8, 0))

        steps = [
            "BƯỚC 1\nIMU: lấy bias & kiểm tra\ndấu 5 trục",
            "BƯỚC 2\n2 bánh xe: chiều quay,\nvi bước, 360°, ramp 3S",
            "BƯỚC 3\nServo chân, trim, Zero Roll,\nđo K_ff",
            "BƯỚC 4\n3 điểm cân bằng PITCH\n(h = 0.20 / 0.50 / 0.80)",
            "BƯỚC 5\nXuất robot_config.h",
        ]
        self.nav_btns = []
        for i, txt in enumerate(steps):
            b = tk.Button(self.nav, text=txt, justify="left", anchor="w",
                          font=("Segoe UI", 9, "bold"), padx=8, pady=8,
                          wraplength=210, command=lambda k=i: self._goto(k))
            b.pack(fill="x", pady=3)
            self.nav_btns.append(b)
        tk.Label(self.nav, text="(bấm 1 bước để quay lại; làm\nđúng thứ tự 1 → 5)",
                 bg=BG, fg="#555", font=("Segoe UI", 9), justify="left").pack(anchor="w", padx=4, pady=6)

        self.step_frames = [
            self._build_step0(), self._build_step1(), self._build_step2(),
            self._build_step3(), self._build_step4(),
        ]

        # ---------------- thanh dưới: điều hướng + thông báo ----------------
        bottom = tk.Frame(root, bg=BG)
        bottom.pack(fill="x", padx=8, pady=6)
        self.btn_prev = self._mkbtn(bottom, "← Bước trước", self._prev)
        self.btn_prev.pack(side="left")
        self.btn_next = self._mkbtn(bottom, "Bước tiếp →", self._next)
        self.btn_next.pack(side="left", padx=(8, 0))
        self.lbl_stepinfo = tk.Label(bottom, text="Bước 1 / 5", bg=BG,
                                     font=("Segoe UI", 10, "bold"))
        self.lbl_stepinfo.pack(side="left", padx=14)
        self.lbl_msg = tk.Label(bottom, text="", bg=BG, fg="#0a5a00",
                                font=("Segoe UI", 10), anchor="w")
        self.lbl_msg.pack(side="left", padx=6)

    # ===================================================== các bước UI =====
    def _build_step0(self):
        f = tk.Frame(self.content, bg=WHITE)
        tk.Label(f, text="BƯỚC 1 / 5 — KIỂM TRA IMU (GY-6500): lấy bias & kiểm tra dấu 5 trục",
                 bg=WHITE, font=F_TITLE, anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        self._hint(f, "1) Lấy bias: đặt/cầm xe NẰM YÊN hoàn toàn, bấm [Lấy GYRO_BIAS 3 giây]. "
                      "Trong 3 giây đó KHÔNG chạm vào xe. Kết quả là GYRO_BIAS_X/Y/Z.")
        self._hint(f, "2) Kiểm tra dấu — cầm thân xe trên tay, nghiêng chậm:")
        self._hint(f, "   • CHÚI MẶT TỚI TRƯỚC (mũi xe hướng xuống): Pitch phải DƯƠNG (+), Gy phải DƯƠNG (+).")
        self._hint(f, "   • NGHIÊNG SANG PHẢI: Roll phải DƯƠNG (+), Gx phải DƯƠNG (+).")
        self._hint(f, "   • XOAY SANG TRÁI (nhìn từ trên, ngược chiều kim đồng hồ): Gz phải DƯƠNG (+).")
        self._hint(f, "3) Nếu dấu ngược: bấm nút đảo dấu tương ứng (Gx/Gy/Gz cho gyro, Ax/Ay/Az cho accel), "
                      "hoặc Swap X-Y nếu chip gắn xoay 90°. Sau đó nghiêng lại để kiểm tra.")

        row = tk.Frame(f, bg=WHITE)
        row.pack(fill="x", padx=12, pady=6)
        self.btn_bias = self._mkbtn(row, "▶ Lấy GYRO_BIAS (3 giây)", lambda: self._start_capture("IMUBIAS", "bias", 1), bold=True, font_size=11)
        self.btn_bias.pack(side="left")
        self.btn_swap = self._mkbtn(row, "Swap X-Y: TẮT (bấm để đổi)", self._toggle_swap)
        self.btn_swap.pack(side="left", padx=(16, 0))

        sg = tk.Frame(f, bg=WHITE)
        sg.pack(fill="x", padx=12, pady=2)
        tk.Label(sg, text="Đảo dấu gyro:", bg=WHITE, font=F_N).pack(side="left")
        for key, label in (("gyX", "Gx"), ("gyY", "Gy"), ("gyZ", "Gz")):
            b = self._mkbtn(sg, f"{label}: + (đảo)", lambda k=key: self._toggle_sign(k))
            b.pack(side="left", padx=3)
            self.sign_btns[key] = (b, label)
        tk.Label(sg, text="   Đảo dấu accel:", bg=WHITE, font=F_N).pack(side="left")
        for key, label in (("acX", "Ax"), ("acY", "Ay"), ("acZ", "Az")):
            b = self._mkbtn(sg, f"{label}: + (đảo)", lambda k=key: self._toggle_sign(k))
            b.pack(side="left", padx=3)
            self.sign_btns[key] = (b, label)

        self.lbl_imu_sign = tk.Label(f, text="", bg="#fffbe6", fg="#111", justify="left",
                                     anchor="w", font=("Consolas", 11), padx=10, pady=8)
        self.lbl_imu_sign.pack(fill="x", padx=12, pady=(8, 4))
        return f

    def _build_step1(self):
        f = tk.Frame(self.content, bg=WHITE)
        tk.Label(f, text="BƯỚC 2 / 5 — 2 BÁNH XE: chiều quay, vi bước, 360°, ramp 3S",
                 bg=WHITE, font=F_TITLE, anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        self._hint(f, "⚠ TRƯỚC KHI QUAY: NHẤC 2 BÁNH LÊN KHỎI SÀN (kê xe lên hộp hoặc cầm chắc) — "
                      "nếu để bánh chạm sàn, xe sẽ chạy!", color="#b00000", bold=True)

        tk.Label(f, text="2.1 — Từng bánh: chiều TIẾN", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(8, 2))
        r = tk.Frame(f, bg=WHITE)
        r.pack(fill="x", padx=12)
        self._mkbtn(r, "Quay bánh L +3 rad/s", lambda: self._wheel("WHEEL L 3")).pack(side="left", padx=2)
        self._mkbtn(r, "Quay bánh R +3 rad/s", lambda: self._wheel("WHEEL R 3")).pack(side="left", padx=2)
        self._mkbtn(r, "Cả 2 +3 rad/s (tiến)", lambda: self._wheel("WHEEL BOTH 3")).pack(side="left", padx=2)
        self._mkbtn(r, "Dừng bánh", lambda: self._wheel("WHEEL STOP")).pack(side="left", padx=2)
        r2 = tk.Frame(f, bg=WHITE)
        r2.pack(fill="x", padx=12, pady=3)
        self._mkbtn(r2, "Đảo chiều bánh L (tự quay lại +3)", lambda: self._invert_wheel("L")).pack(side="left", padx=2)
        self._mkbtn(r2, "Đảo chiều bánh R (tự quay lại +3)", lambda: self._invert_wheel("R")).pack(side="left", padx=2)
        self._hint(f, "Quay bánh L +3 → nhìn bánh TRÁI: mặt trên bánh phải chạy tới trước (chiều xe tiến). "
                      "Nếu quay ngược → bấm [Đảo chiều bánh L] (tự quay lại). Làm tương tự bánh R. "
                      "Sau đó bấm [Cả 2 +3]: cả 2 bánh phải cùng quay TIẾN.", color="#333333")
        self.lbl_wheel_state = tk.Label(f, text="", bg="#fffbe6", fg="#111", justify="left",
                                        anchor="w", font=("Consolas", 11), padx=10, pady=6)
        self.lbl_wheel_state.pack(fill="x", padx=12, pady=(6, 2))

        tk.Label(f, text="2.2 — Test xoay trái", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        self._mkbtn(f, "Test xoay trái (wL=-3, wR=+3)", lambda: self._wheel("WHEEL TURN 3")).pack(anchor="w", padx=12, pady=3)
        self._hint(f, "Bánh L quay NGƯỢC (-3), bánh R quay TIẾN (+3) → nhìn từ trên, xe có xu hướng xoay TRÁI (CCW).",
                   color="#333333")

        tk.Label(f, text="2.3 — Test 360° (1 vòng)", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        r3 = tk.Frame(f, bg=WHITE)
        r3.pack(fill="x", padx=12)
        tk.Label(r3, text="Vi bước đang gắn trên driver:", bg=WHITE, font=F_N).pack(side="left")
        self.ms_var = tk.StringVar(value="8")
        cb = ttk.Combobox(r3, textvariable=self.ms_var, values=("4", "8", "16"), width=4, state="readonly")
        cb.pack(side="left", padx=4)
        cb.bind("<<ComboboxSelected>>", lambda e: self._wheel(f"MICRO {self.ms_var.get()}"))
        self._mkbtn(r3, "Test 360° (1 vòng mỗi bánh)", lambda: self._wheel("SPIN360")).pack(side="left", padx=6)
        self._hint(f, "Mặc định 1/8 → STEPS_PER_RAD = 254.65. Mỗi bánh phải quay đúng 1 vòng (360°). "
                      "Nếu sai → chọn lại vi bước cho khớp rồi bấm lại.", color="#333333")

        tk.Label(f, text="2.4 — Test ramp 3S", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        self._mkbtn(f, "Test ramp ±12 rad/s @45 rad/s²", lambda: self._wheel("RAMP")).pack(anchor="w", padx=12, pady=2)
        self._hint(f, "Bánh tăng tốc +12 → đảo -12 mỗi 1.5 s, tổng ~9 s. Nhìn/nghe: bánh chạy mượt, không khựng/trượt bước. "
                      "Dùng pin 3S đã cắm.", color="#333333")
        return f

    def _build_step2(self):
        f = tk.Frame(self.content, bg=WHITE)
        tk.Label(f, text="BƯỚC 3 / 5 — SERVO CHÂN, ROLL & K_ff",
                 bg=WHITE, font=F_TITLE, anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        self._hint(f, "⚠ Giữ thân xe bằng tay hoặc đặt trên sàn: chân sẽ nâng/hạ; calib KHÔNG tự cân bằng. "
                      "Nếu xe có thể đổ hãy đỡ tay.", color="#b00000", bold=True)

        tk.Label(f, text="3.1 — Nâng/hạ chiều cao", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(6, 2))
        r = tk.Frame(f, bg=WHITE)
        r.pack(fill="x", padx=12)
        for h in ("0.20", "0.50", "0.80"):
            self._mkbtn(r, f"h = {h}", lambda hh=h: self._height(hh)).pack(side="left", padx=2)
        self._hint(f, "h=0.80: thân phải NÂNG CAO; h=0.20: thân HẠ THẤP. Chạy êm 0.30/s, không chạm cơ khí.",
                   color="#333333")

        tk.Label(f, text="3.2 — Trim 2 servo tại h = 0.50", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        r2 = tk.Frame(f, bg=WHITE)
        r2.pack(fill="x", padx=12)
        tk.Label(r2, text="SERVO_L_TRIM:", bg=WHITE, font=F_N).pack(side="left")
        self._mkbtn(r2, "L -1°", lambda: self._trim("L", -1)).pack(side="left", padx=2)
        self._mkbtn(r2, "L +1°", lambda: self._trim("L", 1)).pack(side="left", padx=2)
        tk.Label(r2, text="   SERVO_R_TRIM:", bg=WHITE, font=F_N).pack(side="left")
        self._mkbtn(r2, "R -1°", lambda: self._trim("R", -1)).pack(side="left", padx=2)
        self._mkbtn(r2, "R +1°", lambda: self._trim("R", 1)).pack(side="left", padx=2)
        self._hint(f, "Đặt h=0.50 trước. Chỉnh 2 trim cho 2 chân ngang bằng / thân không nghiêng "
                      "(nhìn bảng live: roll hiệu chỉnh ≈ 0.00°).", color="#333333")

        tk.Label(f, text="3.3 — Zero Roll", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        self.btn_zero = self._mkbtn(f, "Zero Roll (trung bình 2 giây)", lambda: self._start_capture("ZEROROLL", "zero_roll", 2), bold=True)
        self.btn_zero.pack(anchor="w", padx=12, pady=2)
        self._hint(f, "Đặt xe trên sàn phẳng, giữ yên. Bấm nút → firmware lấy trung bình 2 s góc roll, "
                      "lưu làm mốc ROLL_OFFSET_RAD; sau đó roll hiệu chỉnh phải ≈ 0.00°.", color="#333333")

        tk.Label(f, text="3.4 — Đo K_ff", bg=WHITE, font=F_H).pack(anchor="w", padx=12, pady=(4, 0))
        self.btn_kff = self._mkbtn(f, "Đo K_ff (tự đặt legL=0.65, legR=0.35 → về 0.50/0.50)",
                                   lambda: self._start_capture("KFF", "kff", 3), bold=True)
        self.btn_kff.pack(anchor="w", padx=12, pady=2)
        self._hint(f, "Đặt xe trên sàn phẳng, giữ nhẹ/đỡ xe (thân sẽ nghiêng phải). Firmware đặt legL=0.65, "
                      "legR=0.35 (dh=+0.15), chờ chân tới vị trí + ổn định, đo roll 1 s, tính K_FF = 0.15/roll(rad), "
                      "rồi tự về h=0.50/0.50. Mong đợi: roll > 0 (nghiêng phải), K_FF ≈ 0.71 (sim). "
                      "Làm Zero Roll TRƯỚC khi đo K_ff.", color="#333333")

        self.lbl_servo_live = tk.Label(f, text="", bg="#fffbe6", fg="#111", justify="left",
                                       anchor="w", font=("Consolas", 10), padx=10, pady=8)
        self.lbl_servo_live.pack(fill="x", padx=12, pady=(8, 4))
        return f

    def _build_step3(self):
        f = tk.Frame(self.content, bg=WHITE)
        tk.Label(f, text="BƯỚC 4 / 5 — ĐO 3 ĐIỂM CÂN BẰNG PITCH (h = 0.20 / 0.50 / 0.80)",
                 bg=WHITE, font=F_TITLE, anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        self._hint(f, "Stepper đang giữ vị trí (không điều khiển bánh). Với từng mức h: bấm nút h tương ứng "
                      "(chân sẽ di chuyển tới chiều cao đó); đặt xe trên sàn, tì tay nhẹ để bánh chạm sàn và "
                      "dò cho thân xe đứng yên không đổ trước/sau — đó là điểm cân bằng.")
        self._hint(f, "Khi đã giữ đúng: bấm [Đo pitch]. App đếm ngược 2 s (giữ im/thả tay), rồi firmware "
                      "lấy trung bình pitch 2 s và lưu. Làm lần lượt h=0.20 → 0.50 → 0.80.", bold=True)

        r = tk.Frame(f, bg=WHITE)
        r.pack(fill="x", padx=12, pady=6)
        self._mkbtn(r, "Đặt h = 0.20 (LOW)", lambda: self._pitch_level(0)).pack(side="left", padx=2)
        self._mkbtn(r, "Đặt h = 0.50 (MID)", lambda: self._pitch_level(1)).pack(side="left", padx=2)
        self._mkbtn(r, "Đặt h = 0.80 (HIGH)", lambda: self._pitch_level(2)).pack(side="left", padx=2)
        self.btn_pitch = self._mkbtn(r, "Đo pitch (2 s đếm ngược + 2 s trung bình)",
                                     self._press_pitch_measure, bold=True, font_size=11)
        self.btn_pitch.pack(side="left", padx=8)
        self.lbl_pcap = tk.Label(f, text="", bg=WHITE, fg="#0a5a00", font=("Segoe UI", 10, "bold"))
        self.lbl_pcap.pack(anchor="w", padx=12)

        self.lbl_pitch_live = tk.Label(f, text="", bg="#fffbe6", fg="#111", justify="left",
                                       anchor="w", font=("Consolas", 11), padx=10, pady=8)
        self.lbl_pitch_live.pack(fill="x", padx=12, pady=(8, 4))
        return f

    def _build_step4(self):
        f = tk.Frame(self.content, bg=WHITE)
        tk.Label(f, text="BƯỚC 5 / 5 — XUẤT robot_config.h",
                 bg=WHITE, font=F_TITLE, anchor="w").pack(fill="x", padx=12, pady=(10, 4))
        self._hint(f, "Kiểm tra các giá trị đã calib xong ở 4 bước trên, bấm [Ghi robot_config.h]. "
                      "File được ghi tại: " + CFG_PATH + " — nội dung cũng hiện bên dưới và có thể Copy.")
        r = tk.Frame(f, bg=WHITE)
        r.pack(fill="x", padx=12, pady=4)
        self._mkbtn(r, "Ghi robot_config.h", self._export_config, bold=True, font_size=11).pack(side="left")
        self._mkbtn(r, "Copy vào clipboard", self._copy_config).pack(side="left", padx=6)
        self.txt_cfg = tk.Text(f, height=22, font=("Consolas", 9), wrap="none")
        self.txt_cfg.pack(fill="both", expand=True, padx=12, pady=6)
        return f

    # ================================================ state / navigation =====
    def _show_step(self, idx):
        if idx < 0 or idx > 4:
            return
        if self.pcap_phase == 1:
            self.pcap_phase = 0
            self._refresh_capture_buttons()
        self.step = idx
        for i, fr in enumerate(self.step_frames):
            if i == idx:
                fr.pack(fill="both", expand=True)
            else:
                fr.pack_forget()
        for i, b in enumerate(self.nav_btns):
            b.configure(bg="#cfe4ff" if i == idx else "#f7f7f7")
        self.lbl_stepinfo.configure(text=f"Bước {idx + 1} / 5")
        self.btn_prev.configure(state="normal" if idx > 0 else "disabled")
        self.btn_next.configure(state="normal" if idx < 4 else "disabled")

    def _goto(self, idx):
        if idx != self.step:
            self._wheel("WHEEL STOP")
            self._show_step(idx)

    def _next(self):
        if self.step < 4:
            self._wheel("WHEEL STOP")
            self._show_step(self.step + 1)

    def _prev(self):
        if self.step > 0:
            self._wheel("WHEEL STOP")
            self._show_step(self.step - 1)

    def _msg(self, text):
        try:
            self.lbl_msg.configure(text=text)
        except tk.TclError:
            pass

    # ======================================================= UDP receive =====
    def _poll(self):
        if self.closed:
            return
        now = time.time()
        try:
            while True:
                try:
                    data, addr = self.sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                s = data.decode("utf-8", errors="ignore").strip()
                if not s:
                    continue
                if s.startswith("T,"):
                    parts = s.split(",")
                    if len(parts) >= 1 + len(TEL_NAMES):
                        for i, nm in enumerate(TEL_NAMES):
                            try:
                                self.tel[nm] = float(parts[1 + i])
                            except ValueError:
                                self.tel[nm] = 0.0
                        self.last_rx = now
                        if self.esp_ip is None:
                            self.esp_ip = addr[0]
                            self.ip_var.set(addr[0])
                elif s.startswith("PONG,") or s.startswith("HELLO,"):
                    ip = s.split(",", 1)[1].strip()
                    if ip and (self.esp_ip is None or self.esp_ip != ip):
                        self.esp_ip = ip
                        self.ip_var.set(ip)
        except Exception:
            pass

        # heartbeat 1 Hz để watchdog ESP32 không dừng bánh khi đang quan sát
        if self.esp_ip and now - self._last_hb > 1.0:
            self._last_hb = now
            try:
                self.sock.sendto(b"PING\n", (self.esp_ip, CMD_PORT))
            except OSError:
                pass

        # trạng thái kết nối
        if self.esp_ip and self.tel and (now - self.last_rx) < 2.0:
            self.lbl_status.configure(
                text=f"Đang kết nối ESP32 {self.esp_ip} — nhận telemetry 20 Hz (OK)", fg="#0a5a00")
        elif self.esp_ip:
            age = now - self.last_rx if self.tel else -1
            self.lbl_status.configure(
                text=f"ESP32 {self.esp_ip}: chưa có telemetry" +
                     (f" ({age:.1f} s)" if age >= 0 else "") +
                     " — kiểm tra Wi-Fi 'thanh', pin 3S, firewall UDP 4211, hoặc IP.",
                fg="#b00000")
        else:
            self.lbl_status.configure(
                text="Chưa kết nối — bấm [Tìm ESP32] (PC phải cùng Wi-Fi 'thanh' pass 11111111), "
                     "hoặc nhập IP ESP32 in ở Serial Monitor (115200) rồi bấm [Kết nối].",
                fg="#555555")

        # theo dõi phép đo không block
        cs = int(round(self.tel.get("calibState", 0)))
        if self.waiting:
            exp = {"bias": 1, "zero_roll": 2, "kff": 3, "pitch": 4}.get(self.waiting)
            if exp is not None and cs == exp:
                self.waiting_seen = True
            if self.waiting_seen and cs == 0:
                which = self.waiting
                self.waiting = None
                self.waiting_seen = False
                if which == "bias":
                    self.bias_done = True
                    self._msg("Đã lấy GYRO_BIAS xong — kiểm tra dấu 5 trục ở khung bên dưới.")
                elif which == "zero_roll":
                    self.zero_done = True
                    self._msg("Đã Zero Roll xong — roll hiệu chỉnh phải ≈ 0.00°.")
                elif which == "kff":
                    self.kff_done = True
                    self._msg("Đã đo K_FF xong — xem dòng trạng thái bên dưới.")
                elif which == "pitch":
                    h = self.tel.get("tgtLegL", 0.5)
                    idx = 0 if h < 0.35 else (1 if h < 0.65 else 2)
                    self.pitch_done[idx] = True
                    self._msg("Đã lưu pitch điểm cân bằng — xem bảng 3 điểm.")
                    try:
                        self.lbl_pcap.configure(text="Đã lưu pitch — xem bảng 3 điểm ở trên.")
                    except tk.TclError:
                        pass
                self._refresh_capture_buttons()
            elif now - self.waiting_since > 12.0:
                self.waiting = None
                self.waiting_seen = False
                self._msg("Hết thời gian chờ ESP32 — kiểm tra kết nối rồi bấm lại.")
                self._refresh_capture_buttons()

        # đếm ngược 2 s trước khi lấy trung bình pitch
        if self.pcap_phase == 1:
            rem = 2.0 - (now - self.pcap_t0)
            if rem > 0:
                try:
                    self.lbl_pcap.configure(text=f"Đếm ngược {rem:.1f} s — giữ im / thả tay ngay...")
                except tk.TclError:
                    pass
            else:
                self.pcap_phase = 0
                self._send("PITCHCAP")
                self.waiting = "pitch"
                self.waiting_since = now
                self.waiting_seen = False
                try:
                    self.lbl_pcap.configure(text="Đang lấy trung bình pitch 2 s...")
                except tk.TclError:
                    pass
                self._refresh_capture_buttons()

        self._update_live()
        self.root.after(50, self._poll)

    # ==================================================== live display =====
    def _update_live(self):
        t = self.tel
        if not t:
            return
        d = RAD2DEG
        pitch = t.get("pitch", 0.0) * d
        roll = t.get("roll", 0.0) * d
        rolloff = t.get("rollOff", 0.0) * d
        rolladj = roll - rolloff
        gx = t.get("gx", 0.0); gy = t.get("gy", 0.0); gz = t.get("gz", 0.0)
        legL = t.get("legL", 0.0); legR = t.get("legR", 0.0)
        tgtL = t.get("tgtLegL", 0.0); tgtR = t.get("tgtLegR", 0.0)
        wL = t.get("wL", 0.0); wR = t.get("wR", 0.0)
        trimL = t.get("trimL", 0.0); trimR = t.get("trimR", 0.0)
        kff = t.get("kff", 0.0)
        bL = t.get("invL", 1.0); bR = t.get("invR", 1.0)
        micro = int(round(t.get("micro", 8.0)))
        spr = t.get("spr", 0.0)
        imuok = int(round(t.get("imuOk", 0.0)))
        state = int(round(t.get("state", 0.0)))
        cs = int(round(t.get("calibState", 0.0)))
        swap = int(round(t.get("swap", 0.0)))
        gyx = int(round(t.get("gySx", 1.0))); gyy = int(round(t.get("gySy", 1.0))); gyz = int(round(t.get("gySz", 1.0)))
        acx = int(round(t.get("acSx", 1.0))); acy = int(round(t.get("acSy", 1.0))); acz = int(round(t.get("acSz", 1.0)))
        bx = t.get("bx", 0.0); by = t.get("by", 0.0); bz = t.get("bz", 0.0)

        self.lv_pitch.configure(text=f"{pitch:+8.2f}°")
        self.lv_roll.configure(text=f"{roll:+8.2f}°")
        self.lv_rolladj.configure(text=f"{rolladj:+8.2f}°")
        self.lv_gyro.configure(text=f"gx {gx:+.3f}  gy {gy:+.3f}  gz {gz:+.3f}")

        self.lv_bottom.configure(text=(
            f"Chân L/R hiện tại: {legL:.3f} / {legR:.3f}   (đặt: {tgtL:.2f} / {tgtR:.2f})   "
            f"Bánh wL/wR: {wL:+.2f} / {wR:+.2f} rad/s   Trạng thái bánh: {STATE_NAMES.get(state, state)}   "
            f"calib: {CS_NAMES.get(cs, cs)}\n"
            f"Trim L/R: {trimL:+.1f} / {trimR:+.1f}°   RollOffset: {rolloff:+.2f}°   K_ff: {kff:.3f}   "
            f"Invert L/R: {'BẬT' if bL else 'TẮT'}/{'BẬT' if bR else 'TẮT'}   micro 1/{micro}   "
            f"STEPS_PER_RAD {spr:.4f}\n"
            f"Bias gyro: X={bx:+.5f}  Y={by:+.5f}  Z={bz:+.5f} rad/s   Swap X-Y: {'BẬT' if swap else 'TẮT'}   "
            f"dấu gyro {gyx:+d}/{gyy:+d}/{gyz:+d}   dấu accel {acx:+d}/{acy:+d}/{acz:+d}   IMU: {'OK' if imuok else 'LỖI'}"
        ))

        # các nút đảo dấu
        for key, (btn, label) in self.sign_btns.items():
            signmap = {"gyX": "gySx", "gyY": "gySy", "gyZ": "gySz",
                       "acX": "acSx", "acY": "acSy", "acZ": "acSz"}
            v = int(round(t.get(signmap[key], 1.0)))
            btn.configure(text=f"{label}: {'+' if v > 0 else '-'} (đảo)")
        try:
            self.btn_swap.configure(text=f"Swap X-Y: {'BẬT' if swap else 'TẮT'} (bấm để đổi)")
        except tk.TclError:
            pass

        # step 1 live
        if self.waiting == "bias" or cs == 1:
            bstat = "đang lấy... (3 s, giữ im)"
        elif self.bias_done:
            bstat = "OK (đã lấy)"
        else:
            bstat = "chưa lấy (bấm nút 1)"
        try:
            self.lbl_imu_sign.configure(text=(
                f"pitch = {pitch:+7.2f}°   gy = {gy:+.3f} rad/s   → chúi tới trước: CẢ HAI phải DƯƠNG (+)\n"
                f"roll  = {roll:+7.2f}°   gx = {gx:+.3f} rad/s   → nghiêng phải: CẢ HAI phải DƯƠNG (+)\n"
                f"gz = {gz:+.3f} rad/s   → xoay trái (CCW nhìn từ trên): phải DƯƠNG (+)\n"
                f"GYRO_BIAS: X={bx:+.5f}  Y={by:+.5f}  Z={bz:+.5f} rad/s   — {bstat}"
            ))
        except (AttributeError, tk.TclError):
            pass

        # step 2 live
        try:
            self.lbl_wheel_state.configure(text=(
                f"Trạng thái bánh: {STATE_NAMES.get(state, state)}   |   "
                f"INVERT L: {'BẬT' if bL else 'TẮT'}   INVERT R: {'BẬT' if bR else 'TẮT'}   |   "
                f"vi bước 1/{micro}   STEPS_PER_RAD = {spr:.4f}"
            ))
        except (AttributeError, tk.TclError):
            pass

        # step 3 live
        zstat = "đang chạy (2 s)..." if self.waiting == "zero_roll" else ("OK (đã lấy)" if self.zero_done else "chưa làm")
        kstat = "đang đo..." if self.waiting == "kff" else ("OK (đã đo)" if self.kff_done else "chưa làm")
        try:
            self.lbl_servo_live.configure(text=(
                f"Đặt h (tgt): L={tgtL:.2f} R={tgtR:.2f}   |   Chân hiện tại: L={legL:.3f} R={legR:.3f}   |   "
                f"Trim L={trimL:+.1f}° R={trimR:+.1f}°\n"
                f"Roll offset = {rolloff:+.2f}°   |   roll hiệu chỉnh = {rolladj:+.2f}°\n"
                f"Zero Roll: {zstat}   |   K_ff: {kstat}   K_ff hiện tại = {kff:.3f}   (sim 0.71)"
            ))
        except (AttributeError, tk.TclError):
            pass

        # step 4 live
        eqL = t.get("eqLow", 0.0); eqM = t.get("eqMid", 0.0); eqH = t.get("eqHigh", 0.0)
        cur_lvl = "LOW (h=0.20)" if tgtL < 0.35 else ("MID (h=0.50)" if tgtL < 0.65 else "HIGH (h=0.80)")

        def eqtxt(v, done):
            return f"{v * d:+7.2f}° = {v:+.5f} rad" if done or abs(v) > 1e-6 else "chưa đo"

        try:
            self.lbl_pitch_live.configure(text=(
                f"h hiện tại: L={tgtL:.2f} R={tgtR:.2f}  → mức {cur_lvl}   |   "
                f"calibState: {CS_NAMES.get(cs, cs)}\n"
                f"LOW  (h=0.20): {eqtxt(eqL, self.pitch_done[0])}\n"
                f"MID  (h=0.50): {eqtxt(eqM, self.pitch_done[1])}\n"
                f"HIGH (h=0.80): {eqtxt(eqH, self.pitch_done[2])}"
            ))
        except (AttributeError, tk.TclError):
            pass

    def _refresh_capture_buttons(self):
        busy = self.waiting is not None or self.pcap_phase != 0
        st = "disabled" if busy else "normal"
        for name in ("btn_bias", "btn_zero", "btn_kff", "btn_pitch"):
            b = getattr(self, name, None)
            if b is not None:
                try:
                    b.configure(state=st)
                except tk.TclError:
                    pass

    # =========================================================== actions =====
    def _emergency(self):
        self._send("STOP")
        self._msg("!! ĐÃ GỬI DỪNG KHẨN (STOP) — ngắt tốc độ 2 stepper ngay !!")

    def _discover(self):
        targets = {"255.255.255.255"}
        try:
            targets.add(socket.gethostbyname("robot-esp32s3.local"))
        except OSError:
            pass
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.connect(("8.8.8.8", 80))
                ip = s.getsockname()[0]
            finally:
                s.close()
            if ip and not ip.startswith("127."):
                targets.add(ip.rsplit(".", 1)[0] + ".255")
        except OSError:
            pass
        self._discover_until = time.time() + 6.0
        self._msg("Đang tìm ESP32 trên Wi-Fi (PING broadcast :4210)...")
        self._ping_loop()

    def _ping_loop(self):
        if self.closed:
            return
        if time.time() > self._discover_until:
            return
        for t in {"255.255.255.255"}:
            try:
                self.sock.sendto(b"PING\n", (t, CMD_PORT))
            except OSError:
                pass
        try:
            ip = socket.gethostbyname("robot-esp32s3.local")
            self.sock.sendto(b"PING\n", (ip, CMD_PORT))
        except OSError:
            pass
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                s.connect(("8.8.8.8", 80))
                local = s.getsockname()[0]
            finally:
                s.close()
            if local and not local.startswith("127."):
                self.sock.sendto(b"PING\n", (local.rsplit(".", 1)[0] + ".255", CMD_PORT))
        except OSError:
            pass
        self.root.after(700, self._ping_loop)

    def _connect(self):
        ip = self.ip_var.get().strip()
        if not ip:
            self._msg("Nhập IP ESP32 (xem Serial Monitor 115200) hoặc bấm [Tìm ESP32].")
            return
        self.esp_ip = ip
        self._send("PING")
        self._msg(f"Đã gửi PING tới {ip}:{CMD_PORT} — chờ telemetry...")

    def _send(self, cmd):
        if not self.esp_ip:
            self._msg("Chưa kết nối ESP32 — bấm [Tìm ESP32] hoặc nhập IP rồi bấm [Kết nối].")
            return False
        try:
            self.sock.sendto((cmd + "\n").encode("ascii"), (self.esp_ip, CMD_PORT))
            return True
        except OSError as exc:
            self._msg(f"Lỗi gửi UDP: {exc}")
            return False

    def _start_capture(self, cmd, which, expected):
        if self.waiting is not None or self.pcap_phase != 0:
            self._msg("Đang có phép đo khác chạy — chờ xong rồi bấm lại.")
            return
        if not self.tel:
            self._msg("Chưa có telemetry từ ESP32 — kiểm tra kết nối trước.")
            return
        self._send(cmd)
        self.waiting = which
        self.waiting_since = time.time()
        self.waiting_seen = False
        self._refresh_capture_buttons()
        if which == "bias":
            self._msg("Đã gửi lấy bias — giữ xe im 3 giây (không chạm) rồi kiểm tra.")
        elif which == "zero_roll":
            self._msg("Đã gửi Zero Roll — giữ xe im trên sàn phẳng 2 giây.")
        elif which == "kff":
            self._msg("Đã gửi đo K_ff — giữ/đỡ xe, thân sẽ nghiêng phải rồi tự về h=0.50/0.50.")
        else:
            self._msg("Đã gửi phép đo.")

    # ---- IMU ----
    def _toggle_swap(self):
        cur = int(round(self.tel.get("swap", 0.0)))
        self._send(f"IMUSWAP {0 if cur else 1}")

    def _toggle_sign(self, key):
        t = self.tel
        gx = int(round(t.get("gySx", 1.0))); gy = int(round(t.get("gySy", 1.0))); gz = int(round(t.get("gySz", 1.0)))
        ax = int(round(t.get("acSx", 1.0))); ay = int(round(t.get("acSy", 1.0))); az = int(round(t.get("acSz", 1.0)))
        if key in ("gyX", "gyY", "gyZ"):
            if key == "gyX": gx = -gx
            elif key == "gyY": gy = -gy
            else: gz = -gz
            self._send(f"GYS {gx} {gy} {gz}")
        else:
            if key == "acX": ax = -ax
            elif key == "acY": ay = -ay
            else: az = -az
            self._send(f"ACS {ax} {ay} {az}")

    # ---- wheels ----
    def _wheel(self, cmd):
        if self._send(cmd):
            if cmd == "WHEEL STOP":
                self._msg("Đã dừng 2 bánh.")
            elif cmd == "SPIN360":
                self._msg("Đang test 360° — quan sát mỗi bánh quay đúng 1 vòng.")
            elif cmd == "RAMP":
                self._msg("Đang test ramp ±12 rad/s @45 rad/s² (~9 s) — bánh phải chạy mượt.")
            elif cmd.startswith("WHEEL TURN"):
                self._msg("Test xoay trái: bánh L quay ngược, bánh R quay tiến.")
            elif cmd.startswith("MICRO"):
                self._msg(f"Đã đổi vi bước thành {cmd} — STEPS_PER_RAD cập nhật ở khung live.")
            else:
                self._msg(f"Đã gửi: {cmd}")

    def _invert_wheel(self, side):
        self._send(f"INV {side}")
        self._send(f"WHEEL {side} 3")
        self._msg(f"Đã đảo chiều bánh {side} và quay lại +3 rad/s — nhìn lại chiều quay.")

    # ---- servo / roll ----
    def _height(self, h):
        if self._send(f"H {h}"):
            self._msg(f"Đã đặt h={h} (cả 2 chân).")

    def _trim(self, side, delta):
        if self._send(f"TRIM {side} {delta}"):
            self._msg(f"Đã chỉnh SERVO_{side}_TRIM {delta:+d}°.")

    def _pitch_level(self, lvl):
        h = ("0.20", "0.50", "0.80")[lvl]
        if self._send(f"PITCHLEVEL {h}"):
            self._msg(f"Đã đặt h={h} cho mức {('LOW', 'MID', 'HIGH')[lvl]}.")

    def _press_pitch_measure(self):
        if self.waiting is not None or self.pcap_phase != 0:
            self._msg("Đang có phép đo khác chạy — chờ xong rồi bấm lại.")
            return
        if not self.tel:
            self._msg("Chưa có telemetry từ ESP32 — kiểm tra kết nối trước.")
            return
        if int(round(self.tel.get("calibState", 0))) != 0:
            self._msg("ESP32 đang chạy phép đo khác — chờ xong.")
            return
        self.pcap_phase = 1
        self.pcap_t0 = time.time()
        self.lbl_pcap.configure(text="Đếm ngược 2.0 s — giữ im / thả tay ngay...")
        self._refresh_capture_buttons()
        self._msg("Chuẩn bị đo pitch: 2 s đếm ngược → tự động lấy trung bình 2 s.")

    # ---- export ----
    def _build_config_text(self):
        t = self.tel

        def f(v, nd=5):
            return f"{float(v):.{nd}f}f"

        L = []
        L.append("// robot_config.h — sinh boi calib_pc.py (Calib_Robot8.ino + calib_pc.py)")
        L.append(f"// {time.strftime('%Y-%m-%d %H:%M:%S')}")
        L.append("#pragma once")
        L.append("")
        L.append("// --- IMU GY-6500 (SPI) ---")
        L.append(f"#define GYRO_BIAS_X  {f(t.get('bx', 0.0))}")
        L.append(f"#define GYRO_BIAS_Y  {f(t.get('by', 0.0))}")
        L.append(f"#define GYRO_BIAS_Z  {f(t.get('bz', 0.0))}")
        L.append(f"#define IMU_SWAP_XY  {'true' if int(round(t.get('swap', 0.0))) else 'false'}")
        L.append(f"#define IMU_GYRO_SIGN_X  {int(round(t.get('gySx', 1.0)))}")
        L.append(f"#define IMU_GYRO_SIGN_Y  {int(round(t.get('gySy', 1.0)))}")
        L.append(f"#define IMU_GYRO_SIGN_Z  {int(round(t.get('gySz', 1.0)))}")
        L.append(f"#define IMU_ACC_SIGN_X  {int(round(t.get('acSx', 1.0)))}")
        L.append(f"#define IMU_ACC_SIGN_Y  {int(round(t.get('acSy', 1.0)))}")
        L.append(f"#define IMU_ACC_SIGN_Z  {int(round(t.get('acSz', 1.0)))}")
        L.append("")
        L.append("// --- 2 banh stepper ---")
        L.append(f"#define INVERT_WHEEL_L  {'true' if int(round(t.get('invL', 1.0))) else 'false'}")
        L.append(f"#define INVERT_WHEEL_R  {'true' if int(round(t.get('invR', 1.0))) else 'false'}")
        L.append(f"#define MICROSTEP  {int(round(t.get('micro', 8.0)))}")
        L.append(f"#define STEPS_PER_RAD  {f(t.get('spr', 254.6479), 4)}")
        L.append("")
        L.append("// --- 2 servo chan / roll / K_ff ---")
        L.append(f"#define SERVO_L_TRIM  {f(t.get('trimL', 0.0), 2)}")
        L.append(f"#define SERVO_R_TRIM  {f(t.get('trimR', 5.0), 2)}")
        L.append(f"#define ROLL_OFFSET_RAD  {f(t.get('rollOff', 0.0))}")
        L.append(f"#define K_FF_REAL  {f(t.get('kff', 0.0), 4)}")
        L.append("")
        L.append("// --- 3 diem can bang pitch ---")
        d = RAD2DEG
        L.append(f"#define PITCH_REAL_EQ_LOW_RAD  {f(t.get('eqLow', 0.0))}")
        L.append(f"#define PITCH_REAL_EQ_LOW_DEG  {f(t.get('eqLow', 0.0) * d, 3)}")
        L.append(f"#define PITCH_REAL_EQ_MID_RAD  {f(t.get('eqMid', 0.0))}")
        L.append(f"#define PITCH_REAL_EQ_MID_DEG  {f(t.get('eqMid', 0.0) * d, 3)}")
        L.append(f"#define PITCH_REAL_EQ_HIGH_RAD  {f(t.get('eqHigh', 0.0))}")
        L.append(f"#define PITCH_REAL_EQ_HIGH_DEG  {f(t.get('eqHigh', 0.0) * d, 3)}")
        return "\n".join(L) + "\n"

    def _export_config(self):
        txt = self._build_config_text()
        try:
            with open(CFG_PATH, "w", encoding="utf-8") as fh:
                fh.write(txt)
            self.txt_cfg.delete("1.0", "end")
            self.txt_cfg.insert("1.0", txt)
            self._msg(f"Đã ghi {CFG_PATH}")
        except OSError as exc:
            self._msg(f"Ghi file lỗi: {exc}")
        print(txt)

    def _copy_config(self):
        txt = self._build_config_text()
        self.root.clipboard_clear()
        self.root.clipboard_append(txt)
        self._msg("Đã copy robot_config.h vào clipboard.")

    def _on_close(self):
        self.closed = True
        try:
            self._send("STOP")
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def main():
    root = tk.Tk()
    app = App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
