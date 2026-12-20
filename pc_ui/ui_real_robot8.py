"""ui_real_robot8.py — PC (Tkinter) điều khiển robot8 thật qua Wi-Fi UDP (firmware Robot8_ESP32_RL.ino).

Chạy:  python pc_ui/ui_real_robot8.py  (từ thư mục gốc repo)

- ESP32 chạy RL onboard 100 Hz (14 obs / 2 action + 3 vòng ngoài).
- PC gửi lệnh UDP :4210 (gói C liên tục ~25 Hz + ARM/DISARM/DRY/REZERO), nhận telemetry 20 Hz + MSG.
- Space = DISARM (ép robot về DISARMED, dừng bánh, chân về 0.50).
- TAY CẦM (dùng lại xbox_ctrl.py + xbox_config.json đã calib bằng xbox_calib.py):
    cần TIẾN/LÙI (vx)  -> v_user = giá trị cần × Drive Speed
    cần XOAY (yaw)      -> wz_user = giá trị cần × Turn Speed
    cần CHIỀU CAO (h)   -> Height h = 0.50 + 0.30 × cần (chỉ khi đẩy khỏi vùng chết)
    cần NGHIÊNG (roll)  -> Cmd Roll = 10° × cần (chỉ khi đẩy khỏi vùng chết)
    nút "jump"          -> ARM        nút "stop" -> DISARM
    nút vx_sens_up/down -> Drive Speed ±0.02 ; yaw_sens_up/down -> Turn Speed ±0.05
  (Tay cầm RAW ESP32 dùng đúng mapping A2/A3/A6/A1 + B9.1/B9.0/B8.3/B8.2/B8.1/B8.0 trong xbox_config.json;
   Xbox XInput dùng map mặc định LY/LX/RY/RX + A/B/RB/LB. Nút "Hiệu chuẩn tay cầm" mở xbox_calib.py.)
"""
import os
import socket
import subprocess
import sys
import time
import tkinter as tk
from tkinter import ttk

try:
    import xbox_ctrl as XB
except Exception:
    XB = None

BASE = os.path.dirname(os.path.abspath(__file__))
CMD_PORT = 4210
LISTEN_PORT = 4211
RAD2DEG = 57.29577951308232

STATE_NAMES = {0: "DISARMED", 1: "DRY_RUN", 2: "ARMED", 3: "TILT_STOP"}
STATE_COLORS = {0: "#555555", 1: "#1565c0", 2: "#1b5e20", 3: "#b71c1c"}

# Thứ tự field (sau chữ 'T') trong telemetry của Robot8_ESP32_RL.ino:
TEL_NAMES = [
    "state", "loop_us", "loop_max_us",
    "pitch_raw_deg", "pitch_rl_deg", "pitch_err_deg",
    "roll_raw_deg", "roll_meas_deg", "cmd_roll_deg",
    "legL", "legR", "wL", "wR", "aL", "aR",
    "x_err_cm", "i_pitch_deg", "i_roll", "cmd_pitch_deg", "cmd_wz",
    "v_step", "w_cmdL", "w_cmdR", "yaw_deg",
    "dry", "hold_pos", "roll_level", "h_cmd", "reason", "rezero",
    "bx", "by", "bz", "gate",
]

BG = "#ececec"
WHITE = "#ffffff"
F_TITLE = ("Segoe UI", 13, "bold")
F_H = ("Segoe UI", 11, "bold")
F_N = ("Segoe UI", 10)
F_MONO = ("Consolas", 10)
F_BIG = ("Consolas", 15, "bold")


class App:
    def __init__(self, root):
        self.root = root
        root.title("Robot8 REAL — RL onboard 100 Hz (Wi-Fi UDP)")
        root.geometry("1260x790")
        root.minsize(1080, 700)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self._on_close)

        self.closed = False
        self.esp_ip = None
        self.tel = {}
        self.last_rx = 0.0
        self._tele_times = []
        self.udp_hz = 0.0
        self._discover_until = 0.0
        self._last_ctrl_send = 0.0
        self._last_hello = 0.0
        self.last_state = 0

        # điều khiển từ UI
        self.hold_v = 0
        self.hold_y = 0
        self.v_target = tk.DoubleVar(value=0.20)     # 0.10-0.30 m/s
        self.wz_target = tk.DoubleVar(value=0.80)    # 0.5-1.5 rad/s
        self.h_var = tk.DoubleVar(value=0.50)        # 0.20-0.80
        self.roll_var = tk.DoubleVar(value=0.0)      # -10..+10 deg
        self.hold_pos = tk.BooleanVar(value=True)
        self.roll_level = tk.BooleanVar(value=False)
        # S4: tinh chinh live BalanceFirstDriveController (gui lenh TUNE)
        self.max_pitch = tk.DoubleVar(value=6.0)     # deg, 4.0-11.5 (mac dinh an toan 6.0)
        self.kp_v = tk.DoubleVar(value=0.30)         # 0.10-0.45 (kp_v_drive)
        self.ki_v_drive = tk.DoubleVar(value=0.22)   # 0.0-0.40
        self._last_tune_t = 0.0
        self._last_tune_vals = None
        self.dry_var = tk.BooleanVar(value=False)
        self.ip_var = tk.StringVar(value="")

        # joystick
        self.pad = None
        self.pad_map = None
        self.pad_kind = ""
        self._pad_prev = set()
        self._pad_try_t = 0.0
        self.joy_v = 0.0
        self.joy_wz = 0.0
        self.joy_h = 0.0
        self.joy_roll = 0.0
        self._calib_proc = None

        # đích điều khiển: "REAL" (ESP32 thật) hoặc "MUJOCO" (sim_bridge_robot8.py)
        self.target = "REAL"
        self._target_ip = None
        self._real_ip = ""
        self._bridge_proc = None
        self._saved_flags = (True, False)
        self._bridge_path = os.path.join(BASE, "sim_bridge_robot8.py")
        self._focus_attempts = 0
        self._focus_next_t = 0.0

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        try:
            self.sock.bind(("", LISTEN_PORT))
        except OSError as exc:
            print("Khong bind UDP", LISTEN_PORT, exc)
        self.sock.setblocking(False)

        self._build_ui()
        root.bind("<space>", lambda e: self._disarm())
        root.bind("<F2>", lambda e: self._toggle_target())
        root.bind_class("Button", "<space>", lambda e: (self._disarm(), "break")[1])
        root.bind_class("Entry", "<space>", lambda e: (self._disarm(), "break")[1])
        for k, s in (("w", +1), ("Up", +1), ("s", -1), ("Down", -1)):
            root.bind(f"<KeyPress-{k}>", lambda e, ss=s: self._set_hold_v(ss))
            root.bind(f"<KeyRelease-{k}>", lambda e: self._set_hold_v(0))
        for k, s in (("a", +1), ("Left", +1), ("d", -1), ("Right", -1)):
            root.bind(f"<KeyPress-{k}>", lambda e, ss=s: self._set_hold_y(ss))
            root.bind(f"<KeyRelease-{k}>", lambda e: self._set_hold_y(0))
        root.after(40, self._tick)
        root.after(900, self._discover)
        root.after(300, self._open_pad)

    # ============================================================= UI ======
    def _btn(self, parent, text, cmd, bold=False, bg=None, fg=None, size=10, padx=8, pady=3):
        kw = dict(text=text, command=cmd, font=("Segoe UI", size, "bold" if bold else "normal"),
                  padx=padx, pady=pady)
        if bg:
            kw["bg"] = bg
        if fg:
            kw["fg"] = fg
        return tk.Button(parent, **kw)

    def _build_ui(self):
        root = self.root
        # ---------- top bar ----------
        top = tk.Frame(root, bg=BG)
        top.pack(fill="x", padx=8, pady=6)
        r1 = tk.Frame(top, bg=BG)
        r1.pack(fill="x")
        tk.Label(r1, text="ROBOT8 REAL", bg=BG, font=F_TITLE).pack(side="left")
        self.btn_target = self._btn(r1, "Đích: NGOÀI ĐỜI (F2 đổi)", self._toggle_target,
                                    bold=True, bg="#ffe08a", size=10)
        self.btn_target.pack(side="left", padx=(8, 0))
        self.btn_open_sim = self._btn(r1, "▶ MỞ MUJOCO (hiện robot)", self._open_sim,
                                      bold=True, bg="#c8e6c9", size=10)
        self.btn_open_sim.pack(side="left", padx=(4, 0))
        tk.Label(r1, text="  ESP32 IP:", bg=BG, font=F_H).pack(side="left", padx=(14, 0))
        ent = tk.Entry(r1, textvariable=self.ip_var, width=18, font=("Consolas", 11))
        ent.pack(side="left", padx=4)
        ent.bind("<Return>", lambda e: self._connect())
        self.ent_ip = ent
        self.btn_connect = self._btn(r1, "Kết nối", self._connect)
        self.btn_connect.pack(side="left", padx=2)
        self.btn_discover = self._btn(r1, "Tìm ESP32", self._discover)
        self.btn_discover.pack(side="left", padx=2)
        self.lbl_status = tk.Label(top, text="Chưa kết nối", bg=BG, fg="#555",
                                   font=F_N, anchor="w")
        self.lbl_status.pack(fill="x")

        # ---------- ARM / DISARM / state / safety ----------
        ctl = tk.Frame(root, bg=WHITE, relief="groove", bd=2)
        ctl.pack(fill="x", padx=8, pady=3)
        r = tk.Frame(ctl, bg=WHITE)
        r.pack(fill="x", padx=8, pady=6)
        self.btn_arm = self._btn(r, "ARM", self._arm, bold=True, bg="#2e7d32", fg="white", size=14, padx=18, pady=8)
        self.btn_arm.pack(side="left")
        self.btn_disarm = self._btn(r, "DISARM (Space)", self._disarm, bold=True, bg="#c62828", fg="white", size=14, padx=18, pady=8)
        self.btn_disarm.pack(side="left", padx=6)
        self.lbl_state = tk.Label(r, text="DISARMED", bg=WHITE, fg="#555",
                                  font=("Segoe UI", 16, "bold"))
        self.lbl_state.pack(side="left", padx=14)
        self.chk_dry = tk.Checkbutton(r, text="DRY RUN (Tắt bánh test chiều RL)",
                                      variable=self.dry_var, bg=WHITE, font=F_H,
                                      command=self._on_dry)
        self.chk_dry.pack(side="left", padx=6)
        self.btn_rezero = self._btn(r, "Re-zero Gyro", self._rezero)
        self.btn_rezero.pack(side="left", padx=6)

        # ---------- joystick row ----------
        joy = tk.Frame(root, bg=WHITE, relief="groove", bd=2)
        joy.pack(fill="x", padx=8, pady=2)
        jr = tk.Frame(joy, bg=WHITE)
        jr.pack(fill="x", padx=8, pady=3)
        tk.Label(jr, text="Tay cầm:", bg=WHITE, font=F_H).pack(side="left")
        self.lbl_pad = tk.Label(jr, text="chưa dò tay cầm...", bg=WHITE, fg="#444",
                                font=F_MONO, anchor="w")
        self.lbl_pad.pack(side="left", padx=8)
        self._btn(jr, "Hiệu chuẩn tay cầm (xbox_calib.py)", self._launch_calib).pack(side="right", padx=2)
        self._btn(jr, "Dò lại tay cầm", self._open_pad).pack(side="right", padx=2)

        # ---------- motion controls ----------
        mot = tk.Frame(root, bg=WHITE, relief="groove", bd=2)
        mot.pack(fill="x", padx=8, pady=3)
        r = tk.Frame(mot, bg=WHITE)
        r.pack(fill="x", padx=8, pady=4)
        for txt, kind, s, col in (("▲ TIẾN (W)", "v", +1, "#d8f0d8"),
                                  ("▼ LÙI (S)", "v", -1, "#f0d8d8"),
                                  ("◀ XOAY TRÁI (A)", "y", +1, "#d8e4f0"),
                                  ("▶ XOAY PHẢI (D)", "y", -1, "#d8e4f0")):
            b = tk.Button(r, text=txt, width=15, font=("Segoe UI", 10, "bold"), bg=col)
            b.pack(side="left", padx=2)
            if kind == "v":
                b.bind("<ButtonPress-1>", lambda ev, ss=s: self._set_hold_v(ss))
                b.bind("<ButtonRelease-1>", lambda ev: self._set_hold_v(0))
            else:
                b.bind("<ButtonPress-1>", lambda ev, ss=s: self._set_hold_y(ss))
                b.bind("<ButtonRelease-1>", lambda ev: self._set_hold_y(0))
        tk.Label(r, text="  (thả tay / thả phím = 0)", bg=WHITE, fg="#666",
                 font=("Segoe UI", 9)).pack(side="left")

        r = tk.Frame(mot, bg=WHITE)
        r.pack(fill="x", padx=8, pady=2)
        tk.Label(r, text="Drive Speed:", bg=WHITE, font=F_H).pack(side="left")
        ttk.Scale(r, from_=0.10, to=0.30, orient="horizontal", length=130,
                  variable=self.v_target).pack(side="left", padx=3)
        self.lbl_v = tk.Label(r, text="0.20 m/s", bg=WHITE, font=F_MONO, width=9)
        self.lbl_v.pack(side="left")
        tk.Label(r, text="Turn Speed:", bg=WHITE, font=F_H).pack(side="left", padx=(8, 0))
        ttk.Scale(r, from_=0.5, to=1.5, orient="horizontal", length=110,
                  variable=self.wz_target).pack(side="left", padx=3)
        self.lbl_wz = tk.Label(r, text="0.80 rad/s", bg=WHITE, font=F_MONO, width=11)
        self.lbl_wz.pack(side="left")

        r = tk.Frame(mot, bg=WHITE)
        r.pack(fill="x", padx=8, pady=2)
        tk.Label(r, text="Height h:", bg=WHITE, font=F_H).pack(side="left")
        ttk.Scale(r, from_=0.20, to=0.80, orient="horizontal", length=160,
                  variable=self.h_var).pack(side="left", padx=3)
        self.lbl_h = tk.Label(r, text="0.50", bg=WHITE, font=F_MONO, width=5)
        self.lbl_h.pack(side="left")
        tk.Label(r, text="Cmd Roll:", bg=WHITE, font=F_H).pack(side="left", padx=(8, 0))
        ttk.Scale(r, from_=-10.0, to=10.0, orient="horizontal", length=130,
                  variable=self.roll_var).pack(side="left", padx=3)
        self.lbl_roll = tk.Label(r, text="+0.0°", bg=WHITE, font=F_MONO, width=6)
        self.lbl_roll.pack(side="left")
        self._btn(r, "0°", self._roll_zero).pack(side="left", padx=3)

        r = tk.Frame(mot, bg=WHITE)
        r.pack(fill="x", padx=8, pady=2)
        tk.Checkbutton(r, text="Hold Pos (BalanceFirst)", variable=self.hold_pos, bg=WHITE,
                       font=F_H).pack(side="left", padx=4)
        tk.Checkbutton(r, text="Roll Leveling (PD+I)", variable=self.roll_level, bg=WHITE,
                       font=F_H).pack(side="left", padx=4)
        tk.Label(r, text="  mặc định: Hold Pos BẬT, Roll Leveling TẮT", bg=WHITE, fg="#666",
                 font=("Segoe UI", 9)).pack(side="left")

        # S4: tinh chinh live BalanceFirstDriveController
        r = tk.Frame(mot, bg=WHITE)
        r.pack(fill="x", padx=8, pady=2)
        tk.Label(r, text="max_pitch:", bg=WHITE, font=F_H).pack(side="left")
        ttk.Scale(r, from_=4.0, to=11.5, orient="horizontal", length=120,
                  variable=self.max_pitch).pack(side="left", padx=3)
        self.lbl_max_pitch = tk.Label(r, text="6.0°", bg=WHITE, font=F_MONO, width=6)
        self.lbl_max_pitch.pack(side="left")
        tk.Label(r, text="kp_v (lái):", bg=WHITE, font=F_H).pack(side="left", padx=(10, 0))
        ttk.Scale(r, from_=0.10, to=0.45, orient="horizontal", length=120,
                  variable=self.kp_v).pack(side="left", padx=3)
        self.lbl_kp_v = tk.Label(r, text="0.300", bg=WHITE, font=F_MONO, width=6)
        self.lbl_kp_v.pack(side="left")
        tk.Label(r, text="ki_v_drive:", bg=WHITE, font=F_H).pack(side="left", padx=(10, 0))
        ttk.Scale(r, from_=0.0, to=0.40, orient="horizontal", length=120,
                  variable=self.ki_v_drive).pack(side="left", padx=3)
        self.lbl_ki_v = tk.Label(r, text="0.220", bg=WHITE, font=F_MONO, width=6)
        self.lbl_ki_v.pack(side="left")
        tk.Label(r, text="  (gửi TUNE → BalanceFirstDriveController)", bg=WHITE, fg="#666",
                 font=("Segoe UI", 9)).pack(side="left")

        # ---------- HUD ----------
        hud = tk.Frame(root, bg="#ffffff", relief="groove", bd=2)
        hud.pack(fill="both", expand=True, padx=8, pady=3)
        big = tk.Frame(hud, bg=WHITE)
        big.pack(fill="x", padx=6, pady=4)
        self.hud = {}

        def field(parent, key, title, font=F_BIG):
            f = tk.Frame(parent, bg=WHITE)
            f.pack(side="left", padx=8)
            tk.Label(f, text=title, bg=WHITE, fg="#666", font=("Segoe UI", 9)).pack(anchor="w")
            v = tk.Label(f, text="--", bg=WHITE, fg="#000", font=font)
            v.pack(anchor="w")
            self.hud[key] = v

        field(big, "pitch_raw", "PITCH RAW (°)")
        field(big, "pitch_err", "PITCH ERR (°)")
        field(big, "roll", "ROLL (°)")
        field(big, "legs", "LEG L / R")
        field(big, "wheels", "w_L / w_R (rad/s)")
        field(big, "actions", "a_L / a_R")
        big2 = tk.Frame(hud, bg=WHITE)
        big2.pack(fill="x", padx=6, pady=(0, 2))
        field(big2, "cmd_pitch", "CMD_PITCH (°)")
        field(big2, "i_pitch", "i_pitch (°)")
        field(big2, "gate", "GATE (0-1)")
        self.hud_txt = tk.Label(hud, text="", bg=WHITE, fg="#222", justify="left",
                                anchor="w", font=F_MONO)
        self.hud_txt.pack(fill="x", padx=8, pady=(2, 6))

        self.lbl_msg = tk.Label(root, text="", bg=BG, fg="#0a5a00", font=("Segoe UI", 10),
                                anchor="w")
        self.lbl_msg.pack(fill="x", padx=10, pady=(0, 6))

    def _msg(self, t):
        try:
            self.lbl_msg.configure(text=t)
        except tk.TclError:
            pass

    # ============================================================ actions ===
    def _recompute_targets(self):
        try:
            self.lbl_v.configure(text=f"{self.v_target.get():.2f} m/s")
            self.lbl_wz.configure(text=f"{self.wz_target.get():.2f} rad/s")
            self.lbl_h.configure(text=f"{self.h_var.get():.2f}")
            self.lbl_roll.configure(text=f"{self.roll_var.get():+.1f}°")
            self.lbl_max_pitch.configure(text=f"{self.max_pitch.get():.1f}°")
            self.lbl_kp_v.configure(text=f"{self.kp_v.get():.3f}")
            self.lbl_ki_v.configure(text=f"{self.ki_v_drive.get():.3f}")
        except tk.TclError:
            pass

    def _arm(self):
        self._send("ARM")
        self._msg("Đã gửi ARM — robot kiểm tra điều kiện (|pitch_err|<8°, |roll|<12°) mới vào ARMED.")

    def _disarm(self):
        self._send("DISARM")
        self._msg("Đã gửi DISARM (dừng bánh, chân về 0.50).")

    def _on_dry(self):
        if self.last_state == 0:
            self._send(f"DRY {1 if self.dry_var.get() else 0}")
            self._msg(f"DRY = {1 if self.dry_var.get() else 0}")
        else:
            self.dry_var.set(bool(int(round(self.tel.get('dry', 0.0)))))
            self._msg("DRY chỉ đổi được khi DISARMED.")

    def _rezero(self):
        if self.last_state == 0:
            self._send("REZERO")
            self._msg("Đang re-zero gyro — giữ xe thật im 3 s (chỉ khi DISARMED).")
        else:
            self._msg("Re-zero chỉ khi DISARMED.")

    def _roll_zero(self):
        self.roll_var.set(0.0)
        self._recompute_targets()

    def _typing_in_entry(self):
        try:
            return isinstance(self.root.focus_get(), (tk.Entry, ttk.Entry, ttk.Combobox))
        except tk.TclError:
            return False

    def _set_hold_v(self, s):
        if self._typing_in_entry():
            return
        self.hold_v = s

    def _set_hold_y(self, s):
        if self._typing_in_entry():
            return
        self.hold_y = s

    # ===================================================== đích REAL/MUJOCO =
    def _toggle_target(self):
        self._set_target("MUJOCO" if self.target == "REAL" else "REAL")
        if self.target == "MUJOCO":
            self._focus_attempts = 24
            self._focus_next_t = 0.0

    def _spawn_bridge(self):
        env = dict(os.environ)
        env["PYTHONIOENCODING"] = "utf-8"
        try:
            self._bridge_proc = subprocess.Popen(
                [sys.executable, "-X", "utf8", self._bridge_path], cwd=BASE, env=env)
            return True
        except Exception as exc:
            self._bridge_proc = None
            self._msg(f"Không mở được sim_bridge_robot8.py: {exc}")
            return False

    def _open_sim(self):
        """Nút '▶ MỞ MUJOCO (hiện robot)': mở/cửa sổ MuJoCo 3D và đưa nó lên trước."""
        if self.target != "MUJOCO":
            self._set_target("MUJOCO")
        elif self._bridge_proc is None or self._bridge_proc.poll() is not None:
            self._stop_bridge()
            self._bridge_proc = None
            if not self._spawn_bridge():
                return
            self._msg("Đang mở lại cửa sổ MuJoCo...")
        else:
            self._msg("MuJoCo đang chạy — đang đưa cửa sổ 3D ra trước...")
        self._focus_attempts = 24
        self._focus_next_t = 0.0

    def _focus_mujoco_window(self):
        """Đưa cửa sổ MuJoCo lên trước (tìm theo PID bridge hoặc tiêu đề chứa 'MuJoCo')."""
        try:
            import ctypes
            from ctypes import wintypes
            user32 = ctypes.WinDLL("user32")
            pid = self._bridge_proc.pid if self._bridge_proc is not None else None
            found = []
            EnumProc = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)

            def cb(hwnd, lparam):
                try:
                    if not user32.IsWindowVisible(hwnd):
                        return True
                    ok = False
                    if pid is not None:
                        wpid = wintypes.DWORD(0)
                        user32.GetWindowThreadProcessId(hwnd, ctypes.byref(wpid))
                        ok = (wpid.value == pid)
                    if not ok:
                        n = user32.GetWindowTextLengthW(hwnd)
                        if n > 0:
                            buf = ctypes.create_unicode_buffer(n + 1)
                            user32.GetWindowTextW(hwnd, buf, n + 1)
                            ok = ("mujoco" in buf.value.lower())
                    if ok:
                        found.append(hwnd)
                        return False
                except Exception:
                    pass
                return True

            user32.EnumWindows(EnumProc(cb), 0)
            if found:
                hwnd = found[0]
                user32.ShowWindow(hwnd, 9)          # SW_RESTORE
                user32.SetForegroundWindow(hwnd)
                user32.BringWindowToTop(hwnd)
                return True
        except Exception:
            pass
        return False

    def _stop_bridge(self):
        p = self._bridge_proc
        self._bridge_proc = None
        if p is not None:
            try:
                if p.poll() is None:
                    p.terminate()
                try:
                    p.wait(timeout=2.0)
                except Exception:
                    p.kill()
            except Exception:
                pass

    def _set_target_widgets(self):
        sim = (self.target == "MUJOCO")
        try:
            self.btn_target.configure(text=("Đích: MUJOCO  (F2 đổi)" if sim
                                            else "Đích: NGOÀI ĐỜI  (F2 đổi)"))
            self.ent_ip.configure(state="disabled" if sim else "normal")
            self.btn_connect.configure(state="disabled" if sim else "normal")
            self.btn_discover.configure(state="disabled" if sim else "normal")
            st = int(round(self.tel.get("state", 0))) if self.tel else 0
            self.chk_dry.configure(
                state="disabled" if (sim or st != 0) else "normal")
        except tk.TclError:
            pass

    def _set_target(self, which):
        if which == self.target:
            return
        if which == "MUJOCO":
            # an toàn robot thật: gửi DISARM trước khi rời đích REAL
            if self.esp_ip and self.target == "REAL":
                for c in ("DISARM", "DRY 0"):
                    try:
                        self.sock.sendto((c + "\n").encode("ascii"), (self.esp_ip, CMD_PORT))
                    except OSError:
                        pass
            self._real_ip = self.ip_var.get().strip() or (self.esp_ip or "")
            self._saved_flags = (bool(self.hold_pos.get()), bool(self.roll_level.get()))
            if self._bridge_proc is None or self._bridge_proc.poll() is not None:
                if not self._spawn_bridge():
                    return
            self.target = "MUJOCO"
            self.esp_ip = "127.0.0.1"
            self._target_ip = "127.0.0.1"
            self.ip_var.set("127.0.0.1")
            self.tel = {}
            self.last_rx = 0.0
            self._tele_times = []
            self.hold_pos.set(True)
            self.roll_level.set(True)
            self.dry_var.set(False)
            self._set_target_widgets()
            self._msg("Đích: MUJOCO — cửa sổ 3D mở; Hold Pos & Roll Leveling bật sẵn. "
                      "Bấm ARM để chạy (hoặc không cần ARM mà chỉ xem). F2 để quay về REAL.")
        else:  # REAL
            self._stop_bridge()
            self.target = "REAL"
            self.esp_ip = self._real_ip or None
            self._target_ip = None
            self.ip_var.set(self._real_ip or "")
            self.tel = {}
            self.last_rx = 0.0
            self._tele_times = []
            self.hold_pos.set(self._saved_flags[0])
            self.roll_level.set(self._saved_flags[1])
            self._set_target_widgets()
            self._msg("Đích: NGOÀI ĐỜI (REAL) — nhập IP ESP32 (hoặc Tìm ESP32) rồi Kết nối. "
                      "(Robot thật đã được gửi DISARM khi rời đích.)")

    def _connect(self):
        if self.target == "MUJOCO":
            self._msg("Đang ở đích MUJOCO — bấm F2 để quay về REAL trước.")
            return
        ip = self.ip_var.get().strip()
        if not ip:
            self._msg("Nhập IP ESP32 (xem Serial Monitor 115200) hoặc bấm Tìm ESP32.")
            return
        try:
            resolved = socket.gethostbyname(ip)
        except OSError:
            resolved = None
        self.esp_ip = resolved or ip
        self._target_ip = resolved
        if resolved:
            self.ip_var.set(resolved)
        self._send("PING")
        self._msg(f"Đã gửi PING tới {self.esp_ip}:{CMD_PORT}")

    def _discover(self):
        if self.target == "MUJOCO":
            self._msg("Đang ở đích MUJOCO — F2 để quay về REAL rồi bấm Tìm ESP32.")
            return
        self._discover_until = time.time() + 6.0
        self._msg("Đang tìm ESP32 (PING broadcast :4210) — PC cùng Wi-Fi 'thanh'.")
        self._ping_loop()

    def _ping_loop(self):
        if self.closed or time.time() > self._discover_until:
            return
        if self.target == "MUJOCO":
            return
        targets = {"255.255.255.255"}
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
        try:
            targets.add(socket.gethostbyname("robot-esp32s3.local"))
        except OSError:
            pass
        for t in targets:
            try:
                self.sock.sendto(b"PING\n", (t, CMD_PORT))
            except OSError:
                pass
        self.root.after(700, self._ping_loop)

    # ===================================================== joystick ========
    def _pad_status(self, text):
        try:
            self.lbl_pad.configure(text=text)
        except tk.TclError:
            pass

    def _close_pad(self):
        if self.pad is not None:
            try:
                dev = getattr(self.pad, "dev", None)
                if dev is not None:
                    dev.close()
            except Exception:
                pass
        self.pad = None

    def _open_pad(self):
        if XB is None:
            self._pad_status("Không import được xbox_ctrl.py")
            return
        self._close_pad()
        try:
            cfg = XB.load_config()
        except Exception:
            cfg = None
        try:
            pad = XB.open_pad(cfg=cfg)
        except Exception:
            pad = None
        if pad is None:
            self.pad = None
            self.pad_map = None
            self.pad_kind = ""
            self._pad_status("Không thấy tay cầm — cắm USB rồi bấm 'Dò lại tay cầm' (hoặc chạy xbox_scan.py)")
            return
        self.pad = pad
        kind = pad.kind
        self.pad_kind = kind
        if kind == "RAW":
            axes_cfg = (cfg or {}).get("axes") or {}
            self.pad_map = {
                "axes": {k: (str(m.get("axis")), float(m.get("sign", 1.0)))
                         for k, m in axes_cfg.items() if isinstance(m, dict)},
                "buttons": dict((cfg or {}).get("buttons") or {}),
            }
            self._pad_status(f"Tay cầm: RAW '{getattr(pad, 'name', '')}' — map lấy từ xbox_config.json (đã calib)")
        elif kind == "XInput":
            self.pad_map = {
                "axes": {"vx": ("LY", 1.0), "yaw": ("LX", -1.0), "h": ("RY", 1.0), "roll": ("RX", 1.0)},
                "buttons": {"stop": "B", "jump": "A", "vx_sens_up": "RB", "vx_sens_down": "LB"},
            }
            self._pad_status("Tay cầm: Xbox XInput — LY tiến, LX xoay, RY cao, RX nghiêng; A=ARM, B=DISARM, LB/RB=Drive Speed")
        else:
            self.pad_map = {
                "axes": {"vx": ("Y", 1.0), "yaw": ("X", -1.0), "h": ("R", 1.0), "roll": ("Z", 1.0)},
                "buttons": {},
            }
            self._pad_status("Tay cầm: HID — Y tiến, X xoay, R cao, Z nghiêng (ARM/DISARM bằng UI/Space)")
        self._pad_prev = set()

    def _bump_target(self, var, delta, lo, hi):
        try:
            var.set(max(lo, min(hi, float(var.get()) + delta)))
        except tk.TclError:
            pass

    def _launch_calib(self):
        if XB is None:
            self._msg("Không import được xbox_ctrl.py (cần file cạnh ui_real_robot8.py)")
            return
        if self._calib_proc is not None:
            return
        self._close_pad()
        try:
            env = dict(os.environ)
            env["PYTHONIOENCODING"] = "utf-8"
            self._calib_proc = subprocess.Popen(
                [sys.executable, "-X", "utf8", os.path.join(BASE, "xbox_calib.py")],
                cwd=BASE, env=env)
            self._msg("Đã mở xbox_calib.py — hiệu chuẩn tay cầm xong thì ĐÓNG cửa sổ đó để UI tự nạp lại mapping.")
        except Exception as exc:
            self._calib_proc = None
            self._msg(f"Không mở được xbox_calib.py: {exc}")

    def _poll_pad(self, now):
        if self._calib_proc is not None:
            return
        if self.pad is None:
            if now - self._pad_try_t >= 2.0:
                self._pad_try_t = now
                self._open_pad()
            return
        try:
            ax, bt = self.pad.poll()
        except Exception:
            self.pad = None
            return
        m = self.pad_map or {"axes": {}, "buttons": {}}
        amap = m.get("axes", {})
        bmap = m.get("buttons", {})

        def av(name):
            mm = amap.get(name)
            if not mm:
                return 0.0
            v = float(ax.get(mm[0], 0.0)) * float(mm[1])
            if abs(v) < 0.10:
                return 0.0
            return max(-1.0, min(1.0, v))

        self.joy_v = av("vx")
        self.joy_wz = av("yaw")
        self.joy_h = av("h")
        self.joy_roll = av("roll")
        try:
            self.lbl_pad.configure(text=(
                f"Tay cầm ({self.pad_kind}): vx={self.joy_v:+.2f} yaw={self.joy_wz:+.2f} "
                f"h={self.joy_h:+.2f} roll={self.joy_roll:+.2f} | nút: {','.join(sorted(bt)) or '-'}"))
        except tk.TclError:
            pass

        pressed = set(bt) - self._pad_prev
        self._pad_prev = set(bt)
        if bmap.get("stop") in pressed:
            self._disarm()
        if bmap.get("jump") in pressed:
            self._arm()
        if bmap.get("vx_sens_up") in pressed:
            self._bump_target(self.v_target, +0.02, 0.10, 0.30)
        if bmap.get("vx_sens_down") in pressed:
            self._bump_target(self.v_target, -0.02, 0.10, 0.30)
        if bmap.get("yaw_sens_up") in pressed:
            self._bump_target(self.wz_target, +0.05, 0.5, 1.5)
        if bmap.get("yaw_sens_down") in pressed:
            self._bump_target(self.wz_target, -0.05, 0.5, 1.5)

    def _send(self, cmd):
        if not self.esp_ip:
            # thử broadcast nếu chưa có IP? KHÔNG gửi lệnh nguy hiểm; báo
            self._msg("Chưa kết nối ESP32 — bấm Tìm ESP32 hoặc nhập IP.")
            return False
        try:
            self.sock.sendto((cmd + "\n").encode("ascii"), (self.esp_ip, CMD_PORT))
            return True
        except OSError as exc:
            self._msg(f"Lỗi gửi UDP: {exc}")
            return False

    def _send_control(self):
        if not self.esp_ip:
            return
        v_max = float(self.v_target.get())
        w_max = float(self.wz_target.get())
        v = self.hold_v * v_max
        wz = self.hold_y * w_max
        # ưu tiên cần tay cầm khi đẩy khỏi vùng chết; ở giữa thì dùng phím/nút UI
        if abs(self.joy_v) > 0.0:
            v = self.joy_v * v_max
        if abs(self.joy_wz) > 0.0:
            wz = self.joy_wz * w_max
        h = float(self.h_var.get())
        if abs(self.joy_h) > 0.0:
            h = max(0.20, min(0.80, 0.50 + 0.30 * self.joy_h))
            self.h_var.set(h)
        roll_deg = float(self.roll_var.get())
        if abs(self.joy_roll) > 0.0:
            roll_deg = 10.0 * self.joy_roll
            self.roll_var.set(roll_deg)
        roll = roll_deg * 0.017453292519943295
        cmd = f"C,{v:.4f},{wz:.4f},{h:.4f},{roll:.5f},{1 if self.hold_pos.get() else 0},{1 if self.roll_level.get() else 0}"
        try:
            self.sock.sendto((cmd + "\n").encode("ascii"), (self.esp_ip, CMD_PORT))
        except OSError:
            pass
        # S4: tinh chinh live (doi gia tri -> gui ngay; khong doi -> gui lai moi 0.5 s)
        vals = (round(float(self.max_pitch.get()), 2), round(float(self.kp_v.get()), 3),
                round(float(self.ki_v_drive.get()), 3))
        now = time.time()
        if vals != self._last_tune_vals or now - self._last_tune_t >= 0.5:
            self._last_tune_vals = vals
            self._last_tune_t = now
            tune = f"TUNE,{vals[0]:.2f},{vals[1]:.3f},{vals[2]:.3f}"
            try:
                self.sock.sendto((tune + "\n").encode("ascii"), (self.esp_ip, CMD_PORT))
            except OSError:
                pass

    # ========================================================== UDP poll ====
    def _tick(self):
        if self.closed:
            return
        now = time.time()

        # nếu đích MUJOCO mà cửa sổ 3D bị đóng (bridge thoát) -> quay về REAL
        if self.target == "MUJOCO" and self._bridge_proc is not None:
            if self._bridge_proc.poll() is not None:
                self._msg("Cửa sổ MuJoCo đã đóng — chuyển về đích REAL.")
                self._set_target("REAL")

        # joystick: nếu cửa sổ xbox_calib.py vừa đóng thì nạp lại mapping
        if self._calib_proc is not None:
            if self._calib_proc.poll() is not None:
                self._calib_proc = None
                self._open_pad()
                self._msg("Hiệu chuẩn tay cầm xong — đã nạp lại mapping từ xbox_config.json")
        self._poll_pad(now)

        # đưa cửa sổ MuJoCo lên trước trong vài giây sau khi mở (cửa sổ cần thời gian hiện)
        if self._focus_attempts > 0 and now >= self._focus_next_t:
            self._focus_next_t = now + 0.25
            self._focus_attempts -= 1
            if self.target != "MUJOCO":
                self._focus_attempts = 0
            elif self._focus_mujoco_window():
                self._focus_attempts = 0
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
                # chỉ nhận gói từ đích đang chọn (REAL: IP ESP32 ; MUJOCO: 127.0.0.1)
                if self._target_ip and addr[0] != self._target_ip:
                    continue
                if s.startswith("R,"):
                    parts = s.split(",")
                    if len(parts) >= 1 + len(TEL_NAMES):
                        for i, nm in enumerate(TEL_NAMES):
                            try:
                                self.tel[nm] = float(parts[1 + i])
                            except ValueError:
                                self.tel[nm] = 0.0
                        self.last_rx = now
                        self._tele_times.append(now)
                        if self._target_ip is None:
                            self._target_ip = addr[0]
                        if self.esp_ip is None:
                            self.esp_ip = addr[0]
                            self.ip_var.set(addr[0])
                        self._update_hud()
                elif s.startswith("T,"):
                    # telemetry cua Calib_Robot8.ino (37 field) — chi bao trang thai, khong ghi de MSG
                    self._calib_ts = now
                elif s.startswith("MSG,"):
                    self._msg(("MUJOCO: " if self.target == "MUJOCO" else "ESP: ") + s[4:])
                elif s.startswith("PONG,") or s.startswith("HELLO,"):
                    ip = s.split(",", 1)[1].strip()
                    if ip:
                        if self._target_ip is None:
                            self._target_ip = addr[0]
                            self.esp_ip = ip
                            self.ip_var.set(ip)
                        if self.target == "REAL" and self.esp_ip is None:
                            self.esp_ip = ip
                            self.ip_var.set(ip)
        except Exception:
            pass

        # UDP Hz
        cutoff = now - 1.0
        while self._tele_times and self._tele_times[0] < cutoff:
            self._tele_times.pop(0)
        self.udp_hz = float(len(self._tele_times))

        # send control 25 Hz
        if now - self._last_ctrl_send >= 0.04:
            self._last_ctrl_send = now
            self._send_control()

        # status
        if self.target == "MUJOCO":
            if self.tel and (now - self.last_rx) < 2.0:
                self.lbl_status.configure(text="Đích MUJOCO — telemetry 20 Hz OK (cửa sổ 3D đang chạy)", fg="#0a5a00")
            elif self._bridge_proc is None or self._bridge_proc.poll() is not None:
                self.lbl_status.configure(text="Đích MUJOCO — bridge chưa/không chạy", fg="#b00000")
            else:
                self.lbl_status.configure(text="Đích MUJOCO — đang chờ telemetry từ sim_bridge_robot8.py", fg="#555555")
        elif self.esp_ip and self.tel and (now - self.last_rx) < 2.0:
            self.lbl_status.configure(text=f"Đang kết nối ESP32 {self.esp_ip} — telemetry 20 Hz OK",
                                      fg="#0a5a00")
        elif now - getattr(self, "_calib_ts", 0.0) < 2.0:
            self.lbl_status.configure(
                text="ESP32 đang gửi telemetry của firmware Calib (T,...) — cần nạp Robot8_ESP32_RL.ino",
                fg="#b00000")
        elif self.esp_ip:
            self.lbl_status.configure(text=f"ESP32 {self.esp_ip}: chưa có telemetry — kiểm tra Wi-Fi/pin/UDP 4211",
                                      fg="#b00000")
        else:
            self.lbl_status.configure(text="Chưa kết nối — bấm Tìm ESP32 (PC cùng Wi-Fi 'thanh', pass 11111111)",
                                      fg="#555555")

        # enabled/disabled buttons theo state
        st = int(round(self.tel.get("state", 0))) if self.tel else 0
        self.last_state = st
        try:
            self.btn_arm.configure(state="normal" if st == 0 else "disabled")
            self.chk_dry.configure(
                state="disabled" if (self.target == "MUJOCO" or st != 0) else "normal")
            self.btn_rezero.configure(state="normal" if st == 0 else "disabled")
            self.btn_disarm.configure(state="normal" if st != 0 else "disabled")
        except tk.TclError:
            pass

        self._recompute_targets()
        self.root.after(25, self._tick)

    def _update_hud(self):
        t = self.tel
        st = int(round(t.get("state", 0.0)))
        self.lbl_state.configure(text=STATE_NAMES.get(st, str(st)),
                                 fg=STATE_COLORS.get(st, "#000"))
        self.hud["pitch_raw"].configure(text=f"{t.get('pitch_raw_deg', 0):+7.2f}")
        self.hud["pitch_err"].configure(text=f"{t.get('pitch_err_deg', 0):+7.2f}")
        self.hud["roll"].configure(text=f"{t.get('roll_meas_deg', 0):+7.2f}")
        self.hud["legs"].configure(text=f"{t.get('legL', 0):.3f}/{t.get('legR', 0):.3f}")
        self.hud["wheels"].configure(text=f"{t.get('wL', 0):+.2f}/{t.get('wR', 0):+.2f}")
        self.hud["actions"].configure(text=f"{t.get('aL', 0):+.3f}/{t.get('aR', 0):+.3f}")
        self.hud["cmd_pitch"].configure(text=f"{t.get('cmd_pitch_deg', 0):+7.2f}")
        self.hud["i_pitch"].configure(text=f"{t.get('i_pitch_deg', 0):+7.2f}")
        self.hud["gate"].configure(text=f"{t.get('gate', 1.0):.3f}")
        self.hud_txt.configure(text=(
            f"state={STATE_NAMES.get(st, st):<9}  loop_us={t.get('loop_us', 0):6.0f} (max {t.get('loop_max_us', 0):6.0f})  "
            f"UDP={self.udp_hz:4.0f} Hz  dry={int(round(t.get('dry', 0)))}  hold_pos={int(round(t.get('hold_pos', 0)))}  "
            f"roll_level={int(round(t.get('roll_level', 0)))}  rezero={int(round(t.get('rezero', 0)))}\n"
            f"pitch_rl={t.get('pitch_rl_deg', 0):+7.2f}°  roll_raw={t.get('roll_raw_deg', 0):+7.2f}°  "
            f"cmd_roll={t.get('cmd_roll_deg', 0):+6.2f}°  x_err={t.get('x_err_cm', 0):+6.2f} cm  "
            f"i_pitch={t.get('i_pitch_deg', 0):+6.2f}°  i_roll={t.get('i_roll', 0):+.4f}\n"
            f"cmd_pitch={t.get('cmd_pitch_deg', 0):+6.2f}°  cmd_wz={t.get('cmd_wz', 0):+.2f}  "
            f"v_step={t.get('v_step', 0):+.3f} m/s  w_cmd={t.get('w_cmdL', 0):+.2f}/{t.get('w_cmdR', 0):+.2f} rad/s  "
            f"yaw={t.get('yaw_deg', 0):+6.1f}°  h={t.get('h_cmd', 0):.2f}  reason={int(round(t.get('reason', 0)))}\n"
            f"gyro_bias = {t.get('bx', 0):+.5f}, {t.get('by', 0):+.5f}, {t.get('bz', 0):+.5f} rad/s"
        ))

    def _on_close(self):
        self.closed = True
        try:
            self._close_pad()
        except Exception:
            pass
        try:
            if self.target == "REAL":
                self._send("DISARM")
        except Exception:
            pass
        try:
            self._stop_bridge()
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
