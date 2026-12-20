"""ui_sim_inner.py — giao dien lai test 3D cho kien truc lai 14 obs / 2 action (RL 2 banh + 3 vong ngoai).

  python ui_sim_inner.py

Model: best_inner_s3 (mac dinh) / ppo_inner_s3_final / ppo_inner_s2_final.
Dieu khien (nut giu chuot, phim UI, hoac phim trong cua so MuJoCo 3D):
  W / Up = TIEN,  S / Down = LUI,  A / Left = XOAY TRAI,  D / Right = XOAY PHAI,  Space = DUNG KHAN.
  (Trong cua so 3D: phim bam = toggle bat/tat; Space = dung. Trong UI: giu = chay, tha = phanh.)
  Cruise: giu ga tu dong (tha tay ra van chay).
Sliders: Drive Speed 0.10-0.35 m/s, Turn Speed 0.5-1.8 rad/s, Height h 0.20-0.80, Cmd Roll -10..+10 deg.
Checks: Hold Pos (PI), Roll Leveling (PD+I), Spawn Bump 1.8 cm, Push X/Y 2N.
"""
import math
import os
import sys
import time
import tkinter as tk
from tkinter import ttk

import mujoco
import mujoco.viewer
import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE)

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize  # noqa: E402

from controllers_robot8 import clamp  # noqa: E402
from robot8_inner_env import Robot8InnerEnv, interp2d  # noqa: E402

MDIR = os.path.normpath(os.path.join(BASE, "..", "pretrained"))
MODELS = {
    "best_inner_s4": (os.path.join(MDIR, "best_inner_s4.zip"), os.path.join(MDIR, "best_inner_s4_vec.pkl")),
    "ppo_inner_s4_final": (os.path.join(MDIR, "ppo_inner_s4_final.zip"), os.path.join(MDIR, "ppo_inner_s4_final_vec.pkl")),
    "best_inner_s3": (os.path.join(MDIR, "best_inner_s3.zip"), os.path.join(MDIR, "best_inner_s3_vec.pkl")),
    "ppo_inner_s3_final": (os.path.join(MDIR, "ppo_inner_s3_final.zip"), os.path.join(MDIR, "ppo_inner_s3_final_vec.pkl")),
    "ppo_inner_s2_final": (os.path.join(MDIR, "ppo_inner_s2_final.zip"), os.path.join(MDIR, "ppo_inner_s2_final_vec.pkl")),
}
# chi giu model co san trong pretrained/ (repo chi ship best_inner_s4)
MODELS = {k: v for k, v in MODELS.items() if os.path.exists(v[0]) and os.path.exists(v[1])}
if not MODELS:
    MODELS["best_inner_s4"] = (os.path.join(MDIR, "best_inner_s4.zip"), os.path.join(MDIR, "best_inner_s4_vec.pkl"))
KEY_W, KEY_S, KEY_A, KEY_D, KEY_SPACE = 87, 83, 65, 68, 32
KEY_RIGHT, KEY_LEFT, KEY_DOWN, KEY_UP = 262, 263, 264, 265


class _ZeroPitch:
    def __init__(self):
        self.i_pitch = 0.0
        self.x_ref = 0.0

    def reset(self, x_step=0.0):
        self.i_pitch = 0.0
        self.x_ref = float(x_step)

    def step(self, *a, **k):
        return 0.0


class _SymLegs:
    def __init__(self):
        self.i_roll = 0.0

    def reset(self, h=0.5):
        self.i_roll = 0.0

    def step(self, h_cmd, roll_cmd, roll_meas, gyro_x, dt, pitch=0.0, gyro_y=0.0, gyro_z=0.0):
        h = clamp(h_cmd, 0.20, 0.80)
        return h, h


def place_bump(e, side, H=0.018, x_ahead=0.35):
    mp = e.bump_mid[side]
    theta = math.radians(14.0)
    hx, hz = 0.060, 0.010
    zc = H - (hx * math.sin(theta) + hz * math.cos(theta))
    x = float(e.data.qpos[e.root_q] + x_ahead)
    y = 0.086 if side == 0 else -0.086
    e.data.mocap_pos[mp] = [x, y, zc]
    e.data.mocap_quat[mp] = [math.cos(0.5 * theta), 0.0, -math.sin(0.5 * theta), 0.0]


def hide_bumps(e):
    for k in (0, 1):
        e.data.mocap_pos[e.bump_mid[k]] = [0.0, 0.0, -1.0]
        e.data.mocap_quat[e.bump_mid[k]] = [1.0, 0.0, 0.0, 0.0]


# ---------------- chẩn đoán lý do reset (chỉ đọc, không đổi logic vật lý) ----------------
def floor_contact_pairs(e):
    """Danh sách (geom_floor, geom_kia) của các contact chạm sàn gây _bad_floor (bỏ qua bánh xe)."""
    m, d = e.model, e.data
    pairs = []
    for i in range(d.ncon):
        c = d.contact[i]
        for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if a == e.floor_gid and int(m.geom_bodyid[b]) not in (e.wL, e.wR):
                try:
                    nm = m.geom(b).name or ("geom%d" % b)
                except Exception:
                    nm = "geom%d" % b
                pairs.append((m.geom(a).name or "floor", nm))
    return pairs


def classify_reset(e, term, trunc, t_sim):
    """Trả về 1 dòng mô tả lý do reset: t_sim | loại | pitch, pitch_eq, roll, cmd_roll, leg_L, leg_R | floor=(g1,g2)..."""
    R, p, roll, gw, gb = e._read()
    peq = interp2d(e.leg_L, e.leg_R, e.eq_legs, e.eq_pitch)
    vals = ("pitch=%+.2f pitch_eq=%+.2f roll=%+.2f cmd_roll=%+.2f leg_L=%.3f leg_R=%.3f"
            % (math.degrees(p), math.degrees(peq), math.degrees(roll), math.degrees(e.cmd_roll),
               e.leg_L, e.leg_R))
    if not all(math.isfinite(x) for x in (p, roll, peq, e.leg_L, e.leg_R)):
        return "t_sim=%.2f s | NAN | %s" % (t_sim, vals)
    tags = []
    pairs = floor_contact_pairs(e)
    if term:
        if abs(p - peq) > math.radians(40.0):
            tags.append("TERM_PITCH")
        if abs(roll - e.cmd_roll) > math.radians(35.0):
            tags.append("TERM_ROLL")
        if pairs:
            tags.append("TERM_FLOOR")
    if not tags and trunc:
        tags.append("TRUNCATED_TIME_LIMIT")
    if not tags:
        tags.append("UNKNOWN")
    line = "t_sim=%.2f s | %s | %s" % (t_sim, "+".join(tags), vals)
    if "TERM_FLOOR" in tags:
        line += " | floor=" + ",".join("(%s,%s)" % pr for pr in pairs)
    return line


class App:
    def __init__(self, root):
        self.root = root
        root.title("Robot8 inner (14 obs / 2 action)")
        root.geometry("+16+16")
        root.attributes("-topmost", True)
        root.configure(bg="#f4f4f4")
        root.protocol("WM_DELETE_WINDOW", self._on_close)

        self.mode = ("best_inner_s4" if "best_inner_s4" in MODELS else next(iter(MODELS)))
        self.closed = False
        self.pending_switch = False
        self.done_count = 0
        self.t_sim = 0.0                 # tong thoi gian mo phong da chay (s)
        self._ep_reported = False        # da bao ly do term trong episode nay chua
        self._trunc_reported = False     # da bao het-gio luot nay chua
        self.auto_reset = tk.BooleanVar(value=True)   # Auto-reset khi nga (mac dinh BAT)
        self._last_reset_line = "—"
        self.hold_v = 0          # +1 Tien, -1 Lui
        self.hold_y = 0          # +1 Trai, -1 Phai
        self.mode_var = tk.StringVar(value=self.mode)
        self.v_target = tk.DoubleVar(value=0.25)
        self.wz_target = tk.DoubleVar(value=1.0)
        self.h_var = tk.DoubleVar(value=0.50)
        self.roll_var = tk.DoubleVar(value=0.0)
        self.hold_pos = tk.BooleanVar(value=True)
        self.roll_level = tk.BooleanVar(value=True)
        self.spawn_bump = tk.BooleanVar(value=False)
        self.cruise = tk.BooleanVar(value=False)
        self.terrain = tk.BooleanVar(value=False)
        self._zero_pitch = _ZeroPitch()
        self._sym_legs = _SymLegs()
        self._pos_real = None
        self._leg_real = None
        self.obs = None

        self._load(self.mode)
        self._build_ui()
        self._bind_keys()
        root.focus_force()

    # ------------------------------------------------------------ model/env
    def _load(self, mode):
        mp, vp = MODELS[mode]
        self.mode = mode
        terr = ("best_inner_s4" in mode) or ("ppo_inner_s4" in mode)
        self.env = DummyVecEnv([lambda: Robot8InnerEnv(enable_bumps=False, enable_dr=False,
                                                      enable_terrain=terr)])
        self.vn = VecNormalize.load(vp, self.env)
        self.vn.training = False
        self.vn.norm_reward = False
        self.model = PPO.load(mp, device="cpu")
        self.e = self.vn.envs[0]
        self.m = self.e.model
        self.d = self.e.data
        self._pos_real = self.e.pos_ctrl
        self._leg_real = self.e.leg_ctrl
        # UI tang kp_v de ga dap ung nhanh hon; S4: controller co kp_v_drive thay kp_v
        if hasattr(self._pos_real, "kp_v"):
            self._pos_real.kp_v = 0.30
            print(f"[UI-INNER] pos_ctrl.kp_v={self._pos_real.kp_v:.2f}", flush=True)
        elif hasattr(self._pos_real, "kp_v_drive"):
            self._pos_real.kp_v_drive = 0.30
            print(f"[UI-INNER] pos_ctrl.kp_v_drive={self._pos_real.kp_v_drive:.2f} "
                  f"(kp_stand={self._pos_real.kp_v_stand:.2f})", flush=True)
        self.done_count = 0
        print(f"[UI-INNER] load {mode} model={os.path.basename(mp)} terrain_xml={self.e.xml_path[-22:]}", flush=True)
        self.reset_env()

    def reset_env(self):
        obs, _ = self.e.reset()
        self._ep_reported = False
        self._trunc_reported = False
        self.obs = np.asarray(obs, dtype=np.float32).copy()
        e = self.e
        e.next_cmd_step = 10 ** 18
        e.next_noise_step = 10 ** 18
        e.cmd_pitch_noise = 0.0
        e.cmd_v_goal = 0.0
        e.cmd_wz_goal = 0.0
        e.cmd_roll = math.radians(float(self.roll_var.get()))
        e.cmd_h_goal = float(self.h_var.get())
        e.yaw_ctrl.reset(e._yaw())
        self.hold_v = 0
        self.hold_y = 0
        hide_bumps(e)
        if self.spawn_bump.get():
            place_bump(e, 0, 0.018)
        self._apply_terrain()
        print("  [RESET]", flush=True)

    def _apply_terrain(self):
        e = self.e
        if not getattr(e, "enable_terrain", False):
            return
        if self.terrain.get():
            e.set_terrain("ramp", dx=0.40)
            e._place_bump_chain_ahead(n=4, first=0.40 + 2.70 + 0.30)
            print("  [TERRAIN] Ramp 9deg (dx=0.40) + 4 bump so le (sau ramp)", flush=True)
        else:
            e.set_terrain("flat")
            if self.spawn_bump.get():
                place_bump(e, 0, 0.018)
            print("  [TERRAIN] flat", flush=True)

    def _on_terrain(self):
        self._apply_terrain()

    def _on_close(self):
        self.closed = True

    def _on_mode(self):
        self.pending_switch = True

    # ------------------------------------------------------------ callbacks
    def _on_v(self, v):
        self.lbl_v.configure(text=f"{float(v):.2f} m/s")

    def _on_wz(self, v):
        self.lbl_wz.configure(text=f"{float(v):.1f} rad/s")

    def _on_h(self, v):
        self.e.cmd_h_goal = float(v)
        self.lbl_h.configure(text=f"{float(v):.2f}")

    def _on_roll(self, v):
        deg = float(v)
        self.e.cmd_roll = math.radians(deg)
        self.lbl_roll.configure(text=f"{deg:+.1f}°")

    def _reset_roll(self):
        self.roll_var.set(0.0)
        self.e.cmd_roll = 0.0
        self.lbl_roll.configure(text="+0.0°")

    def _stop(self):
        self.hold_v = 0
        self.hold_y = 0
        self.cruise.set(False)
        print("  [STOP]", flush=True)

    def _set_hold_v(self, s, force_release=False):
        if s == 0 and self.cruise.get() and not force_release:
            return
        self.hold_v = s
        if s != 0:
            print(f"  [CMD v] {'TIEN' if s > 0 else 'LUI'}", flush=True)

    def _set_hold_y(self, s, force_release=False):
        if s == 0 and self.cruise.get() and not force_release:
            return
        self.hold_y = s
        if s != 0:
            print(f"  [CMD y] {'TRAI' if s > 0 else 'PHAI'}", flush=True)

    def _on_cruise(self):
        if not self.cruise.get():
            self.hold_v = 0
            self.hold_y = 0
        print(f"  [CRUISE] {'ON' if self.cruise.get() else 'OFF'} hold_v={self.hold_v} hold_y={self.hold_y}",
              flush=True)

    def _toggle_v(self, s):
        self.hold_v = 0 if self.hold_v == s else s
        print(f"  [VIEWER CMD v] {self.hold_v:+d}", flush=True)

    def _toggle_y(self, s):
        self.hold_y = 0 if self.hold_y == s else s
        print(f"  [VIEWER CMD y] {self.hold_y:+d}", flush=True)

    def _viewer_key(self, key):
        if key in (KEY_W, KEY_UP):
            self._toggle_v(+1)
        elif key in (KEY_S, KEY_DOWN):
            self._toggle_v(-1)
        elif key in (KEY_A, KEY_LEFT):
            self._toggle_y(+1)
        elif key in (KEY_D, KEY_RIGHT):
            self._toggle_y(-1)
        elif key == KEY_SPACE:
            self._stop()

    def _bind_keys(self):
        r = self.root
        r.bind("<KeyPress-w>", lambda ev: self._set_hold_v(+1))
        r.bind("<KeyRelease-w>", lambda ev: self._set_hold_v(0))
        r.bind("<KeyPress-Up>", lambda ev: self._set_hold_v(+1))
        r.bind("<KeyRelease-Up>", lambda ev: self._set_hold_v(0))
        r.bind("<KeyPress-s>", lambda ev: self._set_hold_v(-1))
        r.bind("<KeyRelease-s>", lambda ev: self._set_hold_v(0))
        r.bind("<KeyPress-Down>", lambda ev: self._set_hold_v(-1))
        r.bind("<KeyRelease-Down>", lambda ev: self._set_hold_v(0))
        r.bind("<KeyPress-a>", lambda ev: self._set_hold_y(+1))
        r.bind("<KeyRelease-a>", lambda ev: self._set_hold_y(0))
        r.bind("<KeyPress-Left>", lambda ev: self._set_hold_y(+1))
        r.bind("<KeyRelease-Left>", lambda ev: self._set_hold_y(0))
        r.bind("<KeyPress-d>", lambda ev: self._set_hold_y(-1))
        r.bind("<KeyRelease-d>", lambda ev: self._set_hold_y(0))
        r.bind("<KeyPress-Right>", lambda ev: self._set_hold_y(-1))
        r.bind("<KeyRelease-Right>", lambda ev: self._set_hold_y(0))
        r.bind("<KeyPress-space>", lambda ev: self._stop())

    def _apply_flags(self):
        e = self.e
        e.pos_ctrl = self._pos_real if self.hold_pos.get() else self._zero_pitch
        e.leg_ctrl = self._leg_real if self.roll_level.get() else self._sym_legs

    def _on_bump(self):
        e = self.e
        hide_bumps(e)
        if self.spawn_bump.get():
            place_bump(e, 0, 0.018)
            print("  [BUMP] 1.8 cm truoc banh trai", flush=True)
        else:
            print("  [BUMP] off", flush=True)

    def _push(self, ax):
        f = 2.0
        e = self.e
        e._manual_push_left = 15
        if ax == "x":
            e._manual_push_force[:] = [f, 0.0]
        else:
            e._manual_push_force[:] = [0.0, f]
        print(f"  [PUSH] 2 N {'X' if ax == 'x' else 'Y'} x 0.15 s", flush=True)

    # ---------------------------------------------------------------- step
    def step(self):
        e = self.e
        e.cmd_v_goal = self.hold_v * float(self.v_target.get())
        e.cmd_wz_goal = self.hold_y * float(self.wz_target.get())
        self._apply_flags()
        a, _ = self.model.predict(self.vn.normalize_obs(self.obs[None, :]), deterministic=True)
        act = np.asarray(a[0], dtype=np.float64)
        obs, r, term, trunc, info = e.step(act)
        self.obs = np.asarray(obs, dtype=np.float32).copy()
        self.t_sim += e.dt
        if term or trunc:
            self._handle_env_done(term, trunc)

    def _report_reset(self, line):
        self._last_reset_line = line
        print("  [RESET-REASON] " + line, flush=True)
        try:
            self.lbl_reset.configure(text="Last Reset: " + line)
        except tk.TclError:
            pass

    def _handle_env_done(self, term, trunc):
        """term: ngã (reset neu auto_reset); trunc: hết giờ max_steps -> KHÔNG tự reset khi lái trên UI."""
        e = self.e
        if term:
            if self._ep_reported:
                return
            self._ep_reported = True
            line = classify_reset(e, True, trunc, self.t_sim)
            self._report_reset(line)
            if self.auto_reset.get():
                self.done_count += 1
                print(f"  [NGÃ] lan {self.done_count} -> reset", flush=True)
                self.reset_env()
            else:
                print("  [AUTO-RESET OFF] giữ nguyên trạng thái (không reset)", flush=True)
        else:
            # chỉ truncated (hết 30 s) -> không reset, tiếp tục lái
            if self._trunc_reported:
                return
            self._trunc_reported = True
            line = classify_reset(e, False, True, self.t_sim)
            self._report_reset(line + " | (KHÔNG reset — hết giờ tập, tiếp tục lái)")
            print("  [TIME-LIMIT] KHÔNG tự reset khi đang lái tự do trên UI", flush=True)

    # ---------------------------------------------------------- metrics 10Hz
    def update_metrics(self):
        e = self.e
        R, pitch, roll, gw, g_body = e._read()
        w = e.data.qvel[[e.wL_d, e.wR_d]]
        wl, wr = float(w[0]), -float(w[1])
        xref = getattr(self._pos_real, "x_ref", getattr(self._pos_real, "x_start", e._x_step()))
        x_err = (float(xref) - e._x_step()) * 100.0
        tau = max(abs(float(e.data.actuator_force[e.act_wL])),
                  abs(float(e.data.actuator_force[e.act_wR])))
        self.lbl_pitch.configure(text=f"Pitch: {math.degrees(pitch):+6.2f}°")
        self.lbl_roll.configure(text=f"Roll: {math.degrees(roll):+6.2f}° (cmd {math.degrees(e.cmd_roll):+.1f}°)")
        self.lbl_legs.configure(text=f"Leg L/R: {e.leg_L:.3f} / {e.leg_R:.3f}")
        self.lbl_xerr.configure(text=f"x_err: {x_err:+.1f} cm")
        self.lbl_ip.configure(text=f"i_pitch: {math.degrees(self._pos_real.i_pitch):+.2f}°  gate: {getattr(self._pos_real, 'gate', 1.0):.2f}")
        self.lbl_ir.configure(text=f"i_roll: {self._leg_real.i_roll:+.4f}")
        self.lbl_tau.configure(text=f"max|tau|: {tau:.3f} N·m")
        self.lbl_cmdv.configure(text=f"v_cmd: {e.cmd_v_goal:+.2f}  v_step: {e._last_v:+.3f}")
        self.lbl_cmdp.configure(text=f"cmd_pitch: {math.degrees(e.cmd_pitch_cur):+.2f}°")
        self.lbl_wz.configure(text=f"wz_cmd: {e.cmd_wz_cur:+.2f}  wz_meas: {float(gw[2]):+.2f}")
        self.lbl_state.configure(
            text=f"wL={wl:+.2f} wR={wr:+.2f} falls={self.done_count} "
                 f"hold_v={self.hold_v:+d} hold_y={self.hold_y:+d} cruise={int(self.cruise.get())}")

    # ------------------------------------------------------------------ UI
    def _build_ui(self):
        bg = "#f4f4f4"
        pad = dict(padx=6, pady=2)
        f = tk.Frame(self.root, bg=bg)
        f.pack(fill="x", **pad)
        tk.Label(f, text="Model:", bg=bg, font=("Segoe UI", 10, "bold")).pack(side="left")
        for key in ("best_inner_s4", "ppo_inner_s4_final",
                    "best_inner_s3", "ppo_inner_s3_final", "ppo_inner_s2_final"):
            ttk.Radiobutton(f, text=key, value=key, variable=self.mode_var,
                            command=self._on_mode).pack(side="left", padx=3)
        ttk.Checkbutton(f, text="Cruise (giữ ga)", variable=self.cruise,
                        command=self._on_cruise).pack(side="left", padx=8)
        # nut giu tien/lui/xoay
        fb = tk.Frame(self.root, bg=bg)
        fb.pack(fill="x", **pad)
        btns = [
            ("▲ TIẾN (W)", "v", +1, "#d8f0d8"),
            ("▼ LÙI (S)", "v", -1, "#f0d8d8"),
            ("◀ XOAY TRÁI (A)", "y", +1, "#d8e4f0"),
            ("▶ XOAY PHẢI (D)", "y", -1, "#d8e4f0"),
        ]
        for txt, kind, s, col in btns:
            b = tk.Button(fb, text=txt, width=14, font=("Segoe UI", 10, "bold"), bg=col)
            b.pack(side="left", padx=2)
            if kind == "v":
                b.bind("<ButtonPress-1>", lambda ev, ss=s: self._set_hold_v(ss))
                b.bind("<ButtonRelease-1>", lambda ev: self._set_hold_v(0))
            else:
                b.bind("<ButtonPress-1>", lambda ev, ss=s: self._set_hold_y(ss))
                b.bind("<ButtonRelease-1>", lambda ev: self._set_hold_y(0))
        b_stop = tk.Button(fb, text="■ DỪNG KHẨN (Space)", width=18, font=("Segoe UI", 10, "bold"), bg="#ffd070")
        b_stop.pack(side="left", padx=2)
        b_stop.bind("<ButtonPress-1>", lambda ev: self._stop())
        # sliders
        f2 = tk.Frame(self.root, bg=bg)
        f2.pack(fill="x", **pad)
        tk.Label(f2, text="Drive Speed:", bg=bg, font=("Segoe UI", 10, "bold")).pack(side="left")
        ttk.Scale(f2, from_=0.10, to=0.35, orient="horizontal", length=130, variable=self.v_target,
                  command=self._on_v).pack(side="left", padx=3)
        self.lbl_v = tk.Label(f2, text="0.25 m/s", bg=bg, font=("Segoe UI", 10), width=9)
        self.lbl_v.pack(side="left")
        tk.Label(f2, text="Turn Speed:", bg=bg, font=("Segoe UI", 10, "bold")).pack(side="left", padx=(6, 0))
        ttk.Scale(f2, from_=0.5, to=1.8, orient="horizontal", length=110, variable=self.wz_target,
                  command=self._on_wz).pack(side="left", padx=3)
        self.lbl_wz0 = tk.Label(f2, text="1.0 rad/s", bg=bg, font=("Segoe UI", 10), width=10)
        self.lbl_wz0.pack(side="left")
        # do cao / roll
        f3 = tk.Frame(self.root, bg=bg)
        f3.pack(fill="x", **pad)
        tk.Label(f3, text="Height h:", bg=bg, font=("Segoe UI", 10, "bold")).pack(side="left")
        ttk.Scale(f3, from_=0.20, to=0.80, orient="horizontal", length=150, variable=self.h_var,
                  command=self._on_h).pack(side="left", padx=3)
        self.lbl_h = tk.Label(f3, text="0.50", bg=bg, font=("Segoe UI", 10), width=5)
        self.lbl_h.pack(side="left")
        tk.Label(f3, text="Cmd Roll:", bg=bg, font=("Segoe UI", 10, "bold")).pack(side="left", padx=(8, 0))
        ttk.Scale(f3, from_=-10.0, to=10.0, orient="horizontal", length=120, variable=self.roll_var,
                  command=self._on_roll).pack(side="left", padx=3)
        self.lbl_roll = tk.Label(f3, text="+0.0°", bg=bg, font=("Segoe UI", 10), width=6)
        self.lbl_roll.pack(side="left")
        ttk.Button(f3, text="Reset Roll 0°", command=self._reset_roll).pack(side="left", padx=3)
        # checkboxes + push
        f4 = tk.Frame(self.root, bg=bg)
        f4.pack(fill="x", **pad)
        ttk.Checkbutton(f4, text="Hold Pos (PI)", variable=self.hold_pos).pack(side="left", padx=4)
        ttk.Checkbutton(f4, text="Roll Leveling (PD+I)", variable=self.roll_level).pack(side="left", padx=4)
        ttk.Checkbutton(f4, text="Spawn Bump 1.8 cm", variable=self.spawn_bump,
                        command=self._on_bump).pack(side="left", padx=4)
        ttk.Checkbutton(f4, text="Ramp + Multi-Bump", variable=self.terrain,
                        command=self._on_terrain).pack(side="left", padx=4)
        ttk.Checkbutton(f4, text="Auto-reset khi ngã", variable=self.auto_reset).pack(side="left", padx=4)
        ttk.Button(f4, text="Push X 2N", command=lambda: self._push("x")).pack(side="left", padx=3)
        ttk.Button(f4, text="Push Y 2N", command=lambda: self._push("y")).pack(side="left", padx=3)
        ttk.Button(f4, text="Reset", command=self.reset_env).pack(side="left", padx=3)
        # HUD
        f6 = tk.Frame(self.root, bg="#ffffff", relief="groove", bd=2)
        f6.pack(fill="x", padx=8, pady=4)
        big = ("Consolas", 13, "bold")
        med = ("Consolas", 11)
        self.lbl_pitch = tk.Label(f6, text="Pitch: --", bg="#ffffff", font=big, anchor="w")
        self.lbl_roll = tk.Label(f6, text="Roll: --", bg="#ffffff", font=big, anchor="w")
        self.lbl_legs = tk.Label(f6, text="Leg L/R: --", bg="#ffffff", font=big, anchor="w")
        self.lbl_cmdv = tk.Label(f6, text="v_cmd: --", bg="#ffffff", font=("Consolas", 13), anchor="w")
        self.lbl_cmdp = tk.Label(f6, text="cmd_pitch: --", bg="#ffffff", font=("Consolas", 13), anchor="w")
        self.lbl_wz = tk.Label(f6, text="wz: --", bg="#ffffff", font=("Consolas", 13), anchor="w")
        self.lbl_xerr = tk.Label(f6, text="x_err: --", bg="#ffffff", font=med, anchor="w")
        self.lbl_ip = tk.Label(f6, text="i_pitch: --", bg="#ffffff", font=med, anchor="w")
        self.lbl_ir = tk.Label(f6, text="i_roll: --", bg="#ffffff", font=med, anchor="w")
        self.lbl_tau = tk.Label(f6, text="max|tau|: --", bg="#ffffff", font=med, anchor="w")
        self.lbl_state = tk.Label(f6, text="", bg="#ffffff", font=("Consolas", 9), anchor="w")
        self.lbl_reset = tk.Label(f6, text="Last Reset: —", bg="#ffffff", fg="#b00000",
                                  font=("Consolas", 9), anchor="w", justify="left", wraplength=1150)
        self.lbl_pitch.grid(row=0, column=0, sticky="w", padx=5)
        self.lbl_roll.grid(row=0, column=1, sticky="w", padx=5)
        self.lbl_legs.grid(row=0, column=2, sticky="w", padx=5)
        self.lbl_cmdv.grid(row=1, column=0, sticky="w", padx=5)
        self.lbl_cmdp.grid(row=1, column=1, sticky="w", padx=5)
        self.lbl_wz.grid(row=1, column=2, sticky="w", padx=5)
        self.lbl_xerr.grid(row=2, column=0, sticky="w", padx=5)
        self.lbl_ip.grid(row=2, column=1, sticky="w", padx=5)
        self.lbl_ir.grid(row=2, column=2, sticky="w", padx=5)
        self.lbl_tau.grid(row=3, column=0, sticky="w", padx=5)
        self.lbl_state.grid(row=3, column=1, columnspan=2, sticky="w", padx=5)
        self.lbl_reset.grid(row=4, column=0, columnspan=3, sticky="w", padx=5)
        self.lbl_wz0.configure(text="1.0 rad/s")

    def run(self):
        try:
            self.root.update()
        except tk.TclError:
            return
        while not self.closed:
            m, d = self.m, self.d
            try:
                with mujoco.viewer.launch_passive(m, d, key_callback=self._viewer_key) as viewer:
                    viewer.cam.lookat[:] = [0.0, 0.0, 0.12]
                    viewer.cam.distance = 0.8
                    viewer.cam.elevation = -12
                    viewer.cam.azimuth = 135
                    t_next = time.perf_counter()
                    k = 0
                    while viewer.is_running() and not self.closed and not self.pending_switch:
                        self.step()
                        viewer.sync()
                        k += 1
                        if k % 3 == 0:
                            try:
                                self.root.update()
                            except tk.TclError:
                                self.closed = True
                                break
                        if k % 10 == 0:
                            try:
                                self.update_metrics()
                            except tk.TclError:
                                self.closed = True
                                break
                        t_next += 0.01
                        dt_sleep = t_next - time.perf_counter()
                        if dt_sleep > 0:
                            time.sleep(dt_sleep)
                        else:
                            t_next = time.perf_counter()
                        if self.pending_switch:
                            break
            except Exception as exc:
                print(f"[UI] viewer closed: {exc}", flush=True)
                self.closed = True
                break
            if self.closed:
                break
            if self.pending_switch:
                self.pending_switch = False
                try:
                    self.root.update()
                except tk.TclError:
                    self.closed = True
                    break
                self._load(self.mode_var.get())
                continue
            else:
                break
        try:
            self.root.destroy()
        except tk.TclError:
            pass


def main():
    root = tk.Tk()
    try:
        app = App(root)
        app.run()
    except Exception as exc:
        print(f"[UI] error: {exc}", flush=True)
        try:
            root.destroy()
        except tk.TclError:
            pass
        raise


if __name__ == "__main__":
    main()
