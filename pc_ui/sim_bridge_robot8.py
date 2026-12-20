"""sim_bridge_robot8.py — "ESP32 giả" trên MuJoCo cho ui_real_robot8.py (chế độ MUJOCO).

UI (ui_real_robot8.py) nói chuyện với tiến trình này qua UDP giống hệt firmware thật:
  - nghe lệnh ở UDP :4210:  C v wz h roll_rad hold_pos roll_level | ARM | DISARM | STOP | DRY 0/1 | REZERO | PING
  - gửi telemetry "R,..." 20 Hz + "MSG,..." về IP:port gửi lệnh; trả "PONG,<ip>".
  - chạy Robot8InnerEnv (enable_bumps=False, enable_dr=False) + model best_inner_s3 100 Hz + cửa sổ MuJoCo 3D.
  - Trạng thái giống firmware: 0 DISARMED (đứng yên, pose cân bằng), 2 ARMED (RL chạy), 3 TILT_STOP;
    DRY_RUN (1): chạy vòng điều khiển + RL nhưng bánh không được cấp lệnh (act chỉ để hiển thị).
"""
import math
import os
import socket
import sys
import time

import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))
SIM_DIR = os.path.normpath(os.path.join(BASE, "..", "sim"))
sys.path.insert(0, SIM_DIR)

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402

from controllers_robot8 import clamp  # noqa: E402
from robot8_inner_env import Robot8InnerEnv  # noqa: E402

MODEL = os.path.normpath(os.path.join(BASE, "..", "pretrained", "best_inner_s4.zip"))
VEC = os.path.normpath(os.path.join(BASE, "..", "pretrained", "best_inner_s4_vec.pkl"))
NPZ = os.path.normpath(os.path.join(BASE, "..", "firmware", "rl_weights.npz"))
CMD_PORT = 4210
RAD2DEG = 57.29577951308232
DEG2RAD = math.pi / 180.0

# 3 điểm pitch cân bằng của sim (robot8_constants.md, dh=0)
EQ_LOW_DEG = 11.575
EQ_MID_DEG = 9.897
EQ_HIGH_DEG = 9.492

ARM_PITCH_MAX = 8.0 * DEG2RAD
ARM_ROLL_MAX = 12.0 * DEG2RAD
TILT_PITCH_MAX = 32.0 * DEG2RAD
TILT_ROLL_MAX = 32.0 * DEG2RAD


def sim_eq_rad(h):
    h = clamp(float(h), 0.20, 0.80)
    if h <= 0.50:
        t = clamp((h - 0.20) / 0.30, 0.0, 1.0)
        return (EQ_LOW_DEG + t * (EQ_MID_DEG - EQ_LOW_DEG)) * DEG2RAD
    t = clamp((h - 0.50) / 0.30, 0.0, 1.0)
    return (EQ_MID_DEG + t * (EQ_HIGH_DEG - EQ_MID_DEG)) * DEG2RAD


class _ZeroPitch:
    """Thay PositionHoldController khi Hold Pos tắt: cmd_pitch = 0."""
    i_pitch = 0.0
    x_ref = 0.0

    def reset(self, x_step=0.0):
        self.i_pitch = 0.0
        self.x_ref = float(x_step)

    def step(self, *a, **k):
        return 0.0


class _LegNoLevel:
    """Thay RollPriorityLegController khi Roll Leveling tắt: nâng/hạ h + feedforward K_ff*cmd_roll, Kp/Ki/Kd=0."""

    def __init__(self, k_ff=0.71, h_min=0.20, h_max=0.80, h_rate=0.30, dh_rate=0.80, dh_max=0.30):
        self.k_ff = k_ff
        self.h_min = h_min
        self.h_max = h_max
        self.h_rate = h_rate
        self.dh_rate = dh_rate
        self.dh_max = dh_max
        self.h_ramp = 0.5
        self.dh_ramp = 0.0
        self.i_roll = 0.0

    def reset(self, h=0.5):
        self.h_ramp = clamp(float(h), self.h_min, self.h_max)
        self.dh_ramp = 0.0
        self.i_roll = 0.0

    def step(self, h_cmd, roll_cmd, roll_meas, gyro_x, dt, pitch=0.0, gyro_y=0.0, gyro_z=0.0):
        h_target = clamp(float(h_cmd), self.h_min, self.h_max)
        dh_target = clamp(self.k_ff * float(roll_cmd), -self.dh_max, self.dh_max)
        self.h_ramp += clamp(h_target - self.h_ramp, -self.h_rate * dt, self.h_rate * dt)
        self.dh_ramp += clamp(dh_target - self.dh_ramp, -self.dh_rate * dt, self.dh_rate * dt)
        h_eff = clamp(self.h_ramp, self.h_min + abs(self.dh_ramp), self.h_max - abs(self.dh_ramp))
        return clamp(h_eff + self.dh_ramp, 0.0, 1.0), clamp(h_eff - self.dh_ramp, 0.0, 1.0)


class Policy:
    """Suy luận MLP 14->128->128->2 bằng numpy từ rl_weights.npz (không cần torch/SB3 -> mở nhanh)."""

    def __init__(self, npz_path=NPZ):
        d = np.load(npz_path)
        self.W0 = d["W0"].astype(np.float32)
        self.b0 = d["b0"].astype(np.float32).reshape(-1)
        self.W1 = d["W1"].astype(np.float32)
        self.b1 = d["b1"].astype(np.float32).reshape(-1)
        self.W2 = d["W2"].astype(np.float32)
        self.b2 = d["b2"].astype(np.float32).reshape(-1)
        self.mean = d["obs_mean"].astype(np.float32).reshape(1, 14)
        self.inv = d["obs_inv_std"].astype(np.float32).reshape(1, 14)

    def act(self, obs):
        x = np.clip((np.asarray(obs, dtype=np.float32).reshape(1, 14) - self.mean) * self.inv, -10.0, 10.0)
        h = np.tanh(x @ self.W0.T + self.b0)
        h = np.tanh(h @ self.W1.T + self.b1)
        a = np.clip(h @ self.W2.T + self.b2, -1.0, 1.0)
        return a.reshape(2).astype(np.float64)


def bring_window_to_front_by_pid(pid=None, max_try=8, delay=0.1):
    """Đưa cửa sổ (MuJoCo) của tiến trình pid (mặc định: chính tiến trình này) lên trước."""
    try:
        import ctypes
        from ctypes import wintypes
        user32 = ctypes.WinDLL("user32")
        if pid is None:
            pid = os.getpid()
        EnumProc = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)
        for _ in range(max_try):
            found = []

            def cb(hwnd, lparam):
                try:
                    if not user32.IsWindowVisible(hwnd):
                        return True
                    wpid = wintypes.DWORD(0)
                    user32.GetWindowThreadProcessId(hwnd, ctypes.byref(wpid))
                    if wpid.value == pid:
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
            time.sleep(delay)
    except Exception:
        pass
    return False


class Bridge:
    def __init__(self):
        self.env = Robot8InnerEnv(enable_bumps=False, enable_dr=False)
        obs, _ = self.env.reset()
        self.env.next_cmd_step = 10 ** 18
        self.env.next_noise_step = 10 ** 18
        self.env.cmd_pitch_noise = 0.0
        self.real_pos = self.env.pos_ctrl
        self.real_leg = self.env.leg_ctrl
        self.zero_pitch = _ZeroPitch()
        self.no_level = _LegNoLevel(k_ff=self.real_leg.k_ff)
        self.pos_off = self.zero_pitch
        self.leg_off = self.no_level

        self.policy = Policy(NPZ)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", CMD_PORT))
        self.sock.setblocking(False)

        self.pc_ip = None
        self.pc_port = 0
        self.has_pc = False
        self.last_pc_t = 0.0
        self.pc_ever = False

        self.state = 0          # 0 DISARMED, 1 DRY_RUN, 2 ARMED, 3 TILT_STOP
        self.dry = False
        self.reason = 0
        self.ui_v = 0.0
        self.ui_wz = 0.0
        self.ui_h = 0.50
        self.ui_roll = 0.0
        self.ui_hold_pos = True
        self.ui_roll_level = True

        self.act = np.zeros(2)
        self.loop_us = 0.0
        self.loop_max_us = 0.0
        self.last_tel = 0.0
        self._reset_env()

    # ------------------------------------------------------------ helpers
    def _apply_flags(self):
        if self.ui_hold_pos:
            self.env.pos_ctrl = self.real_pos
        else:
            self.env.pos_ctrl = self.zero_pitch
        if self.ui_roll_level:
            self.env.leg_ctrl = self.real_leg
        else:
            self.env.leg_ctrl = self.leg_off

    def _reset_env(self):
        self.env.pos_ctrl = self.real_pos if self.ui_hold_pos else self.zero_pitch
        self.env.leg_ctrl = self.real_leg if self.ui_roll_level else self.leg_off
        obs, _ = self.env.reset()
        self.env.next_cmd_step = 10 ** 18
        self.env.next_noise_step = 10 ** 18
        self.env.cmd_pitch_noise = 0.0
        self.env.cmd_v_goal = 0.0
        self.env.cmd_wz_goal = 0.0
        self.env.cmd_h_goal = self.ui_h
        self.env.cmd_roll = self.ui_roll
        h0 = clamp(0.5 * (self.env.leg_L + self.env.leg_R), 0.20, 0.80)
        self.real_pos.reset(self.env.x_prev)
        self.real_leg.reset(h0)
        self.zero_pitch.reset(self.env.x_prev)
        self.no_level.reset(h0)
        self.env.yaw_ctrl.reset(self.env._yaw())
        self.obs = obs
        self.act = np.zeros(2)

    def _enter_disarmed(self):
        self.state = 0
        self.reason = 0
        self._reset_env()
        self.send_msg("DISARMED")

    def _enter_tilt(self, why):
        self.state = 3
        self.reason = why
        if why == 3:
            self.send_msg("TILT_STOP: |pitch_err| > 32deg (MUJOCO)")
        else:
            self.send_msg("TILT_STOP: |roll - cmd_roll| > 32deg (MUJOCO)")

    def _gate(self):
        R, pitch, roll, gw, gb = self.env._read()
        h = clamp(0.5 * (self.env.leg_L + self.env.leg_R), 0.20, 0.80)
        perr = pitch - sim_eq_rad(h)
        return perr, roll

    def _enter_run(self, dry):
        self.env.prev_a[:] = 0.0
        self.env.prev_a2[:] = 0.0
        self.env.w_cmd[:] = 0.0
        self.env.cmd_pitch_cur = 0.0
        self.env.cmd_wz_cur = 0.0
        self.env.cmd_v_goal = self.ui_v
        self.env.cmd_wz_goal = self.ui_wz
        self.env.cmd_h_goal = self.ui_h
        self.env.cmd_roll = self.ui_roll
        self._apply_flags()
        h0 = clamp(0.5 * (self.env.leg_L + self.env.leg_R), 0.20, 0.80)
        self.real_pos.reset(self.env._x_step())
        self.real_leg.reset(h0)
        self.zero_pitch.reset(self.env._x_step())
        self.no_level.reset(h0)
        self.env.yaw_ctrl.reset(self.env._yaw())
        self.obs = self.env._obs()
        self.act = np.zeros(2)
        self.reason = 0
        self.dry = dry
        self.state = 1 if dry else 2
        self.send_msg("DRY_RUN (banh khoa, chi test chieu RL) (MUJOCO)" if dry else "ARMED (MUJOCO)")

    # ------------------------------------------------------------ UDP
    def send_msg(self, text):
        if not self.has_pc:
            return
        try:
            self.sock.sendto(("MSG,%s\n" % text).encode("ascii", errors="replace"),
                             (self.pc_ip, self.pc_port))
        except OSError:
            pass

    def handle_cmd(self, s):
        tok = s.replace(",", " ").split()
        if not tok:
            return
        c = tok[0].upper()
        if c == "C" and len(tok) >= 7:
            self.ui_v = float(tok[1])
            self.ui_wz = float(tok[2])
            self.ui_h = clamp(float(tok[3]), 0.20, 0.80)
            self.ui_roll = clamp(float(tok[4]), -10.0 * DEG2RAD, 10.0 * DEG2RAD)
            self.ui_hold_pos = int(tok[5]) != 0
            self.ui_roll_level = int(tok[6]) != 0
        elif c == "PING":
            ip = "127.0.0.1"
            if self.has_pc:
                try:
                    self.sock.sendto(("PONG,%s\n" % ip).encode("ascii"), (self.pc_ip, self.pc_port))
                except OSError:
                    pass
        elif c == "ARM":
            if self.state != 0:
                self.send_msg("ARM: dang o trang thai khac DISARMED")
                return
            perr, roll = self._gate()
            if abs(perr) > ARM_PITCH_MAX:
                self.reason = 1
                self.send_msg("ARM TU CHOI: |pitch_err|=%.1f deg > 8 deg (giu thang dung)" % (perr * RAD2DEG))
                return
            if abs(roll) > ARM_ROLL_MAX:
                self.reason = 2
                self.send_msg("ARM TU CHOI: |roll|=%.1f deg > 12 deg (giu thang)" % (roll * RAD2DEG))
                return
            self._enter_run(self.dry)
        elif c in ("DISARM", "STOP"):
            if self.state != 0:
                self._enter_disarmed()
        elif c == "DRY" and len(tok) >= 2:
            self.dry = (int(tok[1]) != 0)
        elif c == "TUNE" and len(tok) >= 4:
            pc = self.real_pos
            if hasattr(pc, "pitch_max"):
                pc.pitch_max = clamp(float(tok[1]), 4.0, 11.5) * DEG2RAD
                pc.kp_v_drive = clamp(float(tok[2]), 0.10, 0.45)
                pc.ki_v_drive = clamp(float(tok[3]), 0.0, 0.40)
        elif c == "REZERO":
            self.send_msg("REZERO: bo qua (mo phong khong co gyro bias)")

    def poll_udp(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(1024)
            except BlockingIOError:
                break
            except OSError:
                break
            s = data.decode("ascii", errors="ignore").strip()
            self.pc_ip = addr[0]
            self.pc_port = addr[1]
            self.has_pc = True
            self.pc_ever = True
            self.last_pc_t = time.perf_counter()
            if s:
                self.handle_cmd(s)

    def send_telemetry(self):
        if not self.has_pc:
            return
        env = self.env
        R, pitch, roll, gw, gb = env._read()
        if self.state in (1, 2):
            pass
        h = clamp(0.5 * (env.leg_L + env.leg_R), 0.20, 0.80)
        sim_eq = sim_eq_rad(h)
        pitch_err = pitch - sim_eq
        w = env.data.qvel[[env.wL_d, env.wR_d]]
        wL = float(w[0]); wR = -float(w[1])
        try:
            x_step = env._x_step()
            xr = getattr(env.pos_ctrl, "x_start", getattr(env.pos_ctrl, "x_ref", x_step))
            x_err_cm = (xr - x_step) * 100.0
        except Exception:
            x_err_cm = 0.0
        i_pitch = getattr(env.pos_ctrl, "i_pitch", 0.0) * RAD2DEG
        i_roll = getattr(env.leg_ctrl, "i_roll", 0.0)
        v_step = getattr(env, "_last_v", 0.0)
        yaw = env._yaw() * RAD2DEG
        line = ("R,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.3f,%.3f,%.4f,%.4f,%.2f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%d,%d,%d,%.3f,%d,%d,%.5f,%.5f,%.5f,%.3f\n" % (
            self.state,
            int(self.loop_us), int(self.loop_max_us),
            pitch * RAD2DEG, pitch * RAD2DEG, pitch_err * RAD2DEG,
            roll * RAD2DEG, roll * RAD2DEG, self.ui_roll * RAD2DEG,
            env.leg_L, env.leg_R,
            wL, wR,
            float(self.act[0]), float(self.act[1]),
            x_err_cm, i_pitch, i_roll,
            env.cmd_pitch_cur * RAD2DEG, env.cmd_wz_cur,
            v_step, float(env.w_cmd[0]), float(env.w_cmd[1]),
            yaw,
            1 if self.dry else 0,
            1 if self.ui_hold_pos else 0,
            1 if self.ui_roll_level else 0,
            self.ui_h,
            self.reason, 0,
            0.0, 0.0, 0.0, float(getattr(self.env.pos_ctrl, "gate", 1.0))))
        try:
            self.sock.sendto(line.encode("ascii"), (self.pc_ip, self.pc_port))
        except OSError:
            pass
        self.loop_max_us = 0.0

    # ------------------------------------------------------------ 100 Hz
    def tick(self):
        t0 = time.perf_counter()
        if self.state == 0 or self.state == 3:
            self.loop_us = (time.perf_counter() - t0) * 1e6
            return
        env = self.env
        # watchdog UDP: mất PC > 0.5 s -> v/wz = 0
        v_eff = self.ui_v
        wz_eff = self.ui_wz
        if self.pc_ever and (time.perf_counter() - self.last_pc_t > 0.5):
            v_eff = 0.0
            wz_eff = 0.0
        env.cmd_v_goal = v_eff
        env.cmd_wz_goal = wz_eff
        env.cmd_h_goal = self.ui_h
        env.cmd_roll = self.ui_roll
        self._apply_flags()
        a = self.policy.act(self.obs)
        act = np.asarray(a, dtype=np.float64)
        self.act = act
        if self.state == 2:
            R, pitch, roll, gw, gb = env._read()
            h = clamp(0.5 * (env.leg_L + env.leg_R), 0.20, 0.80)
            perr = pitch - sim_eq_rad(h)
            if abs(perr) > TILT_PITCH_MAX:
                self._enter_tilt(3)
                self.loop_us = (time.perf_counter() - t0) * 1e6
                return
            if abs(roll - self.ui_roll) > TILT_ROLL_MAX:
                self._enter_tilt(4)
                self.loop_us = (time.perf_counter() - t0) * 1e6
                return
            obs, r, term, trunc, info = env.step(act)
            self.obs = obs
            if term:
                R, pitch, roll, gw, gb = env._read()
                h = clamp(0.5 * (env.leg_L + env.leg_R), 0.20, 0.80)
                perr = pitch - sim_eq_rad(h)
                self._enter_tilt(3 if abs(perr) > TILT_PITCH_MAX else 4)
            elif trunc:
                self._enter_tilt(3)
        else:
            # DRY_RUN: bánh không được cấp lệnh (action 0), act chỉ hiển thị
            obs, r, term, trunc, info = env.step(np.zeros(2))
            self.obs = obs
        us = (time.perf_counter() - t0) * 1e6
        self.loop_us = us
        if us > self.loop_max_us:
            self.loop_max_us = us

    def run(self):
        print("[sim-bridge] env + model loaded; UDP :%d; mo cua so MuJoCo..." % CMD_PORT, flush=True)
        with mujoco.viewer.launch_passive(self.env.model, self.env.data) as viewer:
            viewer.cam.lookat[:] = [0.0, 0.0, 0.12]
            viewer.cam.distance = 0.8
            viewer.cam.elevation = -12
            viewer.cam.azimuth = 135
            bring_window_to_front_by_pid()
            next_tick = time.perf_counter()
            self.last_tel = time.perf_counter()
            while viewer.is_running():
                self.poll_udp()
                now = time.perf_counter()
                if now >= next_tick:
                    next_tick += 0.01
                    if now - next_tick > 0.05:
                        next_tick = now + 0.01
                    self.tick()
                if now - self.last_tel >= 0.05:
                    self.last_tel = now
                    self.send_telemetry()
                viewer.sync()
                time.sleep(0.0005)
        self.sock.close()
        print("[sim-bridge] closed", flush=True)


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    Bridge().run()


if __name__ == "__main__":
    main()
