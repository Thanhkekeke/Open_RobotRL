"""controllers_robot8.py — bo dieu khien lai robot8 (14-obs / 2-action, Roll uu tien ngoai RL).

Thuan Python math -> port 1:1 sang C++ cho ESP32-S3 (khong numpy, khong gym).
Quy uoc (theo robot8_constants.md):
  - leg_L > leg_R  => roll +  (nghieng phai), K_ff = dh/roll = 0.71 1/rad
  - roll luon duoc dieu khien ngoai RL: leg_L = h_eff + dh, leg_R = h_eff - dh
  - cmd_pitch (rad): + = chui truoc;  cmd_wz (rad/s): + = xoay trai
  - x_step (m) quy uoc doi xung: x_step = 0.5*(theta_L + theta_R)*0.04
"""
import math


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class RollPriorityLegController:
    """Roll la vong ngoai (nhanh) — chieu cao nhuong cho roll khi cham bien.

    step(h_cmd, roll_cmd, roll_meas, gyro_x, dt) -> (leg_L, leg_R)
    """

    def __init__(self, k_ff=0.71, kp_roll=0.15, ki_roll=2.0, kd_roll=0.02,
                 deadband_rad=math.radians(0.8), h_min=0.20, h_max=0.80,
                 dh_max=0.30, h_rate_max=0.30, dh_rate_max=0.80,
                 gyro_lpf_alpha=0.30, roll_cmd_rate_max=math.radians(25.0)):
        self.k_ff = float(k_ff)
        self.kp_roll = float(kp_roll)
        self.ki_roll = float(ki_roll)
        self.kd_roll = float(kd_roll)
        self.deadband_rad = float(deadband_rad)
        self.h_min = float(h_min)
        self.h_max = float(h_max)
        self.dh_max = float(dh_max)
        self.h_rate_max = float(h_rate_max)      # leg/s
        self.dh_rate_max = float(dh_rate_max)    # leg/s
        self.gyro_lpf_alpha = float(gyro_lpf_alpha)
        self.roll_cmd_rate_max = float(roll_cmd_rate_max)  # rad/s (ramp roll cmd -> trieu tieu overshoot)
        self.reset(0.5)

    def reset(self, h=0.5):
        h0 = clamp(float(h), self.h_min, self.h_max)
        self.h_ramp = h0
        self.dh_ramp = 0.0
        self.i_roll = 0.0
        self.roll_rate_f = 0.0
        self.roll_cmd_ramp = 0.0

    def step(self, h_cmd, roll_cmd, roll_meas, gyro_x, dt, pitch=0.0, gyro_y=0.0, gyro_z=0.0):
        # tach roll rate that: khu nhieu cheo -wz*sin(pitch) khi xoay (ZYX Euler)
        roll_rate = float(gyro_x) + math.tan(float(pitch)) * (
            float(gyro_y) * math.sin(float(roll_meas)) + float(gyro_z) * math.cos(float(roll_meas)))
        self.roll_rate_f += self.gyro_lpf_alpha * (roll_rate - self.roll_rate_f)
        # ramp roll_cmd -> tranh buoc nhay cmd khien roll vot qua (quet shin)
        self.roll_cmd_ramp += clamp(float(roll_cmd) - self.roll_cmd_ramp,
                                    -self.roll_cmd_rate_max * dt, self.roll_cmd_rate_max * dt)
        rc = self.roll_cmd_ramp
        e_roll = rc - float(roll_meas)
        if abs(e_roll) <= self.deadband_rad:
            e_db = 0.0
            # DONG BANG i_roll (khong tich phan trong deadband)
        else:
            e_db = e_roll - math.copysign(self.deadband_rad, e_roll)
            self.i_roll = clamp(self.i_roll + self.ki_roll * e_db * dt,
                                -self.dh_max, self.dh_max)
        dh_target = clamp(self.k_ff * rc + self.i_roll
                          + self.kp_roll * e_db - self.kd_roll * self.roll_rate_f,
                          -self.dh_max, self.dh_max)
        # ramp 2 toc do: roll nhanh, chieu cao cham
        h_target = clamp(float(h_cmd), self.h_min, self.h_max)
        self.h_ramp += clamp(h_target - self.h_ramp,
                             -self.h_rate_max * dt, self.h_rate_max * dt)
        self.dh_ramp += clamp(dh_target - self.dh_ramp,
                              -self.dh_rate_max * dt, self.dh_rate_max * dt)
        # uu tien bien do cho roll: h_eff nhuong cho |dh|
        h_eff = clamp(self.h_ramp,
                      self.h_min + abs(self.dh_ramp),
                      self.h_max - abs(self.dh_ramp))
        leg_L = clamp(h_eff + self.dh_ramp, 0.0, 1.0)
        leg_R = clamp(h_eff - self.dh_ramp, 0.0, 1.0)
        return leg_L, leg_R


class PositionHoldController:
    """Tao cmd_pitch (rad) tu xung banh x_step/v_step.

    - v_user == 0        : PI+D giu vi tri quanh x_ref; i_pitch (clamp +-3 deg) tu bu lech CoM
    - |v_user| > 1e-4    : ramp v_drive (0.35 m/s^2; phanh 0.35->0.22 theo h), dong bang i_pitch,
                           P theo (v_drive - v_step) -> cmd_pitch
    - cmd_pitch clamp +-4 deg.
    """

    def __init__(self, kp_x=0.22, ki_x=0.08, kd_x=0.24, kp_v=0.18,
                 pitch_max=math.radians(4.0), i_pitch_max=math.radians(3.0),
                 v_accel=0.35, v_brake_lo=0.35, v_brake_hi=0.22,
                 v_max=0.30, vstep_alpha=0.30):
        self.kp_x = float(kp_x)
        self.ki_x = float(ki_x)
        self.kd_x = float(kd_x)
        self.kp_v = float(kp_v)
        self.pitch_max = float(pitch_max)
        self.i_pitch_max = float(i_pitch_max)
        self.v_accel = float(v_accel)
        self.v_brake_lo = float(v_brake_lo)
        self.v_brake_hi = float(v_brake_hi)
        self.v_max = float(v_max)
        self.vstep_alpha = float(vstep_alpha)
        self.reset(0.0)

    def reset(self, x_step=0.0):
        self.x_ref = float(x_step)
        self.i_pitch = 0.0
        self.v_drive = 0.0
        self.v_step_f = 0.0

    def brake_accel(self, h_cmd):
        f = clamp((float(h_cmd) - 0.20) / 0.60, 0.0, 1.0)
        return self.v_brake_lo + f * (self.v_brake_hi - self.v_brake_lo)

    def step(self, v_user, x_step, v_step, h_cmd, dt):
        self.v_step_f += self.vstep_alpha * (float(v_step) - self.v_step_f)
        v_user = clamp(float(v_user), -self.v_max, self.v_max)
        if abs(v_user) > 1e-4:
            # che do lai: ramp v_drive
            if abs(v_user) < abs(self.v_drive) or v_user * self.v_drive < 0.0:
                a = self.brake_accel(h_cmd)
            else:
                a = self.v_accel
            self.v_drive += clamp(v_user - self.v_drive, -a * dt, a * dt)
            self.x_ref = float(x_step)          # vong vi tri dong bang, bam vi tri hien tai
            cmd_pitch = self.kp_v * (self.v_drive - self.v_step_f)
        else:
            # che do dung/giu vi tri: v_drive giam dan ve 0
            a = self.brake_accel(h_cmd)
            self.v_drive += clamp(0.0 - self.v_drive, -a * dt, a * dt)
            e = self.x_ref - float(x_step)
            self.i_pitch = clamp(self.i_pitch + self.ki_x * e * dt,
                                 -self.i_pitch_max, self.i_pitch_max)
            cmd_pitch = self.kp_x * e + self.i_pitch - self.kd_x * self.v_step_f
        return clamp(cmd_pitch, -self.pitch_max, self.pitch_max)


class BalanceFirstDriveController:
    """Vong ngoai "uu tien thang bang #1" (S4): thay PositionHoldController.

    Bo ghim vi tri cung (x_ref/i_x/kd_x) — chi dieu khien VAN TOC banh (velocity PI overdamped)
    + cong uu tien thang bang + xa nhanh i_pitch khi vuot dinh doc / phanh vuot toc.

    step(v_user, v_step, h_cmd, pitch_err, gyro_y, dt) -> cmd_pitch (rad)
      - DUNG YEN  (|v_user|==0 va |v_drive|<0.01): kp_v_stand=0.28, ki_v_stand=0.14,
        deadband van toc +-0.02 m/s cho tich phan i_pitch; chi ham v_step -> 0.
      - LAI/LEO DOC (|v_user|>0 hoac |v_drive|>=0.01): kp_v_drive=0.30, ki_v_drive=0.22,
        tich phan i_pitch lien tuc (anti-windup khi bao hoa cung dau v_err).
      - DANG RAMP GA/PHANH (|v_drive - v_user| > 0.01) va |v_err| <= 0.10 -> DONG BANG i_pitch
        (dung giua doc khong tut).
      - xa nhanh i_pitch 2.0x khi i_pitch*v_err < 0 VA (|v_err| > 0.10 hoac |v_drive - v_user| <= 0.01).
      - CONG THANG BANG: |pitch_err| > 3.5 deg hoac |gyro_y| > 1.0 -> dong bang i_pitch;
        gate = clip(1 - (|pitch_err|-3.5deg)/4.5deg, 0, 1);
        cmd_pitch = clip(gate*kp_v*v_err + i_pitch, +-pitch_max).
    """

    def __init__(self, kp_v_stand=0.28, ki_v_stand=0.14, kp_v_drive=0.30, ki_v_drive=0.22,
                 pitch_max=math.radians(11.5), i_pitch_max=math.radians(10.0),
                 v_accel=0.35, v_brake_lo=0.35, v_brake_hi=0.22, v_max=0.30,
                 deadband_v=0.02, gate_err_start=math.radians(3.5),
                 gate_err_span=math.radians(4.5), gate_gyro_max=1.0,
                 discharge_gain=2.0, v_drive_on=0.01):
        self.kp_v_stand = float(kp_v_stand)
        self.ki_v_stand = float(ki_v_stand)
        self.kp_v_drive = float(kp_v_drive)
        self.ki_v_drive = float(ki_v_drive)
        self.pitch_max = float(pitch_max)
        self.i_pitch_max = float(i_pitch_max)
        self.v_accel = float(v_accel)
        self.v_brake_lo = float(v_brake_lo)
        self.v_brake_hi = float(v_brake_hi)
        self.v_max = float(v_max)
        self.deadband_v = float(deadband_v)
        self.gate_err_start = float(gate_err_start)
        self.gate_err_span = float(gate_err_span)
        self.gate_gyro_max = float(gate_gyro_max)
        self.discharge_gain = float(discharge_gain)
        self.v_drive_on = float(v_drive_on)
        self.reset(0.0)

    def reset(self, x_step=0.0):
        self.x_start = float(x_step)      # chi de bao cao do troi (KHONG dua vao dieu khien)
        self.i_pitch = 0.0
        self.v_drive = 0.0
        self.v_err = 0.0
        self.gate = 1.0
        self.frozen = False
        self.drive_mode = False

    def brake_accel(self, h_cmd):
        f = clamp((float(h_cmd) - 0.20) / 0.60, 0.0, 1.0)
        return self.v_brake_lo + f * (self.v_brake_hi - self.v_brake_lo)

    def step(self, v_user, v_step, h_cmd, pitch_err, gyro_y, dt):
        dt = float(dt)
        v_user = clamp(float(v_user), -self.v_max, self.v_max)
        # ---- ramp v_drive (giong ban cu, khong co x_ref)
        if abs(v_user) > 1e-4:
            if abs(v_user) < abs(self.v_drive) or v_user * self.v_drive < 0.0:
                a = self.brake_accel(h_cmd)
            else:
                a = self.v_accel
            self.v_drive += clamp(v_user - self.v_drive, -a * dt, a * dt)
        else:
            a = self.brake_accel(h_cmd)
            self.v_drive += clamp(0.0 - self.v_drive, -a * dt, a * dt)

        drive = (abs(v_user) > 1e-4) or (abs(self.v_drive) >= self.v_drive_on)
        self.drive_mode = drive
        kp_v = self.kp_v_drive if drive else self.kp_v_stand
        ki_v = self.ki_v_drive if drive else self.ki_v_stand
        v_err = self.v_drive - float(v_step)
        self.v_err = v_err

        # ---- cong uu tien thang bang
        pe = abs(float(pitch_err))
        gy = abs(float(gyro_y))
        self.gate = clamp(1.0 - (pe - self.gate_err_start) / self.gate_err_span, 0.0, 1.0)
        freeze = (pe > self.gate_err_start) or (gy > self.gate_gyro_max)
        self.frozen = freeze

        if not freeze:
            ramping = abs(self.v_drive - v_user) > 0.01
            if ramping and abs(v_err) <= 0.10:
                # dang ramp ga/phanh va sai so nho -> DONG BANG i_pitch (dung giua doc khong tut)
                pass
            # deadband van toc +-0.02 m/s chi ap dung cho che do dung yen
            elif drive or abs(v_err) > self.deadband_v:
                # xa nhanh 2.0x khi i_pitch va v_err nguoc dau VA (|v_err|>0.10 hoac da het ramp)
                if (abs(self.i_pitch) > 1e-9 and self.i_pitch * v_err < 0.0
                        and (abs(v_err) > 0.10 or not ramping)):
                    ki_eff = self.discharge_gain * ki_v
                else:
                    ki_eff = ki_v
                # anti-windup: bao hoa +-pitch_max hoac i_pitch +-i_pitch_max cung dau v_err -> dung tich phan
                out_pre = self.gate * kp_v * v_err + self.i_pitch
                sat_hi = ((out_pre >= self.pitch_max) or (self.i_pitch >= self.i_pitch_max)) and v_err > 0.0
                sat_lo = ((out_pre <= -self.pitch_max) or (self.i_pitch <= -self.i_pitch_max)) and v_err < 0.0
                if not (sat_hi or sat_lo):
                    self.i_pitch = clamp(self.i_pitch + ki_eff * v_err * dt,
                                         -self.i_pitch_max, self.i_pitch_max)

        cmd_pitch = self.gate * kp_v * v_err + self.i_pitch
        return clamp(cmd_pitch, -self.pitch_max, self.pitch_max)


class YawController:
    """cmd_wz: khi giu xoay -> ramp wz_drive 3 rad/s^2, yaw_ref=yaw_meas; tha -> giu huong P."""

    def __init__(self, kp_yaw=1.0, wz_accel=3.0, wz_max=2.0):
        self.kp_yaw = float(kp_yaw)
        self.wz_accel = float(wz_accel)
        self.wz_max = float(wz_max)
        self.reset(0.0)

    def reset(self, yaw_meas=0.0):
        self.yaw_ref = float(yaw_meas)
        self.wz_drive = 0.0

    def step(self, wz_user, yaw_meas, dt):
        if abs(wz_user) > 1e-4:
            self.wz_drive += clamp(float(wz_user) - self.wz_drive,
                                   -self.wz_accel * dt, self.wz_accel * dt)
            self.yaw_ref = float(yaw_meas)
            cmd = self.wz_drive
        else:
            self.wz_drive += clamp(0.0 - self.wz_drive,
                                   -self.wz_accel * dt, self.wz_accel * dt)
            cmd = self.kp_yaw * wrap_pi(self.yaw_ref - float(yaw_meas))
        return clamp(cmd, -self.wz_max, self.wz_max)
