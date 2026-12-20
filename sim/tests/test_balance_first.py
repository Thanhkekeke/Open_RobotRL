"""test_balance_first.py — unit test nhanh BalanceFirstDriveController (S4).

(a) day troi 30 cm luc mat thang bang (pitch_err = 6 deg) -> phanh em ve v=0, KHONG keo nguoc x=0.
(b) dang leo doc (i_pitch=+4.5 deg) -> dot ngot vuot toc tren dinh phang -> i_pitch xa nhanh ve 0, khong giat.
"""
import math
import sys

import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from controllers_robot8 import BalanceFirstDriveController  # noqa: E402

DEG = math.pi / 180.0
G = 9.81


def plant_vel(v, cmd_pitch, dt):
    """Mo hinh don gian: v_dot = g*cmd_pitch (robot8 can bang banh, gain ~ g)."""
    return v + G * cmd_pitch * dt


def test_a():
    c = BalanceFirstDriveController()
    c.reset(0.0)
    x = 0.30            # da bi day troi 30 cm
    v = 0.25            # dang lan toi
    dt = 0.01
    pitch_err = 6.0 * DEG   # mat thang bang (> 3.5 deg -> i_pitch dong bang, gate = 0.444)
    x_min_after = x
    v_after = []
    cmd_max = 0.0
    i0 = c.i_pitch
    for k in range(600):    # 6 s
        cmd = c.step(0.0, v, 0.5, pitch_err, 0.0, dt)
        cmd_max = max(cmd_max, abs(cmd))
        v = plant_vel(v, cmd, dt)
        x += v * dt
        if k > 200:
            v_after.append(v)
            x_min_after = min(x_min_after, x)
    ok = True
    msgs = []
    if abs(v) > 0.005:
        ok = False; msgs.append("v cuoi = %.4f != 0" % v)
    if x < 0.30 - 1e-6:
        ok = False; msgs.append("x quay nguoc ve x<0.30 (x=%.4f)" % x)
    if min(v_after) < -0.01:
        ok = False; msgs.append("v am manh sau khi dung (min=%.4f)" % min(v_after))
    if abs(c.i_pitch - i0) > 1e-9:
        ok = False; msgs.append("i_pitch khong dong bang khi pitch_err=6deg")
    if cmd_max > c.pitch_max + 1e-9:
        ok = False; msgs.append("cmd vuot pitch_max")
    print("(a) x0=0.30 v0=0.25 pitch_err=6deg | x_cuoi=%.3f m | v_cuoi=%.5f m/s | "
          "min_v(sau 2s)=%.4f | cmd_max=%.2f deg | i_pitch=%.2f deg | gate=%.3f | %s" %
          (x, v, min(v_after), cmd_max / DEG, c.i_pitch / DEG, c.gate,
           "PASS" if ok else "FAIL: " + "; ".join(msgs)))
    return ok


def test_b():
    c = BalanceFirstDriveController()
    c.reset(0.0)
    c.v_drive = 0.25
    c.i_pitch = 4.5 * DEG       # dang chui de leo doc
    v = 0.25                    # toc do xe (m/s)
    dt = 0.01
    slope_ff = 4.5 * DEG        # disturbance cua doc: a = g*(cmd_pitch - slope_ff), can bang khi cmd_pitch=+4.5deg
    # phase 1: steady tren doc (v_err=0, a=0)
    for _ in range(100):
        cmd = c.step(0.25, v, 0.5, 0.0, 0.0, dt)
        v += G * (cmd - slope_ff) * dt
    i_start = c.i_pitch
    if abs(i_start - 4.5 * DEG) > 1e-6 or abs(v - 0.25) > 1e-3:
        print("(b) FAIL phase1 khong on dinh: i=%.3f deg v=%.4f" % (c.i_pitch / DEG, v))
        return False
    # phase 2: dot ngot qua dinh phang (disturbance = 0) -> vuot toc
    slope_ff = 0.0
    prev = c.i_pitch
    max_di = 0.0
    mono = True
    first_zero = None
    v_peak = v
    for k in range(800):        # 8 s
        cmd = c.step(0.25, v, 0.5, 0.0, 0.0, dt)
        v += G * cmd * dt
        v_peak = max(v_peak, v)
        di = abs(c.i_pitch - prev)
        max_di = max(max_di, di)
        if first_zero is None:
            if c.i_pitch > prev + 1e-12:
                mono = False
            if abs(c.i_pitch) < 0.005 * DEG:
                first_zero = (k + 1) * dt
        prev = c.i_pitch
        if cmd > c.pitch_max + 1e-9 or cmd < -c.pitch_max - 1e-9:
            print("(b) FAIL cmd vuot pitch_max")
            return False
    ok = True
    msgs = []
    if abs(c.i_pitch) > 0.05 * DEG:
        ok = False; msgs.append("i_pitch cuoi = %.3f deg != 0" % (c.i_pitch / DEG))
    if not mono:
        ok = False; msgs.append("i_pitch khong giam don dieu truoc khi ve 0")
    if first_zero is None:
        ok = False; msgs.append("i_pitch khong ve 0 trong 8s")
    elif first_zero > 2.5:
        ok = False; msgs.append("i_pitch xa qua cham (%.2f s)" % first_zero)
    if abs(v - 0.25) > 0.01:
        ok = False; msgs.append("v cuoi = %.3f != 0.25" % v)
    print("(b) i_pitch 4.5deg -> 0: t_ve_0=%.2f s | v_peak=%.3f m/s | max|di|/step=%.5f rad | "
          "don dieu=%s | %s" % (first_zero if first_zero is not None else -1, v_peak, max_di, mono,
                                "PASS" if ok else "FAIL: " + "; ".join(msgs)))
    return ok


if __name__ == "__main__":
    a = test_a()
    b = test_b()
    print("RESULT:", "PASS" if (a and b) else "FAIL")
    sys.exit(0 if (a and b) else 1)
