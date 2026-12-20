"""test_ctrl_port.py — kiem chung port 1:1 3 vong ngoai controllers_robot8.py -> C++ (trong sketch).

Sinh code_esp_inner\\Robot8_ESP32_RL\\ctrl_verify.cpp (include chinh .ino + stub Arduino),
bien dich bang zig va so sanh voi Python tren cung chuoi input ngau nhien.
"""
import math
import os
import subprocess
import sys

import numpy as np

_TESTS = os.path.dirname(os.path.abspath(__file__))
BASE = os.path.dirname(_TESTS)
SKETCH_DIR = os.path.normpath(os.path.join(BASE, "..", "firmware", "Robot8_ESP32_RL"))
def _find_zig():
    import shutil
    z = shutil.which("zig")
    if z:
        return z
    cand = os.path.join(sys.prefix, "Lib", "site-packages", "ziglang", "zig.exe")
    return cand if os.path.exists(cand) else "zig"
ZIG = _find_zig()
STUBS = os.path.join(_TESTS, "stubs_arduino")
sys.path.insert(0, BASE)
from controllers_robot8 import (BalanceFirstDriveController, RollPriorityLegController,  # noqa: E402
                                YawController, clamp)

rng = np.random.default_rng(20240101)
N = 400
DT = 0.01


def fmt(v):
    s = f"{float(v):.8g}"
    if not any(c in s for c in ".eE"):
        s += ".0"
    return s + "f"


def c_arr(name, rows):
    lines = [f"static const float {name}[{len(rows)}][{len(rows[0])}] = {{"]
    for r in rows:
        lines.append("  {" + ", ".join(fmt(v) for v in r) + "},")
    lines.append("};")
    return "\n".join(lines)


# ---------------- leg controller inputs ----------------
h_cmd = rng.uniform(0.22, 0.78, N)
roll_cmd = rng.uniform(-0.10, 0.10, N) * (rng.random(N) < 0.35)
rm = np.clip(np.cumsum(rng.normal(0, 0.004, N)), -0.15, 0.15)
gx = np.concatenate([[0.0], np.diff(rm) / DT]) + rng.normal(0, 0.03, N)
gy = rng.normal(0, 0.10, N)
gz = rng.normal(0, 0.10, N)
pitch = np.clip(np.cumsum(rng.normal(0, 0.002, N)) + 0.17, 0.0, 0.35)
level = (rng.random(N) > 0.15).astype(int)

lc = RollPriorityLegController(k_ff=0.71)
leg_rows = []
for i in range(N):
    if level[i]:
        L, R = lc.step(float(h_cmd[i]), float(roll_cmd[i]), float(rm[i]), float(gx[i]), DT,
                       pitch=float(pitch[i]), gyro_y=float(gy[i]), gyro_z=float(gz[i]))
    else:
        lc.i_roll = 0.0
        lc.roll_rate_f = 0.0
        dh_target = clamp(lc.k_ff * float(roll_cmd[i]), -lc.dh_max, lc.dh_max)
        h_target = clamp(float(h_cmd[i]), lc.h_min, lc.h_max)
        lc.h_ramp += clamp(h_target - lc.h_ramp, -lc.h_rate_max * DT, lc.h_rate_max * DT)
        lc.dh_ramp += clamp(dh_target - lc.dh_ramp, -lc.dh_rate_max * DT, lc.dh_rate_max * DT)
        h_eff = clamp(lc.h_ramp, lc.h_min + abs(lc.dh_ramp), lc.h_max - abs(lc.dh_ramp))
        L = clamp(h_eff + lc.dh_ramp, 0.0, 1.0)
        R = clamp(h_eff - lc.dh_ramp, 0.0, 1.0)
    leg_rows.append([h_cmd[i], roll_cmd[i], rm[i], gx[i], gy[i], gz[i], pitch[i],
                     level[i], L, R])

# ---------------- balance-first drive inputs (S4) ----------------
v_user = rng.uniform(-0.3, 0.3, N) * (rng.random(N) < 0.4)
v_step = np.cumsum(rng.normal(0, 0.004, N))
h_cmd2 = rng.uniform(0.2, 0.8, N)
pitch_err = np.clip(np.cumsum(rng.normal(0, 0.004, N)), -0.30, 0.30)
gyro_y = rng.normal(0, 0.5, N)
pc = BalanceFirstDriveController()
pos_rows = []
for i in range(N):
    cp = pc.step(float(v_user[i]), float(v_step[i]), float(h_cmd2[i]),
                 float(pitch_err[i]), float(gyro_y[i]), DT)
    pos_rows.append([v_user[i], v_step[i], h_cmd2[i], pitch_err[i], gyro_y[i], cp])

# ---------------- yaw inputs ----------------
wz_user = rng.uniform(-1.8, 1.8, N) * (rng.random(N) < 0.4)
yaw_meas = np.clip(np.cumsum(rng.normal(0, 0.02, N)), -3.13, 3.13)
yc = YawController()
yaw_rows = []
for i in range(N):
    cw = yc.step(float(wz_user[i]), float(yaw_meas[i]), DT)
    yaw_rows.append([wz_user[i], yaw_meas[i], cw])

cpp = os.path.join(_TESTS, "ctrl_verify.cpp")
L = []
L.append("#include <stdio.h>")
L.append("#include <math.h>")
L.append("#include <string.h>")
L.append('#include "Arduino.h"')
L.append('#include "SPI.h"')
L.append('#include "WiFi.h"')
L.append('#include "WiFiUdp.h"')
L.append('#include "ESPmDNS.h"')
L.append("SerialClass Serial; WiFiClass WiFi; SPIClass SPI; MDNSClass MDNS;")
L.append('#include "Robot8_ESP32_RL.ino"')
L.append("")
L.append(c_arr("LEG_IN", leg_rows))
L.append(c_arr("POS_IN", pos_rows))
L.append(c_arr("YAW_IN", yaw_rows))
L.append(r"""
int main(void) {
  double maxLeg = 0, maxPos = 0, maxYaw = 0;
  legCtrl.init(0.71f);
  for (int i = 0; i < %(N)d; i++) {
    float L, R;
    const float *r = LEG_IN[i];
    legCtrl.step(r[0], r[1], r[2], r[3], 0.01f, r[6], r[4], r[5], r[7] != 0.0f, L, R);
    double d1 = fabs((double)L - (double)r[8]) + fabs((double)R - (double)r[9]);
    if (d1 > maxLeg) maxLeg = d1;
  }
  posCtrl.init();
  for (int i = 0; i < %(N)d; i++) {
    const float *r = POS_IN[i];
    float cp = posCtrl.step(r[0], r[1], r[2], r[3], r[4], 0.01f);
    double d = fabs((double)cp - (double)r[5]);
    if (d > maxPos) maxPos = d;
  }
  yawCtrl.init();
  for (int i = 0; i < %(N)d; i++) {
    const float *r = YAW_IN[i];
    float cw = yawCtrl.step(r[0], r[1], 0.01f);
    double d = fabs((double)cw - (double)r[2]);
    if (d > maxYaw) maxYaw = d;
  }
  printf("max|leg_L/R diff| = %%.8g\n", maxLeg);
  printf("max|cmd_pitch diff| = %%.8g\n", maxPos);
  printf("max|cmd_wz diff| = %%.8g\n", maxYaw);
  int ok = (maxLeg < 2e-3) && (maxPos < 2e-3) && (maxYaw < 2e-3);
  printf("RESULT: %%s\n", ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
""" % {"N": N})
with open(cpp, "w", encoding="utf-8") as f:
    f.write("\n".join(L))
print("wrote", cpp)

exe = os.path.join(_TESTS, "ctrl_verify.exe")
r = subprocess.run([ZIG, "c++", "-O2", "-std=c++17", "-I", STUBS, "-I", SKETCH_DIR, cpp, "-o", exe],
                   capture_output=True, text=True)
if r.returncode != 0:
    print("[ZIG] compile error:\n", r.stderr[-3000:])
    sys.exit(1)
r = subprocess.run([exe], capture_output=True, text=True)
print(r.stdout.strip())
print("exit", r.returncode)
