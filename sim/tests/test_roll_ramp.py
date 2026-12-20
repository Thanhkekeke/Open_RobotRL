"""test_roll_ramp.py — test nhanh roll ±8 do (h=0.50) sau khi them roll_cmd_ramp (25 deg/s).

Mô phỏng đúng logic eval/ui (S4-v2 best_inner_s4, enable_terrain=True, dr=False), bắt đầu tại
h=0.50 (eq_reset[3]) & cmd_roll=±8 do, chạy 15 s deterministic; báo max|roll|, min z_shin (mm),
có TERM_FLOOR (shin chạm sàn) không; kèm sweep tĩnh (nghiêng quanh trục x) để tham chiếu gầm.
"""
import math
import sys

import cloudpickle
import mujoco
import numpy as np

import os
BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRETRAINED = os.path.normpath(os.path.join(BASE, "..", "pretrained"))
sys.path.insert(0, BASE)

from stable_baselines3 import PPO  # noqa: E402

from robot8_inner_env import Robot8InnerEnv, interp2d  # noqa: E402

DEG = 180.0 / math.pi
vn = cloudpickle.load(open(os.path.join(PRETRAINED, "best_inner_s4_vec.pkl"), "rb"))
MEAN = np.asarray(vn.obs_rms.mean, dtype=np.float32)
VAR = np.asarray(vn.obs_rms.var, dtype=np.float32)
POL = PPO.load(os.path.join(PRETRAINED, "best_inner_s4.zip"), device="cpu")


def norm(o):
    return np.clip((o - MEAN) / np.sqrt(VAR + 1e-8), -10, 10)


def shin_min_z(e):
    m, d = e.model, e.data
    out = {}
    for nm in ("shin_L", "shin_R"):
        bid = m.body(nm).id
        zmin = 1e9
        for gid in range(m.ngeom):
            if int(m.geom_bodyid[gid]) != bid:
                continue
            mid = int(m.geom_dataid[gid])
            if mid < 0:
                continue
            st = int(m.mesh_vertadr[mid])
            n = int(m.mesh_vertnum[mid])
            v = m.mesh_vert[st:st + n]
            w = d.geom_xpos[gid] + v @ d.geom_xmat[gid].reshape(3, 3).T
            zmin = min(zmin, float(w[:, 2].min()))
        out[nm] = zmin
    return out


def floor_pairs(e):
    m, d = e.model, e.data
    pairs = []
    for i in range(d.ncon):
        c = d.contact[i]
        for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if a == e.floor_gid and int(m.geom_bodyid[b]) not in (e.wL, e.wR):
                pairs.append((m.geom(a).name or "floor", m.geom(b).name or ("geom%d" % b)))
    return pairs


def rollout(cmd_deg, secs=15.0, seed=5006):
    e = Robot8InnerEnv(enable_bumps=False, enable_dr=False, enable_terrain=True)
    e.reset(seed=seed)
    e.next_cmd_step = 10 ** 18
    e.next_noise_step = 10 ** 18
    e.cmd_pitch_noise = 0.0
    e.set_terrain("flat")
    # khởi tạo tại h = 0.50 (không random 0.30)
    e.data.qpos[:] = e.eq_reset[3].copy()
    e.data.qvel[:] = 0.0
    mujoco.mj_forward(e.model, e.data)
    e.leg_ctrl.reset(0.5)
    e.pos_ctrl.reset(e._x_step())
    e.yaw_ctrl.reset(e._yaw())
    e.cmd_v_goal = 0.0
    e.cmd_wz_goal = 0.0
    e.cmd_h_goal = 0.50
    e.cmd_roll = math.radians(cmd_deg)
    R, p, r, gw, gb = e._read()
    if hasattr(e, "_pitch_lpf"):
        e._pitch_lpf = float(p)
        e._roll_lpf = float(r)
    e._last_obs = e._obs()
    obs = e._last_obs
    max_roll = 0.0
    minz = 1e9
    term = False
    rows = []
    n = int(round(secs / e.dt))
    for k in range(n):
        a, _ = POL.predict(norm(obs)[None, :], deterministic=True)
        obs, rw, term, trunc, info = e.step(np.asarray(a[0], dtype=np.float64))
        z = shin_min_z(e)
        roll = math.degrees(info["roll"])
        max_roll = max(max_roll, abs(roll))
        minz = min(minz, z["shin_L"], z["shin_R"])
        if k < 5 or k % 100 == 0:
            rows.append((k * e.dt, roll, math.degrees(e.leg_ctrl.roll_cmd_ramp), e.leg_L, e.leg_R,
                         min(z["shin_L"], z["shin_R"])))
        if term:
            break
    res = dict(cmd=cmd_deg, term=term, t_end=(k + 1) * e.dt, max_roll=max_roll, minz=minz,
               floor=floor_pairs(e), rows=rows)
    return res


def static_sweep():
    e = Robot8InnerEnv(enable_bumps=False, enable_dr=False, enable_terrain=True)
    e.reset(seed=1)
    e.set_terrain("flat")
    d, m = e.data, e.model
    q = e.eq_reset[3].copy()
    out = []
    for phi in range(0, 15):
        d.qpos[:] = q
        qq = d.qpos[e.root_q + 3:e.root_q + 7].copy()
        qd = np.array([math.cos(0.5 * math.radians(phi)), math.sin(0.5 * math.radians(phi)), 0.0, 0.0])
        qn = np.zeros(4)
        mujoco.mju_mulQuat(qn, qd, qq)
        d.qpos[e.root_q + 3:e.root_q + 7] = qn / np.linalg.norm(qn)
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        zc = min(float(d.xpos[e.wL][2]), float(d.xpos[e.wR][2]))
        d.qpos[e.root_q + 2] += 0.04 - zc
        mujoco.mj_forward(m, d)
        z = shin_min_z(e)
        out.append((phi, 100 * z["shin_L"], 100 * z["shin_R"]))
    return out


if __name__ == "__main__":
    print("roll_cmd_ramp_max = %.1f deg/s" % math.degrees(0.0 + math.radians(25.0)))
    for cmd in (7.0, 8.0, -8.0, 10.0, -10.0):
        r = rollout(cmd)
        print("cmd=%+5.1f do | term=%s t_end=%5.2f s | max|roll|=%5.2f do | min_z_shin=%6.2f mm | floor=%s"
              % (r["cmd"], r["term"], r["t_end"], r["max_roll"], 1000 * r["minz"], r["floor"]))
        print("   mẫu: t, roll, cmd_ramp, legL, legR, minz_mm:",
              [(round(t, 2), round(rl, 2), round(cr, 2), round(ll, 3), round(lr, 3), round(1000 * mz, 2))
               for (t, rl, cr, ll, lr, mz) in r["rows"][:3]])
    print("--- tĩnh: h=0.50, nghiêng quanh trục x, bánh thấp nhất chạm sàn (từ đỉnh mesh) ---")
    for phi, zl, zr in static_sweep():
        print("  roll=%+2d° | z_shin_L=%6.2f mm | z_shin_R=%6.2f mm | min=%6.2f mm" % (phi, zl, zr, min(zl, zr)))
