"""robot8_inner_env.py — Gymnasium env moi: 14 obs / 2 action, 100 Hz, Roll ngoai RL.

  - bang 2D pitch_eq(leg_L, leg_R) + tu the reset sach (cache robot8_eq_table.npz)
    giai tren nhanh 4-bar danh nghia q_hip = 0.19 - 0.94*leg
  - obs 14: [pitch, roll, gx, gy, gz, wL_std/19.635, wR_std/19.635, legL, legR,
             prev_aL, prev_aR, cmd_pitch, cmd_roll, cmd_wz]
  - action 2: a_L, a_R (gia toc banh chuan hoa) -> w_cmd tich phan 45 rad/s^2
  - chan: RollPriorityLegController (ngoai RL);
    vong ngoai S4: BalanceFirstDriveController (uu tien thang bang #1) -> cmd_pitch (+-9 deg);
    huong: YawController -> cmd_wz
  - S4 (enable_terrain=True, XML robot8_inner_s4.xml): 25% flat+push manh, 25% tilt gravity
    25% ramp_1 (9 deg, dinh phang 0.7 m), 25% chuoi bump so le; DR: LPF pitch/roll + he so gia toc banh.
"""
import math
import os
import sys

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from pathlib import Path as _P
_SIM_DIR = _P(__file__).resolve().parent
sys.path.insert(0, str(_SIM_DIR))
from controllers_robot8 import (BalanceFirstDriveController, PositionHoldController,  # noqa: E402
                                RollPriorityLegController, YawController, clamp, wrap_pi)

XML_PATH = str(_SIM_DIR / "models_xml" / "robot8_inner.xml")
XML_PATH_S4 = str(_SIM_DIR / "models_xml" / "robot8_inner_s4.xml")
EQ_CACHE = str(_SIM_DIR / "robot8_eq_table.npz")
LEG_GRID = np.array([0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80], dtype=np.float64)
WHEEL_R = 0.04
WHEEL_VEL_MAX = 19.635
WHEEL_ACC_MAX = 45.0
CMD_PITCH_MAX_DEG = 12.0         # S4-v2: noi dai cmd_pitch env +-12 deg (du leo doc 10 deg)
HIP_AT0, HIP_AT1 = 0.19, -0.75
SERVO_DEG_S = 10.0
LEG_SPAN_DEG = 55.0
RAMP_THETA = math.radians(9.0)   # goc doc cua ramp_1 (khop robot8_inner_s4.xml)


def leg_to_hip(leg):
    return HIP_AT0 + leg * (HIP_AT1 - HIP_AT0)


def quat_to_R(quat):
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, quat)
    return R.reshape(3, 3)


def pitch_roll_of_R(R):
    g = R.T @ np.array([0.0, 0.0, -1.0])
    return float(np.arctan2(g[0], -g[2])), float(np.arcsin(np.clip(-g[1], -1.0, 1.0)))


# --------------------------- 4-bar solver + 2D table (nhanh danh nghia) -------
class _Kin:
    def __init__(self, xml_path):
        self.m = mujoco.MjModel.from_xml_path(xml_path)
        m = self.m
        self.base = m.body("base_link").id
        self.wL = m.body("wheel_L").id
        self.wR = m.body("wheel_R").id
        self.wheel_r = 0.04
        self.jid = lambda n: m.joint(n).id
        self.aid = lambda n: m.actuator(n).id
        self.hL = m.jnt_qposadr[self.jid("hip_L")]
        self.hR = m.jnt_qposadr[self.jid("hip_R")]
        self.root_q = m.jnt_qposadr[self.jid("root_free")]
        self.root_d = m.jnt_dofadr[self.jid("root_free")]
        self.act_hL = self.aid("act_hip_L")
        self.act_hR = self.aid("act_hip_R")
        self.act_wL = self.aid("act_wheel_L")
        self.act_wR = self.aid("act_wheel_R")
        self.max_step = (SERVO_DEG_S / LEG_SPAN_DEG) * m.opt.timestep

    def solve_pose(self, legL, legR, warm, nsteps=2500):
        """Ghim base z=0.5, thang; ramp hip den leg_to_hip(leg) -> 4-bar on dinh."""
        m = self.m
        tmp = mujoco.MjData(m)
        if warm is not None:
            tmp.qpos[:] = warm
            tmp.qvel[:] = 0.0
        tL, tR = leg_to_hip(legL), leg_to_hip(legR)
        cL = float(tmp.qpos[self.hL]) if warm is not None else tL
        cR = float(tmp.qpos[self.hR]) if warm is not None else tR
        for _ in range(nsteps):
            tmp.qpos[self.root_q:self.root_q + 7] = [0, 0, 0.5, 1, 0, 0, 0]
            tmp.qvel[self.root_d:self.root_d + 6] = 0.0
            cL += clamp(tL - cL, -self.max_step, self.max_step)
            cR += clamp(tR - cR, -self.max_step, self.max_step)
            tmp.ctrl[self.act_hL] = cL
            tmp.ctrl[self.act_hR] = cR
            tmp.ctrl[self.act_wL] = 0.0
            tmp.ctrl[self.act_wR] = 0.0
            mujoco.mj_step(m, tmp)
        if abs(float(tmp.qpos[self.hL]) - tL) > 0.01 or abs(float(tmp.qpos[self.hR]) - tR) > 0.01:
            # chua toi dich -> giai tiep
            for _ in range(nsteps * 2):
                tmp.qpos[self.root_q:self.root_q + 7] = [0, 0, 0.5, 1, 0, 0, 0]
                tmp.qvel[self.root_d:self.root_d + 6] = 0.0
                cL += clamp(tL - cL, -self.max_step, self.max_step)
                cR += clamp(tR - cR, -self.max_step, self.max_step)
                tmp.ctrl[self.act_hL] = cL
                tmp.ctrl[self.act_hR] = cR
                tmp.ctrl[self.act_wL] = 0.0
                tmp.ctrl[self.act_wR] = 0.0
                mujoco.mj_step(m, tmp)
        return tmp.qpos.copy()

    def roll_of(self, q):
        dd = mujoco.MjData(self.m)
        dd.qpos[:] = q
        mujoco.mj_forward(self.m, dd)
        pL = dd.xpos[self.wL] - dd.xpos[self.base]
        pR = dd.xpos[self.wR] - dd.xpos[self.base]
        return float(np.arctan2(-(pL[2] - pR[2]), (pL[1] - pR[1])))

    def apply_roll(self, q, phi):
        q = q.copy()
        quat = np.array([math.cos(0.5 * phi), math.sin(0.5 * phi), 0.0, 0.0])
        qn = np.zeros(4)
        mujoco.mju_mulQuat(qn, quat, q[self.root_q + 3:self.root_q + 7])
        q[self.root_q + 3:self.root_q + 7] = qn / np.linalg.norm(qn)
        return q

    def equil_pitch(self, q):
        q = q.copy()
        for _ in range(12):
            dd = mujoco.MjData(self.m)
            dd.qpos[:] = q
            mujoco.mj_forward(self.m, dd)
            mujoco.mj_comPos(self.m, dd)
            com = dd.subtree_com[self.base]
            wmid = 0.5 * (dd.xpos[self.wL] + dd.xpos[self.wR])
            dx = float(com[0] - wmid[0])
            dz = max(float(com[2] - wmid[2]), 0.02)
            phi = float(np.arctan2(dx, dz))
            if abs(phi) < 1e-5:
                break
            qd = np.array([math.cos(0.5 * phi), 0.0, -math.sin(0.5 * phi), 0.0])
            qn = np.zeros(4)
            mujoco.mju_mulQuat(qn, qd, q[self.root_q + 3:self.root_q + 7])
            q[self.root_q + 3:self.root_q + 7] = qn / np.linalg.norm(qn)
        return q

    def place_floor(self, q):
        q = q.copy()
        dd = mujoco.MjData(self.m)
        dd.qpos[:] = q
        mujoco.mj_forward(self.m, dd)
        zc = min(float(dd.xpos[self.wL][2]), float(dd.xpos[self.wR][2]))
        q[self.root_q + 2] += (self.wheel_r - zc)
        return q

    def pitch_of(self, q):
        return pitch_roll_of_R(quat_to_R(q[self.root_q + 3:self.root_q + 7]))[0]


def build_eq_table(xml_path=XML_PATH, cache=EQ_CACHE, verbose=False):
    kin = _Kin(xml_path)
    n = len(LEG_GRID)
    pitch_eq = np.zeros((n, n), dtype=np.float64)
    hip_err = np.zeros((n, n), dtype=np.float64)
    warm = kin.solve_pose(0.5, 0.5, None, nsteps=2500)
    order = []
    for i in range(n):
        for j in range(n):
            order.append((i, j))
    # di dan tu (0.5,0.5) ra xung quanh de warm-start it sai nhanh
    mid = 3
    order.sort(key=lambda ij: abs(ij[0] - mid) + abs(ij[1] - mid))
    for (i, j) in order:
        lL, lR = float(LEG_GRID[i]), float(LEG_GRID[j])
        q = kin.solve_pose(lL, lR, warm, nsteps=1200)
        warm = q
        hip_err[i, j] = max(abs(float(q[kin.hL]) - leg_to_hip(lL)),
                            abs(float(q[kin.hR]) - leg_to_hip(lR)))
        phi = kin.roll_of(q)
        qe = kin.equil_pitch(kin.apply_roll(q, phi))
        pitch_eq[i, j] = kin.pitch_of(qe)
        if verbose:
            print("  leg(%.2f,%.2f) pitch_eq=%.3f deg hip_err=%.4f" %
                  (lL, lR, math.degrees(pitch_eq[i, j]), hip_err[i, j]), flush=True)
    reset_q = np.zeros((n, kin.m.nq), dtype=np.float64)
    for i, h in enumerate(LEG_GRID):
        q = kin.solve_pose(float(h), float(h), warm, nsteps=1500)
        phi = kin.roll_of(q)
        qe = kin.equil_pitch(kin.apply_roll(q, phi))
        reset_q[i] = kin.place_floor(qe)
    np.savez(cache, legs=LEG_GRID, pitch_eq=pitch_eq, hip_err=hip_err, reset_qpos=reset_q)
    return dict(legs=LEG_GRID, pitch_eq=pitch_eq, hip_err=hip_err, reset_qpos=reset_q)


def load_eq_table(cache=EQ_CACHE, xml_path=XML_PATH):
    if not os.path.exists(cache):
        return build_eq_table(xml_path, cache)
    d = np.load(cache)
    return dict(legs=d["legs"], pitch_eq=d["pitch_eq"], hip_err=d["hip_err"],
                reset_qpos=d["reset_qpos"])


def interp2d(x, y, legs, table):
    x = float(clamp(x, legs[0], legs[-1]))
    y = float(clamp(y, legs[0], legs[-1]))
    ix = int(np.searchsorted(legs, x) - 1)
    ix = max(0, min(len(legs) - 2, ix))
    iy = int(np.searchsorted(legs, y) - 1)
    iy = max(0, min(len(legs) - 2, iy))
    tx = (x - legs[ix]) / (legs[ix + 1] - legs[ix])
    ty = (y - legs[iy]) / (legs[iy + 1] - legs[iy])
    return float((1 - tx) * (1 - ty) * table[ix, iy] + tx * (1 - ty) * table[ix + 1, iy]
                 + (1 - tx) * ty * table[ix, iy + 1] + tx * ty * table[ix + 1, iy + 1])


def pitch_eq_at(leg_L, leg_R, legs=None, table=None):
    if legs is None or table is None:
        d = load_eq_table()
        legs, table = d["legs"], d["pitch_eq"]
    return interp2d(leg_L, leg_R, legs, table)


class Robot8InnerEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 100}

    def __init__(self, xml_path=XML_PATH, cache=EQ_CACHE, control_hz=100.0,
                 enable_bumps=False, enable_dr=False, max_steps=None, enable_terrain=False):
        super().__init__()
        self.enable_terrain = bool(enable_terrain)
        if self.enable_terrain and xml_path == XML_PATH and os.path.exists(XML_PATH_S4):
            xml_path = XML_PATH_S4
        self.xml_path = xml_path
        self.enable_bumps = bool(enable_bumps)
        self.enable_dr = bool(enable_dr)
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.control_hz = float(control_hz)
        self.frame_skip = max(1, int(round(1.0 / (self.control_hz * m.opt.timestep))))
        self.dt = m.opt.timestep * self.frame_skip
        self.max_steps = int(max_steps) if max_steps is not None else int(round(30.0 / self.dt))
        self.base = m.body("base_link").id
        self.wL = m.body("wheel_L").id
        self.wR = m.body("wheel_R").id
        self.floor_gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.root_jid = m.joint("root_free").id
        self.root_q = int(m.jnt_qposadr[self.root_jid])
        self.root_d = int(m.jnt_dofadr[self.root_jid])
        self.wL_jid = m.joint("wheel_L_j").id
        self.wR_jid = m.joint("wheel_R_j").id
        self.wL_q = int(m.jnt_qposadr[self.wL_jid])
        self.wR_q = int(m.jnt_qposadr[self.wR_jid])
        self.wL_d = int(m.jnt_dofadr[self.wL_jid])
        self.wR_d = int(m.jnt_dofadr[self.wR_jid])
        self.hipL_q = int(m.jnt_qposadr[m.joint("hip_L").id])
        self.hipR_q = int(m.jnt_qposadr[m.joint("hip_R").id])
        self.act_hip_L = m.actuator("act_hip_L").id
        self.act_hip_R = m.actuator("act_hip_R").id
        self.act_wL = m.actuator("act_wheel_L").id
        self.act_wR = m.actuator("act_wheel_R").id
        self.s_quat = int(m.sensor_adr[m.sensor("base_quat").id])
        self.s_gyro = int(m.sensor_adr[m.sensor("imu_gyro").id])
        # bump/ramp mocap ids (XML S3 chi co bump_1..2; XML S4 co bump_1..4 + ramp_1)
        self.bump_mid = []
        self.bump_gid = []
        for _k in (1, 2, 3, 4):
            _bn = "bump_%d" % _k
            if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, _bn) >= 0:
                self.bump_mid.append(int(m.body_mocapid[m.body(_bn).id]))
                self.bump_gid.append(int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, _bn + "_geom")))
        self.ramp_ids = {}       # goc (deg) -> mocap id: ramp_1=9deg, ramp_8deg, ramp_7deg
        for _ang, _bn in ((9, "ramp_1"), (8, "ramp_8deg"), (7, "ramp_7deg")):
            if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, _bn) >= 0:
                self.ramp_ids[_ang] = int(m.body_mocapid[m.body(_bn).id])
        self.ramp_mid = self.ramp_ids.get(9, -1)   # compat: ramp 9 deg
        self.ramp_gid = -1
        if self.ramp_mid >= 0:
            self.ramp_gid = int(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "ramp_up"))
        self._ramp_angle = 9
        self.grav0 = np.array(m.opt.gravity, copy=True)

        d = load_eq_table(cache, xml_path)
        self.eq_legs = np.asarray(d["legs"], dtype=np.float64)
        self.eq_pitch = np.asarray(d["pitch_eq"], dtype=np.float64)
        self.eq_reset = np.asarray(d["reset_qpos"], dtype=np.float64)

        # S4-v2: vong Roll khop 100% firmware (kp_roll=0.15, ki_roll=2.0, kd_roll=0.02, dh_rate_max=0.80)
        self.leg_ctrl = RollPriorityLegController(k_ff=0.71, deadband_rad=math.radians(0.8),
                                                  h_min=0.20, h_max=0.80, dh_max=0.30,
                                                  h_rate_max=0.30, dh_rate_max=0.80)
        # S4: vong ngoai "uu tien thang bang #1" (thay PositionHoldController)
        self.pos_ctrl = BalanceFirstDriveController()
        self.yaw_ctrl = YawController()

        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(14,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

        self.w_cmd = np.zeros(2, dtype=np.float64)
        self.prev_a = np.zeros(2, dtype=np.float64)
        self.prev_a2 = np.zeros(2, dtype=np.float64)
        self.x_prev = 0.0
        self.ep_steps = 0
        self.cmd_v_goal = 0.0
        self.cmd_wz_goal = 0.0
        self.cmd_h_goal = 0.5
        self.cmd_roll = 0.0
        self.cmd_pitch_noise = 0.0
        self.next_cmd_step = 0
        self.next_noise_step = 0
        self.cmd_pitch_cur = 0.0
        self.cmd_wz_cur = 0.0
        self.leg_L = 0.5
        self.leg_R = 0.5
        self._last_obs = np.zeros(14, dtype=np.float32)
        self.np_random = np.random.default_rng(0)
        self._reset_tasks = 0
        # DR state / goc de khoi phuc
        self._base_mass0 = float(m.body_mass[self.base])
        self._base_ipos0 = np.array(m.body_ipos[self.base], copy=True)
        self._floor_fric0 = float(m.geom_friction[self.floor_gid, 0])
        self.latency_steps = 1
        self._act_q = [np.zeros(2) for _ in range(4)]
        self._obs_q = [np.zeros(14, dtype=np.float32) for _ in range(4)]
        self.imu_bias_p = 0.0
        self.imu_bias_r = 0.0
        self.imu_gyro_bias = np.zeros(3)
        self._push_next_t = 1e9
        self._push_left = 0
        self._push_force = np.zeros(2)
        self._ep_time = 0.0
        self._manual_push_left = 0
        self._manual_push_force = np.zeros(2)
        # S4: DR LPF obs pitch/roll + he so dap ung gia toc banh
        self._lpf_alpha = 1.0
        self._wheel_acc_scale = 1.0
        self._pitch_lpf = 0.0
        self._roll_lpf = 0.0
        # S4: terrain
        self._terrain_type = -1
        self._terrain_params = {}
        self._script = []
        self._script_idx = 0
        self._ramp_dx = 0.35

    # ------------------------------------------------------------- helpers
    def _gravity_pitch_roll(self, R):
        """Pitch/roll theo huong TRONG LUC THUC (kieu IMU): khop firmware (pitch_raw).
        Khi gravity xoay (dốc), day la pitch/roll trong he the gioi, khong phai he mat san."""
        g = np.asarray(self.model.opt.gravity, dtype=np.float64)
        n = float(np.linalg.norm(g))
        if n < 1e-9:
            return pitch_roll_of_R(R)
        gb = R.T @ (g / n)
        return (float(math.atan2(gb[0], -gb[2])),
                float(math.asin(np.clip(-gb[1], -1.0, 1.0))))

    def _read(self):
        quat = self.data.sensordata[self.s_quat:self.s_quat + 4]
        R = quat_to_R(quat)
        pitch, roll = self._gravity_pitch_roll(R)
        gw_sensor = np.asarray(self.data.sensordata[self.s_gyro:self.s_gyro + 3], dtype=np.float64)
        # FIX he toa do: sensor <gyro> cua MuJoCo tra van toc goc trong HE CUA SENSOR (body),
        # KHONG phai world -> khong nhan R^T (truoc day R^T lam sai lech theo yaw/pitch).
        g_body = gw_sensor.copy()
        gw_world = R @ g_body
        return R, pitch, roll, gw_world, g_body

    def _x_step(self):
        thL = float(self.data.qpos[self.wL_q])
        thR = -float(self.data.qpos[self.wR_q])      # quy uoc doi xung: chay tien ca 2 > 0
        return 0.5 * (thL + thR) * WHEEL_R

    def _yaw(self):
        # goc yaw tu quat (z-yaw, FLU)
        q = self.data.qpos[self.root_q + 3:self.root_q + 7]
        R = quat_to_R(q)
        return float(math.atan2(R[1, 0], R[0, 0]))

    def _bad_floor(self):
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a == self.floor_gid:
                    bid = int(self.model.geom_bodyid[b])
                    if bid not in (self.wL, self.wR):
                        return True
        return False

    def _sample_task(self):
        rng = self.np_random
        u = rng.random()
        # doan xoay (wz_goal != 0) chiem ~35% (20% xoay tai cho + 15% vua chay vua xoay nhe)
        if u < 0.25:
            v_goal, wz_goal = 0.0, 0.0
        elif u < 0.65:
            v_goal = float(rng.uniform(-0.30, 0.30))
            wz_goal = 0.0
            if abs(v_goal) < 0.08:
                v_goal = math.copysign(0.15, v_goal if v_goal != 0 else 1.0)
        elif u < 0.85:
            v_goal, wz_goal = 0.0, float(rng.uniform(-1.5, 1.5))
        else:
            v_goal = float(rng.uniform(-0.15, 0.15))
            wz_goal = float(rng.uniform(-0.8, 0.8))
        h_goal = float(rng.uniform(0.20, 0.80))
        roll = float(math.radians(10.0) * rng.uniform(-1.0, 1.0)) if rng.random() < 0.30 else 0.0
        self.cmd_v_goal, self.cmd_wz_goal, self.cmd_h_goal, self.cmd_roll = v_goal, wz_goal, h_goal, roll
        self.next_cmd_step = self.ep_steps + int(rng.uniform(4.0, 8.0) / self.dt)

    def _hide_bumps(self):
        for mp in self.bump_mid:
            self.data.mocap_pos[mp] = [0.0, 0.0, -1.0]
            self.data.mocap_quat[mp] = [1.0, 0.0, 0.0, 0.0]
        for mp in self.ramp_ids.values():
            self.data.mocap_pos[mp] = [0.0, 0.0, -1.0]
            self.data.mocap_quat[mp] = [1.0, 0.0, 0.0, 0.0]
        self.model.opt.gravity[:] = self.grav0

    def _place_bumps(self):
        """S3: mac dinh giau; enable_bumps: 1 bump ngau nhien (giu tuong thich)."""
        self._hide_bumps()
        if self.enable_terrain:
            return False
        if not self.enable_bumps:
            return False
        if self.cmd_roll != 0.0:
            return False
        if self.np_random.random() >= 0.35:
            return False
        if len(self.bump_mid) < 2:
            return False
        H = float(self.np_random.uniform(0.010, 0.022))
        side = int(self.np_random.integers(0, 2))
        y = 0.086 if side == 0 else -0.086
        x = float(self.data.qpos[self.root_q] + self.np_random.uniform(0.45, 0.80))
        theta = math.radians(14.0)                         # doc vat
        hx, hy, hz = 0.060, 0.050, 0.010
        zc = H - (hx * math.sin(theta) + hz * math.cos(theta))  # dinh go ~ H
        mp = self.bump_mid[side]
        self.data.mocap_pos[mp] = [x, y, zc]
        self.data.mocap_quat[mp] = [math.cos(0.5 * theta), 0.0, -math.sin(0.5 * theta), 0.0]
        self._bump_info = dict(side=side, x=x, y=y, H=H)
        return True

    # ------------------------------------------------------- terrain S4 ---
    def _yaw_quat(self, yaw):
        return np.array([math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)])

    def _set_gravity_slope_rad(self, alpha, beta):
        """Xoay gravity: doc doc alpha (+ = doc len theo +x robot) + suon ngang beta."""
        g = -float(self.grav0[2])
        ca, sa = math.cos(alpha), math.sin(alpha)
        cb, sb = math.cos(beta), math.sin(beta)
        # Ry(alpha) @ (0,0,-g) = (-g sin a, 0, -g cos a); Rx(beta) xoay tiep quanh x
        self.model.opt.gravity[:] = [-g * sa, g * ca * sb, -g * ca * cb]

    def _align_gravity_pitch(self, base_qpos=None):
        """Xoay pitch (quanh truc y) tu tu the goc tu do (base_qpos, mac dinh tu the reset phang)
        den can bang tinh theo gravity hien tai (CoM tren duong trong luc qua tiep diem), roi dat banh cham san.
        Tim nghiem gan 0 nhat (scan -6..+32 deg) de khong chon nham nghiem khac.
        """
        m, d = self.model, self.data
        gx, gz = float(m.opt.gravity[0]), float(m.opt.gravity[2])
        if abs(gz) < 1e-6:
            return
        if base_qpos is None:
            base_qpos = getattr(self, "_qpos_flat_reset", None)
        if base_qpos is not None:
            d.qpos[:] = base_qpos
        # gravity nghien theo truc +x the gioi => dua yaw ve 0 de robot huong doc (dung doc doc)
        yaw_b = self._yaw()
        if abs(yaw_b) > 1e-6:
            qb = np.asarray(d.qpos[self.root_q + 3:self.root_q + 7], dtype=np.float64)
            qz = np.array([math.cos(-0.5 * yaw_b), 0.0, 0.0, math.sin(-0.5 * yaw_b)])
            qn = np.zeros(4)
            mujoco.mju_mulQuat(qn, qz, qb)
            d.qpos[self.root_q + 3:self.root_q + 7] = qn / np.linalg.norm(qn)
            mujoco.mj_forward(m, d)
        q0 = d.qpos.copy()

        def _apply(delta):
            d.qpos[:] = q0
            q = np.asarray(q0[self.root_q + 3:self.root_q + 7], dtype=np.float64)
            qd = np.array([math.cos(0.5 * delta), 0.0, -math.sin(0.5 * delta), 0.0])
            qn = np.zeros(4)
            mujoco.mju_mulQuat(qn, qd, q)
            d.qpos[self.root_q + 3:self.root_q + 7] = qn / np.linalg.norm(qn)
            d.qvel[:] = 0.0
            mujoco.mj_forward(m, d)
            zc = min(float(d.xpos[self.wL][2]), float(d.xpos[self.wR][2]))
            d.qpos[self.root_q + 2] += 0.04 - zc
            mujoco.mj_forward(m, d)
            mujoco.mj_comPos(m, d)
            com = d.subtree_com[self.base]
            wx = 0.5 * (float(d.xpos[self.wL][0]) + float(d.xpos[self.wR][0]))
            return (com[0] - wx) * gz - com[2] * gx   # moment quanh tiep diem (0 = can bang)

        # scan tim khoang doi dau GAN delta=0 nhat (quet ra 2 phia: 0, -1, +1, -2, +2 ...)
        # quy uoc: delta am = pitch TANG (theo qd = Ry(-delta)) => doc len +x can delta ~ -1.7*alpha
        seq = [0.0]
        for k in range(1, 35):
            seq.append(-1.0 * k)
            seq.append(+1.0 * k)
        lo = hi = None
        prev_d = prev_f = None
        for d_deg in seq:
            dl = math.radians(d_deg)
            f = _apply(dl)
            if prev_f is not None and (prev_f == 0.0 or prev_f * f <= 0.0):
                lo, hi = prev_d, dl
                break
            prev_d, prev_f = dl, f
        if lo is None:
            d.qpos[:] = q0
            mujoco.mj_forward(m, d)
            return
        flo = _apply(lo)
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            fm = _apply(mid)
            if abs(fm) < 1e-8:
                break
            if (fm > 0.0) == (flo > 0.0):
                lo, flo = mid, fm
            else:
                hi = mid
        _apply(0.5 * (lo + hi))
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)

    def _quat_mul(self, a, b):
        out = np.zeros(4)
        mujoco.mju_mulQuat(out, np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64))
        return out / np.linalg.norm(out)

    def _place_bump(self, mp, x, y, z, H, yaw=0.0, theta=math.radians(14.0)):
        hx, hz = 0.060, 0.010
        zc = H - (hx * math.sin(theta) + hz * math.cos(theta))
        qt = np.array([math.cos(0.5 * theta), 0.0, -math.sin(0.5 * theta), 0.0])
        q = self._quat_mul(self._yaw_quat(yaw), qt) if abs(yaw) > 1e-9 else qt
        self.data.mocap_pos[mp] = [float(x), float(y), float(zc + z)]
        self.data.mocap_quat[mp] = q

    def _place_bump_chain_ahead(self, n=4, first=0.30, sep_lo=0.20, sep_hi=0.35,
                                h_lo=0.010, h_hi=0.022, side0=None, hs=None):
        """Chuoi go so le trai/phai dat truoc huong chay (theo yaw hien tai)."""
        rng = self.np_random
        n = min(int(n), len(self.bump_mid))
        rx = float(self.data.qpos[self.root_q])
        ry = float(self.data.qpos[self.root_q + 1])
        yaw = self._yaw()
        cy, sy = math.cos(yaw), math.sin(yaw)
        d = float(first)
        side = int(rng.integers(0, 2)) if side0 is None else int(side0)
        for k in range(n):
            H = float(rng.uniform(h_lo, h_hi)) if hs is None else float(hs[k])
            dy = 0.086 if side == 0 else -0.086
            x = rx + cy * d - sy * dy
            y = ry + sy * d + cy * dy
            self._place_bump(self.bump_mid[k], x, y, 0.0, H, yaw=yaw)
            d += float(rng.uniform(sep_lo, sep_hi))
            side = 1 - side
        self._bump_info = dict(chain=n, first=first)
        return True

    def _place_ramp(self, dx=0.35, yaw=None, angle_deg=9):
        mp = self.ramp_ids.get(int(angle_deg), -1)
        if mp < 0:
            return False
        if yaw is None:
            yaw = self._yaw()
        rx = float(self.data.qpos[self.root_q])
        ry = float(self.data.qpos[self.root_q + 1])
        self.data.mocap_pos[mp] = [rx + float(dx) * math.cos(yaw),
                                   ry + float(dx) * math.sin(yaw), 0.0]
        self.data.mocap_quat[mp] = self._yaw_quat(yaw)
        self._ramp_dx = float(dx)
        self._ramp_angle = int(angle_deg)
        self.ramp_mid = mp
        return True

    def _init_slope_ipitch(self):
        """Sau khi align doc: dat san i_pitch = delta_pitch_eq (tranh soc buoc nhay +~12 deg o t=0)."""
        try:
            _R, p, _r, _gw, _gb = self._read()
            peq = interp2d(self.leg_L, self.leg_R, self.eq_legs, self.eq_pitch)
            delta = float(p) - float(peq)
            pc = self.pos_ctrl
            if hasattr(pc, "i_pitch") and hasattr(pc, "i_pitch_max"):
                lim = float(pc.i_pitch_max)
                pc.i_pitch = max(-lim, min(lim, delta))
        except Exception:
            pass

    def _tilt_pose_h050(self):
        """Pose phang h=0.50 (eq_reset[3]) + leg_ctrl h_ramp=0.50 truoc khi align doc."""
        q = self.eq_reset[3].copy()
        self.data.qpos[:] = q
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        if hasattr(self.leg_ctrl, "reset"):
            self.leg_ctrl.reset(0.50)

    def set_terrain(self, kind="flat", **kw):
        """Ep kieu dia hinh (eval / manual): flat | tilt | ramp | bumps."""
        self._hide_bumps()
        self._terrain_type = -1
        self._terrain_params = {"kind": kind}
        k = str(kind).lower()
        if k == "tilt":
            alpha = math.radians(float(kw.get("alpha_deg", 0.0)))
            beta = math.radians(float(kw.get("beta_deg", 0.0)))
            self._set_gravity_slope_rad(alpha, beta)
            self._tilt_pose_h050()               # h0 = 0.50 (eval) truoc khi align
            self._align_gravity_pitch(base_qpos=self.eq_reset[3])
            self._init_slope_ipitch()
            self._terrain_type = 1
            self._terrain_params = dict(kind="tilt", alpha=alpha, beta=beta)
        elif k == "ramp":
            ang = int(kw.get("angle_deg", 9))
            self._place_ramp(float(kw.get("dx", 0.35)), angle_deg=ang)
            self._terrain_type = 2
            self._terrain_params = dict(kind="ramp", dx=float(kw.get("dx", 0.35)), angle_deg=ang)
        elif k == "bumps":
            self._place_bump_chain_ahead(n=int(kw.get("n", 3)), first=float(kw.get("first", 0.35)),
                                         sep_lo=float(kw.get("sep_lo", 0.25)),
                                         sep_hi=float(kw.get("sep_hi", 0.35)),
                                         h_lo=float(kw.get("h_lo", 0.015)),
                                         h_hi=float(kw.get("h_hi", 0.020)),
                                         side0=kw.get("side0", None), hs=kw.get("hs", None))
            self._terrain_type = 3
            self._terrain_params = dict(kind="bumps", n=int(kw.get("n", 3)))
        elif k != "flat":
            raise ValueError("terrain kind khong hop le: %r" % kind)
        return self._terrain_type

    def _setup_terrain(self):
        """S4: 25% flat+push / 25% gravity tilt / 25% ramp / 25% bump chain."""
        self._hide_bumps()
        self._script = []
        self._script_idx = 0
        rng = self.np_random
        if not self.enable_terrain:
            self._terrain_type = -1
            return
        t = int(rng.integers(0, 4))
        self._terrain_type = t
        if t == 1:
            alpha = float(rng.uniform(-math.radians(10.0), math.radians(10.0)))
            beta = float(rng.uniform(-math.radians(5.0), math.radians(5.0)))
            self._set_gravity_slope_rad(alpha, beta)
            self._align_gravity_pitch()
            self._init_slope_ipitch()
            self._terrain_params = dict(kind="tilt", alpha=alpha, beta=beta)
        elif t == 2:
            ang = int(rng.choice([7, 8, 9]))
            dx = float(rng.uniform(0.35, 0.50))
            self._place_ramp(dx, angle_deg=ang)
            v = float(rng.uniform(0.20, 0.30))
            stop_x = dx + 1.0 * math.cos(math.radians(ang)) + 0.30
            dur = max(4.0, stop_x / max(v, 0.1))
            self._script = [(v, 0.0, 0.50, 0.0, dur), (0.0, 0.0, 0.50, 0.0, 5.0)]
            self._terrain_params = dict(kind="ramp", dx=dx, v=v, angle_deg=ang)
        elif t == 3:
            self._place_bump_chain_ahead(n=4, first=0.30)
            v = float(rng.uniform(0.18, 0.28))
            self._script = [(v, 0.0, 0.50, 0.0, 7.0), (0.0, 0.0, 0.50, 0.0, 4.0),
                            (v, 0.0, 0.50, 0.0, 7.0), (0.0, 0.0, 0.50, 0.0, 4.0)]
            self._terrain_params = dict(kind="bumps", n=4, v=v)
        else:
            self._terrain_params = dict(kind="flat_push")

    def _next_task(self):
        """Task tiep theo: terrain script (ramp/bump) hoac random nhu S3."""
        if self.enable_terrain and self._terrain_type in (2, 3) and self._script:
            if self._script_idx < len(self._script):
                item = self._script[self._script_idx]
                self._script_idx += 1
            else:
                item = self._script[-1]
            v, wz, h, roll, dur = item
            if self._terrain_type == 3 and abs(v) > 0.05:
                self._place_bump_chain_ahead(n=4, first=0.30)
            self.cmd_v_goal = float(v)
            self.cmd_wz_goal = float(wz)
            self.cmd_h_goal = float(h)
            self.cmd_roll = float(roll)
            self.next_cmd_step = self.ep_steps + int(float(dur) / self.dt)
            return
        self._sample_task()

    def _obs(self):
        R, pitch, roll, gw, g_body = self._read()
        if self.enable_dr:
            pitch = pitch + self.imu_bias_p + float(self.np_random.normal(0.0, 0.008))
            roll = roll + self.imu_bias_r + float(self.np_random.normal(0.0, 0.008))
            g_body = g_body + self.imu_gyro_bias + self.np_random.normal(0.0, 0.03, size=3)
        # S4 DR: LPF nhe tren pitch/roll obs (mo phong tre pha bo loc GY-6500)
        self._pitch_lpf += self._lpf_alpha * (pitch - self._pitch_lpf)
        self._roll_lpf += self._lpf_alpha * (roll - self._roll_lpf)
        pitch, roll = self._pitch_lpf, self._roll_lpf
        w = self.data.qvel[[self.wL_d, self.wR_d]]
        w_L_std = float(w[0])
        w_R_std = -float(w[1])
        obs = np.array([
            pitch, roll,
            g_body[0], g_body[1], g_body[2],
            w_L_std / WHEEL_VEL_MAX, w_R_std / WHEEL_VEL_MAX,
            self.leg_L, self.leg_R,
            self.prev_a[0], self.prev_a[1],
            self.cmd_pitch_cur, self.cmd_roll, self.cmd_wz_cur,
        ], dtype=np.float32)
        return obs

    # --------------------------------------------------------------- gym API
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.np_random = np.random.default_rng(seed)
        m, d = self.model, self.data
        idx = int(self.np_random.integers(0, len(self.eq_legs)))
        h0 = float(self.eq_legs[idx])
        d.qpos[:] = self.eq_reset[idx]
        if self.enable_dr:
            # S3: random yaw khoi tao trong [-pi, +pi] (quay quaternion quanh Z) -> bat bien yaw
            yaw_r = float(self.np_random.uniform(-math.pi, math.pi))
            qz = np.array([math.cos(0.5 * yaw_r), 0.0, 0.0, math.sin(0.5 * yaw_r)])
            qn = np.zeros(4)
            mujoco.mju_mulQuat(qn, qz, d.qpos[self.root_q + 3:self.root_q + 7])
            d.qpos[self.root_q + 3:self.root_q + 7] = qn / np.linalg.norm(qn)
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        self.ep_steps = 0
        self.w_cmd[:] = 0.0
        self.prev_a[:] = 0.0
        self.prev_a2[:] = 0.0
        self.leg_ctrl.reset(h0)
        self.leg_L, self.leg_R = self.leg_ctrl.step(h0, 0.0, 0.0, 0.0, self.dt)
        self.x_prev = self._x_step()
        self.pos_ctrl.reset(self.x_prev)
        self.yaw_ctrl.reset(self._yaw())
        self.cmd_pitch_noise = 0.0
        self.cmd_pitch_cur = 0.0
        self.cmd_wz_cur = 0.0
        self._reset_tasks += 1
        yaw0 = self._yaw()
        self._qpos_flat_reset = d.qpos.copy()   # tu the goc chua nghieng (de can bang doc)
        # S4: dia hinh (truoc task de script ramp/bump) + task dau tien
        if self.enable_terrain:
            self._setup_terrain()
            if self._script:
                self._next_task()
            else:
                self._sample_task()
                self._sample_task()
            self.yaw_ctrl.reset(yaw0)
            self._place_bumps_after_reset = False
        else:
            # task dau tien
            self._sample_task()
            self._sample_task()   # tranh truong hop task dau = stand
            # khong cho yaw_ref lech
            self.yaw_ctrl.reset(yaw0)
            self._place_bumps_after_reset = self._place_bumps()
        R0 = quat_to_R(d.qpos[self.root_q + 3:self.root_q + 7])
        pitch0, roll0 = self._gravity_pitch_roll(R0)
        # ---- DR (chi khi enable_dr) ----
        m.body_mass[self.base] = self._base_mass0
        m.body_ipos[self.base] = self._base_ipos0
        m.geom_friction[self.floor_gid, 0] = self._floor_fric0
        if self.enable_dr:
            m.body_mass[self.base] = self._base_mass0 * float(self.np_random.uniform(0.85, 1.15))
            ip = self._base_ipos0.copy()
            ip[0] += float(self.np_random.uniform(-0.008, 0.008))
            ip[2] += float(self.np_random.uniform(-0.008, 0.008))
            m.body_ipos[self.base] = ip
            m.geom_friction[self.floor_gid, 0] = float(self.np_random.uniform(0.5, 1.3))
            self.imu_bias_p = float(self.np_random.uniform(-0.015, 0.015))
            self.imu_bias_r = float(self.np_random.uniform(-0.015, 0.015))
            self.imu_gyro_bias = self.np_random.uniform(-0.02, 0.02, size=3)
            self.latency_steps = int(self.np_random.integers(1, 5))
            self._push_next_t = float(self.np_random.uniform(4.0, 7.0))
            # S4-v2 DR: LPF pitch/roll obs [0.75,1.0] + he so dap ung gia toc banh [0.88,1.0]
            self._lpf_alpha = float(self.np_random.uniform(0.75, 1.0))
            self._wheel_acc_scale = float(self.np_random.uniform(0.88, 1.0))
        else:
            self.imu_bias_p = 0.0
            self.imu_bias_r = 0.0
            self.imu_gyro_bias = np.zeros(3)
            self.latency_steps = 0
            self._push_next_t = 1e9
            self._lpf_alpha = 1.0
            self._wheel_acc_scale = 1.0
        if self.enable_terrain and self._terrain_type == 0:
            # 25% flat + day manh 1.5-3.5 N
            self._push_next_t = float(self.np_random.uniform(3.0, 6.0))
        self._pitch_lpf = float(pitch0 + (self.imu_bias_p if self.enable_dr else 0.0))
        self._roll_lpf = float(roll0 + (self.imu_bias_r if self.enable_dr else 0.0))
        self._push_left = 0
        self._push_force[:] = 0.0
        self._ep_time = 0.0
        self._act_hist = []
        d.xfrc_applied[self.base, :] = 0.0
        mujoco.mj_forward(m, d)
        obs = self._obs()
        self._obs_hist = [obs.copy() for _ in range(self.latency_steps)]
        self._last_obs = obs
        return obs, {}

    def step(self, action):
        m, d = self.model, self.data
        a = np.asarray(action, dtype=np.float64)
        a = np.clip(a, -1.0, 1.0).reshape(2)
        self.ep_steps += 1
        dt = self.dt
        self._ep_time += dt
        # ---- action delay (0 = khong tre, DR: 1..4 buoc) ----
        self._act_hist.append(a.copy())
        if len(self._act_hist) > self.latency_steps:
            a_use = self._act_hist.pop(0)
        else:
            a_use = np.zeros(2, dtype=np.float64)

        # ---- lenh nhiem vu ----
        if self.ep_steps >= self.next_cmd_step:
            self._next_task()
            if not self.enable_terrain:
                self._place_bumps()
        if self.ep_steps >= self.next_noise_step:
            self.cmd_pitch_noise = float(self.np_random.uniform(-math.radians(1.5), math.radians(1.5)))
            self.next_noise_step = self.ep_steps + int(self.np_random.uniform(0.2, 0.6) / dt)

        # ---- do trang thai ----
        R, pitch, roll, gw, g_body = self._read()
        if self.enable_dr:
            pitch_m = pitch + self.imu_bias_p + float(self.np_random.normal(0.0, 0.008))
            roll_m = roll + self.imu_bias_r + float(self.np_random.normal(0.0, 0.008))
            g_body_m = g_body + self.imu_gyro_bias + self.np_random.normal(0.0, 0.03, size=3)
        else:
            pitch_m, roll_m, g_body_m = pitch, roll, g_body
        w = d.qvel[[self.wL_d, self.wR_d]]
        w_std = np.array([float(w[0]), -float(w[1])])
        x_step = self._x_step()
        v_step = (x_step - self.x_prev) / dt
        yaw = self._yaw()

        # ---- vong ngoai ----
        pitch_eq_ctl = interp2d(self.leg_L, self.leg_R, self.eq_legs, self.eq_pitch)
        # S4: cong thang bang do sai so TRACKING cua RL (pitch - (pitch_eq + cmd_pitch truoc)),
        # de tren doc cmd_pitch/i_pitch van tich luy duoc (khong bi khoa khi pitch lech do doc).
        pitch_err_ctl = pitch_m - (pitch_eq_ctl + self.cmd_pitch_cur)
        cmd_pitch_raw = self.pos_ctrl.step(self.cmd_v_goal, v_step, self.cmd_h_goal,
                                           pitch_err_ctl, float(g_body_m[1]), dt)
        self.cmd_pitch_cur = float(clamp(cmd_pitch_raw + self.cmd_pitch_noise,
                                         -math.radians(CMD_PITCH_MAX_DEG),
                                         math.radians(CMD_PITCH_MAX_DEG)))
        self.cmd_wz_cur = float(self.yaw_ctrl.step(self.cmd_wz_goal, yaw, dt))
        self.leg_L, self.leg_R = self.leg_ctrl.step(self.cmd_h_goal, self.cmd_roll, roll_m,
                                                    float(g_body_m[0]), dt,
                                                    pitch=pitch_m, gyro_y=float(g_body_m[1]),
                                                    gyro_z=float(g_body_m[2]))

        # ---- action bánh -> w_cmd (quy uoc doi xung) ----
        self.w_cmd = np.clip(self.w_cmd + a_use * (WHEEL_ACC_MAX * self._wheel_acc_scale) * dt,
                             -WHEEL_VEL_MAX, WHEEL_VEL_MAX)
        d.ctrl[self.act_wL] = float(+self.w_cmd[0])
        d.ctrl[self.act_wR] = float(-self.w_cmd[1])
        qh = leg_to_hip(np.array([self.leg_L, self.leg_R]))
        d.ctrl[self.act_hip_L] = float(qh[0])
        d.ctrl[self.act_hip_R] = float(qh[1])

        # ---- DR: luc day nhieu len than (DR: 0.8-1.8 N; terrain flat_push: 0.8-1.8 N), 0.15 s ----
        d.xfrc_applied[self.base, :] = 0.0
        push_en = self.enable_dr or (self.enable_terrain and self._terrain_type == 0)
        if push_en:
            if self._push_left == 0 and self._ep_time >= self._push_next_t:
                self._push_left = int(round(0.15 / dt))
                if self.enable_terrain and self._terrain_type == 0:
                    mag = float(self.np_random.uniform(0.8, 1.8))
                else:
                    mag = float(self.np_random.uniform(0.8, 1.8))
                ang = float(self.np_random.uniform(0.0, 2.0 * math.pi))
                self._push_force[:] = [mag * math.cos(ang), mag * math.sin(ang)]
                self._push_next_t = self._ep_time + float(self.np_random.uniform(4.0, 7.0))
            if self._push_left > 0:
                d.xfrc_applied[self.base, 0:2] = self._push_force
                self._push_left -= 1
        if self._manual_push_left > 0:
            d.xfrc_applied[self.base, 0:2] = self._manual_push_force
            self._manual_push_left -= 1

        # ---- physics ----
        for _ in range(self.frame_skip):
            mujoco.mj_step(m, d)
        self.x_prev = x_step
        last_a = self.prev_a.copy()
        last_a2 = self.prev_a2.copy()
        self.prev_a2 = last_a
        self.prev_a = a.copy()

        # ---- obs / reward ----
        R2, pitch2, roll2, gw2, g_body2 = self._read()
        w2 = d.qvel[[self.wL_d, self.wR_d]]
        w_std2 = np.array([float(w2[0]), -float(w2[1])])
        x_step2 = self._x_step()
        v_step2 = (x_step2 - x_step) / dt
        yaw2 = self._yaw()
        self._last_v = v_step2

        pitch_eq = interp2d(self.leg_L, self.leg_R, self.eq_legs, self.eq_pitch)
        pitch_target = pitch_eq + self.cmd_pitch_cur
        e_pitch = pitch2 - pitch_target
        r_pitch = 3.0 * math.exp(-(e_pitch / 0.05) ** 2)
        r_wz = 1.5 * math.exp(-((float(gw2[2]) - self.cmd_wz_cur) / 0.30) ** 2)
        a_rate = float(np.sum((a - last_a) ** 2))
        a_jerk = float(np.sum((a - 2.0 * last_a + last_a2) ** 2))
        gy_y = float(g_body2[1])
        steady = abs(self.cmd_pitch_noise) < 0.005
        over = np.maximum(0.0, np.abs(w_std2) / WHEEL_VEL_MAX - 0.80)
        r_smooth = -(0.03 * a_rate + 0.015 * a_jerk
                     + (0.10 * min(gy_y * gy_y, 10.0) if steady else 0.0)
                     + 4.0 * float(np.sum(over ** 2)))
        r_alive = 1.0
        reward = r_alive + r_pitch + r_wz + r_smooth
        reward = max(reward, -2.0)          # chan duoi: khong am qua sau khi khoi dau

        term = (abs(pitch2 - pitch_eq) > math.radians(40.0)
                or abs(roll2 - self.cmd_roll) > math.radians(35.0)
                or self._bad_floor())
        trunc = self.ep_steps >= self.max_steps

        if self.enable_dr:
            p2m = pitch2 + self.imu_bias_p + float(self.np_random.normal(0.0, 0.008))
            r2m = roll2 + self.imu_bias_r + float(self.np_random.normal(0.0, 0.008))
            g2m = g_body2 + self.imu_gyro_bias + self.np_random.normal(0.0, 0.03, size=3)
        else:
            p2m, r2m, g2m = pitch2, roll2, g_body2
        # S4 DR: LPF nhe tren pitch/roll obs
        self._pitch_lpf += self._lpf_alpha * (p2m - self._pitch_lpf)
        self._roll_lpf += self._lpf_alpha * (r2m - self._roll_lpf)
        p2m, r2m = self._pitch_lpf, self._roll_lpf
        obs_now = np.array([
            p2m, r2m,
            g2m[0], g2m[1], g2m[2],
            w_std2[0] / WHEEL_VEL_MAX, w_std2[1] / WHEEL_VEL_MAX,
            self.leg_L, self.leg_R,
            self.prev_a[0], self.prev_a[1],
            self.cmd_pitch_cur, self.cmd_roll, self.cmd_wz_cur,
        ], dtype=np.float32)
        self._obs_hist.append(obs_now)
        if len(self._obs_hist) > self.latency_steps:
            obs = self._obs_hist.pop(0)
        else:
            obs = obs_now
        self._last_obs = obs
        info = {
            "pitch": pitch2, "roll": roll2, "pitch_eq": pitch_eq,
            "r_pitch": r_pitch, "r_wz": r_wz, "r_smooth": r_smooth, "r_alive": r_alive,
            "a_rate": a_rate, "a_jerk": a_jerk, "gyro_y": gy_y,
            "v_goal": self.cmd_v_goal, "wz_goal": self.cmd_wz_goal,
            "h_goal": self.cmd_h_goal, "cmd_roll": self.cmd_roll,
            "cmd_pitch": self.cmd_pitch_cur, "cmd_wz": self.cmd_wz_cur,
            "x": x_step2, "v": v_step2,
            "i_pitch": float(getattr(self.pos_ctrl, "i_pitch", 0.0)),
            "gate": float(getattr(self.pos_ctrl, "gate", 1.0)),
            "v_drive": float(getattr(self.pos_ctrl, "v_drive", 0.0)),
            "terrain_type": int(self._terrain_type),
            "wz": float(gw2[2]),
            "max_tau": float(max(abs(float(d.actuator_force[self.act_wL])),
                                 abs(float(d.actuator_force[self.act_wR])))),
            "w_sat": bool(np.max(np.abs(self.w_cmd)) >= WHEEL_VEL_MAX - 0.01),
        }
        return obs, float(reward), bool(term), bool(trunc), info


def colclamp_m4(x):
    return clamp(x, -math.radians(4.0), math.radians(4.0))
