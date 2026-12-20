"""ui_sim_inner_reset_test.py — headless 25 s/lan, đúng logic ui_sim_inner.py (model best_inner_s4).

Kiểm tra reset vì (a) đứng yên, (b) h 0.20<->0.80, (c) roll +-8°, (d) Ramp + Multi-Bump.
In MỌI lần reset kèm lý do (classify_reset của ui_sim_inner) + cặp geom chạm sàn.
"""
import math
import sys

import cloudpickle
import numpy as np

import os
BASE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRETRAINED = os.path.normpath(os.path.join(BASE, "..", "pretrained"))
sys.path.insert(0, BASE)

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize  # noqa: E402

from robot8_inner_env import Robot8InnerEnv  # noqa: E402
from ui_sim_3d import classify_reset, hide_bumps, place_bump  # noqa: E402

MDIR = PRETRAINED
MODE = "best_inner_s4"
MP = MDIR + "\\" + MODE + ".zip"
VP = MDIR + "\\" + MODE + "_vec.pkl"
DEG = 180.0 / math.pi


class UiLogic:
    """Tái hiện App.load/reset_env/step của ui_sim_inner.py (không Tk, không viewer)."""

    def __init__(self):
        self.env = DummyVecEnv([lambda: Robot8InnerEnv(enable_bumps=False, enable_dr=False,
                                                       enable_terrain=True)])
        self.vn = VecNormalize.load(VP, self.env)
        self.vn.training = False
        self.vn.norm_reward = False
        self.model = PPO.load(MP, device="cpu")
        self.e = self.vn.envs[0]
        self.hold_v = 0
        self.hold_y = 0
        self.v_target = 0.25
        self.wz_target = 1.0
        self.h_cmd = 0.50
        self.roll_cmd_deg = 0.0
        self.spawn_bump = False
        self.terrain = False
        self.auto_reset = True
        self.t_sim = 0.0
        self._ep_reported = False
        self._trunc_reported = False
        self.resets = []
        self.done_count = 0
        self.reset_env(first=True)

    def reset_env(self, first=False):
        obs, _ = self.e.reset()
        self.obs = np.asarray(obs, dtype=np.float32).copy()
        self._ep_reported = False
        self._trunc_reported = False
        e = self.e
        e.next_cmd_step = 10 ** 18
        e.next_noise_step = 10 ** 18
        e.cmd_pitch_noise = 0.0
        e.cmd_v_goal = 0.0
        e.cmd_wz_goal = 0.0
        e.cmd_roll = math.radians(self.roll_cmd_deg)
        e.cmd_h_goal = self.h_cmd
        e.yaw_ctrl.reset(e._yaw())
        self.hold_v = 0
        self.hold_y = 0
        hide_bumps(e)
        if self.spawn_bump:
            place_bump(e, 0, 0.018)
        self._apply_terrain()

    def _apply_terrain(self):
        e = self.e
        if not getattr(e, "enable_terrain", False):
            return
        if self.terrain:
            e.set_terrain("ramp", dx=0.40)
            e._place_bump_chain_ahead(n=4, first=0.40 + 2.70 + 0.30)
        else:
            e.set_terrain("flat")
            if self.spawn_bump:
                place_bump(e, 0, 0.018)

    def on_term(self, tag, term, trunc):
        """Giống _handle_env_done: ghi lại nếu xảy ra reset/term/trunc."""
        e = self.e
        line = classify_reset(e, term, trunc, self.t_sim)
        if term:
            self._ep_reported = True
            rec = dict(scn=tag, t=round(self.t_sim, 2), line=line, term=term, trunc=trunc,
                       action=("RESET" if self.auto_reset else "KEEP"), ep_steps=e.ep_steps)
            self.resets.append(rec)
            if self.auto_reset:
                self.done_count += 1
                self.reset_env()
        else:
            if self._trunc_reported:
                return
            self._trunc_reported = True
            self.resets.append(dict(scn=tag, t=round(self.t_sim, 2), line=line, term=term, trunc=trunc,
                                    action="KEEP (không reset vì hết giờ)", ep_steps=e.ep_steps))

    def step(self, tag):
        e = self.e
        e.cmd_v_goal = self.hold_v * float(self.v_target)
        e.cmd_wz_goal = self.hold_y * float(self.wz_target)
        e.cmd_roll = math.radians(self.roll_cmd_deg)
        e.cmd_h_goal = self.h_cmd
        a, _ = self.model.predict(self.vn.normalize_obs(self.obs[None, :]), deterministic=True)
        obs, r, term, trunc, info = e.step(np.asarray(a[0], dtype=np.float64))
        self.obs = np.asarray(obs, dtype=np.float32).copy()
        self.t_sim += e.dt
        if term or trunc:
            self.on_term(tag, term, trunc)

    def run(self, tag, secs, schedule=None, terrain=False, drive_v=0.0):
        self.terrain = terrain
        self.roll_cmd_deg = 0.0
        self.h_cmd = 0.50
        self.hold_v = 0
        self.hold_y = 0
        self.reset_env()
        n = int(round(secs / self.e.dt))
        for k in range(n):
            t = k * self.e.dt
            if schedule:
                h, roll, v = schedule(t)
                if h is not None:
                    self.h_cmd = h
                if roll is not None:
                    self.roll_cmd_deg = roll
                if v is not None:
                    self.hold_v = v
            if drive_v and not schedule:
                self.hold_v = 1 if drive_v > 0 else -1
            self.step(tag)


def main():
    ui = UiLogic()
    # (a) đứng yên 35 s (đủ để chạm max_steps=30 s) — 35 s, không phải 25 s, để bắt trunc
    ui.resets = []
    ui.run("(a) đứng yên 35 s", 35.0, schedule=None, terrain=False, drive_v=0.0)
    # (b) h 0.20 <-> 0.80
    def sched_h(t):
        h = 0.50
        if 2.0 <= t < 6.0:
            h = 0.20
        elif 6.0 <= t < 10.0:
            h = 0.80
        elif 10.0 <= t < 14.0:
            h = 0.20
        elif 14.0 <= t < 18.0:
            h = 0.80
        elif 18.0 <= t < 22.0:
            h = 0.20
        elif 22.0 <= t < 25.0:
            h = 0.50
        return h, None, None
    ui.run("(b) h 0.20<->0.80", 25.0, schedule=sched_h, terrain=False, drive_v=0.0)
    # (c) roll +-8
    def sched_r(t):
        roll = 0.0
        if 2.0 <= t < 6.0:
            roll = 8.0
        elif 6.0 <= t < 10.0:
            roll = -8.0
        elif 10.0 <= t < 14.0:
            roll = 8.0
        elif 14.0 <= t < 18.0:
            roll = -8.0
        elif 22.0 <= t < 25.0:
            roll = 8.0
        return None, roll, None
    ui.run("(c) roll ±8°", 25.0, schedule=sched_r, terrain=False, drive_v=0.0)
    # (d) Ramp + Multi-Bump, chạy tới 0.25 m/s
    ui.run("(d) Ramp + Multi-Bump", 25.0, schedule=None, terrain=True, drive_v=0.25)

    print("=" * 120)
    print("S4-v2 (best_inner_s4) | headless theo đúng logic ui_sim_inner.py")
    print("Tổng số sự kiện reset/term/trunc: %d" % len(ui.resets))
    print("=" * 120)
    for i, r in enumerate(ui.resets):
        print("[%02d] %s" % (i + 1, r["scn"]))
        print("     " + r["line"])
        print("     ep_steps=%d | term=%s trunc=%s | hành động: %s" %
              (r["ep_steps"], r["term"], r["trunc"], r["action"]))
    print("=" * 120)
    from collections import Counter
    cnt = Counter()
    for r in ui.resets:
        tag = r["line"].split("|")[1].strip()
        cnt[(r["scn"], tag)] += 1
    for k, v in sorted(cnt.items()):
        print("%-24s %-40s x%d" % (k[0], k[1], v))


if __name__ == "__main__":
    main()
