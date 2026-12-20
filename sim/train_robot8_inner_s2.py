"""train_robot8_inner_s2.py — PPO Giai doan 2 (Xoay + Go gach + DR), resume tu s1 final.

  python train_robot8_inner_s2.py

Load: models_robot8_inner/ppo_inner_s1_final.zip + ppo_inner_s1_final_vec.pkl
Env: robot8_inner_env.py enable_bumps=True, enable_dr=True
Save: models_robot8_inner/best_inner_s2.zip + best_inner_s2_vec.pkl,
      ppo_inner_s2_final.zip + vec
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import torch
import torch.nn as nn

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback  # noqa: E402
from stable_baselines3.common.vec_env import (DummyVecEnv, SubprocVecEnv, VecMonitor,  # noqa: E402
                                              VecNormalize)

from robot8_inner_env import Robot8InnerEnv  # noqa: E402

SAVE_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "pretrained"))
LOG_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "logs"))
os.makedirs(LOG_DIR, exist_ok=True)
S1_MODEL = os.path.join(SAVE_DIR, "ppo_inner_s1_final.zip")
S1_VEC = os.path.join(SAVE_DIR, "ppo_inner_s1_final_vec.pkl")


def linear_lr(start, end):
    def fn(progress_remaining):
        return float(end + (start - end) * progress_remaining)
    return fn


def make_env(seed, bumps=True, dr=True):
    def _thunk():
        os.environ["OMP_NUM_THREADS"] = "1"
        torch.set_num_threads(1)
        env = Robot8InnerEnv(enable_bumps=bumps, enable_dr=dr)
        env.reset(seed=seed)
        env.action_space.seed(seed)
        return env
    return _thunk


def place_bump(e, side, H=0.018, x_ahead=0.60):
    mp = e.bump_mid[side]
    theta = math.radians(14.0)
    hx, hz = 0.060, 0.010
    zc = H - (hx * math.sin(theta) + hz * math.cos(theta))
    x = float(e.data.qpos[e.root_q] + x_ahead)
    y = 0.086 if side == 0 else -0.086
    e.data.mocap_pos[mp] = [x, y, zc]
    e.data.mocap_quat[mp] = [math.cos(0.5 * theta), 0.0, -math.sin(0.5 * theta), 0.0]


SCENARIOS = [
    ("stand_h020", dict(v=0.0, wz=0.0, h=0.20, roll=0.0)),
    ("stand_h050", dict(v=0.0, wz=0.0, h=0.50, roll=0.0)),
    ("stand_h080", dict(v=0.0, wz=0.0, h=0.80, roll=0.0)),
    ("drive_p025", dict(v=0.25, wz=0.0, h=0.50, roll=0.0)),
    ("drive_m025", dict(v=-0.25, wz=0.0, h=0.50, roll=0.0)),
    ("turn_p10", dict(v=0.0, wz=1.0, h=0.50, roll=0.0, secs=15.0)),
    ("roll_p8", dict(v=0.0, wz=0.0, h=0.50, roll=math.radians(8.0))),
    ("roll_m8", dict(v=0.0, wz=0.0, h=0.50, roll=math.radians(-8.0))),
    ("bump_left", dict(v=0.20, wz=0.0, h=0.50, roll=0.0, bump=0, secs=15.0)),
    ("bump_right", dict(v=0.20, wz=0.0, h=0.50, roll=0.0, bump=1, secs=15.0)),
]


class ProgressCB(BaseCallback):
    def __init__(self, log_path, every=20000):
        super().__init__()
        self.log_path = log_path
        self.every = every
        self._t0 = None
        self._last = 0

    def _on_step(self) -> bool:
        if self._t0 is None:
            self._t0 = time.time()
        n = self.num_timesteps
        if n - self._last >= self.every:
            self._last = n
            buf = self.model.ep_info_buffer
            rew = float(np.mean([e["r"] for e in buf])) if buf else float("nan")
            ln = float(np.mean([e["l"] for e in buf])) if buf else float("nan")
            now = time.time()
            fps = max(0, n - 2_000_000) / max(1e-9, now - self._t0)
            line = f"[{n:8d}] fps={fps:6.0f} ep_rew={rew:8.1f} ep_len={ln:6.1f} elapsed={now - self._t0:6.1f}s"
            print(line, flush=True)
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        return True


class StandardEvalCB(BaseCallback):
    def __init__(self, eval_freq, save_dir, tag, log_path, seconds=15.0):
        super().__init__()
        self.eval_freq = int(eval_freq)
        self.save_dir = save_dir
        self.tag = tag
        self.log_path = log_path
        self.seconds = float(seconds)
        self._last = 0
        self.best = -1e9
        self._vec = None
        self._vn = None

    def _ensure(self):
        if self._vec is None:
            self._vec = DummyVecEnv([lambda: Robot8InnerEnv(enable_bumps=False, enable_dr=False)])
            self._vn = VecNormalize(self._vec, norm_obs=True, norm_reward=False,
                                    clip_obs=10.0, training=False)
            self._vn.training = False

    def _sync(self):
        tv = self.model.get_vec_normalize_env()
        self._vn.obs_rms.mean[:] = tv.obs_rms.mean
        self._vn.obs_rms.var[:] = tv.obs_rms.var
        self._vn.obs_rms.count = tv.obs_rms.count

    def _run_case(self, sc, seed):
        e = self._vn.envs[0]
        e.reset(seed=seed)
        e.next_cmd_step = 10 ** 18
        e.next_noise_step = 10 ** 18
        e.cmd_v_goal = float(sc.get("v", 0.0))
        e.cmd_wz_goal = float(sc.get("wz", 0.0))
        e.cmd_h_goal = float(sc.get("h", 0.50))
        e.cmd_roll = float(sc.get("roll", 0.0))
        e.cmd_pitch_noise = 0.0
        if "bump" in sc:
            place_bump(e, int(sc["bump"]), 0.018)
        secs = float(sc.get("secs", self.seconds))
        n = int(round(secs / e.dt))
        ep, ew, gy, tp = [], [], [], []
        wsat = 0
        tot = 0.0
        fell = False
        k = 0
        for k in range(n):
            obs = e._last_obs
            a, _ = self.model.predict(self._vn.normalize_obs(obs[None, :]), deterministic=True)
            obs, r, term, trunc, info = e.step(np.asarray(a[0], dtype=np.float64))
            tot += float(r)
            ep.append(abs(info["pitch"] - (info["pitch_eq"] + info["cmd_pitch"])))
            ew.append(abs(info["wz"] - info["cmd_wz"]))
            gy.append(info["gyro_y"])
            tp.append(info["max_tau"])
            wsat += int(info["w_sat"])
            if term or trunc:
                fell = True
                break
        t_alive = (k + 1) * e.dt
        return dict(fell=fell, t=t_alive, frac=t_alive / secs,
                    perr=math.degrees(float(np.mean(ep))) if ep else 0.0,
                    werr=float(np.mean(ew)) if ew else 0.0,
                    gy=math.degrees(float(np.std(gy))) if gy else 0.0,
                    tau=float(np.max(tp)) if tp else 0.0,
                    wsat=100.0 * wsat / max(1, len(ep)), rew=tot)

    def _evaluate(self):
        self._ensure()
        self._sync()
        rows = []
        for i, (name, sc) in enumerate(SCENARIOS):
            rows.append((name, self._run_case(sc, seed=5000 + i)))
        mean_frac = float(np.mean([r["frac"] for _, r in rows]))
        mean_perr = float(np.mean([r["perr"] for _, r in rows]))
        mean_werr = float(np.mean([r["werr"] for _, r in rows]))
        n_fell = sum(1 for _, r in rows if r["fell"])
        score = mean_frac - 0.01 * mean_perr
        return rows, score, mean_frac, mean_perr, mean_werr, n_fell

    def _on_step(self) -> bool:
        if self.num_timesteps - self._last < self.eval_freq:
            return True
        self._last = self.num_timesteps
        rows, score, mf, mp, mw, nf = self._evaluate()
        line = (f"[EVALCB] {self.num_timesteps} | fell={nf}/10 | surv={mf * 100:.1f}% | "
                f"|pitch_err|={mp:.2f}deg | |wz_err|={mw:.3f}rad/s | score={score:.3f}")
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(line + "\n")
            for name, r in rows:
                f.write(f"    {name:<12} {'FALL@%.2fs' % r['t'] if r['fell'] else 'OK':<10} "
                        f"perr={r['perr']:.2f} werr={r['werr']:.3f} gy={r['gy']:.1f} "
                        f"tau={r['tau']:.3f} wsat={r['wsat']:.1f}%\n")
        if score > self.best:
            self.best = score
            self.model.save(os.path.join(self.save_dir, f"best_inner_{self.tag}.zip"))
            self.model.get_env().save(os.path.join(self.save_dir, f"best_inner_{self.tag}_vec.pkl"))
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=2_000_000)
    ap.add_argument("--envs", type=int, default=10)
    ap.add_argument("--eval-freq", type=int, default=100_000)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--tag", default="s2")
    ap.add_argument("--lr-start", type=float, default=1.5e-4)
    ap.add_argument("--lr-end", type=float, default=3e-5)
    args = ap.parse_args()

    os.makedirs(SAVE_DIR, exist_ok=True)
    os.makedirs(LOG_DIR, exist_ok=True)
    torch.set_num_threads(1)
    log_path = os.path.join(LOG_DIR, "train_inner_s2.txt")
    with open(log_path, "a", encoding="utf-8") as f:
        f.write(f"\n=== PPO robot8_inner stage2 (turn35+go+DR) {time.strftime('%Y-%m-%d %H:%M:%S')} "
                f"(envs={args.envs}, steps={args.steps}, resume=s1_final)\n")
    print(f"[TRAIN-S2] resume s1_final + steps={args.steps} envs={args.envs} bumps=ON dr=ON "
          f"lr={args.lr_start:g}->{args.lr_end:g} target_kl=0.02", flush=True)

    venv = SubprocVecEnv([make_env(args.seed + 200 + i, bumps=True, dr=True) for i in range(args.envs)])
    venv = VecMonitor(venv)
    venv = VecNormalize.load(S1_VEC, venv)
    venv.training = True

    lr_fn = linear_lr(args.lr_start, args.lr_end)
    custom = dict(learning_rate=lr_fn, target_kl=0.02, ent_coef=0.002,
                  n_steps=1024, batch_size=256)
    model = PPO.load(S1_MODEL, env=venv, device="cpu", custom_objects=custom)
    model.learning_rate = lr_fn
    model.lr_schedule = lr_fn
    print(f"[RESUME] {S1_MODEL} da hoc {model.num_timesteps:,} buoc | "
          f"n_steps={model.n_steps} target_kl={model.target_kl} ent={model.ent_coef}", flush=True)

    cbs = [ProgressCB(log_path, every=20000),
           StandardEvalCB(args.eval_freq, SAVE_DIR, args.tag, log_path, seconds=15.0)]
    model.learn(total_timesteps=args.steps, callback=cbs, reset_num_timesteps=False, log_interval=10)
    model.save(os.path.join(SAVE_DIR, "ppo_inner_s2_final.zip"))
    venv.save(os.path.join(SAVE_DIR, "ppo_inner_s2_final_vec.pkl"))
    print("DONE", flush=True)
    venv.close()


if __name__ == "__main__":
    main()
