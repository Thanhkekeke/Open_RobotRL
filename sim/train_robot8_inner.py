"""train_robot8_inner.py — PPO Giai doan 1 (Clean, 2M) cho kien truc lai 14 obs / 2 action.

  python train_robot8_inner.py

Env: robot8_inner_env.py (enable_bumps=False, enable_dr=False), 100 Hz.
Save: models_robot8_inner/best_inner_s1.zip + best_inner_s1_vec.pkl, ppo_inner_s1_final.zip
"""
import argparse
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


def linear_lr(start, end):
    def fn(progress_remaining):
        return float(end + (start - end) * progress_remaining)
    return fn


def make_env(seed, bumps=False, dr=False):
    def _thunk():
        os.environ["OMP_NUM_THREADS"] = "1"
        torch.set_num_threads(1)
        env = Robot8InnerEnv(enable_bumps=bumps, enable_dr=dr)
        env.reset(seed=seed)
        env.action_space.seed(seed)
        return env
    return _thunk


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
            fps = n / max(1e-9, now - self._t0)
            line = (f"[{n:8d}] fps={fps:6.0f} ep_rew={rew:8.1f} ep_len={ln:6.1f} "
                    f"elapsed={now - self._t0:6.1f}s")
            print(line, flush=True)
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        return True


class EvalCB(BaseCallback):
    def __init__(self, eval_freq, n_ep, seconds, hz, save_dir, tag, log_path):
        super().__init__()
        self.eval_freq = int(eval_freq)
        self.n_ep = int(n_ep)
        self.seconds = float(seconds)
        self.hz = float(hz)
        self.save_dir = save_dir
        self.tag = tag
        self.log_path = log_path
        self._last = 0
        self.best = -1e18
        self._vec = None
        self._vn = None

    def _ensure(self):
        if self._vec is None:
            self._vec = DummyVecEnv([lambda: Robot8InnerEnv(enable_bumps=False, enable_dr=False)])
            self._vn = VecNormalize(self._vec, norm_obs=True, norm_reward=False,
                                    clip_obs=10.0, training=False)
            self._vn.training = False

    def _sync_stats(self):
        tv = self.model.get_vec_normalize_env()
        self._vn.obs_rms.mean[:] = tv.obs_rms.mean
        self._vn.obs_rms.var[:] = tv.obs_rms.var
        self._vn.obs_rms.count = tv.obs_rms.count

    def _evaluate(self):
        self._ensure()
        self._sync_stats()
        n = int(round(self.seconds * self.hz))
        lens, rews, perr, werr, gys, taus, wsat = [], [], [], [], [], [], []
        for ep in range(self.n_ep):
            obs = self._vn.reset()
            tot = 0.0
            k = 0
            ep_p, ep_w, ep_g = [], [], []
            tmax = 0.0
            nsat = 0
            nst = 0
            for k in range(n):
                a, _ = self.model.predict(obs, deterministic=True)
                obs, r, done, info = self._vn.step(a)
                inf = info[0] if isinstance(info, (list, tuple)) else info
                tot += float(r[0])
                ep_p.append(abs(inf["pitch"] - (inf["pitch_eq"] + inf["cmd_pitch"])))
                ep_w.append(abs(inf["wz"] - inf["cmd_wz"]))
                ep_g.append(inf["gyro_y"])
                tmax = max(tmax, inf["max_tau"])
                nsat += int(inf["w_sat"])
                nst += 1
                if done[0]:
                    break
            lens.append(k + 1)
            rews.append(tot)
            perr.append(float(np.mean(ep_p)) if ep_p else 0.0)
            werr.append(float(np.mean(ep_w)) if ep_w else 0.0)
            gys.append(float(np.std(ep_g)) if ep_g else 0.0)
            taus.append(tmax)
            wsat.append(100.0 * nsat / max(1, nst))
        return dict(len=float(np.mean(lens)), rew=float(np.mean(rews)),
                    perr=float(np.degrees(np.mean(perr))),
                    werr=float(np.mean(werr)),
                    gy=float(np.degrees(np.mean(gys))),
                    tau=float(np.max(taus)), wsat=float(np.mean(wsat)))

    def _on_step(self) -> bool:
        if self.num_timesteps - self._last < self.eval_freq:
            return True
        self._last = self.num_timesteps
        m = self._evaluate()
        line = (f"[EVALCB] {self.num_timesteps} | {m['len']:.0f} | {m['rew']:.1f} | "
                f"{m['perr']:.2f} | {m['werr']:.3f} | {m['gy']:.2f} | {m['tau']:.3f} | {m['wsat']:.1f}")
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(line + "\n")
        if m["rew"] > self.best:
            self.best = m["rew"]
            self.model.save(os.path.join(self.save_dir, f"best_inner_{self.tag}.zip"))
            self.model.get_env().save(os.path.join(self.save_dir, f"best_inner_{self.tag}_vec.pkl"))
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=2_000_000)
    ap.add_argument("--envs", type=int, default=10)
    ap.add_argument("--eval-freq", type=int, default=100_000)
    ap.add_argument("--eval-episodes", type=int, default=4)
    ap.add_argument("--eval-seconds", type=float, default=20.0)
    ap.add_argument("--lr-start", type=float, default=3e-4)
    ap.add_argument("--lr-end", type=float, default=5e-5)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--tag", default="s1")
    args = ap.parse_args()

    os.makedirs(SAVE_DIR, exist_ok=True)
    os.makedirs(LOG_DIR, exist_ok=True)
    torch.set_num_threads(1)
    log_path = os.path.join(LOG_DIR, "train_inner_s1.txt")
    with open(log_path, "a", encoding="utf-8") as f:
        f.write(f"\n=== PPO robot8_inner stage1 clean {time.strftime('%Y-%m-%d %H:%M:%S')} "
                f"(envs={args.envs}, steps={args.steps})\n")
    print(f"[TRAIN] inner stage1 clean steps={args.steps} envs={args.envs} dt=0.01 "
          f"n_steps=1024 batch=256 epochs=10 gamma=0.99 lam=0.95 target_kl=0.025 "
          f"ent={0.002} lr={args.lr_start:g}->{args.lr_end:g}", flush=True)

    venv = SubprocVecEnv([make_env(args.seed + 100 + i) for i in range(args.envs)])
    venv = VecMonitor(venv)
    venv = VecNormalize(venv, norm_obs=True, norm_reward=True, clip_obs=10.0, clip_reward=10.0)

    ppo_kwargs = dict(
        n_steps=1024,
        batch_size=256,
        n_epochs=10,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        target_kl=0.025,
        ent_coef=0.002,
        vf_coef=0.5,
        max_grad_norm=0.5,
        learning_rate=linear_lr(args.lr_start, args.lr_end),
        policy_kwargs=dict(net_arch=dict(pi=[128, 128], vf=[128, 128]),
                           activation_fn=nn.Tanh, log_std_init=-1.0),
        verbose=0,
        seed=args.seed,
        device="cpu",
    )
    model = PPO("MlpPolicy", venv, **ppo_kwargs)
    cbs = [ProgressCB(log_path, every=20000),
           EvalCB(args.eval_freq, args.eval_episodes, args.eval_seconds, 100.0,
                  SAVE_DIR, args.tag, log_path)]
    model.learn(total_timesteps=args.steps, callback=cbs, log_interval=10)
    model.save(os.path.join(SAVE_DIR, "ppo_inner_s1_final.zip"))
    venv.save(os.path.join(SAVE_DIR, "ppo_inner_s1_final_vec.pkl"))
    print("DONE", flush=True)
    venv.close()


if __name__ == "__main__":
    main()
