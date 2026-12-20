"""train_robot8_inner_s4_v2.py — PPO S4-v2 hai pha sach (CHILD-level env da sua Roll gain + tran i_pitch).

  Pha A (1.0M, Clean Terrain): resume best_inner_s3, enable_terrain=True, enable_dr=False,
                               lr 1.2e-4 -> 5e-5, target_kl=0.02, ent=0.001
                               -> s4v2_phaseA.zip/_vec.pkl (best trong pha) + s4v2_phaseA_final
  Pha B (1.5M, DR Terrain)   : resume tu best Pha A, enable_terrain=True, enable_dr=True,
                               lr 8e-5 -> 1.5e-5, target_kl=0.015, ent=0.0008
                               -> best_inner_s4.zip/_vec.pkl + ppo_inner_s4_final.zip/_vec.pkl

  python train_robot8_inner_s4_v2.py --phase A
  python train_robot8_inner_s4_v2.py --phase B
  python train_robot8_inner_s4_v2.py --phase all

EVALCB moi 100k: 13 ca Clean + 13 ca DR; diem = so song + toc do leo slope_up + x_end ramp (>=1.2m).
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import mujoco  # noqa: E402
import torch

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback  # noqa: E402
from stable_baselines3.common.vec_env import (SubprocVecEnv, VecMonitor, VecNormalize)  # noqa: E402

from robot8_inner_env import Robot8InnerEnv  # noqa: E402

SAVE_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "pretrained"))
LOG_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "logs"))
os.makedirs(LOG_DIR, exist_ok=True)
S3_MODEL = os.path.join(SAVE_DIR, "best_inner_s3.zip")
S3_VEC = os.path.join(SAVE_DIR, "best_inner_s3_vec.pkl")
PHASE_A_MODEL = os.path.join(SAVE_DIR, "s4v2_phaseA.zip")
PHASE_A_VEC = os.path.join(SAVE_DIR, "s4v2_phaseA_vec.pkl")
LOG_PATH = os.path.join(LOG_DIR, "train_inner_s4_v2.txt")


def linear_lr(start, end):
    def fn(progress_remaining):
        return float(end + (start - end) * progress_remaining)
    return fn


def make_env(seed, dr):
    def _thunk():
        os.environ["OMP_NUM_THREADS"] = "1"
        torch.set_num_threads(1)
        env = Robot8InnerEnv(enable_bumps=False, enable_dr=dr, enable_terrain=True)
        env.reset(seed=seed)
        env.action_space.seed(seed)
        return env
    return _thunk


# ---------------- 13 kich ban eval (8 co ban + 5 moi bat buoc) ----------------
SCENARIOS = [
    ("stand_h020", dict(v=0.0, wz=0.0, h=0.20, roll=0.0)),
    ("stand_h050", dict(v=0.0, wz=0.0, h=0.50, roll=0.0)),
    ("stand_h080", dict(v=0.0, wz=0.0, h=0.80, roll=0.0)),
    ("drive_p025", dict(v=0.25, wz=0.0, h=0.50, roll=0.0)),
    ("drive_m025", dict(v=-0.25, wz=0.0, h=0.50, roll=0.0)),
    ("turn_p10", dict(v=0.0, wz=1.0, h=0.50, roll=0.0, secs=15.0)),
    ("roll_p8", dict(v=0.0, wz=0.0, h=0.50, roll=math.radians(8.0), h0=0.50)),
    ("roll_m8", dict(v=0.0, wz=0.0, h=0.50, roll=math.radians(-8.0), h0=0.50)),
    ("push_recover", dict(v=0.0, wz=0.0, h=0.50, roll=0.0, push=(2.0, 1.8))),
    ("slope_up_10deg", dict(v=0.25, wz=0.0, h=0.50, roll=0.0,
                            terrain=dict(kind="tilt", alpha_deg=10.0, beta_deg=0.0))),
    ("slope_hold_10deg", dict(v=0.0, wz=0.0, h=0.50, roll=0.0,
                              terrain=dict(kind="tilt", alpha_deg=10.0, beta_deg=0.0))),
    ("ramp_crest_stop", dict(v=0.25, wz=0.0, h=0.50, roll=0.0,
                             terrain=dict(kind="ramp", dx=0.35, angle_deg=9),
                             drive_until_x=1.55)),
    ("rough_multi_bump", dict(v=0.20, wz=0.0, h=0.50, roll=0.0,
                              terrain=dict(kind="bumps", n=3, first=0.45, sep_lo=0.28, sep_hi=0.30,
                                           hs=[0.015, 0.018, 0.020], side0=0))),
]
RAMP_DX = 0.35
RAMP_CREST_X = 1.2      # x_end >= 1.2 m = da vuot dinh phang (dinh o ~1.34 m)


class StandardEvalCB(BaseCallback):
    """13 kich ban x 15 s, Clean + DR; diem uu tien song DR + leo doc + qua dinh ramp."""

    def __init__(self, eval_freq, save_dir, tag, log_path, seconds=15.0):
        super().__init__()
        self.eval_freq = int(eval_freq)
        self.save_dir = save_dir
        self.tag = tag
        self.log_path = log_path
        self.seconds = float(seconds)
        self._last = 0
        self.best = -1e9
        self.rms_mean = np.zeros(14, dtype=np.float32)
        self.rms_var = np.ones(14, dtype=np.float32)
        self._envs = {}
        self.best_paths = (os.path.join(save_dir, f"{tag}.zip"),
                           os.path.join(save_dir, f"{tag}_vec.pkl"))

    def _norm(self, obs):
        x = (obs - self.rms_mean) / np.sqrt(self.rms_var + 1e-8)
        return np.clip(x, -10.0, 10.0)

    def _env(self, dr):
        if dr not in self._envs:
            self._envs[dr] = Robot8InnerEnv(enable_bumps=False, enable_dr=dr, enable_terrain=True)
        return self._envs[dr]

    def _run_case(self, dr, sc, seed):
        e = self._env(dr)
        e.reset(seed=seed)
        e.next_cmd_step = 10 ** 18
        e.next_noise_step = 10 ** 18
        e.cmd_pitch_noise = 0.0
        terr = sc.get("terrain")
        if terr:
            e.set_terrain(**terr)
        else:
            e.set_terrain("flat")
        e.cmd_v_goal = float(sc.get("v", 0.0))
        e.cmd_wz_goal = float(sc.get("wz", 0.0))
        e.cmd_h_goal = float(sc.get("h", 0.50))
        e.cmd_roll = float(sc.get("roll", 0.0))
        h0v = sc.get("h0")
        if h0v is not None:
            # eval: khoi tao dung h0 (vd roll_p8/roll_m8 0.50), khong random xuong 0.30
            idx = int(round((float(h0v) - 0.2) / 0.1))
            idx = max(0, min(len(e.eq_reset) - 1, idx))
            e.data.qpos[:] = e.eq_reset[idx].copy()
            e.data.qvel[:] = 0.0
            mujoco.mj_forward(e.model, e.data)
            e.leg_ctrl.reset(float(h0v))
            e.pos_ctrl.reset(e._x_step())
            e.yaw_ctrl.reset(e._yaw())
        if hasattr(e, "_pitch_lpf"):
            _R, _p, _r, _gw, _gb = e._read()
            e._pitch_lpf = float(_p + (e.imu_bias_p if e.enable_dr else 0.0))
            e._roll_lpf = float(_r + (e.imu_bias_r if e.enable_dr else 0.0))
        e._last_obs = e._obs()
        push = sc.get("push")
        script = sc.get("script")
        secs = float(sc.get("secs", self.seconds))
        n = int(round(secs / e.dt))
        ep, ew, gy, tp = [], [], [], []
        vs, ts = [], []
        tot = 0.0
        fell = False
        k = 0
        obs = e._last_obs
        for k in range(n):
            t = k * e.dt
            if script:
                vg = script[0][1]
                for (tt, vv) in script:
                    if t >= tt:
                        vg = vv
                e.cmd_v_goal = float(vg)
            if sc.get("drive_until_x") is not None:
                # giu v_user=+0.25 den khi banh len dinh phang (x_world >= 1.55) hoac t >= 10 s
                xw = float(e.data.qpos[e.root_q])
                e.cmd_v_goal = 0.25 if (t < 10.0 and xw < float(sc["drive_until_x"])) else 0.0
            if push is not None and k == int(round(push[0] / e.dt)):
                e._manual_push_force[:] = [float(push[1]), 0.0]
                e._manual_push_left = int(round(0.15 / e.dt))
            a, _ = self.model.predict(self._norm(obs)[None, :], deterministic=True)
            obs, r, term, trunc, info = e.step(np.asarray(a[0], dtype=np.float64))
            tot += float(r)
            ep.append(abs(info["pitch"] - (info["pitch_eq"] + info["cmd_pitch"])))
            ew.append(abs(info["wz"] - info["cmd_wz"]))
            gy.append(info["gyro_y"])
            tp.append(info["max_tau"])
            vs.append(float(info["v"]))
            ts.append(t + e.dt)
            if term or trunc:
                fell = True
                break
        t_end = (k + 1) * e.dt
        v = np.asarray(vs)
        out = dict(fell=fell, t=t_end, frac=t_end / secs,
                   perr=math.degrees(float(np.mean(ep))) if ep else 0.0,
                   werr=float(np.mean(ew)) if ew else 0.0,
                   gy=math.degrees(float(np.std(gy))) if gy else 0.0,
                   tau=float(np.max(tp)) if tp else 0.0, rew=tot)
        if ts and ts[-1] > 1.5:
            sel = np.array([tt >= 1.5 for tt in ts])
            out["v_mean"] = float(np.mean(v[sel])) if np.any(sel) else 0.0
        else:
            out["v_mean"] = float(np.mean(v)) if v.size else 0.0
        if push is not None:
            k0 = int(round(push[0] / e.dt)) + 5
            va = v[k0:] if k0 < v.size else v
            out["v_peak"] = float(np.max(np.abs(va))) if va.size else 0.0
            out["v_final"] = float(np.mean(va[-100:])) if va.size >= 100 else (float(np.mean(va)) if va.size else 0.0)
            sc_ = 0
            prev_s = 0
            for x in va:
                s = 1 if x > 0.03 else (-1 if x < -0.03 else 0)
                if s != 0:
                    if prev_s != 0 and s != prev_s:
                        sc_ += 1
                    prev_s = s
            out["v_flips"] = sc_
        out["x_end"] = float(e._x_step())
        out["v_end"] = float(e._last_v) if hasattr(e, "_last_v") else 0.0
        return out

    def _sync_rms(self):
        try:
            tv = self.model.get_vec_normalize_env()
            if tv is not None and tv.obs_rms is not None:
                self.rms_mean = np.asarray(tv.obs_rms.mean, dtype=np.float32).copy()
                self.rms_var = np.asarray(tv.obs_rms.var, dtype=np.float32).copy()
        except Exception:
            pass

    def evaluate(self, report=False):
        self._sync_rms()
        out = {}
        for dr in (False, True):
            rows = []
            for i, (name, sc) in enumerate(SCENARIOS):
                rows.append((name, self._run_case(dr, sc, seed=5000 + i)))
            mf = float(np.mean([r["frac"] for _, r in rows]))
            mp = float(np.mean([r["perr"] for _, r in rows]))
            mw = float(np.mean([r["werr"] for _, r in rows]))
            nf = sum(1 for _, r in rows if r["fell"])
            d = {name: r for name, r in rows}
            up = d["slope_up_10deg"]; hold = d["slope_hold_10deg"]
            ramp = d["ramp_crest_stop"]; push = d["push_recover"]
            climb = float(np.clip(up["v_mean"] / 0.25, -1.0, 1.0)) * (1.0 if not up["fell"] else 0.5)
            hok = float(np.clip(1.0 - abs(hold["v_mean"]) / 0.10, 0.0, 1.0)) * (0.0 if hold["fell"] else 1.0)
            rprog = float(np.clip((ramp["x_end"] - RAMP_DX) / (RAMP_CREST_X - RAMP_DX), 0.0, 1.0)) * (0.0 if ramp["fell"] else 1.0)
            score = mf - 0.005 * mp + 0.10 * climb + 0.12 * rprog + 0.05 * hok
            out[dr] = dict(rows=rows, frac=mf, perr=mp, werr=mw, nf=nf, score=score,
                           climb=climb, hold=hok, ramp=rprog,
                           slope_up_ok=(not up["fell"] and up["v_mean"] > 0.20),
                           slope_hold_ok=(not hold["fell"] and abs(hold["v_mean"]) < 0.10),
                           ramp_ok=(not ramp["fell"] and ramp["x_end"] >= RAMP_CREST_X),
                           push_ok=not push["fell"])
        return out

    def _on_step(self) -> bool:
        if self.num_timesteps - self._last < self.eval_freq:
            return True
        self._last = self.num_timesteps
        out = self.evaluate()
        sc = 0.3 * out[False]["score"] + 0.7 * out[True]["score"]
        line = (f"[EVALCB] {self.num_timesteps} | clean fell={out[False]['nf']}/13 surv={out[False]['frac']*100:.1f}% "
                f"perr={out[False]['perr']:.2f} | DR fell={out[True]['nf']}/13 surv={out[True]['frac']*100:.1f}% "
                f"perr={out[True]['perr']:.2f} | climbC={out[False]['climb']:+.2f} climbD={out[True]['climb']:+.2f} "
                f"rampC={out[False]['ramp']:.2f} rampD={out[True]['ramp']:.2f} "
                f"holdC={out[False]['hold']:.2f} holdD={out[True]['hold']:.2f} | score={sc:.3f}")
        print(line, flush=True)
        with open(self.log_path, "a", encoding="utf-8") as f:
            f.write(line + "\n")
            for dr, tag in ((False, "CLEAN"), (True, "DR")):
                for name, r in out[dr]["rows"]:
                    extra = ""
                    if name == "slope_up_10deg":
                        extra = f" v_mean={r['v_mean']:+.3f}"
                    elif name == "slope_hold_10deg":
                        extra = f" v_mean={r['v_mean']:+.3f}"
                    elif name == "push_recover":
                        extra = f" v_peak={r.get('v_peak', 0):.3f} v_final={r.get('v_final', 0):+.3f} flips={r.get('v_flips', 0)}"
                    elif name == "ramp_crest_stop":
                        extra = f" x_end={r['x_end']:.2f} v_end={r['v_end']:+.3f}"
                    f.write(f"    {tag} {name:<17} {'FALL@%.2fs' % r['t'] if r['fell'] else 'OK':<10} "
                            f"perr={r['perr']:.2f} werr={r['werr']:.3f} gy={r['gy']:.1f} tau={r['tau']:.3f}{extra}\n")
        if sc > self.best:
            self.best = sc
            bp, bv = self.best_paths
            self.model.save(bp)
            self.model.get_env().save(bv)
            print(f"  [SAVE] {os.path.basename(bp)} score={sc:.3f} (C {out[False]['score']:.3f} D {out[True]['score']:.3f})",
                  flush=True)
        return True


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
            line = f"[{n:8d}] ep_rew={rew:8.1f} ep_len={ln:6.1f} elapsed={now - self._t0:6.1f}s"
            print(line, flush=True)
            with open(self.log_path, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        return True


def print_clean_report(out, label):
    o = out[False]
    print("=" * 100)
    print("[%s] CLEAN: fell=%d/13 surv=%.1f%% perr=%.2f climb=%.2f hold=%.2f ramp=%.2f score=%.3f"
          % (label, o["nf"], o["frac"] * 100, o["perr"], o["climb"], o["hold"], o["ramp"], o["score"]))
    for name, r in o["rows"]:
        extra = ""
        if name == "slope_up_10deg":
            extra = "  v_mean=%+.3f" % r["v_mean"]
        elif name == "slope_hold_10deg":
            extra = "  v_mean=%+.3f" % r["v_mean"]
        elif name == "push_recover":
            extra = "  v_peak=%.3f flips=%d" % (r.get("v_peak", 0), r.get("v_flips", 0))
        elif name == "ramp_crest_stop":
            extra = "  x_end=%.2f" % r["x_end"]
        print("  %-17s %-10s perr=%5.2f%s" % (name, ("FALL@%.2fs" % r["t"]) if r["fell"] else "OK", r["perr"], extra))
    print("  CHECK: slope_up(>0.20 m/s) = %s | slope_hold(|v|<0.10) = %s | ramp(x_end>=1.2) = %s | push = %s"
          % (o["slope_up_ok"], o["slope_hold_ok"], o["ramp_ok"], o["push_ok"]))
    print("=" * 100)


def run_phase(phase, steps, envs, seed, lr_start, lr_end, target_kl, ent, dr, resume_model, resume_vec,
              tag, log_path, seed_best=False):
    venv = SubprocVecEnv([make_env(seed + 300 + i, dr) for i in range(envs)])
    venv = VecMonitor(venv)
    venv = VecNormalize.load(resume_vec, venv)
    venv.training = True
    venv.norm_reward = False
    lr_fn = linear_lr(lr_start, lr_end)
    custom = dict(learning_rate=lr_fn, target_kl=target_kl, ent_coef=ent,
                  n_steps=1024, batch_size=256)
    model = PPO.load(resume_model, env=venv, device="cpu", custom_objects=custom)
    model.learning_rate = lr_fn
    model.lr_schedule = lr_fn
    print(f"[{phase}] resume {os.path.basename(resume_model)} + steps={steps} envs={envs} "
          f"dr={dr} lr={lr_start:g}->{lr_end:g} target_kl={target_kl} ent={ent} "
          f"| da hoc {model.num_timesteps:,} buoc", flush=True)
    with open(log_path, "a", encoding="utf-8") as f:
        f.write(f"\n=== PPO robot8_inner S4-v2 pha {phase} {time.strftime('%Y-%m-%d %H:%M:%S')} "
                f"(envs={envs}, steps={steps}, dr={dr}, lr={lr_start:g}->{lr_end:g}, "
                f"target_kl={target_kl}, ent={ent}, resume={os.path.basename(resume_model)})\n")
    cb_eval = StandardEvalCB(100_000, SAVE_DIR, tag, log_path, seconds=15.0)
    cbs = [ProgressCB(log_path, every=20000), cb_eval]
    cbs[0]._last = model.num_timesteps
    cbs[1]._last = model.num_timesteps
    if seed_best:
        cb_eval.model = model          # evaluate() can truoc khi learn() gan callback.model
        out0 = cb_eval.evaluate()
        sc0 = 0.3 * out0[False]["score"] + 0.7 * out0[True]["score"]
        cb_eval.best = sc0
        print(f"[{phase}] diem model khoi dau (truoc polish) = {sc0:.3f} | clean fell={out0[False]['nf']}/13 "
              f"DR fell={out0[True]['nf']}/13 (khong ghi de neu polish khong vuot)", flush=True)
    model.learn(total_timesteps=steps, callback=cbs, reset_num_timesteps=False, log_interval=10)
    return model, venv, cb_eval


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", default="all", choices=["A", "B", "polish", "all"])
    ap.add_argument("--envs", type=int, default=10)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--steps-A", type=int, default=1_000_000)
    ap.add_argument("--steps-B", type=int, default=1_500_000)
    ap.add_argument("--steps-polish", type=int, default=1_000_000)
    args = ap.parse_args()

    os.makedirs(SAVE_DIR, exist_ok=True)
    os.makedirs(LOG_DIR, exist_ok=True)
    torch.set_num_threads(1)

    if args.phase == "polish":
        model, venv, cb = run_phase("polish", args.steps_polish, args.envs, args.seed + 2000,
                                    6.0e-5, 1.0e-5, 0.015, 0.0008, True,
                                    os.path.join(SAVE_DIR, "best_inner_s4.zip"),
                                    os.path.join(SAVE_DIR, "best_inner_s4_vec.pkl"),
                                    "best_inner_s4", LOG_PATH, seed_best=True)
        print(f"[polish] best score = {cb.best:.3f}")
        venv.close()
        print("POLISH XONG -> best_inner_s4.zip/_vec.pkl la ban tot nhat (neu polish vuot)", flush=True)
        return

    if args.phase in ("A", "all"):
        model, venv, cb = run_phase("A", args.steps_A, args.envs, args.seed,
                                    1.2e-4, 5.0e-5, 0.02, 0.001, False,
                                    S3_MODEL, S3_VEC, "s4v2_phaseA", LOG_PATH)
        # luu ban cuoi Pha A + bang eval Clean
        model.save(os.path.join(SAVE_DIR, "s4v2_phaseA_final.zip"))
        venv.save(os.path.join(SAVE_DIR, "s4v2_phaseA_final_vec.pkl"))
        out = cb.evaluate()
        print(f"[PHA A] best score (C/D) = {cb.best:.3f} | final model da luu s4v2_phaseA_final")
        print_clean_report(out, "PHA A - CLEAN 13")
        with open(LOG_PATH, "a", encoding="utf-8") as f:
            f.write(f"[PHA A] best score={cb.best:.3f} | s4v2_phaseA.zip = ban tot nhat Pha A\n")
        venv.close()
        if args.phase == "A":
            print("PHA A XONG. Kiem tra bang Clean tren roi chay: --phase B", flush=True)
            return

    if args.phase in ("B", "all"):
        if not (os.path.exists(PHASE_A_MODEL) and os.path.exists(PHASE_A_VEC)):
            print("Khong co ban Pha A:", PHASE_A_MODEL)
            sys.exit(1)
        model, venv, cb = run_phase("B", args.steps_B, args.envs, args.seed + 1000,
                                    8.0e-5, 1.5e-5, 0.015, 0.0008, True,
                                    PHASE_A_MODEL, PHASE_A_VEC, "best_inner_s4", LOG_PATH)
        model.save(os.path.join(SAVE_DIR, "ppo_inner_s4_final.zip"))
        venv.save(os.path.join(SAVE_DIR, "ppo_inner_s4_final_vec.pkl"))
        out = cb.evaluate()
        print(f"[PHA B] best score = {cb.best:.3f}")
        for dr, tag in ((False, "PHA B - CLEAN 13"), (True, "PHA B - DR 13")):
            o = out[dr]
            print("=" * 100)
            print("[%s] fell=%d/13 surv=%.1f%% perr=%.2f climb=%.2f hold=%.2f ramp=%.2f score=%.3f"
                  % (tag, o["nf"], o["frac"] * 100, o["perr"], o["climb"], o["hold"], o["ramp"], o["score"]))
            for name, r in o["rows"]:
                extra = ""
                if name == "slope_up_10deg":
                    extra = "  v_mean=%+.3f" % r["v_mean"]
                elif name == "slope_hold_10deg":
                    extra = "  v_mean=%+.3f" % r["v_mean"]
                elif name == "push_recover":
                    extra = "  v_peak=%.3f flips=%d" % (r.get("v_peak", 0), r.get("v_flips", 0))
                elif name == "ramp_crest_stop":
                    extra = "  x_end=%.2f" % r["x_end"]
                print("  %-17s %-10s perr=%5.2f%s" % (name, ("FALL@%.2fs" % r["t"]) if r["fell"] else "OK", r["perr"], extra))
        venv.close()
        print("DONE S4-v2", flush=True)


if __name__ == "__main__":
    main()
