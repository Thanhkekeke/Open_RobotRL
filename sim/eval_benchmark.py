"""eval_benchmark.py — cham diem 13 kich ban x 15 s (Clean + DR) cho model S4 (hoac S3).

  python sim/eval_benchmark.py                       # best_inner_s4
  python sim/eval_benchmark.py --model best_inner_s3 # so sanh

In bang day du 13 kich ban Clean + DR + cac chi so leo doc / dung doc / day / ramp / bump.
"""
import argparse
import os
import sys

import cloudpickle

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.normpath(os.path.join(BASE_DIR, "..", "logs"))
sys.path.insert(0, BASE_DIR)

from stable_baselines3 import PPO  # noqa: E402

from train_robot8_inner_s4_v2 import SAVE_DIR, SCENARIOS, StandardEvalCB  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="best_inner_s4")
    ap.add_argument("--vec", default=None)
    ap.add_argument("--seconds", type=float, default=15.0)
    args = ap.parse_args()
    model_path = os.path.join(SAVE_DIR, args.model + ".zip")
    vec_path = args.vec or os.path.join(SAVE_DIR, args.model + "_vec.pkl")
    if not os.path.exists(model_path):
        print("Khong co model:", model_path)
        sys.exit(1)
    if not os.path.exists(vec_path):
        print("Khong co vec:", vec_path)
        sys.exit(1)
    vn = cloudpickle.load(open(vec_path, "rb"))
    cb = StandardEvalCB(0, SAVE_DIR, "eval", os.path.join(LOG_DIR, "eval_tmp.txt"),
                        seconds=args.seconds)
    cb.model = PPO.load(model_path, device="cpu")
    cb.model.policy.set_training_mode(False)
    cb.rms_mean = vn.obs_rms.mean.astype("float32").copy()
    cb.rms_var = vn.obs_rms.var.astype("float32").copy()
    cb._obj = None
    out = cb.evaluate()
    print("=" * 100)
    print("MODEL", args.model, "| 13 kich ban x %.0fs" % args.seconds)
    for dr, tag in ((False, "CLEAN"), (True, "DR")):
        o = out[dr]
        print("-" * 100)
        print("%s: fell=%d/13 surv=%.1f%% perr=%.2f werr=%.3f score=%.3f climb=%.2f hold=%.2f"
              % (tag, o["nf"], o["frac"] * 100, o["perr"], o["werr"], o["score"], o["climb"], o["hold"]))
        for name, r in o["rows"]:
            extra = ""
            if name == "slope_up_10deg":
                extra = "  v_mean=%+.3f (cmd +0.250)" % r["v_mean"]
            elif name == "slope_hold_10deg":
                extra = "  v_mean=%+.3f (drift)" % r["v_mean"]
            elif name == "push_recover":
                extra = "  v_peak=%.3f v_final=%+.3f flips=%d" % (r.get("v_peak", 0), r.get("v_final", 0),
                                                                  r.get("v_flips", 0))
            elif name == "ramp_crest_stop":
                extra = "  x_end=%.2f v_end=%+.3f" % (r["x_end"], r["v_end"])
            print("  %-17s %-10s perr=%5.2f werr=%.3f gy=%4.1f tau=%.3f%s"
                  % (name, ("FALL@%.2fs" % r["t"]) if r["fell"] else "OK", r["perr"], r["werr"],
                     r["gy"], r["tau"], extra))
    print("=" * 100)


if __name__ == "__main__":
    main()
