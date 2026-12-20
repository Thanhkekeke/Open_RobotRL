"""finalize_s4.py — chot S4-v2: eval 13x2 & CHI xuat rl_weights.h khi dat Clean >= 12/13 & DR >= 10/13.

  python finalize_s4.py            # danh gia best_inner_s4; neu dat -> goi export_to_esp32.py
  python finalize_s4.py --no-export

Dieu kien xuat (theo yeu cau): Clean fell <= 1 (>= 12/13) VA DR fell <= 3 (>= 10/13).
"""
import argparse
import os
import sys

import cloudpickle

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE_DIR)

from stable_baselines3 import PPO  # noqa: E402

from train_robot8_inner_s4_v2 import SAVE_DIR, StandardEvalCB  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="best_inner_s4")
    ap.add_argument("--no-export", action="store_true")
    args = ap.parse_args()
    mp = os.path.join(SAVE_DIR, args.model + ".zip")
    vp = os.path.join(SAVE_DIR, args.model + "_vec.pkl")
    if not (os.path.exists(mp) and os.path.exists(vp)):
        print("Khong co model/vec:", mp, vp)
        sys.exit(2)
    vn = cloudpickle.load(open(vp, "rb"))
    cb = StandardEvalCB(0, SAVE_DIR, "eval", os.path.normpath(os.path.join(BASE_DIR, "..", "logs", "eval_tmp.txt")))
    cb.model = PPO.load(mp, device="cpu")
    cb.model.policy.set_training_mode(False)
    cb.rms_mean = vn.obs_rms.mean.astype("float32").copy()
    cb.rms_var = vn.obs_rms.var.astype("float32").copy()
    out = cb.evaluate()
    for dr, tag in ((False, "CLEAN"), (True, "DR")):
        o = out[dr]
        names = {name: r for name, r in o["rows"]}
        print("=" * 90)
        print("[%s] fell=%d/13 surv=%.1f%% perr=%.2f climb=%.2f hold=%.2f ramp=%.2f score=%.3f"
              % (tag, o["nf"], o["frac"] * 100, o["perr"], o["climb"], o["hold"], o["ramp"], o["score"]))
        print("  slope_up v_mean=%+.3f (%s) | slope_hold v_mean=%+.3f (%s) | ramp x_end=%.2f (%s) | push %s"
              % (names["slope_up_10deg"]["v_mean"], "OK" if not names["slope_up_10deg"]["fell"] else "FALL",
                 names["slope_hold_10deg"]["v_mean"], "OK" if not names["slope_hold_10deg"]["fell"] else "FALL",
                 names["ramp_crest_stop"]["x_end"], "OK" if not names["ramp_crest_stop"]["fell"] else "FALL",
                 "OK" if not names["push_recover"]["fell"] else "FALL"))
        for name, r in o["rows"]:
            print("  %-17s %-10s perr=%5.2f" % (name, ("FALL@%.2fs" % r["t"]) if r["fell"] else "OK", r["perr"]))
    clean_ok = out[False]["nf"] <= 1
    dr_ok = out[True]["nf"] <= 3
    nc = {n: r for n, r in out[False]["rows"]}
    ramp_ok = nc["ramp_crest_stop"]["x_end"] >= 1.45
    up_ok = nc["slope_up_10deg"]["v_mean"] >= 0.18
    hold_ok = abs(nc["slope_hold_10deg"]["v_mean"]) <= 0.05
    ok_all = clean_ok and dr_ok and ramp_ok and up_ok and hold_ok
    print("=" * 90)
    print("DIEU KIEN XUAT: Clean %d/13 giam (>=12 can: %s) | DR %d/13 giam (>=10 can: %s) | "
          "ramp x_end=%.2f (>=1.45: %s) | slope_up v_mean=%+.3f (>=+0.18: %s) | "
          "slope_hold |v_mean|=%.3f (<=0.05: %s) => %s"
          % (out[False]["nf"], "OK" if clean_ok else "CHUA", out[True]["nf"], "OK" if dr_ok else "CHUA",
             nc["ramp_crest_stop"]["x_end"], "OK" if ramp_ok else "CHUA",
             nc["slope_up_10deg"]["v_mean"], "OK" if up_ok else "CHUA",
             abs(nc["slope_hold_10deg"]["v_mean"]), "OK" if hold_ok else "CHUA",
             "DU DIEU KIEN -> XUAT" if ok_all else "KHONG DU DIEU KIEN -> KHONG XUAT rl_weights.h"))
    if ok_all and not args.no_export:
        import export_to_esp32 as export_inner_s4
        export_inner_s4.main()
        print("DA XUAT rl_weights.h (S4-v2).")
    elif not args.no_export:
        print("Giu nguyen rl_weights.h hien tai (khong ghi de).")


if __name__ == "__main__":
    main()
