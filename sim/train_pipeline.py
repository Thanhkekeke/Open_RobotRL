"""train_pipeline.py — chay xuyen suot qua trinh train Robot8 tu dau (S1 -> S2 -> S3 -> S4).

  python sim/train_pipeline.py --stage all      # S1 -> S2 -> S3 -> S4 (khuyen nghi)
  python sim/train_pipeline.py --stage s3       # chi chay 1 giai doan
  python sim/train_pipeline.py --stage all --steps 1000000   # ghi de so buoc S1..S3
  python sim/train_pipeline.py --stage s4 --steps-a 1000000 --steps-b 1500000

Thu tu & file:
  s1 -> train_robot8_inner.py      (clean, 2M)        -> pretrained/best_inner_s1.zip + ppo_inner_s1_final
  s2 -> train_robot8_inner_s2.py   (xoay + go + DR)   -> pretrained/best_inner_s2.zip + ppo_inner_s2_final
  s3 -> train_robot8_inner_s3.py   (fine-tune + DR)   -> pretrained/best_inner_s3.zip + ppo_inner_s3_final
  s4 -> train_robot8_inner_s4_v2.py --phase all       (terrain A/B) -> pretrained/best_inner_s4.zip + ppo_inner_s4_final
Sau khi xong: python sim/eval_benchmark.py ; python sim/finalize_s4.py (hoac export_to_esp32.py)
"""
import argparse
import os
import subprocess
import sys
import time

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
STAGES = [
    ("s1", "train_robot8_inner.py"),
    ("s2", "train_robot8_inner_s2.py"),
    ("s3", "train_robot8_inner_s3.py"),
    ("s4", "train_robot8_inner_s4_v2.py"),
]


def main():
    ap = argparse.ArgumentParser(description="Train Robot8 tu dau: S1 -> S2 -> S3 -> S4")
    ap.add_argument("--stage", default="all", choices=["all", "s1", "s2", "s3", "s4"])
    ap.add_argument("--envs", type=int, default=10, help="so env song song (CPU)")
    ap.add_argument("--steps", type=int, default=None, help="so buoc cho tung stage s1..s3")
    ap.add_argument("--steps-a", type=int, default=None, help="S4 Pha A (clean terrain)")
    ap.add_argument("--steps-b", type=int, default=None, help="S4 Pha B (DR terrain)")
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    todo = STAGES if args.stage == "all" else [s for s in STAGES if s[0] == args.stage]
    print("=" * 70)
    print("Robot8 train pipeline | stages:", ", ".join(n for n, _ in todo),
          "| envs:", args.envs, "| seed:", args.seed)
    print("=" * 70, flush=True)
    for name, script in todo:
        path = os.path.join(SIM_DIR, script)
        if not os.path.exists(path):
            print("[LOI] khong thay", path)
            sys.exit(1)
        cmd = [sys.executable, "-X", "utf8", path]
        if name in ("s1", "s2", "s3"):
            cmd += ["--envs", str(args.envs), "--seed", str(args.seed)]
            if args.steps:
                cmd += ["--steps", str(args.steps)]
        else:
            cmd += ["--envs", str(args.envs), "--seed", str(args.seed), "--phase", "all"]
            if args.steps_a:
                cmd += ["--steps-A", str(args.steps_a)]
            if args.steps_b:
                cmd += ["--steps-B", str(args.steps_b)]
        print("\n>>> [%s] %s" % (name, " ".join(cmd)), flush=True)
        t0 = time.time()
        rc = subprocess.run(cmd, cwd=SIM_DIR).returncode
        print("<<< [%s] xong sau %.1f phut (exit %d)" % (name, (time.time() - t0) / 60.0, rc), flush=True)
        if rc != 0:
            print("[LOI] stage %s that bai — dung pipeline." % name)
            sys.exit(rc)
    print("\nXONG. Kiem tra pretrained/ roi chay: python sim/eval_benchmark.py")
    print("Neu dat chuan: python sim/finalize_s4.py  (tự xuat rl_weights.h neu du dieu kien)")


if __name__ == "__main__":
    main()
