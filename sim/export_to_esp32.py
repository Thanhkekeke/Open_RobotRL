"""export_to_esp32.py — xuat mo hinh RL 14-obs/2-action (best_inner_s4) ra rl_weights.h cho ESP32-S3.

  python export_to_esp32.py

Xuat:
  - VecNormalize obs (mean[14], inv_std = 1/sqrt(var+1e-8)), clip_obs=10
  - policy MLP 14 -> 128 -> 128 -> 2 (Tanh), clip(-1,1)
  - rl_infer(const float raw_obs[14], float act_out[2]) thuan C++
  - ghi vao sketch Robot8_ESP32_RL\\rl_weights.h (+ ban code_esp_inner\\rl_weights.h)
  - rl_weights.npz cho sim_bridge_robot8.py
Kiem chung: 100 mau raw_obs ngau nhien, so act_cpp (bien dich zig c++) vs act_sb3.
"""
import os
import subprocess
import sys

import numpy as np

BASE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.normpath(os.path.join(BASE, "..", "firmware"))
SKETCH_DIR = os.path.join(OUT_DIR, "Robot8_ESP32_RL")
MODEL = os.path.normpath(os.path.join(BASE, "..", "pretrained", "best_inner_s4.zip"))
VEC = os.path.normpath(os.path.join(BASE, "..", "pretrained", "best_inner_s4_vec.pkl"))
HEADER = os.path.join(SKETCH_DIR, "rl_weights.h")
HEADER_SKETCH = os.path.join(SKETCH_DIR, "rl_weights.h")
NPZ = os.path.join(OUT_DIR, "rl_weights.npz")
def _find_zig():
    import shutil
    z = shutil.which("zig")
    if z:
        return z
    cand = os.path.join(sys.prefix, "Lib", "site-packages", "ziglang", "zig.exe")
    return cand if os.path.exists(cand) else "zig"
ZIG = _find_zig()

EPS = 1e-8
CLIP_OBS = 10.0
N_IN = 14


def fmt(v):
    s = f"{float(v):.9g}"
    if not any(c in s for c in ".eE"):
        s += ".0"
    return s + "f"


def write_header(mean, inv_std, W0, b0, W1, b1, W2, b2):
    L = []
    L.append("// ============================================================================")
    L.append("// rl_weights.h — robot8 inner RL 14 obs / 2 action (best_inner_s4)")
    L.append("// Sinh tu dong boi export_to_esp32.py — KHONG sua tay.")
    L.append("// obs (raw): [pitch, roll, gx, gy, gz, wL/19.635, wR/19.635, legL, legR,")
    L.append("//             prev_aL, prev_aR, cmd_pitch, cmd_roll, cmd_wz]")
    L.append("// actor: MLP 14 -> 128(Tanh) -> 128(Tanh) -> 2, clip(-1,1)")
    L.append("// ============================================================================")
    L.append("#pragma once")
    L.append("#include <math.h>")
    L.append("#if defined(ARDUINO)")
    L.append("#include <Arduino.h>")
    L.append("#else")
    L.append("#include <cstdint>")
    L.append("#ifndef PROGMEM")
    L.append("#define PROGMEM")
    L.append("#endif")
    L.append("#endif")
    L.append("")
    L.append(f"static const int   RL_N_IN   = {N_IN};")
    L.append("static const int   RL_N_H1   = 128;")
    L.append("static const int   RL_N_H2   = 128;")
    L.append("static const int   RL_N_OUT  = 2;")
    L.append(f"static const float RL_CLIP_OBS = {CLIP_OBS:.1f}f;")
    L.append("")

    def arr(name, values, per_line=8):
        L.append(f"static const float {name}[{len(values)}] PROGMEM = {{")
        for i in range(0, len(values), per_line):
            L.append("  " + ", ".join(fmt(v) for v in values[i:i + per_line]) + ",")
        L.append("};")
        L.append("")

    arr("RL_OBS_MEAN", np.asarray(mean).reshape(-1))
    arr("RL_OBS_INV_STD", np.asarray(inv_std).reshape(-1))
    arr("RL_W0", W0.reshape(-1))     # (128,14) row-major: W0[j*14+i]
    arr("RL_B0", b0.reshape(-1))
    arr("RL_W1", W1.reshape(-1))     # (128,128): W1[j*128+i]
    arr("RL_B1", b1.reshape(-1))
    arr("RL_W2", W2.reshape(-1))     # (2,128): W2[k*128+i]
    arr("RL_B2", b2.reshape(-1))

    L.append("static inline float rl_clipf(float x, float lo, float hi) {")
    L.append("  return x < lo ? lo : (x > hi ? hi : x);")
    L.append("}")
    L.append("")
    L.append("// raw_obs: 14 gia tri chua chuan hoa (dung don vi nhu env)")
    L.append("static void rl_infer(const float raw_obs[14], float act_out[2]) {")
    L.append("  float x[14];")
    L.append("  for (int i = 0; i < 14; i++) {")
    L.append("    x[i] = rl_clipf((raw_obs[i] - RL_OBS_MEAN[i]) * RL_OBS_INV_STD[i],")
    L.append("                    -RL_CLIP_OBS, RL_CLIP_OBS);")
    L.append("  }")
    L.append("  float h1[128];")
    L.append("  for (int j = 0; j < 128; j++) {")
    L.append("    float s = RL_B0[j];")
    L.append("    const float *w = &RL_W0[j * 14];")
    L.append("    for (int i = 0; i < 14; i++) s += w[i] * x[i];")
    L.append("    h1[j] = tanhf(s);")
    L.append("  }")
    L.append("  float h2[128];")
    L.append("  for (int j = 0; j < 128; j++) {")
    L.append("    float s = RL_B1[j];")
    L.append("    const float *w = &RL_W1[j * 128];")
    L.append("    for (int i = 0; i < 128; i++) s += w[i] * h1[i];")
    L.append("    h2[j] = tanhf(s);")
    L.append("  }")
    L.append("  for (int k = 0; k < 2; k++) {")
    L.append("    float s = RL_B2[k];")
    L.append("    const float *w = &RL_W2[k * 128];")
    L.append("    for (int i = 0; i < 128; i++) s += w[i] * h2[i];")
    L.append("    act_out[k] = rl_clipf(s, -1.0f, 1.0f);")
    L.append("  }")
    L.append("}")
    L.append("")
    return "\n".join(L)


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    import torch
    torch.set_num_threads(1)
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    sys.path.insert(0, BASE)
    from robot8_inner_env import Robot8InnerEnv

    dummy = DummyVecEnv([lambda: Robot8InnerEnv(enable_bumps=False, enable_dr=False)])
    vn = VecNormalize.load(VEC, dummy)
    vn.training = False
    vn.norm_reward = False
    model = PPO.load(MODEL, device="cpu")
    pol = model.policy
    mean = np.asarray(vn.obs_rms.mean, dtype=np.float64).reshape(-1)
    var = np.asarray(vn.obs_rms.var, dtype=np.float64).reshape(-1)
    inv_std = 1.0 / np.sqrt(var + EPS)
    print(f"[EXPORT] model={MODEL}")
    print(f"  obs dim={mean.size} clip_obs={vn.clip_obs} eps={vn.epsilon}")
    print(f"  mean   = {np.round(mean, 4)}")
    print(f"  inv_std= {np.round(inv_std, 4)}")

    pn = pol.mlp_extractor.policy_net
    layers = [m for m in pn if isinstance(m, torch.nn.Linear)]
    an = pol.action_net
    print("  policy_net layers:", [(m.in_features, m.out_features) for m in layers],
          "| action_net:", (an.in_features, an.out_features))
    assert len(layers) == 2 and layers[0].in_features == 14 and layers[0].out_features == 128
    assert layers[1].in_features == 128 and layers[1].out_features == 128
    assert an.in_features == 128 and an.out_features == 2
    assert isinstance(pn[1], torch.nn.Tanh) and isinstance(pn[3], torch.nn.Tanh)
    W0 = layers[0].weight.detach().cpu().numpy().astype(np.float64)
    b0 = layers[0].bias.detach().cpu().numpy().astype(np.float64)
    W1 = layers[1].weight.detach().cpu().numpy().astype(np.float64)
    b1 = layers[1].bias.detach().cpu().numpy().astype(np.float64)
    W2 = an.weight.detach().cpu().numpy().astype(np.float64)
    b2 = an.bias.detach().cpu().numpy().astype(np.float64)

    txt = write_header(mean, inv_std, W0, b0, W1, b1, W2, b2)
    with open(HEADER, "w", encoding="utf-8") as f:
        f.write(txt)
    print(f"  wrote {HEADER} ({len(txt)} bytes)")
    os.makedirs(SKETCH_DIR, exist_ok=True)
    with open(HEADER_SKETCH, "w", encoding="utf-8") as f:
        f.write(txt)
    print(f"  wrote {HEADER_SKETCH} ({len(txt)} bytes)")
    # npz gọn cho sim_bridge_robot8.py (nạp nhanh, không cần torch/SB3)
    np.savez(NPZ, W0=W0, b0=b0, W1=W1, b1=b1, W2=W2, b2=b2,
             obs_mean=mean, obs_inv_std=inv_std)
    print(f"  wrote {NPZ} ({os.path.getsize(NPZ)} bytes)")

    # ---- verify: 100 random raw_obs ----
    rng = np.random.default_rng(12345)
    N = 100
    obs_raw = np.zeros((N, 14), dtype=np.float64)
    obs_raw[:, 0] = rng.uniform(-0.3, 0.3, N)      # pitch
    obs_raw[:, 1] = rng.uniform(-0.25, 0.25, N)    # roll
    obs_raw[:, 2:5] = rng.uniform(-2.0, 2.0, (N, 3))  # gyro
    obs_raw[:, 5:7] = rng.uniform(-1.0, 1.0, (N, 2))  # w/19.635
    obs_raw[:, 7:9] = rng.uniform(0.2, 0.8, (N, 2))   # legs
    obs_raw[:, 9:11] = rng.uniform(-1.0, 1.0, (N, 2))  # prev_a
    obs_raw[:, 11] = rng.uniform(-0.07, 0.07, N)   # cmd_pitch
    obs_raw[:, 12] = rng.uniform(-0.21, 0.21, N)   # cmd_roll
    obs_raw[:, 13] = rng.uniform(-2.0, 2.0, N)     # cmd_wz
    obs_norm = vn.normalize_obs(obs_raw.astype(np.float32))
    # SB3 deterministic action = policy._predict with deterministic=True
    with torch.no_grad():
        th_obs = torch.as_tensor(obs_norm, dtype=torch.float32)
        act_sb3 = pol._predict(th_obs, deterministic=True).cpu().numpy()
        # env (robot8_inner_env.step) clip action ve [-1,1] de truoc khi dung; rl_infer cung clip.
        act_sb3 = np.clip(act_sb3, -1.0, 1.0)
    # C++ test file
    import tempfile
    cpp = os.path.join(tempfile.gettempdir(), "robot8_rl_verify.cpp")
    lines = ['#include <stdio.h>', '#include <math.h>', '#include "rl_weights.h"', '',
             'static const float TEST_OBS[%d][14] = {' % N]
    lines.append(",\n".join("  {" + ", ".join(fmt(v) for v in row) + "}" for row in obs_raw))
    lines.append("};")
    lines.append("static const float TEST_REF[%d][2] = {" % N)
    lines.append(",\n".join("  {" + ", ".join(fmt(v) for v in row) + "}" for row in act_sb3))
    lines.append("};")
    lines.append("""int main() {
  double maxd = 0.0; int worst = -1;
  for (int n = 0; n < %d; n++) {
    float out[2];
    rl_infer(TEST_OBS[n], out);
    for (int k = 0; k < 2; k++) {
      double d = fabs((double)out[k] - (double)TEST_REF[n][k]);
      if (d > maxd) { maxd = d; worst = n * 2 + k; }
    }
  }
  printf("max|act_cpp - act_sb3| = %%.9g (worst idx %%d)\\n", maxd, worst);
  printf("RESULT: %%s\\n", maxd < 1e-5 ? "PASS (<1e-5)" : "FAIL");
  return maxd < 1e-5 ? 0 : 1;
}
""" % N)
    with open(cpp, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    # Compile with zig c++ (bundled) if available; also do a float32 numpy sim as fallback.
    exe = os.path.join(tempfile.gettempdir(), "robot8_rl_verify.exe")
    ok_cpp = False
    if os.path.exists(ZIG):
        r = subprocess.run([ZIG, "c++", "-O2", "-std=c++17", "-I", SKETCH_DIR, cpp, "-o", exe],
                           capture_output=True, text=True)
        if r.returncode != 0:
            print("[ZIG] compile error:\n", r.stderr[-2000:])
        else:
            ok_cpp = True
    if ok_cpp:
        r = subprocess.run([exe], capture_output=True, text=True)
        print("[CPP]", r.stdout.strip())
    # numpy float32 simulation (exactly the same op order as rl_infer)
    mean32 = mean.astype(np.float32)
    inv32 = inv_std.astype(np.float32)
    W0f, b0f = W0.astype(np.float32), b0.astype(np.float32)
    W1f, b1f = W1.astype(np.float32), b1.astype(np.float32)
    W2f, b2f = W2.astype(np.float32), b2.astype(np.float32)
    sim = np.zeros((N, 2), dtype=np.float32)
    for n in range(N):
        x = np.clip((obs_raw[n].astype(np.float32) - mean32) * inv32, -10.0, 10.0)
        h1 = np.tanh(b0f + W0f @ x)
        h2 = np.tanh(b1f + W1f @ h1)
        out = np.clip(b2f + W2f @ h2, -1.0, 1.0)
        sim[n] = out
    d = float(np.max(np.abs(sim - act_sb3)))
    print(f"[FLOAT32-SIM] max|act_sim - act_sb3| = {d:.9g} -> {'PASS' if d < 1e-5 else 'FAIL'}")

    print("\n[EVAL RESULT best_inner_s4] chay: python eval_benchmark.py (13 kich ban x 15 s, Clean + DR)")


if __name__ == "__main__":
    main()
